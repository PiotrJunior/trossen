#!/usr/bin/env python3
"""Drive a physical WidowX AI arm from the iLeader phone app.

No recording / episode-outcome handling here -- just: home the arm, wait for
the phone, and while Sync is held, mirror its motion onto the arm in
Cartesian space. Free Drive puts the arm into gravity-compensated backdrive
mode instead of position control.

Workflow:
1. Run this script. It homes the arm and records that pose as the fixed
   reference every Sync delta from the phone gets composed onto.
2. On the phone: open Settings, connect to this server, then on the main
   screen tap "Calibrate Robot" while holding the phone in whatever pose you
   want to correspond to the arm's current (home) position.
3. Hold Sync to drive the arm; toggle Free Drive to backdrive it by hand.
   Each Sync press re-anchors on the arm's actual pose at that instant, so
   anything that moved it in between -- your hands in Free Drive, or an
   external policy -- is picked up from where it now is, with no jump.

Hardware setup:
1. A WXAI V0 arm with follower end effector and ip at 192.168.1.2 (adjust below)
2. iPhone running iLeader, pointed at this machine in Settings (manual host or
   Bonjour)
"""

from __future__ import annotations

import pathlib
import sys
import time

import numpy as np
import trossen_arm

# Resolvable whether or not the package is installed: scripts/ sits beside
# src/, so point at it directly rather than requiring an editable install just
# to run this.
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))

from lerobot_teleoperator_iphone.server import (  # noqa: E402
    IPhoneLeaderServer,
    LeaderState,
    RobotMode,
    RobotState,
)

ARM_IP = "192.168.1.2"
HOME_JOINTS = np.array([0.0, np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0, 0.0])  # 6 arm joints + gripper

# Meters; adjust to your gripper's calibrated travel. Assumes tool=0 closed,
# tool=1 open -- flip the two values if that's backwards for your setup.
GRIPPER_CLOSED_M = 0.0
GRIPPER_OPEN_M = 0.04

LOOP_PERIOD_S = 0.01

# Fraction of each joint's factory-default max velocity to allow. Safety cap
# for teleop, independent of how fast the phone asks the arm to move.
# joint_limits resets to factory defaults on every controller power-cycle
# (it's not stored in EEPROM), so this must be re-applied every run.
MAX_SPEED_SCALE = 0.4

# Time to reach HOME_JOINTS, scaled up as MAX_SPEED_SCALE goes down so the
# homing move never has to exceed the capped velocity to hit a fixed
# deadline (2.0s is the baseline at full, uncapped speed).
HOME_GOAL_TIME_S = 1.0 / MAX_SPEED_SCALE

# End-effector speed ceilings for teleop commands. Each target gets a goal
# time proportional to how far it actually is from the arm, so a fast flick
# of the phone stretches into a longer move instead of demanding an
# impossible velocity. This is the counterpart to MAX_SPEED_SCALE above:
# that clamps per-joint velocity at the controller, this shapes the
# Cartesian command so the clamp is rarely reached in the first place.
MAX_LINEAR_SPEED_M_S = 0.25
MAX_ANGULAR_SPEED_RAD_S = 1.5


def quat_to_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    return np.array([
        [1 - 2 * (qy**2 + qz**2), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx**2 + qz**2), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx**2 + qy**2)],
    ])


def rotvec_to_matrix(rotvec: np.ndarray) -> np.ndarray:
    """Angle-axis rotation vector -> 3x3 rotation matrix (Rodrigues)."""
    angle = np.linalg.norm(rotvec)
    if angle < 1e-9:
        return np.eye(3)
    axis = rotvec / angle
    k = np.array([
        [0, -axis[2], axis[1]],
        [axis[2], 0, -axis[0]],
        [-axis[1], axis[0], 0],
    ])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def matrix_to_rotvec(r: np.ndarray) -> np.ndarray:
    """3x3 rotation matrix -> angle-axis rotation vector (Rodrigues)."""
    cos_angle = np.clip((np.trace(r) - 1) / 2, -1.0, 1.0)
    angle = np.arccos(cos_angle)
    if angle < 1e-6:
        return np.zeros(3)
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / (2 * np.sin(angle))
    return axis * angle


def matrix_to_quat(r: np.ndarray) -> np.ndarray:
    """3x3 rotation matrix -> quaternion (qx, qy, qz, qw)."""
    trace = np.trace(r)
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        qw = 0.25 / s
        qx = (r[2, 1] - r[1, 2]) * s
        qy = (r[0, 2] - r[2, 0]) * s
        qz = (r[1, 0] - r[0, 1]) * s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        qw = (r[2, 1] - r[1, 2]) / s
        qx = 0.25 * s
        qy = (r[0, 1] + r[1, 0]) / s
        qz = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        qw = (r[0, 2] - r[2, 0]) / s
        qx = (r[0, 1] + r[1, 0]) / s
        qy = 0.25 * s
        qz = (r[1, 2] + r[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        qw = (r[1, 0] - r[0, 1]) / s
        qx = (r[0, 2] + r[2, 0]) / s
        qy = (r[1, 2] + r[2, 1]) / s
        qz = 0.25 * s
    return np.array([qx, qy, qz, qw])


def cartesian_to_matrix(cartesian: np.ndarray) -> np.ndarray:
    """[x, y, z, rx, ry, rz] (as returned by get_cartesian_positions) -> 4x4."""
    m = np.eye(4)
    m[:3, :3] = rotvec_to_matrix(np.asarray(cartesian[3:]))
    m[:3, 3] = cartesian[:3]
    return m


def leader_pose_to_matrix(state: LeaderState) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = quat_to_matrix(*state.orientation)
    m[:3, 3] = state.position
    return m


def cartesian_target(
    sync_origin: np.ndarray, leader_origin: np.ndarray, state: LeaderState
) -> np.ndarray:
    """Where the arm should go: its own pose at the moment Sync was pressed,
    composed with the phone's motion since that press -> [x, y, z, rx, ry, rz].

    Re-baselining onto the arm's *actual* pose at each press -- rather than a
    fixed startup reference -- is what stops it jumping when something moved
    it in the meantime (by hand in Free Drive, or by an external policy). A
    stale idea of where the arm "should" be can't drag it anywhere.

    `leader_origin` is the phone's first frame of the engagement, so
    `inv(leader_origin) @ ...` measures from the press regardless of what the
    phone's own numbers are anchored to. As of motion protocol v5 the phone
    already sends motion since the press, making this division a near-no-op --
    it is kept because it also absorbs the frame of latency between the press
    and the first frame that carries it.
    """
    delta = np.linalg.inv(leader_origin) @ leader_pose_to_matrix(state)
    target = sync_origin @ delta
    return np.concatenate([target[:3, 3], matrix_to_rotvec(target[:3, :3])])


def robot_relative_pose(
    home: np.ndarray, current_cartesian: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Arm's actual current pose, relative to `home`, for the phone's status
    display. Note this is anchored to startup home, whereas the phone's
    sent-pose row is anchored to the current Sync press, so the two rows are
    not expected to agree."""
    relative = np.linalg.inv(home) @ cartesian_to_matrix(current_cartesian)
    return relative[:3, 3], matrix_to_quat(relative[:3, :3])


def goal_time_for(current_cartesian: np.ndarray, target: np.ndarray) -> float:
    """How long to give the arm to move from `current_cartesian` to `target`
    (both [x, y, z, rx, ry, rz]) without exceeding either speed ceiling.

    Floored at one loop period: commanding a move shorter than the interval
    until the next command would just mean asking for a speed we can't
    actually sustain, and invites overshoot at the end of each segment.
    """
    linear = float(np.linalg.norm(target[:3] - current_cartesian[:3]))
    # Angular distance is the magnitude of the rotation *between* the two
    # orientations -- not the difference of their rotation vectors, which
    # aren't a vector space (e.g. +pi and -pi about one axis are the same
    # orientation but differ by 2pi as vectors, implying a huge bogus move).
    relative_rotation = (
        rotvec_to_matrix(target[3:]) @ rotvec_to_matrix(current_cartesian[3:]).T
    )
    angular = float(np.linalg.norm(matrix_to_rotvec(relative_rotation)))
    return max(
        linear / MAX_LINEAR_SPEED_M_S,
        angular / MAX_ANGULAR_SPEED_RAD_S,
        LOOP_PERIOD_S,
    )


def apply_speed_cap(driver: trossen_arm.TrossenArmDriver) -> None:
    joint_limits = driver.get_joint_limits()
    for joint_limit in joint_limits:
        joint_limit.velocity_max *= MAX_SPEED_SCALE
        # Factory tolerance is ~0 (by design, to catch bugs in an untuned
        # script -- see set_joint_limits.py). Give the capped ceiling a bit
        # of headroom so brief PID/tracking overshoot doesn't itself fault.
        joint_limit.velocity_tolerance = joint_limit.velocity_max * 0.2
    driver.set_joint_limits(joint_limits)


def reconnect(driver: trossen_arm.TrossenArmDriver) -> None:
    """Re-establish the driver's connection after a network drop (e.g. the
    Mac sleeping invalidates its UDP socket's local address). Retries
    indefinitely rather than crashing the control loop over a transient
    network blip."""
    while True:
        try:
            driver.clear_error()
            return
        except trossen_arm.RuntimeError as e:
            print(f"Reconnect failed ({e}); retrying in 1s...")
            time.sleep(1.0)


def recover_from_driver_error(
    driver: trossen_arm.TrossenArmDriver, error: Exception, free_driving: bool
) -> None:
    # Typically a dropped network connection (e.g. the Mac went to sleep and
    # its UDP socket's local address is now stale) rather than an arm fault
    # -- reconnect and resume in whatever mode we were last in.
    print(f"Arm command failed ({error}); reconnecting...")
    reconnect(driver)
    if free_driving:
        driver.set_all_modes(trossen_arm.Mode.external_effort)
        driver.set_all_external_efforts([0.0] * 7, 0.0, False)
    else:
        driver.set_all_modes(trossen_arm.Mode.position)


def main() -> None:
    print("Configuring the arm...")
    driver = trossen_arm.TrossenArmDriver()
    driver.configure(
        trossen_arm.Model.wxai_v0,
        trossen_arm.StandardEndEffector.wxai_v0_follower,
        ARM_IP,
        True,  # clear_error: don't let a fault from a previous crashed run block startup
    )
    apply_speed_cap(driver)

    print("Moving to home position...")
    driver.set_all_modes(trossen_arm.Mode.position)
    driver.set_all_positions(HOME_JOINTS, HOME_GOAL_TIME_S, True)
    home = cartesian_to_matrix(np.array(driver.get_cartesian_positions()))

    free_driving = False
    # Set on each Sync press: the arm's pose and the phone's pose at that
    # instant. Every command while Sync is held is measured from this pair,
    # so whatever moved the arm between engagements is simply absorbed.
    syncing = False
    sync_origin = np.eye(4)
    leader_origin = np.eye(4)

    print("Waiting for iLeader to connect...")
    with IPhoneLeaderServer() as leader:
        leader.wait_for_connection()
        print("Connected. Hold Sync on the phone to drive the arm (Ctrl-C to stop).")

        try:
            while True:
                state = leader.get_state()
                mode = (
                    RobotMode.free_drive if free_driving
                    else RobotMode.moving if (state is not None and state.sync)
                    else RobotMode.idle
                )

                # Sent every tick regardless of Sync/state so the phone's
                # status display stays current. Optional -- the phone runs
                # fine without it (see IPhoneLeaderServer.send_robot_state).
                try:
                    current_cartesian = np.array(driver.get_cartesian_positions())
                    position, orientation = robot_relative_pose(home, current_cartesian)
                    leader.send_robot_state(RobotState(
                        position=tuple(position),
                        orientation=tuple(orientation),
                        gripper_position=driver.get_gripper_position(),
                        mode=mode,
                        streaming_enabled=True,
                        timestamp=time.monotonic(),
                    ))
                except trossen_arm.RuntimeError as e:
                    recover_from_driver_error(driver, e, free_driving)
                    time.sleep(LOOP_PERIOD_S)
                    continue

                if state is None:
                    # No fresh frame: the phone is gone, or its frames stopped
                    # arriving while the socket still looks up. Drop the
                    # engagement for the same reason a driver fault does --
                    # resuming must re-anchor on where the arm actually is, not
                    # command it toward a target derived from a sync_origin /
                    # leader_origin pair captured before the gap.
                    syncing = False
                    time.sleep(LOOP_PERIOD_S)
                    continue

                try:
                    if state.free_drive:
                        if not free_driving:
                            print("Free Drive: arm is now backdrivable.")
                            driver.set_all_modes(trossen_arm.Mode.external_effort)
                            driver.set_all_external_efforts([0.0] * 7, 0.0, False)
                            free_driving = True
                        syncing = False
                        time.sleep(LOOP_PERIOD_S)
                        continue

                    if free_driving:
                        print("Free Drive off; returning to position control.")
                        driver.set_all_modes(trossen_arm.Mode.position)
                        free_driving = False

                    if not state.sync:
                        syncing = False
                        time.sleep(LOOP_PERIOD_S)
                        continue

                    if not syncing:
                        # Rising edge of Sync: anchor to where the arm and the
                        # phone actually are right now, so the first command
                        # of this engagement is exactly the arm's current pose.
                        sync_origin = cartesian_to_matrix(current_cartesian)
                        leader_origin = leader_pose_to_matrix(state)
                        syncing = True

                    target = cartesian_target(sync_origin, leader_origin, state)
                    driver.set_cartesian_positions(
                        target,
                        trossen_arm.InterpolationSpace.cartesian,
                        goal_time_for(current_cartesian, target),
                        False,
                    )
                    gripper_target = (
                        GRIPPER_CLOSED_M + state.tool * (GRIPPER_OPEN_M - GRIPPER_CLOSED_M)
                    )
                    driver.set_gripper_position(gripper_target, 0.0, False)
                except trossen_arm.RuntimeError as e:
                    recover_from_driver_error(driver, e, free_driving)
                    # The arm may have sagged or been jostled while faulted,
                    # so treat resuming as a fresh engagement rather than
                    # commanding it back to a pre-fault target.
                    syncing = False

                time.sleep(LOOP_PERIOD_S)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
