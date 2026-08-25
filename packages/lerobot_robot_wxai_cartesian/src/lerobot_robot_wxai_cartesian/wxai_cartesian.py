"""WidowX AI arm driven in Cartesian space, as a LeRobot Robot plugin.

FRAMES
------
Three conventions are in play, deliberately. The rule is: **config is
human-facing and relative, the wire format is machine-facing and absolute.**

``home_offset``            zero frame, full rigid composition
    ``T_base_home = T_base_zero @ T_zero_home``. Relative because home needs
    an orientation, and composing poses is how you say "this pose, relative
    to that one".

``safety.workspace_*_m``   ROBOT BASE FRAME, absolute
    A box guards a physical table or wall, which are fixed in the world, so
    the bound belongs in the frame bolted to the world. Also invariant to
    end-effector changes, unlike a zero-relative box, which would move
    whenever t_flange_tool did.

``action`` / ``observation``   ROBOT BASE FRAME, absolute
    Passed to and read from the driver untransformed --
    ``set_cartesian_positions`` and ``get_cartesian_positions`` are both
    defined as "measured in the base frame".

    With ``action_space="delta"`` the action instead carries motion since the
    operator engaged, interpreted in the frame of the pose held at that
    instant (right multiplication -- see ``EngagementAnchor.resolve``). It is
    resolved to an absolute base-frame goal before anything else touches it,
    so everything downstream -- clamping, speed pacing, the driver call -- is
    unchanged and still absolute.

That leaves ``home_offset`` as the only relative quantity, and even that is
effectively additive: the tool pose at ``ZERO_JOINTS`` has identity rotation,
so the composition reduces to ``home_xyz = zero_xyz + offset_xyz``.

So ``ee.z`` is always base-frame z, whatever ``home_offset`` rotates. If home
is rotated, a 3-DOF action still translates along BASE axes while holding
home's orientation -- "+z" means up in the robot's world, not along the
gripper's approach axis. Zero and home affect only where the arm parks at
startup, where the box sits, and (in 3-DOF) which orientation is pinned.

Two reasons actions are not expressed relative to zero or home:

- Observations arrive from the driver in the base frame. Actions in a
  different frame would make ``action ~ observation`` sanity checks
  meaningless and give a policy its input and output in mismatched frames.
- ``home_offset`` is CONFIGURABLE. Home-relative actions would mean changing
  one config value silently reinterprets every previously recorded dataset --
  the same argument that forces ZERO_JOINTS to be a constant.

A zero-frame action space would be coherent (zero is fixed) and would read
more naturally, at the cost of a transform each way per tick and recorded
numbers that no longer match what the driver reports.
"""

from __future__ import annotations

import logging
import time
from typing import Any

import numpy as np
import trossen_arm
from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot.robots.robot import Robot

from .anchoring import EngagementAnchor
from .config_wxai_cartesian import JOINT_NAMES, ZERO_JOINTS, WXAICartesianConfig
from .kinematics import clamp_workspace, compose_cartesian, ensure_finite, goal_time_for

logger = logging.getLogger(__name__)

_EE_KEYS = ["ee.x", "ee.y", "ee.z", "ee.rx", "ee.ry", "ee.rz"]
# Deliberately NOT the same strings as _EE_KEYS -- see action_space in the
# config. A mismatched leader must fail the missing-keys check, not be
# silently reinterpreted.
_DELTA_KEYS = ["delta.x", "delta.y", "delta.z", "delta.rx", "delta.ry", "delta.rz"]
_SYNC_KEY = "sync"
_GRIPPER_KEY = "gripper.pos"

_INTERPOLATION = {
    "cartesian": trossen_arm.InterpolationSpace.cartesian,
    "joint": trossen_arm.InterpolationSpace.joint,
}


class WXAICartesian(Robot):
    config_class = WXAICartesianConfig
    name = "wxai_cartesian"

    def __init__(self, config: WXAICartesianConfig):
        super().__init__(config)
        self.config = config
        self.driver = trossen_arm.TrossenArmDriver()
        self.cameras = make_cameras_from_configs(config.cameras)
        self._is_connected = False

        # get_observation() runs immediately before send_action() every tick,
        # so the pose read there is reused instead of a second round-trip.
        # Guarded by an age check so the class stays correct if called outside
        # that loop (lerobot-replay, or any future async path).
        self._last_cartesian: np.ndarray | None = None
        self._last_cartesian_t: float = 0.0

        # Resolved at connect(), once the arm has actually reached ZERO_JOINTS
        # and reported where that puts the tool. Forward kinematics is not
        # duplicated here -- the arm is asked.
        self._zero_pose: np.ndarray | None = None      # tool pose at ZERO_JOINTS, base frame
        self._home_pose: np.ndarray | None = None      # zero_pose @ home_offset, base frame

        # Already absolute base-frame values, so unlike the poses above these
        # need nothing from the arm and resolve at construction.
        # Only used when action_space="delta"; harmless otherwise.
        self._anchor = EngagementAnchor()

        self._box_lo: np.ndarray | None = None
        self._box_hi: np.ndarray | None = None
        if config.safety.workspace_min_m is not None:
            self._box_lo = np.asarray(config.safety.workspace_min_m, dtype=float)
            self._box_hi = np.asarray(config.safety.workspace_max_m, dtype=float)

    # ------------------------------------------------------------------
    # Feature dicts -- computed from config, which is what makes the
    # 3/6-DOF and gripper switches work.
    # ------------------------------------------------------------------

    @property
    def action_features(self) -> dict:
        names = _DELTA_KEYS if self.config.action_space == "delta" else _EE_KEYS
        keys = names[:3] if self.config.control_dofs == 3 else list(names)
        if self.config.action_space == "delta":
            # Engagement state has to travel with the motion it qualifies:
            # the same delta means "hold still" on a released frame and "move
            # there" on an engaged one.
            keys.append(_SYNC_KEY)
        if self.config.gripper_enabled:
            # Absolute in both modes. The gripper has no re-anchoring problem
            # to solve -- a leader's slider already reports where it wants the
            # jaws, not how far they should shift from wherever they are.
            keys.append(_GRIPPER_KEY)
        return dict.fromkeys(keys, float)

    @property
    def observation_features(self) -> dict:
        """Complete and INDEPENDENT OF CONFIG -- an observation is what the
        robot *is*, not what you happen to be commanding.

        So joints, the full 6-DOF pose and the gripper are recorded even when
        control_dofs=3 pins the orientation or gripper_enabled=False pins the
        gripper. Recording is one-way and lossy; keeping every channel is what
        preserves the ability to detect IK branch flips after the fact and to
        retrain in joint space without collecting new data.

        A pinned channel is near-constant, so its normalisation statistics are
        degenerate. That is a *training-time* concern -- drop the feature when
        building the policy input. Solving it by not recording would trade a
        one-line filter for permanently missing data.
        """
        features: dict[str, Any] = {f"{name}.pos": float for name in JOINT_NAMES}
        features |= dict.fromkeys(_EE_KEYS, float)
        features[_GRIPPER_KEY] = float
        for name, camera in self.cameras.items():
            features[name] = (camera.height, camera.width, 3)
        return features

    @property
    def is_connected(self) -> bool:
        return self._is_connected and all(c.is_connected for c in self.cameras.values())

    @property
    def is_calibrated(self) -> bool:
        # The WidowX AI calibrates in firmware; LeRobot's motor-calibration
        # flow does not apply. Not a stub.
        return True

    def calibrate(self) -> None:
        logger.info("%s calibrates in firmware; nothing to do here", self.name)

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self.driver.configure(
            trossen_arm.Model.wxai_v0,
            trossen_arm.StandardEndEffector.wxai_v0_follower,
            self.config.ip_address,
            True,  # clear_error, so a previous crash does not block startup
        )
        self._is_connected = True

        self.configure()

        limits = self.driver.get_joint_limits()
        logger.info(
            "joint limits in force (factory, untouched): %s",
            [
                f"{n}: pos[{l.position_min:.4f},{l.position_max:.4f}]±{l.position_tolerance:.4f} "
                f"vel<{l.velocity_max:.4f}±{l.velocity_tolerance:.4f} "
                f"eff<{l.effort_max:.2f}±{l.effort_tolerance:.2f}"
                for n, l in zip(JOINT_NAMES, limits)
            ],
        )

        self._establish_reference_poses()

        for camera in self.cameras.values():
            camera.connect()

        logger.info(
            "%s connected: action space %s (control_dofs=%d, gripper_enabled=%s)",
            self.name,
            list(self.action_features),
            self.config.control_dofs,
            self.config.gripper_enabled,
        )

    def configure(self) -> None:
        """Idempotent runtime setup. Also re-run after error recovery, since
        the pinned gripper position is runtime state."""
        self._ensure_connected()
        # The arm may have sagged or been repositioned while faulted, so an
        # origin captured before that no longer describes anything. Dropping
        # it makes the next press re-anchor on wherever the arm actually is.
        self._anchor.release()
        if not self.config.gripper_enabled:
            gripper_limit = self.driver.get_joint_limits()[-1]
            pinned = self.config.gripper_fixed_position_m
            if not (gripper_limit.position_min <= pinned <= gripper_limit.position_max):
                raise ValueError(
                    f"gripper_fixed_position_m={pinned} is outside the gripper's "
                    f"limits [{gripper_limit.position_min}, {gripper_limit.position_max}]"
                )
            self.driver.set_gripper_position(pinned)
            logger.info("gripper disabled, pinned at %.4f m", pinned)

    def disconnect(self) -> None:
        if not self._is_connected:
            return
        try:
            self._goto_zero()
            self.driver.set_all_modes(trossen_arm.Mode.idle)
        finally:
            self.driver.cleanup()
            self._is_connected = False
            self._last_cartesian = None
            self._anchor.release()
            for camera in self.cameras.values():
                if camera.is_connected:
                    camera.disconnect()

    # ------------------------------------------------------------------
    # Per-tick
    # ------------------------------------------------------------------

    def get_observation(self) -> dict[str, Any]:
        self._ensure_connected()

        joints = np.asarray(self.driver.get_all_positions(), dtype=float)
        cartesian = np.asarray(self.driver.get_cartesian_positions(), dtype=float)
        self._last_cartesian = cartesian
        self._last_cartesian_t = time.monotonic()

        observation: dict[str, Any] = {
            f"{name}.pos": float(value) for name, value in zip(JOINT_NAMES, joints)
        }
        observation |= {key: float(v) for key, v in zip(_EE_KEYS, cartesian)}
        if self.config.gripper_enabled:
            observation[_GRIPPER_KEY] = float(joints[-1])
        for name, camera in self.cameras.items():
            observation[name] = camera.async_read()
        return observation

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        self._ensure_connected()

        missing = set(self.action_features) - set(action)
        if missing:
            raise ValueError(f"action is missing {sorted(missing)}")

        current = self._current_cartesian()
        goal = self._resolve_goal(action, current)
        if goal is None:
            # Delta mode, not engaged. Commanding nothing is deliberate:
            # re-sending a position target every idle tick fights the arm
            # against its own holding error.
            return dict(action)

        # Before anything reaches the driver. Clamping is NOT a NaN guard:
        # min(max(nan, lo), hi) propagates NaN straight through.
        ensure_finite("action", goal)
        if self.config.gripper_enabled:
            ensure_finite(_GRIPPER_KEY, [action[_GRIPPER_KEY]])

        # Bounds were resolved to absolute base-frame values at connect().
        goal = clamp_workspace(goal, self._box_lo, self._box_hi)

        # Timing comes from the FINAL goal: computing it from the unclamped
        # target would ask for a shorter move than planned and overspeed its tail.
        seconds = goal_time_for(
            current,
            goal,
            max_ee_linear_speed_m_s=self.config.safety.max_ee_linear_speed_m_s,
            max_ee_angular_speed_rad_s=self.config.safety.max_ee_angular_speed_rad_s,
            min_time_s=1.0 / self.config.loop_rate,
        )

        self.driver.set_cartesian_positions(
            goal.tolist(),
            _INTERPOLATION[self.config.interpolation_space],
            goal_time=seconds,
            blocking=False,  # LeRobot owns the loop timing
        )
        if self.config.gripper_enabled:
            self.driver.set_gripper_position(float(action[_GRIPPER_KEY]))

        # Post-clamp values -- what the arm was actually told, rather than what
        # the caller asked for.
        #
        # NOTE this return value goes NOWHERE under lerobot-record: record_loop
        # assigns `action_values` from the teleop processor's output and
        # discards `_sent_action`, so any clamping done here is invisible to
        # the dataset. Upstream has a TODO acknowledging it. If clamping needs
        # to be visible in recorded data, it has to happen in the
        # teleop_action_processor, whose output is both recorded and executed.
        if self.config.action_space == "delta":
            # A post-clamp *absolute* goal has no representation in a delta
            # feature space without inverting it against the anchor origin,
            # which would be work done purely for a value nothing reads.
            return dict(action)
        features = self.action_features
        sent = {k: float(v) for k, v in zip(_EE_KEYS, goal) if k in features}
        if self.config.gripper_enabled:
            sent[_GRIPPER_KEY] = float(action[_GRIPPER_KEY])
        return sent

    def _resolve_goal(self, action: dict[str, Any], current: np.ndarray) -> np.ndarray | None:
        """Action -> absolute base-frame goal, or None if nothing should be sent.

        The one place the two action spaces differ. Everything after this point
        -- finiteness, clamping, pacing, the driver call -- sees an absolute
        pose either way.
        """
        if self.config.action_space == "delta":
            names = _DELTA_KEYS
            engaged = bool(action[_SYNC_KEY])
        else:
            names = _EE_KEYS
            engaged = True

        translation = [float(action[k]) for k in names[:3]]
        if self.config.control_dofs == 6:
            rotation = [float(action[k]) for k in names[3:]]
        elif self.config.action_space == "delta":
            # 3-DOF delta: no rotation requested, so the identity rotation
            # vector. Pinning happens below, after composition.
            rotation = [0.0, 0.0, 0.0]
        else:
            # 3-DOF absolute: orientation is pinned to the home pose's.
            rotation = list(self._home_pose[3:])
        vec = np.array([*translation, *rotation], dtype=float)

        if self.config.action_space == "absolute":
            return vec

        ensure_finite("action", vec)
        goal = self._anchor.resolve(delta=vec, sync=engaged, current=current)
        if goal is not None and self.config.control_dofs == 3:
            # Re-pin after composing: the anchor's origin carries whatever
            # orientation the arm happened to hold at the press, which for a
            # 3-DOF episode must stay home's for the whole episode.
            goal[3:] = self._home_pose[3:]
        return goal

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------

    def _ensure_connected(self) -> None:
        if not self._is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected; call connect() first")

    def _current_cartesian(self) -> np.ndarray:
        max_age = 1.5 / self.config.loop_rate
        if self._last_cartesian is None or time.monotonic() - self._last_cartesian_t > max_age:
            return np.asarray(self.driver.get_cartesian_positions(), dtype=float)
        return self._last_cartesian

    def _outside_box(self, pose: np.ndarray) -> bool:
        return bool(np.any(pose[:3] < self._box_lo) or np.any(pose[:3] > self._box_hi))

    def _goto_zero(self) -> None:
        """Joint-space move to the fixed reference configuration."""
        self.driver.set_all_positions(
            list(ZERO_JOINTS),
            goal_time=self.config.zero_goal_time_s,
            blocking=True,
        )

    def _establish_reference_poses(self) -> None:
        """Go to zero, learn where that is, then go to home.

        Zero first, always: it is a joint-space move, so it needs no IK and
        reaches a known configuration from anywhere -- including a pose whose
        IK branch differs from home's. Driving straight to home from an
        arbitrary startup pose is the case that produces a surprising
        reconfiguration sweep.
        """
        self._goto_zero()

        # Ask the arm rather than reimplementing forward kinematics, so this
        # tracks the configured end effector (t_flange_tool) for free.
        self._zero_pose = np.asarray(self.driver.get_cartesian_positions(), dtype=float)
        self._home_pose = compose_cartesian(self._zero_pose, self.config.home_offset)

        if self._box_lo is not None:
            if self._outside_box(self._home_pose):
                raise ValueError(
                    f"home pose {self._home_pose[:3].tolist()} lies outside the "
                    f"workspace box [{self._box_lo.tolist()}, {self._box_hi.tolist()}]. "
                    f"Widen safety.workspace_*_m or change home_offset."
                )
            if self._outside_box(self._zero_pose):
                # Not fatal -- the arm has to pass through zero to reach a known
                # configuration -- but the startup and shutdown moves are
                # joint-space and do NOT consult the box, so say so plainly.
                logger.warning(
                    "zero pose %s lies OUTSIDE the workspace box [%s, %s]. The moves "
                    "to and from zero on connect/disconnect bypass the box, so the "
                    "tool will leave it during startup and shutdown.",
                    self._zero_pose[:3].tolist(),
                    self._box_lo.tolist(),
                    self._box_hi.tolist(),
                )

        logger.info(
            "zero pose %s -> home pose %s (offset %s)",
            np.round(self._zero_pose, 4).tolist(),
            np.round(self._home_pose, 4).tolist(),
            list(self.config.home_offset),
        )

        seconds = goal_time_for(
            self._zero_pose,
            self._home_pose,
            max_ee_linear_speed_m_s=self.config.safety.max_ee_linear_speed_m_s,
            max_ee_angular_speed_rad_s=self.config.safety.max_ee_angular_speed_rad_s,
            min_time_s=self.config.home_goal_time_s,
        )
        self.driver.set_cartesian_positions(
            self._home_pose.tolist(),
            _INTERPOLATION[self.config.interpolation_space],
            goal_time=seconds,
            blocking=True,
        )
