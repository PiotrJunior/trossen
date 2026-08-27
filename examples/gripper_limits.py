# Purpose:
# Inspect the gripper's joint limits and widen its lower position bound if
# it's tripping "Joint limit exceeded" errors from mechanical/calibration
# drift rather than a bad encoder (rule that out first with encoder_test.py).

# Hardware setup:
# 1. A WXAI V0 arm with follower end effector and ip at 192.168.1.2

# NOTE: driver.set_joint_limits() is a runtime override -- it resets the
# next time the arm controller is power-cycled. If you want it to stick,
# re-run this (or replicate the widen step) after every power-on.

import trossen_arm

ARM_IP = "192.168.1.2"
MARGIN_M = 0.002  # extra slack below the observed resting position, in meters

if __name__ == "__main__":
    driver = trossen_arm.TrossenArmDriver()

    print("Configuring the driver (clearing any existing error state)...")
    driver.configure(
        trossen_arm.Model.wxai_v0,
        trossen_arm.StandardEndEffector.wxai_v0_follower,
        ARM_IP,
        True,  # clear_error: needed since the gripper is currently past its limit
    )

    gripper_position = driver.get_gripper_position()
    joint_limits = driver.get_joint_limits()
    gripper_limit = joint_limits[-1]

    print(f"Current gripper position:    {gripper_position:.6f} m")
    print(f"Current gripper position_min: {gripper_limit.position_min:.6f} m")
    print(f"Current gripper position_max: {gripper_limit.position_max:.6f} m")

    if gripper_position >= gripper_limit.position_min:
        print("Gripper position is already within limits; nothing to do.")
        raise SystemExit(0)

    new_min = gripper_position - MARGIN_M
    response = input(
        f"Widen position_min from {gripper_limit.position_min:.6f} to "
        f"{new_min:.6f} m for this session (resets on power-cycle)? (y/n): "
    )
    if response.lower() not in ("y", "yes"):
        print("Leaving limits unchanged.")
        raise SystemExit(0)

    gripper_limit.position_min = new_min
    driver.set_joint_limits(joint_limits)

    updated_limit = driver.get_joint_limits()[-1]
    print("Updated. New gripper position_min:", updated_limit.position_min)
