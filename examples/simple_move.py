# Purpose:
# This script demonstrates how to move the arm to different positions.
# Source: https://github.com/TrossenRobotics/trossen_arm/blob/main/demos/python/simple_move.py

# Hardware setup:
# 1. A WXAI V0 arm with leader end effector and ip at 192.168.1.2

# The script does the following:
# 1. Initializes the driver
# 2. Configures the driver
# 3. Opens the gripper
# 4. Moves the arm to a position
# 5. Closes the gripper
# 6. Moves the arm to another position
# 7. The driver automatically sets the mode to idle at the destructor

import numpy as np

import trossen_arm

if __name__ == "__main__":
    print("Initializing the drivers...")
    driver = trossen_arm.TrossenArmDriver()

    print("Configuring the drivers...")
    driver.configure(
        trossen_arm.Model.wxai_v0,
        trossen_arm.StandardEndEffector.wxai_v0_leader,
        "192.168.1.2",
        False,
    )

    print("Opening the gripper...")
    driver.set_gripper_mode(trossen_arm.Mode.external_effort)
    driver.set_gripper_external_effort(20.0, 5.0, True)

    print("Moving the arm...")
    driver.set_arm_modes(trossen_arm.Mode.position)
    driver.set_arm_positions(np.array([0.0, np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0]), 2.0, True)

    print("Closing the gripper...")
    driver.set_gripper_mode(trossen_arm.Mode.external_effort)
    driver.set_gripper_external_effort(-20.0, 5.0, True)

    print("Moving the arm again...")
    driver.set_arm_modes(trossen_arm.Mode.position)
    driver.set_arm_positions(np.zeros(driver.get_num_joints() - 1), 2.0, True)
