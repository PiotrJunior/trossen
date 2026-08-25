# lerobot_robot_wxai_cartesian

A LeRobot robot plugin for the Trossen WidowX AI arm, driven in **Cartesian**
space via `set_cartesian_positions` (IK runs in the arm's firmware).

    --robot.type=wxai_cartesian --robot.ip_address=192.168.1.2

Selectable action space:

| `--robot.dof` | `--robot.gripper_enabled` | action dim |
|---|---|---|
| 6 | true  | 7 |
| 6 | false | 6 |
| 3 | true  | 4 |
| 3 | false | 3 |

In 3-DOF mode the orientation is pinned to `--robot.fixed_orientation_rotvec`.
With the gripper disabled it is held at `--robot.gripper_fixed_position_m`.

Design notes and rationale: `docs/lerobot_robot_plan.md` in the repo root.
