"""Action/observation space shape tests.

Needs `lerobot` installed (the config imports RobotConfig), so it skips
cleanly until the package is synced. The pure math in test_kinematics.py has
no such dependency and always runs.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

try:
    from lerobot_robot_wxai_cartesian.config_wxai_cartesian import (
        JOINT_NAMES,
        SafetyConfig,
        WXAICartesianConfig,
    )
    from lerobot_robot_wxai_cartesian.wxai_cartesian import WXAICartesian

    AVAILABLE = True
except ImportError as exc:  # pragma: no cover
    AVAILABLE = False
    REASON = str(exc)


def _robot(**kwargs):
    return WXAICartesian(WXAICartesianConfig(ip_address="192.168.1.2", **kwargs))


def test_action_space_shapes():
    """The four combinations the DOF and gripper switches produce."""
    expected = {
        (6, True): ["ee.x", "ee.y", "ee.z", "ee.rx", "ee.ry", "ee.rz", "gripper.pos"],
        (6, False): ["ee.x", "ee.y", "ee.z", "ee.rx", "ee.ry", "ee.rz"],
        (3, True): ["ee.x", "ee.y", "ee.z", "gripper.pos"],
        (3, False): ["ee.x", "ee.y", "ee.z"],
    }
    for (dof, gripper), keys in expected.items():
        robot = _robot(dof=dof, gripper_enabled=gripper)
        assert list(robot.action_features) == keys, (dof, gripper)


def test_observation_stays_full_rank_in_3dof():
    """Joints and the full 6-DOF pose are always recorded, so IK branch flips
    stay detectable and a joint-space retrain needs no new data."""
    robot = _robot(dof=3, gripper_enabled=False)
    features = robot.observation_features
    for name in JOINT_NAMES:
        assert f"{name}.pos" in features
    for key in ("ee.x", "ee.y", "ee.z", "ee.rx", "ee.ry", "ee.rz"):
        assert key in features
    # the one exception: a disabled gripper would be a constant column
    assert "gripper.pos" not in features


def test_config_validation():
    for kwargs in (
        {"dof": 4},
        {"loop_rate": 0},
        {"home_joints": [0.0]},
        {"interpolation_space": "screw"},
    ):
        try:
            WXAICartesianConfig(ip_address="x", **kwargs)
        except ValueError:
            pass
        else:
            raise AssertionError(f"expected ValueError for {kwargs}")


def test_workspace_validation():
    # both bounds or neither -- one alone is ambiguous
    try:
        SafetyConfig(workspace_min_m=(0.0, 0.0, 0.0))
    except ValueError:
        pass
    else:
        raise AssertionError("expected ValueError for a half-specified box")

    try:
        SafetyConfig(workspace_min_m=(0.5, 0, 0), workspace_max_m=(0.1, 1, 1))
    except ValueError:
        pass
    else:
        raise AssertionError("expected ValueError for inverted bounds")

    SafetyConfig(workspace_min_m=(0.1, -0.3, 0.0), workspace_max_m=(0.5, 0.3, 0.4))


if __name__ == "__main__":
    if not AVAILABLE:
        print(f"SKIP: lerobot not installed ({REASON})")
        raise SystemExit(0)
    failures = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"  PASS  {name}")
            except Exception as exc:  # noqa: BLE001
                failures += 1
                print(f"  FAIL  {name}: {exc}")
    print(f"\n{'FAILED' if failures else 'all tests passed'} ({failures} failure(s))")
    raise SystemExit(1 if failures else 0)
