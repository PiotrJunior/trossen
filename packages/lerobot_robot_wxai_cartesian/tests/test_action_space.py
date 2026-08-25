"""Action/observation space shape tests.

Needs `lerobot` installed (the config imports RobotConfig), so it skips
cleanly until the package is synced. The pure math in test_kinematics.py has
no such dependency and always runs.
"""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

try:
    from lerobot_robot_wxai_cartesian.config_wxai_cartesian import (
        JOINT_NAMES,
        ZERO_JOINTS,
        SafetyConfig,
        WXAICartesianConfig,
    )
    from lerobot_robot_wxai_cartesian.wxai_cartesian import WXAICartesian

    AVAILABLE = True
except ImportError as exc:  # pragma: no cover
    AVAILABLE = False
    REASON = str(exc)

# Without this the "skips cleanly" promise in the docstring is not kept:
# AVAILABLE was computed and then never consulted, so every test in the file
# failed with NameError instead of skipping.
pytestmark = pytest.mark.skipif(
    not AVAILABLE, reason=f"lerobot not installed: {REASON if not AVAILABLE else ''}"
)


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
    for (dofs, gripper), keys in expected.items():
        robot = _robot(control_dofs=dofs, gripper_enabled=gripper)
        assert list(robot.action_features) == keys, (dofs, gripper)


def test_observation_is_complete_and_config_independent():
    """An observation is what the robot IS, so it must not vary with config.

    Every channel is recorded even when pinned: recording is one-way, and a
    degenerate normalisation statistic is a training-time filter, not a reason
    to lose the data permanently.
    """
    expected = (
        [f"{name}.pos" for name in JOINT_NAMES]
        + ["ee.x", "ee.y", "ee.z", "ee.rx", "ee.ry", "ee.rz"]
        + ["gripper.pos"]
    )
    seen = [
        list(_robot(control_dofs=dofs, gripper_enabled=g).observation_features)
        for dofs in (3, 6)
        for g in (True, False)
    ]
    for features in seen:
        assert features == expected
    assert all(f == seen[0] for f in seen), "observation space must not depend on config"


def test_zero_joints_is_not_configurable():
    """ZERO_JOINTS defines the frame home_offset and the box are measured in,
    so it is part of the data format rather than a preference."""
    assert ZERO_JOINTS == (0.0, math.pi / 2, math.pi / 2, 0.0, 0.0, 0.0, 0.0)
    assert not hasattr(WXAICartesianConfig(ip_address="x"), "zero_joints")
    assert isinstance(ZERO_JOINTS, tuple), "immutable so it cannot be edited in place"


def test_config_validation():
    for kwargs in (
        {"control_dofs": 4},
        {"loop_rate": 0},
        {"home_offset": (0.0, 0.0, 0.0)},
        {"zero_goal_time_s": 0.0},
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


# --- delta action space -------------------------------------------------


def test_delta_action_space_shapes():
    robot = _robot(action_space="delta")
    assert set(robot.action_features) == {
        "delta.x", "delta.y", "delta.z", "delta.rx", "delta.ry", "delta.rz",
        "sync", "gripper.pos",
    }


def test_delta_3dof_drops_rotation_but_keeps_sync():
    robot = _robot(action_space="delta", control_dofs=3)
    assert set(robot.action_features) == {"delta.x", "delta.y", "delta.z", "sync", "gripper.pos"}


def test_delta_and_absolute_key_names_are_disjoint():
    """The interlock: a delta leader pointed at an absolute robot must fail
    the missing-keys check, not be reinterpreted as coordinates."""
    absolute = set(_robot(action_space="absolute").action_features)
    delta = set(_robot(action_space="delta").action_features)
    assert not (absolute & delta) - {"gripper.pos"}


def test_observation_is_independent_of_action_space():
    assert (
        set(_robot(action_space="delta").observation_features)
        == set(_robot(action_space="absolute").observation_features)
    )


def test_invalid_action_space_rejected():
    try:
        _robot(action_space="relative")
    except ValueError:
        pass
    else:
        raise AssertionError("action_space='relative' should be rejected")
