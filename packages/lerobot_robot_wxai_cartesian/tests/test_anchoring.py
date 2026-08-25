"""Tests for EngagementAnchor.

Loaded by file path, like test_kinematics.py: importing the package would pull
in the config module and therefore lerobot, which these tests don't need.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

_SRC = Path(__file__).resolve().parents[1] / "src" / "lerobot_robot_wxai_cartesian"


def _load(name: str):
    spec = importlib.util.spec_from_file_location(name, _SRC / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    # anchoring.py does `from .kinematics import ...`, so the package has to be
    # resolvable even though we're bypassing its __init__.
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


kinematics = _load("kinematics")
sys.modules["lerobot_robot_wxai_cartesian"] = type(sys)("lerobot_robot_wxai_cartesian")
sys.modules["lerobot_robot_wxai_cartesian.kinematics"] = kinematics

spec = importlib.util.spec_from_file_location(
    "lerobot_robot_wxai_cartesian.anchoring", _SRC / "anchoring.py"
)
anchoring = importlib.util.module_from_spec(spec)
spec.loader.exec_module(anchoring)

EngagementAnchor = anchoring.EngagementAnchor

IDENTITY = np.zeros(6)
POSE_A = np.array([0.5, 0.0, 0.4, 0.0, 0.0, 0.0])
POSE_B = np.array([0.3, 0.1, 0.2, 0.0, 0.0, 0.0])


def test_released_by_default():
    assert not EngagementAnchor().engaged


def test_no_sync_commands_nothing():
    anchor = EngagementAnchor()
    assert anchor.resolve(delta=IDENTITY, sync=False, current=POSE_A) is None
    assert not anchor.engaged


def test_rising_edge_with_zero_delta_holds_position():
    """The first frame of an engagement must be exactly where the arm is."""
    anchor = EngagementAnchor()
    goal = anchor.resolve(delta=IDENTITY, sync=True, current=POSE_A)
    np.testing.assert_allclose(goal, POSE_A, atol=1e-12)


def test_origin_is_frozen_not_tracked():
    """The bug this class exists to prevent.

    A leader reports motion since the press, so a delta that stays constant
    means the operator stopped moving. Composing against the arm's *live* pose
    would re-apply that motion every tick and run away.
    """
    anchor = EngagementAnchor()
    delta = np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0])

    first = anchor.resolve(delta=delta, sync=True, current=POSE_A)
    # Arm has now moved to `first`. Same delta, new current.
    second = anchor.resolve(delta=delta, sync=True, current=first)

    np.testing.assert_allclose(first, second, atol=1e-12)


def test_release_reanchors_on_next_press():
    anchor = EngagementAnchor()
    delta = np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0])

    anchor.resolve(delta=delta, sync=True, current=POSE_A)
    anchor.resolve(delta=IDENTITY, sync=False, current=POSE_A)
    goal = anchor.resolve(delta=IDENTITY, sync=True, current=POSE_B)

    np.testing.assert_allclose(goal, POSE_B, atol=1e-12)


def test_explicit_release_matches_sync_drop():
    anchor = EngagementAnchor()
    anchor.resolve(delta=IDENTITY, sync=True, current=POSE_A)
    assert anchor.engaged
    anchor.release()
    assert not anchor.engaged


def test_delta_is_applied_in_the_origin_frame():
    """Right multiplication: a delta along +x follows the origin's own x."""
    # Origin yawed 90 deg about z, so its +x points along base +y.
    origin = np.array([0.0, 0.0, 0.0, 0.0, 0.0, np.pi / 2])
    anchor = EngagementAnchor()
    anchor.resolve(delta=IDENTITY, sync=True, current=origin)

    goal = anchor.resolve(
        delta=np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), sync=True, current=origin
    )
    np.testing.assert_allclose(goal[:3], [0.0, 0.1, 0.0], atol=1e-12)


def test_rotation_composes():
    anchor = EngagementAnchor()
    anchor.resolve(delta=IDENTITY, sync=True, current=IDENTITY)
    goal = anchor.resolve(
        delta=np.array([0.0, 0.0, 0.0, 0.0, 0.0, np.pi / 2]), sync=True, current=IDENTITY
    )
    assert kinematics.geodesic_angle(goal[3:], [0.0, 0.0, np.pi / 2]) < 1e-9


def test_origin_is_copied_not_aliased():
    """A caller reusing its buffer must not silently move the origin."""
    anchor = EngagementAnchor()
    current = POSE_A.copy()
    anchor.resolve(delta=IDENTITY, sync=True, current=current)
    current[0] = 99.0
    goal = anchor.resolve(delta=IDENTITY, sync=True, current=current)
    np.testing.assert_allclose(goal, POSE_A, atol=1e-12)
