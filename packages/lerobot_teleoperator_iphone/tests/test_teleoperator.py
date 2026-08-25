"""Teleoperator and processor behaviour.

Needs `lerobot` installed (both import it), so it skips cleanly until the
package is synced. The math these sit on top of is covered without lerobot in
test_engagement.py and test_transforms.py.

Note the skip is applied via `pytestmark`. Computing an AVAILABLE flag and then
never consulting it is a real failure mode -- it happened in the robot
package's test suite, where all five tests raised NameError instead of
skipping, which looks identical to a broken build.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

try:
    from lerobot.types import TransitionKey

    from lerobot_teleoperator_iphone.config_iphone import IPhoneTeleopConfig
    from lerobot_teleoperator_iphone.iphone import (
        DELTA_KEYS,
        GRIPPER_KEY,
        SYNC_KEY,
        IPhoneTeleoperator,
    )
    from lerobot_teleoperator_iphone.processor import EE_KEYS, ReanchorStep

    AVAILABLE, REASON = True, ""
except ImportError as exc:  # pragma: no cover
    AVAILABLE, REASON = False, str(exc)

pytestmark = pytest.mark.skipif(not AVAILABLE, reason=f"lerobot not installed: {REASON}")


# --- config -------------------------------------------------------------


def test_rejects_a_disabled_freshness_guard():
    with pytest.raises(ValueError):
        IPhoneTeleopConfig(stale_after_s=0.0)


def test_rejects_a_degenerate_gripper_range():
    with pytest.raises(ValueError):
        IPhoneTeleopConfig(gripper_range_m=(0.02, 0.02))


# --- teleoperator -------------------------------------------------------


def _teleop(**kwargs):
    teleop = IPhoneTeleoperator.__new__(IPhoneTeleoperator)
    teleop.config = IPhoneTeleopConfig(**kwargs)
    from lerobot_teleoperator_iphone.engagement import LeaderEngagement

    teleop._server = None
    teleop._engagement = LeaderEngagement()
    teleop._last_gripper = teleop.config.gripper_range_m[0]
    return teleop


def test_action_features_are_disjoint_from_the_absolute_ones():
    """The interlock. These names are the only thing stopping a delta leader
    from having its motion read as coordinates by an absolute robot."""
    teleop = _teleop()
    assert not (set(teleop.action_features) & set(EE_KEYS))


def test_action_features_shape():
    assert set(_teleop().action_features) == {*DELTA_KEYS, GRIPPER_KEY, SYNC_KEY}


def test_no_frame_yields_zero_motion_not_the_last_one():
    """A dropped link must not keep commanding motion."""
    teleop = _teleop()
    action = teleop._action(None)
    assert action[SYNC_KEY] == 0.0
    assert all(action[k] == 0.0 for k in DELTA_KEYS)


def test_gripper_is_reported_even_while_disengaged():
    """It is what the operator is asking for. Whether to act on it while
    disengaged is the consumer's decision, not this one's."""
    teleop = _teleop(gripper_range_m=(0.0, 0.04))
    teleop._last_gripper = 0.03
    assert teleop._action(None)[GRIPPER_KEY] == 0.03


def test_get_action_without_connecting_raises():
    with pytest.raises(Exception):
        _teleop().get_action()


# --- processor ----------------------------------------------------------


def _run(step, action, observation):
    transition = {TransitionKey.OBSERVATION: observation, TransitionKey.ACTION: action}
    return step(transition)[TransitionKey.ACTION]


def _obs(pose, gripper=0.01):
    obs = dict(zip(EE_KEYS, (float(v) for v in pose)))
    obs[GRIPPER_KEY] = gripper
    return obs


def _delta(values, sync=1.0, gripper=0.02):
    action = dict(zip(DELTA_KEYS, (float(v) for v in values)))
    action[SYNC_KEY] = sync
    action[GRIPPER_KEY] = gripper
    return action


POSE_A = [0.5, 0.0, 0.4, 0.0, 0.0, 0.0]


def test_disengaged_holds_the_current_pose():
    """record_loop calls send_action every frame, so "send nothing" is not
    available; the honest command for "not driving" is where the arm already
    is."""
    out = _run(ReanchorStep(), _delta([0.1] * 6, sync=0.0), _obs(POSE_A))
    np.testing.assert_allclose([out[k] for k in EE_KEYS], POSE_A, atol=1e-12)


def test_disengaged_also_holds_the_gripper():
    """Consistent with the delta robot, which ignores the gripper while
    disengaged. The two modes must not differ on this."""
    out = _run(ReanchorStep(), _delta([0.0] * 6, sync=0.0, gripper=0.04), _obs(POSE_A, gripper=0.01))
    assert out[GRIPPER_KEY] == 0.01


def test_rising_edge_anchors_on_the_arms_actual_pose():
    out = _run(ReanchorStep(), _delta([0.0] * 6), _obs(POSE_A))
    np.testing.assert_allclose([out[k] for k in EE_KEYS], POSE_A, atol=1e-12)


def test_origin_is_frozen_so_a_held_delta_does_not_compound():
    step = ReanchorStep()
    delta = _delta([0.1, 0.0, 0.0, 0.0, 0.0, 0.0])
    first = _run(step, delta, _obs(POSE_A))
    moved = [first[k] for k in EE_KEYS]
    second = _run(step, delta, _obs(moved))
    np.testing.assert_allclose([second[k] for k in EE_KEYS], moved, atol=1e-9)


def test_release_reanchors():
    step = ReanchorStep()
    _run(step, _delta([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), _obs(POSE_A))
    _run(step, _delta([0.0] * 6, sync=0.0), _obs(POSE_A))

    elsewhere = [0.3, 0.2, 0.5, 0.0, 0.0, 0.0]
    out = _run(step, _delta([0.0] * 6), _obs(elsewhere))
    np.testing.assert_allclose([out[k] for k in EE_KEYS], elsewhere, atol=1e-12)


def test_workspace_clamp_applies_to_the_recorded_value():
    """The reason clamping lives here and not in send_action: this output is
    both recorded and executed, and send_action's return value is discarded."""
    step = ReanchorStep(workspace_min_m=(0.0, -0.1, 0.0), workspace_max_m=(0.55, 0.1, 0.5))
    out = _run(step, _delta([1.0, 0.0, 0.0, 0.0, 0.0, 0.0]), _obs(POSE_A))
    assert out["ee.x"] == pytest.approx(0.55)


def test_transform_features_is_identity():
    """Not an oversight: the schema is seeded from robot.action_features, so
    in absolute mode the incoming features are already ee.*."""
    features = {"action": {"ee.x": object()}}
    assert ReanchorStep().transform_features(features) is features


def test_reset_drops_the_anchor():
    step = ReanchorStep()
    _run(step, _delta([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), _obs(POSE_A))
    step.reset()

    elsewhere = [0.1, 0.1, 0.1, 0.0, 0.0, 0.0]
    out = _run(step, _delta([0.0] * 6), _obs(elsewhere))
    np.testing.assert_allclose([out[k] for k in EE_KEYS], elsewhere, atol=1e-12)
