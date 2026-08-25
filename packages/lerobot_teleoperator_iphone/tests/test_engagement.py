"""Sync-edge tracking and pose composition.

No lerobot needed: engagement.py and transforms.py between them hold everything
that can be wrong about the teleoperation math, and neither imports it.
"""

from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path

import numpy as np

_SRC = Path(__file__).resolve().parents[1] / "src" / "lerobot_teleoperator_iphone"

# engagement.py does `from . import transforms`, so a stub package with a
# __path__ lets the relative import resolve without running the real __init__
# (which imports lerobot).
_pkg = types.ModuleType("_ileader_pkg")
_pkg.__path__ = [str(_SRC)]
sys.modules["_ileader_pkg"] = _pkg

for name in ("transforms", "engagement"):
    spec = importlib.util.spec_from_file_location(f"_ileader_pkg.{name}", _SRC / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)

engagement = sys.modules["_ileader_pkg.engagement"]
transforms = sys.modules["_ileader_pkg.transforms"]

IDENTITY_Q = (0.0, 0.0, 0.0, 1.0)
UNIT = (1.0, 1.0, 1.0)


def _update(eng, *, sync=True, home_valid=True, position=(0.0, 0.0, 0.0), quat=IDENTITY_Q,
            calibration=IDENTITY_Q, tgains=UNIT, rgains=UNIT):
    return eng.update(
        sync=sync,
        home_valid=home_valid,
        camera_position=position,
        camera_orientation=quat,
        calibration_quat=calibration,
        translation_gains=tgains,
        rotation_gains=rgains,
    )


# --- LeaderEngagement ---------------------------------------------------


def test_starts_released():
    assert not engagement.LeaderEngagement().engaged


def test_no_sync_reports_no_motion():
    eng = engagement.LeaderEngagement()
    assert _update(eng, sync=False) is None
    assert not eng.engaged


def test_no_calibration_reports_no_motion_even_while_synced():
    """v5 could not reach this: the phone withheld the pose entirely when
    uncalibrated. v6 sends a reading regardless, so the host must decline."""
    eng = engagement.LeaderEngagement()
    assert _update(eng, sync=True, home_valid=False) is None
    assert not eng.engaged


def test_first_engaged_frame_is_zero_motion():
    """The press itself must not command anything: the origin is captured from
    the very frame that engages."""
    eng = engagement.LeaderEngagement()
    delta = _update(eng, position=(0.3, -0.2, 0.1))
    np.testing.assert_allclose(delta, np.zeros(6), atol=1e-12)


def test_origin_is_frozen_for_the_engagement():
    """Motion is measured from the press, not from the previous frame."""
    eng = engagement.LeaderEngagement()
    _update(eng, position=(0.0, 0.0, 0.0))
    first = _update(eng, position=(0.1, 0.0, 0.0))
    second = _update(eng, position=(0.1, 0.0, 0.0))
    np.testing.assert_allclose(first, second, atol=1e-12)


def test_release_reanchors_on_the_next_press():
    eng = engagement.LeaderEngagement()
    _update(eng, position=(0.0, 0.0, 0.0))
    _update(eng, position=(0.5, 0.0, 0.0))
    assert _update(eng, sync=False) is None

    delta = _update(eng, position=(0.5, 0.0, 0.0))
    np.testing.assert_allclose(delta, np.zeros(6), atol=1e-12)


def test_gain_scales_the_reported_motion():
    eng = engagement.LeaderEngagement()
    _update(eng)
    full = _update(eng, position=(0.0, 0.0, -0.2))
    eng.release()
    _update(eng)
    half = _update(eng, position=(0.0, 0.0, -0.2), tgains=(0.5, 0.5, 0.5))
    np.testing.assert_allclose(half[:3], np.asarray(full[:3]) * 0.5, atol=1e-9)


def test_a_stale_gap_does_not_silently_resume():
    """release() is what the caller uses on a stale frame. Resuming afterwards
    must measure from the new pose, not from before the gap."""
    eng = engagement.LeaderEngagement()
    _update(eng, position=(0.0, 0.0, 0.0))
    eng.release()
    delta = _update(eng, position=(1.0, 2.0, 3.0))
    np.testing.assert_allclose(delta, np.zeros(6), atol=1e-12)


# --- compose ------------------------------------------------------------


def test_compose_with_zero_delta_is_the_base():
    base = np.array([0.5, 0.1, 0.4, 0.0, 0.2, 0.0])
    np.testing.assert_allclose(engagement.compose(base, np.zeros(6)), base, atol=1e-12)


def test_compose_applies_translation_in_the_base_frame():
    """Right multiplication: +x follows the base's own x, not the world's."""
    base = np.array([0.0, 0.0, 0.0, 0.0, 0.0, np.pi / 2])  # yawed 90 deg
    out = engagement.compose(base, np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    np.testing.assert_allclose(out[:3], [0.0, 0.1, 0.0], atol=1e-12)


def test_compose_accumulates_rotation():
    base = np.array([0.0, 0.0, 0.0, 0.0, 0.0, np.pi / 4])
    out = engagement.compose(base, np.array([0.0, 0.0, 0.0, 0.0, 0.0, np.pi / 4]))
    got = transforms.rotvec_to_matrix(out[3:])
    want = transforms.rotvec_to_matrix([0.0, 0.0, np.pi / 2])
    cos = np.clip((np.trace(got @ want.T) - 1.0) / 2.0, -1.0, 1.0)
    assert float(np.arccos(cos)) < 1e-9


def test_compose_matches_homogeneous_multiplication():
    """Guards the hand-rolled form against the textbook one it replaces."""
    rng = np.random.default_rng(7)
    for _ in range(200):
        base = np.concatenate([rng.normal(size=3), rng.normal(size=3) * 0.7])
        delta = np.concatenate([rng.normal(size=3), rng.normal(size=3) * 0.7])

        def homogeneous(v):
            m = np.eye(4)
            m[:3, :3] = transforms.rotvec_to_matrix(v[3:])
            m[:3, 3] = v[:3]
            return m

        want = homogeneous(base) @ homogeneous(delta)
        got = engagement.compose(base, delta)
        np.testing.assert_allclose(got[:3], want[:3, 3], atol=1e-9)

        got_r = transforms.rotvec_to_matrix(got[3:])
        cos = np.clip((np.trace(got_r @ want[:3, :3].T) - 1.0) / 2.0, -1.0, 1.0)
        assert float(np.arccos(cos)) < 1e-7
