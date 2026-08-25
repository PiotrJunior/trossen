"""Unit tests for the pure math. No hardware, no LeRobot install required.

    python tests/test_kinematics.py      # or: pytest tests/
"""

import importlib.util
import sys
from pathlib import Path

import numpy as np

# Load kinematics.py straight off disk rather than as
# `lerobot_robot_wxai_cartesian.kinematics`. Importing it through the package
# would execute the package __init__, which imports the config, which imports
# lerobot -- defeating the point of keeping the math dependency-free. This is
# the mechanism that lets these tests run with nothing but numpy.
_KINEMATICS = (
    Path(__file__).resolve().parents[1]
    / "src"
    / "lerobot_robot_wxai_cartesian"
    / "kinematics.py"
)
_spec = importlib.util.spec_from_file_location("_kinematics_under_test", _KINEMATICS)
kinematics = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = kinematics
_spec.loader.exec_module(kinematics)

cartesian_to_matrix = kinematics.cartesian_to_matrix
compose_cartesian = kinematics.compose_cartesian
clamp_workspace = kinematics.clamp_workspace
ensure_finite = kinematics.ensure_finite
geodesic_angle = kinematics.geodesic_angle
goal_time_for = kinematics.goal_time_for
matrix_to_cartesian = kinematics.matrix_to_cartesian
matrix_to_rotvec = kinematics.matrix_to_rotvec
rotvec_to_matrix = kinematics.rotvec_to_matrix

SPEEDS = dict(
    max_ee_linear_speed_m_s=0.25,
    max_ee_angular_speed_rad_s=1.5,
    min_time_s=1.0 / 30.0,
)


def _random_rotvecs(rng, n):
    axes = rng.normal(size=(n, 3))
    axes /= np.linalg.norm(axes, axis=1, keepdims=True)
    return axes * rng.uniform(0.0, np.pi, size=(n, 1))


# Round-trip accuracy floors near a half turn: w = cos(angle/2) -> 0 there, and
# recovering it involves cancellation, so error grows to ~sqrt(eps) ~ 1.5e-8
# regardless of the extraction branch. 1e-7 rad is 6e-6 degrees -- orders of
# magnitude below the arm's encoder resolution, so this is a floor worth
# stating rather than a defect worth chasing.
ROTATION_ATOL_RAD = 1e-7


def test_rotvec_matrix_roundtrip():
    rng = np.random.default_rng(0)
    worst = 0.0
    for rotvec in _random_rotvecs(rng, 2000):
        back = matrix_to_rotvec(rotvec_to_matrix(rotvec))
        # Compare as rotations, not as vectors. np.allclose would apply its
        # default rtol=1e-5 and quietly pass almost anything at this scale.
        worst = max(worst, geodesic_angle(back, rotvec))
    assert worst < ROTATION_ATOL_RAD, f"worst round-trip error {worst:.3e} rad"


def test_rotations_are_orthonormal():
    rng = np.random.default_rng(1)
    for rotvec in _random_rotvecs(rng, 500):
        r = rotvec_to_matrix(rotvec)
        assert np.allclose(r @ r.T, np.eye(3), atol=1e-12)
        assert np.isclose(np.linalg.det(r), 1.0, atol=1e-12)


def test_matrix_to_rotvec_stable_at_half_turn():
    """The textbook axis formula divides by sin(angle) and dies here."""
    for axis in np.eye(3):
        for angle in (np.pi - 1e-7, np.pi, np.pi + 1e-7):
            r = rotvec_to_matrix(axis * angle)
            back = matrix_to_rotvec(r)
            assert np.isfinite(back).all(), (axis, angle, back)
            # +pi and -pi are the same orientation; compare as rotations.
            assert geodesic_angle(back, axis * angle) < ROTATION_ATOL_RAD


def test_geodesic_angle_plus_pi_equals_minus_pi():
    """+pi and -pi about one axis are the SAME orientation.

    Naive `norm(a - b)` would report 2*pi = 6.283 rad here, and
    goal_time_for would schedule a 4.19 s move for a stationary wrist.
    """
    for axis in np.eye(3):
        assert geodesic_angle(axis * np.pi, axis * -np.pi) < 1e-6

    naive = float(np.linalg.norm(np.array([np.pi, 0, 0]) - np.array([-np.pi, 0, 0])))
    assert naive > 6.28  # the trap we are avoiding


def test_geodesic_angle_known_values():
    assert np.isclose(geodesic_angle([0, 0, 0], [0, 0, 0]), 0.0)
    assert np.isclose(geodesic_angle([np.pi / 2, 0, 0], [0, 0, 0]), np.pi / 2)
    assert np.isclose(geodesic_angle([np.pi, 0, 0], [0, 0, 0]), np.pi)
    # symmetric
    a, b = [0.3, -0.7, 1.1], [-0.2, 0.4, 0.9]
    assert np.isclose(geodesic_angle(a, b), geodesic_angle(b, a))


def test_goal_time_never_exceeds_either_ceiling():
    rng = np.random.default_rng(2)
    n = 20000
    positions = rng.uniform(-1.0, 1.0, size=(n, 2, 3))
    rotations = _random_rotvecs(rng, 2 * n).reshape(n, 2, 3)
    for i in range(n):
        current = np.concatenate([positions[i, 0], rotations[i, 0]])
        goal = np.concatenate([positions[i, 1], rotations[i, 1]])
        t = goal_time_for(current, goal, **SPEEDS)

        linear = np.linalg.norm(goal[:3] - current[:3])
        angular = geodesic_angle(goal[3:], current[3:])
        assert linear / t <= SPEEDS["max_ee_linear_speed_m_s"] + 1e-9
        assert angular / t <= SPEEDS["max_ee_angular_speed_rad_s"] + 1e-9
        assert t >= SPEEDS["min_time_s"]


def test_goal_time_known_values():
    origin = np.zeros(6)
    one_metre = np.array([1.0, 0, 0, 0, 0, 0])
    assert np.isclose(goal_time_for(origin, one_metre, **SPEEDS), 4.0)  # 1 / 0.25

    half_turn = np.array([0, 0, 0, np.pi, 0, 0])
    assert np.isclose(goal_time_for(origin, half_turn, **SPEEDS), np.pi / 1.5)

    # A stationary pose floors at min_time_s, never zero.
    assert np.isclose(goal_time_for(origin, origin, **SPEEDS), SPEEDS["min_time_s"])


def test_goal_time_does_not_overcharge_for_pi_wrap():
    """Regression: the +pi -> -pi case must be ~free, not a 4.19 s move."""
    current = np.array([0, 0, 0, np.pi, 0, 0])
    goal = np.array([0, 0, 0, -np.pi, 0, 0])
    assert np.isclose(goal_time_for(current, goal, **SPEEDS), SPEEDS["min_time_s"])


def test_clamp_workspace():
    lo, hi = (0.1, -0.3, 0.0), (0.5, 0.3, 0.4)
    rot = [0.1, 0.2, 0.3]

    inside = np.array([0.3, 0.0, 0.2, *rot])
    assert np.allclose(clamp_workspace(inside, lo, hi), inside)

    outside = np.array([0.9, -0.9, 0.9, *rot])
    clamped = clamp_workspace(outside, lo, hi)
    assert np.allclose(clamped[:3], [0.5, -0.3, 0.4])
    assert np.allclose(clamped[3:], rot), "orientation must be untouched"

    # per-axis and independent: an in-range axis is not disturbed
    mixed = np.array([0.9, 0.0, 0.2, *rot])
    assert np.allclose(clamp_workspace(mixed, lo, hi)[:3], [0.5, 0.0, 0.2])

    # disabled when either bound is None
    assert np.allclose(clamp_workspace(outside, None, hi), outside)
    assert np.allclose(clamp_workspace(outside, lo, None), outside)

    # does not mutate its input
    original = outside.copy()
    clamp_workspace(outside, lo, hi)
    assert np.allclose(outside, original)


def test_goal_time_uses_the_clamped_target():
    """Pipeline order: box first, then timing -- so `t` matches the real move."""
    lo, hi = (0.0, -1.0, -1.0), (0.2, 1.0, 1.0)
    current = np.zeros(6)
    raw = np.array([1.0, 0, 0, 0, 0, 0])

    boxed = clamp_workspace(raw, lo, hi)
    assert np.isclose(goal_time_for(current, boxed, **SPEEDS), 0.2 / 0.25)
    # Timing off the raw target would have asked for 4.0 s, overspeeding the
    # tail of a move that is really only 0.2 m.
    assert np.isclose(goal_time_for(current, raw, **SPEEDS), 4.0)


def test_ensure_finite():
    ensure_finite("ok", [0.0, 1.0, -1.0])
    for bad in ([np.nan, 0, 0], [np.inf, 0, 0], [0, -np.inf, 0]):
        try:
            ensure_finite("goal", bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f"expected ValueError for {bad}")


def test_nan_survives_clamping_which_is_why_ensure_finite_exists():
    lo, hi = (0.0, 0.0, 0.0), (1.0, 1.0, 1.0)
    poisoned = clamp_workspace(np.array([np.nan, 0.5, 0.5, 0, 0, 0]), lo, hi)
    assert np.isnan(poisoned[0]), "clamping is not a NaN guard"


def test_cartesian_matrix_roundtrip():
    rng = np.random.default_rng(3)
    for rotvec in _random_rotvecs(rng, 500):
        cartesian = np.concatenate([rng.uniform(-1, 1, 3), rotvec])
        back = matrix_to_cartesian(cartesian_to_matrix(cartesian))
        assert np.allclose(back[:3], cartesian[:3], atol=1e-12)
        assert geodesic_angle(back[3:], cartesian[3:]) < ROTATION_ATOL_RAD


def test_compose_cartesian_identity_offset_is_a_noop():
    """home_offset of all zeros must mean home == zero, exactly."""
    rng = np.random.default_rng(7)
    for rotvec in _random_rotvecs(rng, 200):
        zero = np.concatenate([rng.uniform(-1, 1, 3), rotvec])
        home = compose_cartesian(zero, np.zeros(6))
        assert np.allclose(home[:3], zero[:3], atol=1e-12)
        assert geodesic_angle(home[3:], zero[3:]) < ROTATION_ATOL_RAD


def test_compose_cartesian_is_body_frame():
    """The offset is interpreted in the base pose's OWN frame (right multiply),
    so a +x offset follows the tool's orientation, not the robot base's."""
    # zero pose rotated +90 deg about base z, at the origin
    zero = np.array([0.0, 0.0, 0.0, 0.0, 0.0, np.pi / 2])
    home = compose_cartesian(zero, np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    # +x in the rotated frame points along +y in the base frame
    assert np.allclose(home[:3], [0.0, 0.1, 0.0], atol=1e-9), home[:3]


def test_compose_cartesian_translation_only():
    zero = np.array([0.3, -0.1, 0.2, 0.0, 0.0, 0.0])
    home = compose_cartesian(zero, np.array([0.0, 0.0, 0.15, 0.0, 0.0, 0.0]))
    assert np.allclose(home, [0.3, -0.1, 0.35, 0, 0, 0], atol=1e-12)


def test_pose_composition_matches_teleop_reanchoring():
    """sync_origin @ inv(leader_origin) @ leader_pose, as in teleop_control.py."""
    rng = np.random.default_rng(4)
    sync_origin = cartesian_to_matrix(np.concatenate([rng.uniform(-1, 1, 3), _random_rotvecs(rng, 1)[0]]))
    leader_origin = cartesian_to_matrix(np.concatenate([rng.uniform(-1, 1, 3), _random_rotvecs(rng, 1)[0]]))

    # At the instant of the press the phone has not moved: delta is identity,
    # so the target must be exactly where the arm already is -- no jump.
    delta = np.linalg.inv(leader_origin) @ leader_origin
    target = sync_origin @ delta
    assert np.allclose(target, sync_origin, atol=1e-12)


if __name__ == "__main__":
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
    sys.exit(1 if failures else 0)
