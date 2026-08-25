"""Pure rigid-body math for the WidowX AI Cartesian plugin.

Deliberately free of any ``trossen_arm`` or ``lerobot`` import: everything here
is testable without hardware or a LeRobot install.

A "cartesian" vector throughout is the layout the Trossen driver uses --
``[x, y, z, rx, ry, rz]``, translation in metres followed by the angle-axis
(rotation-vector) representation of the orientation, measured in the base
frame.
"""

from __future__ import annotations

import numpy as np

# Below this, a rotation vector's direction is numerically meaningless.
_EPS = 1e-12


def rotvec_to_matrix(rotvec) -> np.ndarray:
    """Angle-axis rotation vector -> 3x3 rotation matrix (Rodrigues)."""
    rotvec = np.asarray(rotvec, dtype=float)
    angle = float(np.linalg.norm(rotvec))
    if angle < _EPS:
        return np.eye(3)
    axis = rotvec / angle
    k = np.array([
        [0.0, -axis[2], axis[1]],
        [axis[2], 0.0, -axis[0]],
        [-axis[1], axis[0], 0.0],
    ])
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


def matrix_to_rotvec(r: np.ndarray) -> np.ndarray:
    """3x3 rotation matrix -> angle-axis rotation vector, angle in [0, pi].

    Goes via a quaternion rather than the textbook
    ``axis = [r21-r12, ...] / (2 sin(angle))``. That form divides by
    ``sin(angle)``, which vanishes at a half turn, so it loses all precision
    exactly where a teleop wrist is most likely to sit. The quaternion branch
    below is well conditioned across the whole range.
    """
    r = np.asarray(r, dtype=float)
    trace = float(np.trace(r))
    if trace > 0.0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) * s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * np.sqrt(max(1.0 + r[0, 0] - r[1, 1] - r[2, 2], 0.0))
        w = (r[2, 1] - r[1, 2]) / s
        v = np.array([0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s])
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * np.sqrt(max(1.0 + r[1, 1] - r[0, 0] - r[2, 2], 0.0))
        w = (r[0, 2] - r[2, 0]) / s
        v = np.array([(r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s])
    else:
        s = 2.0 * np.sqrt(max(1.0 + r[2, 2] - r[0, 0] - r[1, 1], 0.0))
        w = (r[1, 0] - r[0, 1]) / s
        v = np.array([(r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s])

    # q and -q are the same rotation; pick w >= 0 so the angle lands in [0, pi].
    if w < 0.0:
        w, v = -w, -v
    norm = float(np.linalg.norm(v))
    if norm < _EPS:
        return np.zeros(3)
    return v / norm * (2.0 * np.arctan2(norm, w))


def cartesian_to_matrix(cartesian) -> np.ndarray:
    """[x, y, z, rx, ry, rz] -> 4x4 homogeneous transform."""
    cartesian = np.asarray(cartesian, dtype=float)
    m = np.eye(4)
    m[:3, :3] = rotvec_to_matrix(cartesian[3:])
    m[:3, 3] = cartesian[:3]
    return m


def matrix_to_cartesian(m: np.ndarray) -> np.ndarray:
    """4x4 homogeneous transform -> [x, y, z, rx, ry, rz]."""
    m = np.asarray(m, dtype=float)
    return np.concatenate([m[:3, 3], matrix_to_rotvec(m[:3, :3])])


def compose_cartesian(base, offset) -> np.ndarray:
    """Pose ``offset`` expressed relative to pose ``base``, both as 6-vectors.

    ``T_base_result = T_base @ T_offset`` -- right multiplication, so the
    offset is interpreted in ``base``'s own frame. Used to place the home pose
    relative to the tool pose at ZERO_JOINTS.
    """
    return matrix_to_cartesian(cartesian_to_matrix(base) @ cartesian_to_matrix(offset))


def geodesic_angle(rotvec_a, rotvec_b) -> float:
    """Smallest angle in radians between two orientations, in [0, pi].

    Rotation vectors are NOT a vector space, so ``norm(a - b)`` is wrong: a
    half turn one way and a half turn the other are the same orientation but
    differ by 2*pi as vectors, which would report a 6.28 rad move where the
    true motion is zero.

    Only the trace is used, so no axis is ever extracted and there is no
    division by ``sin(angle)`` to blow up at a half turn.
    """
    relative = rotvec_to_matrix(rotvec_a) @ rotvec_to_matrix(rotvec_b).T
    cos_angle = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.arccos(cos_angle))


def goal_time_for(
    current,
    goal,
    *,
    max_ee_linear_speed_m_s: float,
    max_ee_angular_speed_rad_s: float,
    min_time_s: float,
) -> float:
    """Seconds to allow for ``current -> goal`` so neither EE speed cap is exceeded.

    This is the throttle. Joint limits are a fence: they clip and they trip,
    but they never produce smooth slower motion. Stretching ``goal_time`` is
    what actually paces the arm.

    Both ceilings are END-EFFECTOR speeds and are applied independently --
    whichever binds sets the time. They are not combined into a screw norm.
    """
    current = np.asarray(current, dtype=float)
    goal = np.asarray(goal, dtype=float)
    linear = float(np.linalg.norm(goal[:3] - current[:3]))
    angular = geodesic_angle(goal[3:], current[3:])
    return max(
        linear / max_ee_linear_speed_m_s,
        angular / max_ee_angular_speed_rad_s,
        min_time_s,
    )


def clamp_workspace(goal, workspace_min_m, workspace_max_m) -> np.ndarray:
    """Clamp the tool origin into an axis-aligned box. Orientation untouched.

    Per-axis and independent, which is what an axis-aligned box means -- the
    tool slides along the wall rather than being pulled toward a corner.

    Bounds the TOOL ORIGIN ONLY. The elbow can still swing outside the box;
    this is not a safety cage for the whole arm.
    """
    goal = np.asarray(goal, dtype=float).copy()
    if workspace_min_m is None or workspace_max_m is None:
        return goal
    lo = np.asarray(workspace_min_m, dtype=float)
    hi = np.asarray(workspace_max_m, dtype=float)
    goal[:3] = np.minimum(np.maximum(goal[:3], lo), hi)
    return goal


def ensure_finite(name: str, values) -> None:
    """Raise if any component is NaN or infinite.

    Clamping does not catch this: ``min(max(nan, lo), hi)`` propagates NaN
    straight through, and the arm controller treats non-finite input as its
    own fault class. Check before anything reaches the driver.
    """
    array = np.asarray(values, dtype=float)
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} contains non-finite values: {array.tolist()}")
