"""Config for the WidowX AI Cartesian robot plugin.

Every field becomes a CLI flag automatically via draccus:
``--robot.control_dofs=3``, ``--robot.safety.max_ee_linear_speed_m_s=0.1``.

Two reference poses, and the distinction matters:

``ZERO_JOINTS``
    A fixed joint configuration, NOT configurable. It is the origin every
    other pose in this config is measured from, so it has to be a constant --
    if it moved, every home offset and workspace box in every recorded
    dataset would silently mean something different.

``home_offset``
    A Cartesian pose relative to the pose the tool reaches at ``ZERO_JOINTS``.
    This is the configurable working pose, and in 3-DOF mode its orientation
    is what the tool is pinned to.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from typing import Literal

from lerobot.cameras import CameraConfig
from lerobot.robots.config import RobotConfig

logger = logging.getLogger(__name__)

# Joint names, base to gripper. Matches Trossen's own plugin so datasets stay
# comparable.
JOINT_NAMES = [
    "joint_0",
    "joint_1",
    "joint_2",
    "joint_3",
    "joint_4",
    "joint_5",
    "left_carriage_joint",
]

# The reference configuration. Deliberately a module constant with no config
# override: it defines the frame that `home_offset` and the workspace box are
# expressed in, so it is part of the data format, not a preference.
#
# Computed from the published DH parameters, this puts the tool at
# [0.5178, 0.0, 0.4275] m in the base frame with IDENTITY rotation -- the tool
# axes come out parallel to the base axes. That is worth knowing: since
# T_base_home = T_base_zero @ T_zero_home and the zero rotation is I, the
# composition collapses to plain addition, so home_offset translation behaves
# as a base-frame offset ("z -0.1" is 10 cm straight down) and the workspace
# box shares the same axes. That convenience holds only while the zero pose
# stays unrotated -- one more reason this is a constant.
#
# Predicted, not measured: connect() logs the pose actually read back.
ZERO_JOINTS: tuple[float, ...] = (0.0, math.pi / 2, math.pi / 2, 0.0, 0.0, 0.0, 0.0)


@dataclass
class SafetyConfig:
    """Everything here is enforced in SOFTWARE by this plugin.

    The plugin deliberately writes NO controller configuration: joint limits,
    tolerances and singularity_threshold stay at their factory values, which
    reset on every power-cycle and are therefore always self-consistent. No
    run can leave state that changes the next one's behaviour.
    """

    # END-EFFECTOR (tool-frame) speeds in the base frame, NOT joint speeds.
    # The Jacobian relates the two and depends on configuration, so capping EE
    # speed does not cap joint speed -- near a singularity a modest EE velocity
    # still demands enormous joint velocity. The factory per-joint velocity_max
    # tripwire remains the only guard there.
    #
    # max_ee_angular_speed_rad_s is the magnitude |omega| about the
    # instantaneous rotation axis, not a per-axis budget. 1.5 rad/s ~ 86 deg/s,
    # so a 90 deg wrist reorientation takes ~1.05 s.
    #
    # THIS is the speed control. Joint limits are a fence, not a throttle.
    max_ee_linear_speed_m_s: float = 0.25
    max_ee_angular_speed_rad_s: float = 1.5

    # Axis-aligned box for the TOOL ORIGIN, in ABSOLUTE ROBOT BASE frame
    # coordinates, metres. Not relative to anything: a box exists to keep the
    # tool off a physical table or out of a wall, and those are fixed in the
    # world, so the bound should be fixed in the frame that is bolted to the
    # world. It is also invariant to end-effector changes -- a zero-relative
    # box would silently move when t_flange_tool changed, which is the last
    # thing a table guard should do.
    #
    # For orientation: at ZERO_JOINTS the tool sits at roughly
    # [0.518, 0.0, 0.428] m, and base +z is up, +x forward, +y left.
    #
    # Bounds the tool origin only; the elbow can still swing outside. Not a
    # safety cage. None on either bound disables the check.
    workspace_min_m: tuple[float, float, float] | None = None
    workspace_max_m: tuple[float, float, float] | None = None

    def __post_init__(self) -> None:
        if self.max_ee_linear_speed_m_s <= 0:
            raise ValueError("max_ee_linear_speed_m_s must be > 0")
        if self.max_ee_angular_speed_rad_s <= 0:
            raise ValueError("max_ee_angular_speed_rad_s must be > 0")

        bounds_set = (self.workspace_min_m is not None, self.workspace_max_m is not None)
        if any(bounds_set) and not all(bounds_set):
            raise ValueError(
                "workspace_min_m and workspace_max_m must be set together; "
                "setting only one is ambiguous"
            )
        if all(bounds_set):
            for axis, (lo, hi) in enumerate(zip(self.workspace_min_m, self.workspace_max_m)):
                if lo >= hi:
                    raise ValueError(
                        f"workspace_min_m[{axis}]={lo} must be < workspace_max_m[{axis}]={hi}"
                    )


@RobotConfig.register_subclass("wxai_cartesian")
@dataclass
class WXAICartesianConfig(RobotConfig):
    """--robot.type=wxai_cartesian"""

    ip_address: str

    # --- action space --------------------------------------------------
    # 6 = full pose. 3 = translation only, with the orientation pinned to the
    # orientation of the home pose for the whole episode.
    #
    # This changes action_features, which is part of the DATASET SCHEMA:
    # datasets recorded under different settings cannot be merged, and replay
    # or eval must use the same flags as recording.
    #
    # 3 DOF is not automatically safer: pinning the orientation means IK must
    # satisfy it at every commanded position, so positions that are reachable
    # on their own can be jointly unreachable with that orientation held.
    #
    # NOTE the translation is still along ROBOT BASE axes even in 3-DOF, and
    # even if home_offset rotates the tool -- "+z" is up in the robot's world,
    # not along the gripper's approach axis. See the FRAMES note in
    # wxai_cartesian.py.
    control_dofs: Literal[3, 6] = 6

    # What the numbers in an action MEAN, which is a different question from
    # how many there are.
    #
    # "absolute": ee.* is a pose in the base frame. What a policy should be
    #   trained on -- every frame is self-contained, so a dropped frame or a
    #   restarted episode can't drift, and the recorded target is exactly what
    #   the arm was asked for.
    #
    # "delta": delta.* is motion since the operator engaged (plus a `sync`
    #   channel marking engagement), resolved against the arm's own pose at the
    #   rising edge. Lets a leader device drive the arm under the stock
    #   `lerobot-record`, with no processor in between -- at the cost of a
    #   dataset full of relative actions, which is a worse thing to train on.
    #
    # The key names differ between the two ON PURPOSE. Pointing a delta leader
    # at an absolute robot then fails the missing-keys check in send_action on
    # the first frame, instead of quietly interpreting motion as coordinates.
    action_space: Literal["absolute", "delta"] = "absolute"

    # Home pose, as [x, y, z, rx, ry, rz] RELATIVE TO the tool pose at
    # ZERO_JOINTS: T_base_home = T_base_zero @ T_zero_home. Translation in m,
    # orientation as an angle-axis rotation vector in rad.
    #
    # Full rigid composition, unlike the workspace box above, because home
    # needs an orientation and composing poses is the natural way to say
    # "this pose, relative to that one". All-zeros means home == zero.
    home_offset: tuple[float, float, float, float, float, float] = (0.0,) * 6

    # False = the gripper is still PHYSICALLY ATTACHED, just not commanded;
    # it is pinned at gripper_fixed_position_m. This is NOT the driver's
    # StandardEndEffector.no_gripper, which means the assembly has been
    # removed -- using that with the gripper still bolted on makes inverse
    # dynamics under-compensate and the arm sags.
    #
    # Note this only removes the gripper from the ACTION space. It is still
    # observed; see WXAICartesian.observation_features.
    gripper_enabled: bool = True
    gripper_fixed_position_m: float = 0.0

    safety: SafetyConfig = field(default_factory=SafetyConfig)

    # "cartesian" makes the tool follow a straight line and an orientation
    # geodesic, which is what the EE speed pacing assumes. "joint" interpolates
    # in joint space: smoother through singularities, but the tool traces a
    # curved path and its instantaneous speed can exceed the configured
    # ceiling, degrading the speed caps from a guarantee to a heuristic.
    interpolation_space: Literal["cartesian", "joint"] = "cartesian"

    loop_rate: int = 30
    # Startup is always ZERO_JOINTS first (joint space), then home (Cartesian).
    zero_goal_time_s: float = 3.0
    home_goal_time_s: float = 2.0

    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    def __post_init__(self) -> None:
        # RobotConfig defines its own __post_init__; skipping this would
        # silently bypass base validation.
        super().__post_init__()

        if self.control_dofs not in (3, 6):
            raise ValueError(f"control_dofs must be 3 or 6, got {self.control_dofs}")
        if self.action_space not in ("absolute", "delta"):
            raise ValueError(
                f'action_space must be "absolute" or "delta", got {self.action_space!r}'
            )
        if self.loop_rate <= 0:
            raise ValueError("loop_rate must be > 0")
        if len(self.home_offset) != 6:
            raise ValueError(f"home_offset must have 6 entries, got {len(self.home_offset)}")
        if self.zero_goal_time_s <= 0 or self.home_goal_time_s <= 0:
            raise ValueError("zero_goal_time_s and home_goal_time_s must be > 0")
        if self.interpolation_space not in ("cartesian", "joint"):
            raise ValueError(
                f'interpolation_space must be "cartesian" or "joint", '
                f"got {self.interpolation_space!r}"
            )

        # Warn about settings that are silently ignored, rather than letting
        # someone believe a value took effect.
        if self.gripper_enabled and self.gripper_fixed_position_m != 0.0:
            logger.warning(
                "gripper_fixed_position_m=%s is ignored when gripper_enabled=True",
                self.gripper_fixed_position_m,
            )
        if math.hypot(*self.home_offset[3:]) > math.pi:
            logger.warning(
                "home_offset rotation has magnitude > pi; valid but non-canonical, "
                "the equivalent rotation below pi may be clearer"
            )
        if self.action_space == "delta":
            logger.warning(
                'action_space="delta" records relative actions. Fine for bring-up; '
                "prefer absolute for anything you intend to train on."
            )
        if self.interpolation_space == "joint":
            logger.warning(
                'interpolation_space="joint": the tool traces a curved path, so '
                "max_ee_*_speed become approximate pacing rather than guarantees"
            )
