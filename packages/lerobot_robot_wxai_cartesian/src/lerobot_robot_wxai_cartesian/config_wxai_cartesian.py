"""Config for the WidowX AI Cartesian robot plugin.

Every field here becomes a CLI flag automatically via draccus:
``--robot.dof=3``, ``--robot.safety.max_ee_linear_speed_m_s=0.1``, and so on.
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

    # Axis-aligned box in the ROBOT BASE frame, metres, applied to the TOOL
    # ORIGIN only -- the elbow can still swing outside it. Not a safety cage.
    # None on either bound disables the check.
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
    # 6 = full pose. 3 = translation only, orientation pinned to
    # fixed_orientation_rotvec for the whole episode.
    #
    # This changes action_features, which is part of the DATASET SCHEMA:
    # datasets recorded under different settings cannot be merged, and replay
    # or eval must use the same flags as recording.
    dof: int = 6

    # Used ONLY when dof == 3. Angle-axis in the robot base frame, radians.
    # Note 3-DOF is not automatically safer: pinning the orientation means IK
    # must satisfy it at every commanded position, so combinations that are
    # individually reachable can be jointly unreachable.
    fixed_orientation_rotvec: tuple[float, float, float] = (0.0, 0.0, 0.0)

    # False = the gripper is still PHYSICALLY ATTACHED, just not commanded;
    # it is pinned at gripper_fixed_position_m. This is NOT the same as the
    # driver's StandardEndEffector.no_gripper, which means the assembly has
    # been removed -- using that with the gripper still bolted on makes
    # inverse dynamics under-compensate and the arm sags.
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
    home_joints: list[float] = field(
        default_factory=lambda: [0.0, math.pi / 2, math.pi / 2, 0.0, 0.0, 0.0, 0.0]
    )
    home_goal_time_s: float = 2.0

    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    def __post_init__(self) -> None:
        # RobotConfig defines its own __post_init__; skipping this would
        # silently bypass base validation.
        super().__post_init__()

        if self.dof not in (3, 6):
            raise ValueError(f"dof must be 3 or 6, got {self.dof}")
        if self.loop_rate <= 0:
            raise ValueError("loop_rate must be > 0")
        if len(self.home_joints) != len(JOINT_NAMES):
            raise ValueError(
                f"home_joints must have {len(JOINT_NAMES)} entries, got {len(self.home_joints)}"
            )
        if self.interpolation_space not in ("cartesian", "joint"):
            raise ValueError(
                f'interpolation_space must be "cartesian" or "joint", '
                f"got {self.interpolation_space!r}"
            )

        # Warn about settings that are silently ignored, rather than letting
        # someone believe a value took effect.
        if self.dof == 6 and any(v != 0.0 for v in self.fixed_orientation_rotvec):
            logger.warning(
                "fixed_orientation_rotvec=%s is ignored when dof=6 "
                "(orientation comes from the action)",
                self.fixed_orientation_rotvec,
            )
        if self.gripper_enabled and self.gripper_fixed_position_m != 0.0:
            logger.warning(
                "gripper_fixed_position_m=%s is ignored when gripper_enabled=True",
                self.gripper_fixed_position_m,
            )
        if math.hypot(*self.fixed_orientation_rotvec) > math.pi:
            logger.warning(
                "fixed_orientation_rotvec has magnitude > pi; valid but "
                "non-canonical, the equivalent rotation below pi may be clearer"
            )
        if self.interpolation_space == "joint":
            logger.warning(
                'interpolation_space="joint": the tool traces a curved path, so '
                "max_ee_*_speed become approximate pacing rather than guarantees"
            )
