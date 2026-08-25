from __future__ import annotations

import logging
from dataclasses import dataclass

from lerobot.teleoperators.config import TeleoperatorConfig

logger = logging.getLogger(__name__)


@TeleoperatorConfig.register_subclass("iphone")
@dataclass
class IPhoneTeleopConfig(TeleoperatorConfig):
    """``--teleop.type=iphone``

    Notably absent: the motion gains. They arrive in every frame, because they
    are live operator input rather than configuration -- someone drops the gain
    mid-task to do fine work. A single config value could not describe an
    episode in which that happened.
    """

    # The host binds and the phone dials in. The phone is the long-lived side
    # here: under lerobot-record this process is created and destroyed once per
    # session while the app runs for hours, so the side that retries should be
    # the one that stays up.
    host: str = "0.0.0.0"
    port: int = 50051

    # connect() waits for the phone to notice the new listener. Its reconnect
    # timer is ~2s, so anything below that will fail on a phone that is present
    # and working.
    connect_timeout_s: float = 10.0

    # Frames older than this count as no frame. Guards the half-open case where
    # the phone's frames stop arriving but TCP still believes the link is up:
    # without it the last frame is served forever with `sync` latched true, the
    # operator has lost control with nothing saying so, and resuming commands a
    # jump from a stale anchor.
    stale_after_s: float = 0.2

    # Slider travel -> jaw opening. Belongs here rather than on the robot: it
    # describes the operator's control, not the hardware. The arm's real limits
    # are the robot's business and it clamps to them regardless.
    gripper_range_m: tuple[float, float] = (0.0, 0.04)

    def __post_init__(self) -> None:
        # NOTE no super().__post_init__() here, unlike RobotConfig subclasses.
        # TeleoperatorConfig does not define one, so calling it raises.
        if self.connect_timeout_s <= 0:
            raise ValueError("connect_timeout_s must be > 0")
        if self.stale_after_s <= 0:
            raise ValueError(
                "stale_after_s must be > 0; disabling the freshness guard would "
                "let a frozen frame drive the arm"
            )
        if len(self.gripper_range_m) != 2:
            raise ValueError(f"gripper_range_m must have 2 entries, got {len(self.gripper_range_m)}")
        if self.gripper_range_m[0] == self.gripper_range_m[1]:
            raise ValueError("gripper_range_m endpoints must differ")

        if self.connect_timeout_s < 3.0:
            logger.warning(
                "connect_timeout_s=%.1fs is below the phone's ~2s reconnect interval; "
                "a working phone may not dial back in time",
                self.connect_timeout_s,
            )
