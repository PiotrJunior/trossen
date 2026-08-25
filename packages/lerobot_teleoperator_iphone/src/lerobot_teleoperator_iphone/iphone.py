"""iPhone leader as a LeRobot Teleoperator.

The teleoperator reports what the operator is asking for; it does not decide
what the arm should do about it. That split is forced rather than chosen:
``get_action()`` receives no observation, so re-anchoring onto the arm's actual
pose -- the one step that needs the robot's own state -- cannot happen here.
Everything upstream of that (motion since the press, the calibration basis,
gains, axis convention) needs only phone state, so all of it does.

Which mode the pipeline is running in is not this class's concern. It emits
deltas either way; ``robot.action_space`` is the single switch. See
docs/lerobot_teleop_plan.md §8.
"""

from __future__ import annotations

import logging
from typing import Any

from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot.teleoperators.teleoperator import Teleoperator

from .config_iphone import IPhoneTeleopConfig
from .engagement import LeaderEngagement
from .server import IPhoneLeaderServer

logger = logging.getLogger(__name__)

DELTA_KEYS = ["delta.x", "delta.y", "delta.z", "delta.rx", "delta.ry", "delta.rz"]
GRIPPER_KEY = "gripper.pos"
SYNC_KEY = "sync"


class IPhoneTeleoperator(Teleoperator):
    config_class = IPhoneTeleopConfig
    name = "iphone"

    def __init__(self, config: IPhoneTeleopConfig):
        super().__init__(config)
        self.config = config
        self._server: IPhoneLeaderServer | None = None
        self._engagement = LeaderEngagement()
        self._last_gripper = float(config.gripper_range_m[0])

    # ------------------------------------------------------------------
    # Features
    # ------------------------------------------------------------------

    @property
    def action_features(self) -> dict[str, type]:
        """Matches WXAICartesian's features under ``action_space="delta"``,
        which is what lets the stock lerobot-record drive the arm with no
        processor in between.

        Worth knowing: neither lerobot-record nor lerobot-teleoperate ever
        reads this. Both derive the dataset schema and their display from
        ``robot.action_features``. So this is documentation -- the contract
        that is actually enforced is the missing-keys check in the robot's
        ``send_action``, which is why these names must stay disjoint from the
        absolute ones.
        """
        return dict.fromkeys([*DELTA_KEYS, GRIPPER_KEY, SYNC_KEY], float)

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    @property
    def is_connected(self) -> bool:
        """Link state, deliberately not freshness.

        A phone that is attached but has stopped sending is connected and
        stale, which are different problems with different remedies. Freshness
        is handled per-frame in ``get_action``.
        """
        return self._server is not None and self._server.is_connected

    def connect(self, calibrate: bool = True) -> None:
        if self._server is not None:
            raise DeviceAlreadyConnectedError(f"{self} is already connected")

        self._server = IPhoneLeaderServer(host=self.config.host, port=self.config.port)
        self._server.start()
        logger.info("waiting up to %.1fs for iLeader to connect", self.config.connect_timeout_s)

        if not self._server.wait_for_connection(timeout=self.config.connect_timeout_s):
            self._server.stop()
            self._server = None
            raise DeviceNotConnectedError(
                f"No iLeader connected within {self.config.connect_timeout_s}s. The app "
                f"retries every ~2s, so check it is foregrounded and on the same network."
            )
        logger.info("iLeader connected")

        if calibrate and not self.is_calibrated:
            self.calibrate()

    @property
    def is_calibrated(self) -> bool:
        """Always True, and not a shortcut.

        The app runs ARKit with gravity alignment, which pins which way is down
        but leaves the heading and the origin arbitrary for each session. A
        reference stored from a previous session therefore describes a
        coordinate frame that no longer exists -- there is nothing here that
        could be persisted and reused.

        The phone owns its calibration and reports it in every frame, including
        whether one has been set at all (``home_valid``). ``get_action``
        declines to produce motion without it.
        """
        return True

    def calibrate(self) -> None:
        """No-op. See :pyattr:`is_calibrated`.

        Setting the reference is an operator gesture repeated many times a
        session -- whenever they move around the table -- not a once-per-device
        ceremony, so it lives in the frame stream rather than here.
        """

    def configure(self) -> None:
        pass

    def disconnect(self) -> None:
        if self._server is None:
            raise DeviceNotConnectedError(f"{self} is not connected")
        self._server.stop()
        self._server = None
        self._engagement.release()

    # ------------------------------------------------------------------
    # Action
    # ------------------------------------------------------------------

    def get_action(self) -> dict[str, Any]:
        if self._server is None:
            raise DeviceNotConnectedError(f"{self} is not connected")

        # Freshness-guarded: a frame older than stale_after_s reads as no frame,
        # never as the last one repeated. A repeated frame is a command.
        state = self._server.get_state(max_age_s=self.config.stale_after_s)
        if state is None:
            self._engagement.release()
            return self._action(None)

        low, high = self.config.gripper_range_m
        self._last_gripper = low + float(state.tool) * (high - low)

        delta = self._engagement.update(
            sync=state.sync,
            home_valid=state.home_valid,
            camera_position=state.camera_position,
            camera_orientation=state.camera_orientation,
            calibration_quat=state.calibration,
            translation_gains=state.translation_gains,
            rotation_gains=state.rotation_gains,
        )
        return self._action(delta)

    def _action(self, delta) -> dict[str, Any]:
        """One action dict. ``delta=None`` means no motion is being asked for.

        Zeros rather than the last value, so a dropped link or a released Sync
        can never keep commanding motion. The gripper still reports the slider,
        because it is what the operator is asking for; whether to act on that
        while disengaged is the consumer's call, and both the delta robot and
        ReanchorStep decline to.
        """
        engaged = delta is not None
        values = [0.0] * 6 if delta is None else [float(v) for v in delta]
        action = dict(zip(DELTA_KEYS, values))
        action[GRIPPER_KEY] = self._last_gripper
        action[SYNC_KEY] = 1.0 if engaged else 0.0
        return action

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        """Implemented for the ABC; never called.

        record_loop and teleoperate both gate send_feedback on
        ``robot.name == "unitree_g1"``. Kept as a no-op rather than raising, so
        that if the guard is ever lifted upstream this does not become the
        thing that breaks.
        """
