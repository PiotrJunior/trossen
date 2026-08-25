"""Turning the leader's deltas into absolute targets, before recording.

Only needed for Mode B. The robot can re-anchor unaided -- it *is* the
observation -- so this does not exist to make the arm move correctly. It exists
to change what lands in the dataset: absolute targets rather than deltas.

Why that is worth a custom entry point: an absolute action is self-contained.
A dropped frame or a resumed episode cannot drift, and the recorded number is
the pose the arm was asked for rather than an offset from a state the dataset
does not carry.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np
from lerobot.processor.pipeline import RobotActionProcessorStep
from lerobot.types import RobotAction, TransitionKey

from .engagement import compose
from .iphone import DELTA_KEYS, GRIPPER_KEY, SYNC_KEY

#: Where the robot reports its end-effector pose. Named rather than hardcoded
#: because this step is otherwise generic over Cartesian robots -- but note it
#: does assume the observation carries a Cartesian pose at all.
EE_KEYS = ["ee.x", "ee.y", "ee.z", "ee.rx", "ee.ry", "ee.rz"]


@dataclass
class ReanchorStep(RobotActionProcessorStep):
    """delta.* + sync -> absolute ee.*, re-anchored on the arm's own pose.

    Placed in the teleop pipeline specifically because its output is the only
    one that is *both* recorded and executed. ``robot_action_processor`` runs
    after the recorded value has been taken, and ``send_action``'s return is
    discarded, so a transformation anywhere else is invisible to the dataset.

    That is also why the workspace clamp belongs here rather than on the robot:
    clamping in ``send_action`` records targets the arm never reached, and a
    policy trained on those learns to command through the wall.
    """

    workspace_min_m: tuple[float, float, float] | None = None
    workspace_max_m: tuple[float, float, float] | None = None
    ee_keys: list[str] = field(default_factory=lambda: list(EE_KEYS))
    gripper_key: str = GRIPPER_KEY

    _origin: np.ndarray | None = field(default=None, init=False, repr=False)

    def reset(self) -> None:
        self._origin = None

    def action(self, action: RobotAction) -> RobotAction:
        observation = self.transition[TransitionKey.OBSERVATION] or {}
        current = np.array([float(observation[k]) for k in self.ee_keys])

        if not bool(action.get(SYNC_KEY, 0.0)):
            # Hold. Not "send nothing" -- record_loop calls send_action every
            # frame regardless, so declining is not available; the honest
            # command for "the operator is not driving" is the pose the arm is
            # already in. Holding the gripper too keeps this consistent with
            # the delta robot, which ignores the gripper while disengaged.
            self._origin = None
            held = dict(zip(self.ee_keys, (float(v) for v in current)))
            if self.gripper_key in observation:
                held[self.gripper_key] = float(observation[self.gripper_key])
            return held

        if self._origin is None:
            # Rising edge. Anchoring on the arm's ACTUAL pose is what absorbs
            # whatever moved it since the last engagement -- a hand in Free
            # Drive, a policy, a fault recovery. The first command of a new
            # engagement is therefore exactly where the arm already is.
            self._origin = current.copy()

        delta = np.array([float(action[k]) for k in DELTA_KEYS])
        goal = compose(self._origin, delta)

        if self.workspace_min_m is not None:
            goal[:3] = np.clip(goal[:3], self.workspace_min_m, self.workspace_max_m)

        result = dict(zip(self.ee_keys, (float(v) for v in goal)))
        if self.gripper_key in action:
            result[self.gripper_key] = float(action[self.gripper_key])
        return result

    def get_config(self) -> dict[str, Any]:
        return {
            "workspace_min_m": self.workspace_min_m,
            "workspace_max_m": self.workspace_max_m,
            "ee_keys": self.ee_keys,
            "gripper_key": self.gripper_key,
        }

    def transform_features(self, features):
        """Identity, and that is not an oversight.

        The dataset schema is seeded from ``robot.action_features``, not from
        the teleoperator -- ``create_initial_features(action=robot.action_features)``
        in lerobot_record, with an upstream TODO noting it should not be. So in
        Mode B the incoming features are already ``ee.*``; renaming ``delta.*``
        to ``ee.*`` here would transform keys that were never present.

        The extra ``sync`` this step consumes never reaches the schema, and
        ``build_dataset_frame`` iterates the schema rather than the values, so
        it is simply dropped.
        """
        return features
