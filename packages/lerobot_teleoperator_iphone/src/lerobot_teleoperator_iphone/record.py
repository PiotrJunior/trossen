"""Record entry point for Mode B -- absolute actions in the dataset.

Needed because processors are not reachable from the stock CLI: ``RecordConfig``
has no field for them, and ``lerobot_record.main`` calls ``record()`` with none,
so the identity pipelines always win. ``record()`` itself takes them, though,
and does so with ``None`` defaults and an identity fallback -- a deliberate
"callers may supply these" design. This is that caller.

    lerobot-record-iphone \\
        --robot.type=wxai_cartesian --robot.action_space=absolute \\
        --teleop.type=iphone \\
        --dataset.repo_id=... --dataset.num_episodes=10

For Mode A -- deltas in the dataset, no custom entry point -- use the stock
``lerobot-record`` with ``--robot.action_space=delta`` and none of this.

Requires lerobot >= 0.6.0. In 0.5.1 ``record()`` takes no processor arguments
and builds them internally; ``record_loop()`` accepts them in both, if a
fallback is ever needed.
"""

from __future__ import annotations

import logging

from lerobot.configs import parser
from lerobot.processor.converters import (
    robot_action_observation_to_transition,
    transition_to_robot_action,
)
from lerobot.processor.pipeline import RobotProcessorPipeline
from lerobot.scripts.lerobot_record import RecordConfig, record
from lerobot.utils.import_utils import register_third_party_plugins

from .processor import ReanchorStep

logger = logging.getLogger(__name__)


def build_teleop_pipeline(cfg: RecordConfig) -> RobotProcessorPipeline:
    """The re-anchoring pipeline, configured from the robot's own safety box.

    The box is read from ``cfg.robot`` rather than duplicated onto the teleop
    config: it describes a physical table or wall, which is a property of where
    the arm is bolted down, not of what is driving it. Reading it here is also
    why the two plugins need no knowledge of each other -- ``cfg`` is the only
    thing that spans them.
    """
    safety = getattr(cfg.robot, "safety", None)
    workspace_min = getattr(safety, "workspace_min_m", None)
    workspace_max = getattr(safety, "workspace_max_m", None)

    if workspace_min is None:
        logger.warning(
            "robot has no workspace box, so recorded actions are unclamped. The arm may "
            "still clamp internally, and record_loop discards what send_action returns, "
            "so any such clamping would be invisible in the dataset."
        )

    return RobotProcessorPipeline(
        steps=[ReanchorStep(workspace_min_m=workspace_min, workspace_max_m=workspace_max)],
        to_transition=robot_action_observation_to_transition,
        to_output=transition_to_robot_action,
    )


@parser.wrap()
def main(cfg: RecordConfig):
    # Not automatic on import: lerobot_record.main calls this explicitly, so
    # any replacement entry point has to as well or no plugin is discoverable.
    register_third_party_plugins()

    if getattr(cfg.robot, "action_space", None) == "delta":
        raise ValueError(
            "This entry point re-anchors deltas into absolute targets, so the robot must "
            "be in absolute mode; got action_space='delta'. Either pass "
            "--robot.action_space=absolute, or drop this script and use the stock "
            "lerobot-record, which is all Mode A needs."
        )

    return record(cfg, teleop_action_processor=build_teleop_pipeline(cfg))


if __name__ == "__main__":
    main()
