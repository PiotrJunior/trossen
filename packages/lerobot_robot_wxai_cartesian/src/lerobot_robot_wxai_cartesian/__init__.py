"""LeRobot plugin: WidowX AI arm driven in Cartesian space.

LeRobot discovers this package by name prefix (``lerobot_robot_``) and imports
it, which is what executes the ``@RobotConfig.register_subclass`` decorator and
makes ``--robot.type=wxai_cartesian`` resolve. Both names must be re-exported
here or the registration never runs.
"""

from .config_wxai_cartesian import SafetyConfig, WXAICartesianConfig
from .wxai_cartesian import WXAICartesian

__all__ = ["SafetyConfig", "WXAICartesian", "WXAICartesianConfig"]
