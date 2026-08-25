"""iPhone leader as a LeRobot Teleoperator plugin.

These imports are the whole point of this file: LeRobot discovers plugins by
importing the distribution by name and nothing else, so the
@TeleoperatorConfig.register_subclass decorator only runs if importing the
package reaches it.

Consequence for scripts/: importing any submodule runs this file, so they now
inherit the lerobot dependency. server.py itself has no intra-package imports
and can still be loaded standalone by path, which is what the tests do.
"""

from .config_iphone import IPhoneTeleopConfig
from .iphone import IPhoneTeleoperator

__all__ = ["IPhoneTeleopConfig", "IPhoneTeleoperator"]
