"""iPhone leader as a LeRobot Teleoperator plugin.

Deliberately empty for now. Once IPhoneTeleoperator exists this must import it
and its config, because that import is what runs the @register_subclass
decorator -- LeRobot's plugin discovery imports the distribution by name and
nothing else.

Note the consequence for `scripts/`: importing any submodule runs this file,
so once it pulls in lerobot, the scripts inherit that dependency. They only
need websockets and msgpack today.
"""
