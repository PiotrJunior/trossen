"""Motion-frame decoding.

Loaded by file path so the package __init__ (which will import lerobot once the
teleoperator lands) stays out of the way.
"""

from __future__ import annotations

import importlib.util
import sys
import threading
from pathlib import Path

import pytest

_SRC = Path(__file__).resolve().parents[1] / "src" / "lerobot_teleoperator_iphone"

msgpack = pytest.importorskip("msgpack")
pytest.importorskip("websockets")

# Loaded under a bare name, not as a package submodule: server.py has no
# intra-package imports, so this sidesteps the package __init__ entirely and
# keeps working once that __init__ starts importing lerobot.
spec = importlib.util.spec_from_file_location("_ileader_server", _SRC / "server.py")
server = importlib.util.module_from_spec(spec)
# Registered before exec: @dataclass resolves annotations through
# sys.modules[cls.__module__], which is None for a module that only exists as a
# local variable.
sys.modules[spec.name] = server
spec.loader.exec_module(server)


def _frame(over: dict[int, float] | None = None):
    """A well-formed v6 motion frame, field by field.

    `over` maps wire index -> value. Indices rather than names because the
    point of these tests is that the LAYOUT is right; naming them here would
    just restate the decoder's own opinion of where each field sits.
    """
    vals = [
        float(server.MOTION_PROTOCOL_VERSION),
        0.1, 0.2, 0.3,               # camera position
        0.0, 0.0, 0.0, 1.0,          # camera quaternion
        0.0, 0.0, 0.0, 1.0,          # calibration quaternion
        1.0,                          # home_valid
        1.0,                          # sync
        0.4,                          # tool
        0.0, 0.0, 0.0, 0.0, 0.0,     # recording, discard, free_drive, success, fail
        1.0, 1.0, 1.0,               # translation gains
        1.0, 1.0, 1.0,               # rotation gains
        1234.5,                       # src timestamp
    ]
    assert len(vals) == server.MOTION_FRAME_LEN
    for index, value in (over or {}).items():
        vals[index] = value
    return msgpack.packb(vals)


def _decode(payload):
    srv = server.IPhoneLeaderServer.__new__(server.IPhoneLeaderServer)
    srv._state_lock = threading.Lock()
    srv._state = None
    srv._reported_version_mismatch = False
    srv._handle_message(payload)
    return srv._state


def test_frame_length_matches_the_field_list():
    assert server.MOTION_FRAME_LEN == 27


def test_decodes_a_well_formed_frame():
    state = _decode(_frame())
    assert state is not None
    assert state.camera_position == (0.1, 0.2, 0.3)
    assert state.camera_orientation == (0.0, 0.0, 0.0, 1.0)
    assert state.calibration == (0.0, 0.0, 0.0, 1.0)
    assert state.home_valid is True
    assert state.sync is True
    assert state.translation_gains == (1.0, 1.0, 1.0)


def test_gains_arrive_per_frame():
    """They are live operator input, not configuration -- an episode can
    contain more than one value."""
    state = _decode(_frame({20: 0.25, 21: 0.5, 22: 2.0, 23: 0.1, 24: 0.2, 25: 0.3}))
    assert state.translation_gains == (0.25, 0.5, 2.0)
    assert state.rotation_gains == (0.1, 0.2, 0.3)


def test_home_invalid_is_carried_not_swallowed():
    """The host decides what to do about it; v5 had the phone withhold the
    pose entirely, so this state could not previously reach here."""
    assert _decode(_frame({12: 0.0})).home_valid is False


def test_wrong_version_is_rejected():
    assert _decode(_frame({0: 5.0})) is None


def test_wrong_length_is_rejected():
    assert _decode(msgpack.packb([float(server.MOTION_PROTOCOL_VERSION)] * 16)) is None


def test_diagnostics_string_is_not_a_motion_frame():
    assert _decode(msgpack.packb("WARN: something")) is None


def test_version_mismatch_is_reported_once_per_connection():
    srv = server.IPhoneLeaderServer.__new__(server.IPhoneLeaderServer)
    srv._state_lock = threading.Lock()
    srv._state = None
    srv._reported_version_mismatch = False
    srv._handle_message(_frame({0: 4.0}))
    assert srv._reported_version_mismatch
    srv._handle_message(_frame({0: 4.0}))  # must not raise or re-log
