"""WebSocket server for the iLeader iPhone app (transport option B: the phone
dials out to us instead of us dialing into the phone).

Wraps `websockets` + asyncio behind a plain synchronous API, since the rest
of this project (trossen_arm driver calls, control loops) is synchronous.

    from iphone_leader_server import IPhoneLeaderServer, RobotMode, RobotState

    with IPhoneLeaderServer() as leader:
        leader.wait_for_connection()
        while True:
            state = leader.get_state()
            if state and state.sync:
                ...  # drive the arm from state.position / state.orientation

            # Call every loop tick, regardless of Sync -- this doubles as the
            # connection watchdog's heartbeat, so the phone needs to keep
            # receiving it even when the arm isn't actively being teleoperated.
            leader.send_robot_state(RobotState(
                position=..., orientation=..., gripper_position=...,
                mode=RobotMode.idle, streaming_enabled=True,
                timestamp=time.monotonic(),
            ))
"""

from __future__ import annotations

import asyncio
import dataclasses
import enum
import ipaddress
import logging
import socket
import threading
import time

import msgpack
import websockets
from zeroconf import ServiceInfo, Zeroconf

logger = logging.getLogger(__name__)

# v4 added success/fail (episode outcome labels for HIL-SERL-style data
# collection), extending the wire array from 14 to 16 elements.
MOTION_PROTOCOL_VERSION = 6

#: Elements in one motion frame. v6 widened it from 16: the phone now sends its
#: raw camera pose plus the inputs the host needs to interpret it (calibration
#: rotation, validity, and the six live gains) instead of a pose it computed
#: itself.
MOTION_FRAME_LEN = 27

# Versions the outbound (server -> phone) robot-state array independently of
# MOTION_PROTOCOL_VERSION, which versions the inbound one.
ROBOT_STATE_PROTOCOL_VERSION = 1

# Must match `iLeaderBonjourServiceType` / `iLeaderBonjourDomain` in Networking.swift.
BONJOUR_SERVICE_TYPE = "_ileader._tcp.local."
BONJOUR_DOMAIN = "local."

# Carrier-grade NAT range (RFC 6598), used internally by some VPN clients --
# e.g. NordVPN assigns its tunnel interface an address from here. mDNS is
# LAN-local and can't reach a phone through a VPN tunnel anyway, so an
# address here is never useful to advertise -- and picking one by accident
# (e.g. via the "connect out and see what source IP you get" trick) means
# advertising an address nothing on the LAN can actually reach.
_CGNAT_RANGE = ipaddress.ip_network("100.64.0.0/10")


def _route_probe_ipv4_addresses() -> set[str]:
    """Source addresses the routing table would pick to reach a few common
    private ranges. Nothing is transmitted -- connect() on a UDP socket only
    resolves the route. Probing several targets rather than one public
    address surfaces more than one interface, so this doesn't hinge on
    whichever interface currently owns the default route (on this machine
    that can be a VPN tunnel, which is what the CGNAT filter below drops)."""
    found: set[str] = set()
    for target in ("192.168.1.1", "10.0.0.1", "172.16.0.1", "8.8.8.8"):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect((target, 9))  # port 9 = discard; never actually used
            found.add(sock.getsockname()[0])
        except OSError:
            pass  # no route to that range -- just means no interface there
        finally:
            sock.close()
    return found


def _local_lan_ipv4_addresses() -> list[str]:
    """All of this host's IPv4 addresses that plausibly live on the local
    LAN (Wi-Fi/Ethernet) -- i.e. private-range, excluding loopback and VPN
    overlay ranges. Returns everything matching rather than a single best
    guess, since mDNS supports advertising multiple A records."""
    addrs: set[str] = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            addrs.add(info[4][0])
    except socket.gaierror:
        # A machine can't always resolve its own name -- macOS fails here
        # when mDNS has no usable interface to answer its .local name on,
        # e.g. right after a network change or with Wi-Fi down. Not fatal:
        # the route probe below can still find usable addresses.
        logger.debug("Could not resolve own hostname %r", socket.gethostname())

    addrs |= _route_probe_ipv4_addresses()

    result = []
    for addr in addrs:
        ip = ipaddress.ip_address(addr)
        if not ip.is_private or ip.is_loopback or ip.is_link_local:
            continue
        if ip in _CGNAT_RANGE:
            continue
        result.append(addr)
    return result


def _service_display_name() -> str:
    name = socket.gethostname()
    for suffix in (".local.", ".local"):
        if name.endswith(suffix):
            name = name[: -len(suffix)]
    return name


#: A pose/button frame older than this is treated as no frame at all.
#: Guards the half-open case: if the phone's frames stop arriving while TCP
#: still believes the connection is up, `get_state` would otherwise keep
#: handing out the last frame forever, with `sync` latched true. The arm holds
#: rather than runs away -- a frozen state produces a frozen target -- but the
#: operator has lost control with nothing saying so, and on resumption the
#: stale engagement anchor produces a jump. At 60 Hz from the phone this is
#: ~12 missed frames.
STALE_AFTER_S = 0.2


@dataclasses.dataclass(frozen=True)
class LeaderState:
    """One decoded frame from the iPhone leader.

    As of protocol v6 the pose is the phone's RAW ARKit camera pose -- a sensor
    reading, not a command. Under v5 and earlier it was the motion the phone
    had already computed: delta since the Sync press, rotated into the
    calibration basis, scaled, and converted to the robot's axes. All of that
    now happens host-side, in `transforms.leader_motion`.

    Hence `camera_position` / `camera_orientation` rather than the old
    `position` / `orientation`: the numbers mean something entirely different,
    and a rename makes every caller stop and look instead of silently
    interpreting a sensor reading as a command.
    """

    # Raw ARKit camera pose, phone's world frame.
    camera_position: tuple[float, float, float]  # (x, y, z) meters
    camera_orientation: tuple[float, float, float, float]  # (qx, qy, qz, qw)

    # "Set Robot Home" reference. ROTATION ONLY -- the translation is unused,
    # asserted by the golden harness in iphone-leader/tools/golden.
    calibration: tuple[float, float, float, float]  # (qx, qy, qz, qw)
    home_valid: bool  # False until the operator has set a reference this session

    # Live operator gains, already resolved from the phone's unified/per-axis
    # toggle, so nothing here needs to know that toggle exists.
    translation_gains: tuple[float, float, float]
    rotation_gains: tuple[float, float, float]

    sync: bool
    tool: float
    recording: bool
    discard: bool
    free_drive: bool  # continuous: gravity-compensation ("Free Drive") toggle state
    success: bool  # momentary: true for exactly one frame when "Success" is tapped
    fail: bool  # momentary: true for exactly one frame when "Fail" is tapped
    src_timestamp: float  # ARKit capture time, phone-side monotonic clock
    recv_timestamp: float  # time.monotonic() when this frame was received


class RobotMode(enum.IntEnum):
    """High-level status for the phone's display -- distinct from
    trossen_arm.Mode, which tracks joint-level control mode, not context
    (idle is true both before configure() and while just waiting for Sync)."""

    initializing = 0  # robot not yet connected/configured; a pure
    # liveness signal sent before there's any real state to report.
    idle = 1
    moving = 2
    free_drive = 3
    error = 4


@dataclasses.dataclass(frozen=True)
class RobotState:
    """One outbound frame describing the robot's current state, sent to the
    phone for its status display.

    Entirely optional. A host that never sends these is supported: the phone
    streams pose frames normally without them and shows "no data" where the
    robot status would go. Nothing on the phone's control path reads them, and
    liveness is handled by the transport (TCP keepalive phone-side, WebSocket
    ping here), so there is no rate this must be sent at."""

    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    gripper_position: float
    mode: RobotMode
    streaming_enabled: bool
    timestamp: float


class IPhoneLeaderServer:
    """Accepts a single connection from the iLeader app and exposes its most
    recent pose/button state. Runs its own asyncio event loop on a background
    thread so it can be dropped into synchronous code."""

    def __init__(self, host: str = "0.0.0.0", port: int = 50051):
        self._host = host
        self._port = port

        self._state: LeaderState | None = None
        self._state_lock = threading.Lock()
        self._connected = threading.Event()
        self._ws: websockets.ServerConnection | None = None

        self._reported_version_mismatch = False
        self._loop: asyncio.AbstractEventLoop | None = None
        self._stop_event: asyncio.Event | None = None
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()

        self._zeroconf: Zeroconf | None = None
        self._service_info: ServiceInfo | None = None

    # --- public sync API -----------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("already started")
        self._ready.clear()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout=5.0):
            raise RuntimeError("server failed to start within 5s")
        # Done from this (plain) thread rather than from inside _serve(): the
        # zeroconf sync API spins up its own event loop, which deadlocks if
        # called from a thread that's itself blocked running one (ours).
        self._register_zeroconf()

    def stop(self) -> None:
        if self._loop is None or self._thread is None:
            return
        self._unregister_zeroconf()
        self._loop.call_soon_threadsafe(self._stop_event.set)
        self._thread.join(timeout=5.0)
        self._thread = None
        self._loop = None

    def get_state(self, max_age_s: float | None = STALE_AFTER_S) -> LeaderState | None:
        """Most recently received pose/button frame, or None if there isn't a
        fresh one -- the phone hasn't connected, has disconnected, or its
        frames have stopped arriving.

        Callers driving an arm should not pass `max_age_s=None`; see
        STALE_AFTER_S for why a stale frame is more dangerous than no frame.
        """
        with self._state_lock:
            state = self._state
        if state is None or max_age_s is None:
            return state
        return state if (time.monotonic() - state.recv_timestamp) <= max_age_s else None

    @property
    def is_connected(self) -> bool:
        return self._connected.is_set()

    def wait_for_connection(self, timeout: float | None = None) -> bool:
        return self._connected.wait(timeout=timeout)

    def send_robot_state(self, state: RobotState) -> None:
        """Push one robot-state frame to the connected phone, for its status
        display. No-ops if nothing's connected, and skipping it entirely is a
        supported way to run -- see RobotState."""
        loop, ws = self._loop, self._ws
        if loop is None or ws is None:
            return
        array = [
            ROBOT_STATE_PROTOCOL_VERSION,
            *state.position,
            *state.orientation,
            state.gripper_position,
            int(state.mode),
            1.0 if state.streaming_enabled else 0.0,
            state.timestamp,
        ]
        payload = msgpack.packb(array)
        asyncio.run_coroutine_threadsafe(self._send(ws, payload), loop)

    def __enter__(self) -> IPhoneLeaderServer:
        self.start()
        return self

    def __exit__(self, *exc: object) -> None:
        self.stop()

    # --- internals -------------------------------------------------------

    def _run_loop(self) -> None:
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        self._stop_event = asyncio.Event()
        try:
            self._loop.run_until_complete(self._serve())
        finally:
            self._loop.close()

    async def _serve(self) -> None:
        assert self._stop_event is not None
        # WebSocket ping/pong is what notices a phone that vanished without
        # closing the socket. It's connection hygiene, not the safety
        # mechanism -- that's the freshness check in `get_state`, which acts an
        # order of magnitude sooner -- so keep it slack enough not to drop a
        # working link on a congested LAN. The phone answers automatically
        # (NWProtocolWebSocket.Options.autoReplyPing).
        async with websockets.serve(
            self._handle_client, self._host, self._port,
            ping_interval=5, ping_timeout=5,
        ):
            logger.info("IPhoneLeaderServer listening on %s:%d", self._host, self._port)
            self._ready.set()
            await self._stop_event.wait()

    def _register_zeroconf(self) -> None:
        """Advertise over Bonjour so the phone can discover us by name.

        Best-effort by design: discovery is a convenience, and the phone can
        always be pointed at a manual host:port. Nothing in here is allowed
        to stop the server from accepting connections.
        """
        try:
            addresses = _local_lan_ipv4_addresses()
            if not addresses:
                logger.warning(
                    "No LAN IPv4 address found; skipping Bonjour advertisement "
                    "(the phone will need the server host entered manually)"
                )
                return
            name = f"{_service_display_name()}.{BONJOUR_SERVICE_TYPE}"
            self._service_info = ServiceInfo(
                BONJOUR_SERVICE_TYPE,
                name,
                addresses=[socket.inet_aton(a) for a in addresses],
                port=self._port,
            )
            self._zeroconf = Zeroconf()
            self._zeroconf.register_service(self._service_info)
            logger.info("Advertising as Bonjour service %r at %s", name, addresses)
        except Exception as e:
            # Seen in practice: the host can't resolve its own name, or a
            # leftover process still holds this service name
            # (NonUniqueNameException). Either way, carry on unadvertised.
            logger.warning(
                "Bonjour advertisement failed (%s); the phone will need the "
                "server host entered manually", e
            )
            self._service_info = None
            if self._zeroconf is not None:
                self._zeroconf.close()
                self._zeroconf = None

    def _unregister_zeroconf(self) -> None:
        if self._zeroconf is not None and self._service_info is not None:
            self._zeroconf.unregister_service(self._service_info)
            self._zeroconf.close()
        self._zeroconf = None
        self._service_info = None

    async def _handle_client(self, ws: websockets.ServerConnection) -> None:
        logger.info("iLeader connected from %s", ws.remote_address)
        self._ws = ws
        self._reported_version_mismatch = False
        self._connected.set()
        try:
            async for message in ws:
                self._handle_message(message)
        except websockets.ConnectionClosed:
            pass
        finally:
            self._connected.clear()
            self._ws = None
            with self._state_lock:
                self._state = None
            logger.info("iLeader disconnected")

    async def _send(self, ws: websockets.ServerConnection, payload: bytes) -> None:
        try:
            await ws.send(payload)
        except websockets.ConnectionClosed:
            pass

    def _handle_message(self, message: bytes | str) -> None:
        vals = msgpack.unpackb(message)

        # Diagnostics frames are a msgpack string; motion frames are always a
        # MOTION_FRAME_LEN array (see MOTION_PROTOCOL_VERSION in Networking.swift).
        if isinstance(vals, (str, bytes)):
            text = vals.decode() if isinstance(vals, bytes) else vals
            logger.info("[iLeader] %s", text)
            return

        if len(vals) != MOTION_FRAME_LEN:
            logger.warning(
                "Unexpected message length: %d (expected %d)", len(vals), MOTION_FRAME_LEN
            )
            return

        (
            version,
            tx, ty, tz, qx, qy, qz, qw,
            hqx, hqy, hqz, hqw, home_valid,
            sync, tool, recording, discard, free_drive, success, fail,
            tsx, tsy, tsz, rsx, rsy, rsz,
            src_ts,
        ) = vals

        if int(version) != MOTION_PROTOCOL_VERSION:
            # Once per connection, not once per frame: at the phone's frame
            # rate this would bury every other line in the log.
            if not self._reported_version_mismatch:
                self._reported_version_mismatch = True
                logger.error(
                    "iLeader speaks motion protocol v%s, this server expects v%d. "
                    "Ignoring all motion frames -- update whichever side is older.",
                    int(version), MOTION_PROTOCOL_VERSION,
                )
            return

        state = LeaderState(
            camera_position=(tx, ty, tz),
            camera_orientation=(qx, qy, qz, qw),
            calibration=(hqx, hqy, hqz, hqw),
            home_valid=bool(home_valid),
            translation_gains=(tsx, tsy, tsz),
            rotation_gains=(rsx, rsy, rsz),
            sync=bool(sync),
            tool=tool,
            recording=bool(recording),
            discard=bool(discard),
            free_drive=bool(free_drive),
            success=bool(success),
            fail=bool(fail),
            src_timestamp=src_ts,
            recv_timestamp=time.monotonic(),
        )
        with self._state_lock:
            self._state = state


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    with IPhoneLeaderServer() as leader:
        print(f"Waiting for iLeader to connect on port {leader._port} ...")
        leader.wait_for_connection()
        print("Connected. Printing state at ~10Hz (Ctrl-C to stop).")
        try:
            while True:
                state = leader.get_state()
                if state is not None:
                    print(
                        f"pos={state.position} quat={state.orientation} "
                        f"sync={state.sync} tool={state.tool:.2f} "
                        f"rec={state.recording} discard={state.discard} free_drive={state.free_drive} "
                        f"success={state.success} fail={state.fail}"
                    )
                # No real arm driver in this standalone demo, so there's
                # never anything but `initializing` to report -- but it must
                # still be sent every tick, since it's now also the phone's
                # connection watchdog heartbeat.
                leader.send_robot_state(RobotState(
                    position=(0.0, 0.0, 0.0),
                    orientation=(0.0, 0.0, 0.0, 1.0),
                    gripper_position=0.0,
                    mode=RobotMode.initializing,
                    streaming_enabled=True,
                    timestamp=time.monotonic(),
                ))
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
