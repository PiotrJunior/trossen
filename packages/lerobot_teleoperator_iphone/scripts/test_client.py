#!/usr/bin/env python3
"""Connect to iLeader via WebSocket and log its motion frames.

Diagnostic only -- teleop_control.py is what actually drives the arm.

STALE in one respect: the streaming on/off command below no longer does
anything. The phone used to refuse to send until told to, which meant it was
inert against a host that sent no telemetry; that gate was removed. The
command is left in because sending it is harmless and this script is also used
to check the link stays up under traffic.
"""

import asyncio
import argparse
import pathlib
import sys
import time
import msgpack
import websockets

# Imported rather than redeclared: this file previously pinned its own copy at
# 4 while the server moved to 5, so it would have rejected every frame the app
# sent and blamed the app. Duplicated protocol constants are how that happens.
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src"))
from lerobot_teleoperator_iphone.server import MOTION_PROTOCOL_VERSION  # noqa: E402

TOGGLE_INTERVAL = 10  # seconds

frame_count = 0
last_fps_time = time.monotonic()
streaming = True


async def log_messages(ws):
    global frame_count
    async for message in ws:
        vals = msgpack.unpackb(message)
        # Diagnostics frames are sent as a msgpack string; motion frames are
        # always a 16-element array.
        if isinstance(vals, (str, bytes)):
            text = vals.decode() if isinstance(vals, bytes) else vals
            print(f"[app] {text}")
            continue
        if len(vals) != 16:
            print(f"Unexpected message length: {len(vals)}")
            continue
        (version, tx, ty, tz, qx, qy, qz, qw, sync, tool, recording, discard,
         free_drive, success, fail, src_ts) = vals
        if int(version) != MOTION_PROTOCOL_VERSION:
            print(
                f"Unexpected protocol version: {version} "
                f"(expected {MOTION_PROTOCOL_VERSION})"
            )
            continue
        frame_count += 1
        print(
            f"v{int(version)}  "
            f"pos=({tx:+.3f}, {ty:+.3f}, {tz:+.3f})  "
            f"quat=({qx:+.3f}, {qy:+.3f}, {qz:+.3f}, {qw:+.3f})  "
            f"sync={int(sync)} tool={tool:+.2f} "
            f"rec={int(recording)} discard={int(discard)} free_drive={int(free_drive)} "
            f"success={int(success)} fail={int(fail)} "
            f"src_ts={src_ts:.4f}"
        )


async def report_fps():
    global frame_count, last_fps_time
    while True:
        await asyncio.sleep(1)
        now = time.monotonic()
        fps = frame_count / (now - last_fps_time)
        frame_count = 0
        last_fps_time = now
        print(f"[fps] {fps:.1f} Hz")


async def heartbeat(ws):
    """Send streaming command every 1s as application-layer heartbeat."""
    while True:
        await ws.send(msgpack.packb(1 if streaming else 0))
        await asyncio.sleep(1)


async def toggle_streaming(ws):
    global streaming
    await ws.send(msgpack.packb(1))
    print("[cmd] streaming ON")
    while True:
        await asyncio.sleep(TOGGLE_INTERVAL)
        streaming = not streaming
        await ws.send(msgpack.packb(1 if streaming else 0))
        print(f"\n[cmd] streaming {'ON' if streaming else 'OFF'}")


async def main():
    parser = argparse.ArgumentParser(description="Log iLeader data stream")
    parser.add_argument("--host", default="192.168.1.106", help="iPhone IP address")
    parser.add_argument("--port", type=int, default=50051, help="WebSocket port")
    args = parser.parse_args()

    uri = f"ws://{args.host}:{args.port}"
    print(f"Connecting to {uri} ...")

    async with websockets.connect(uri) as ws:
        print("Connected.\n")
        await asyncio.gather(log_messages(ws), toggle_streaming(ws), report_fps(), heartbeat(ws))


if __name__ == "__main__":
    asyncio.run(main())
