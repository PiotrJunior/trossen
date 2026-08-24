# iLeader code review — findings

Original review of the Swift app (`iLeader/`) as of `ac8fddd`.
Updated on branch `iphone-leader-optional-telemetry`.

Everything below is closed except where marked **Open**. None of it has been
run against the arm — see "Hardware validation" at the bottom.

---

## 1. The phone's pose accumulator was dead weight — fixed

`accumulatedRobotOffset` / `engagementBaseOffset` and the freeze in
`beginSyncEngagement()` composed a base that `teleop_control.py` divided
straight back out: `leader_origin` is sampled on the rising edge of Sync, so
the base cancelled exactly. ~40 lines that could not affect the arm, left over
from before re-anchoring moved host-side.

The phone now sends motion since the Sync press. `MOTION_PROTOCOL_VERSION`
went 4 → 5: the array's shape and types are unchanged, so the version is the
only thing that can catch an old app driving a new host, or a consumer reading
the pose as an absolute command. That mismatch is now logged once per
connection instead of once per frame.

## 2. `toolValue` had three defaults across four sites — fixed

Backgrounding set the slider to 0.5 but put 0.2 on the wire, so resuming
streamed 0.5 and opened the gripper with no user input. One
`toolDefault = 0.2` now feeds all four sites — the more closed of the two, so
getting this wrong again leaves the gripper shut rather than opening it.

## 3. Protocol version mismatch failed silently and invisibly — fixed

A robot-state version bump on one side produced a link that looked entirely
healthy while every pose frame was silently dropped. Now reported once per
connection, to the host's log and on screen. Frames are also accepted at
*at least* `robotStateFieldCount` values rather than exactly that many, so a
host may append fields within a version without breaking older builds.

## 4. Structural bloat — mostly fixed

- Thirteen `captured*` locals in `didUpdate` → one `FrameSnapshot`.
- The axis swizzle, previously written twice → one `AxisScale.apply`.
- `ARStreamManager` moved to its own file; ControlPage.swift 1080 → 655 lines.

**Open:** the ten `@Published` scale properties, ~55 lines of hand-rolled
UserDefaults get/set with an inconsistent idiom — `translationUnified` checks
`object(forKey:) == nil`, the scales use `v > 0 ? v : default`, which silently
turns a stored `0` into the default. Safe today only because SettingsPage
clamps to >= 0.1. Left alone deliberately: SettingsPage binds to each property
individually, so collapsing them means touching persistence for no functional
gain. Worth doing behind a property wrapper if these are extended.

## 5. Driver recovery churned the websocket — fixed

The phone's 2s heartbeat watchdog tore down and rebuilt the connection while
the arm was mid-recovery, because `teleop_control.py:reconnect()` doesn't send
robot state while retrying. Resolved by removing the application-level
watchdog entirely (see below) rather than by the originally suggested fix of
sending `mode=error` frames during recovery.

Sending those frames is still worth doing for *visibility* — the operator
currently gets no on-screen reason for the stall — but it is no longer needed
to keep the link up.

---

# Design changes made alongside

Not part of the original review; from the discussion about whether robot
telemetry should exist at all.

## Robot telemetry is now optional

**The invariant: nothing on the control path may read robot telemetry.**
A host that never sends robot-state frames is a supported configuration.

Previously it was not, and the failure was total rather than graceful:
`serverStreamingEnabled` started false and only ever flipped inside
`_handleMessage`, so with no telemetry every pose frame was dropped by the
guard in `didUpdate`. No telemetry meant no teleop at all. That gate was
vestigial anyway — all three host send sites hardcode
`streaming_enabled=True`.

Telemetry also now expires after 1s rather than leaving the last frame on
screen forever, so "stopped arriving" and "never supported" look the same to
the operator, and both look like no data rather than stale data.

## Liveness moved to the transport

The heartbeat was application-level: the phone reset a 2s watchdog on any
decoded robot-state frame. That makes liveness depend on telemetry the host
isn't obliged to send.

- Phone: TCP keepalive (~4s to notice a peer that vanished without closing
  the socket). Clean exits and crashes both close the socket and are seen
  immediately regardless.
- Host: WebSocket ping/pong, which `websockets` already ran at its 20s
  default and the phone already answered via `autoReplyPing`. Now 5s.

## Staleness guard — the actual safety fix

`recv_timestamp` was recorded on every frame and read by nothing. A phone
whose frames stopped arriving while TCP still believed the link was up kept
handing out its last frame forever, with `sync` latched true.

The arm holds rather than runs away — a frozen state produces a frozen target
— but the operator has lost control with nothing saying so, and resuming after
the gap commands a jump from a stale engagement anchor.

`get_state()` now treats frames older than `STALE_AFTER_S` (200ms) as no frame,
and `teleop_control.py` drops the engagement when that happens, so resuming
re-anchors. Same handling a driver fault already had, for the same reason.

---

# Hardware validation

**None of this has been run against the arm.** The app builds clean for the
iOS simulator; that is all that has been checked.

Ordered by how likely it is to be the thing that misbehaves:

1. **`22c252a` — motion protocol v5.** The algebra says end-to-end behaviour is
   unchanged (`inv(identity) @ target == target`), but this is the commit that
   changes what goes on the wire. Revert this first if resync jumps.
2. **`ae58e33` — staleness guard.** If 200ms is too tight for the actual
   phone-to-host frame cadence, Sync will drop out during normal operation.
   Watch for engagements ending on their own.
3. **`ae58e33` — TCP keepalive.** 2s idle / 1s interval / 2 probes is
   aggressive; a congested LAN could produce spurious reconnects.
4. **`7f47b48` — momentary button clearing.** Rewritten from three
   `if pressed { clear }` blocks to an unconditional clear after capture.
   Equivalent on the same actor, but Discard/Success/Fail should be confirmed
   to still fire exactly once per press.

Both sides must be updated together — v4 and v5 do not interoperate, by
design. The host now says so in its log rather than dropping frames quietly.
