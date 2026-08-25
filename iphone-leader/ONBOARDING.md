# iLeader onboarding

You don't know Swift, so this is written to get you reading this codebase productively,
not to teach Swift in general. It covers only the language features this app actually uses.

## What this app does

Turns an iPhone into a 6-DOF teleop controller. ARKit tracks the phone's pose 60x/sec;
the app runs a WebSocket server that streams that pose (plus button states) to whatever
Python/ROS process connects to it. See the main conversation history / repo notes for the
full protocol breakdown — this doc is about *reading the code*, not the wire format.

## Reading order

Read in this order. Skip the rest until you need them.

1. **`iLeader/Networking.swift`** — the WebSocket server and wire protocol. Self-contained,
   no UI. Start here.
2. **`iLeader/ControlPage.swift`** — the big one (~800 lines). UI layout + the ARKit session
   + the pose math (the "sync clutch"). This is where the actual teleop logic lives.
3. **`iLeader/iLeaderApp.swift`** — app entry point. 30 lines, just wires things up.
4. **`iLeader/SettingsPage.swift`** — settings screen (port number, scale sliders). Simple
   SwiftUI form, nothing conceptually new once you've read ControlPage.
5. **`iLeader/NetworkUtils.swift`** — 40 lines, lists active network interfaces (Wi-Fi IP etc.)
   for display in Settings. Trivial.
6. **`iLeader/ICMPPing.swift`** — raw ICMP ping implementation. **Not called from anywhere
   else in the app** (I grepped for it — dead code, probably left over from a removed
   "test connection" feature). Ignore unless you're cleaning up.
7. `iLeader.xcodeproj/` — Xcode's project config (build settings, file list). Not code you edit
   by hand. `Assets.xcassets/` is icons; `short_double_low.m4a` is the tracking-lost alert sound.

## Swift survival kit

Just enough to parse what's in these files.

**`struct` vs `class`** — `struct` is a value type (copied on assignment, e.g. `Pose` in
Networking.swift). `class` is a reference type (shared, mutated in place, e.g.
`WebSocketMotionServer`, `ARStreamManager`). Rule of thumb here: data gets a `struct`,
anything stateful/long-lived gets a `class`.

**Optionals (`?` and `!`)** — `String?` means "a String, or nil." You unwrap with:
```swift
guard let data = content else { return }     // bail out if nil
if let x = maybe { /* x is non-nil here */ }
```
`try?` on a line like `try? MessagePackDecoder().decode(...)` means "attempt this, turn
failure into nil instead of throwing."

**Closures** — `{ ... }` at the end of a function call is a trailing closure, e.g.:
```swift
listener?.stateUpdateHandler = { [weak self] state in ... }
```
This is just "assign a callback function." `[weak self]` means "don't keep `self` alive
just because this closure references it" (avoids memory leaks) — mentally you can ignore it.
`@Sendable`/`@escaping` are concurrency-safety annotations the compiler needs; ignore them too
when first reading.

**SwiftUI property wrappers** (the `@Something` prefixes in `ControlPage.swift`/`SettingsPage.swift`):
| Wrapper | Meaning |
|---|---|
| `@State` | Local UI state owned by this view (like React's `useState`) |
| `@Published` (inside a `class: ObservableObject`) | A property that auto-refreshes any UI reading it when it changes |
| `@StateObject` / `@ObservedObject` | "Watch this class's `@Published` properties for changes" — `StateObject` if this view owns/creates it, `ObservedObject` if it's handed in |
| `@Binding` | A read-write reference to someone else's `@State`, passed down to a child view |
| `@AppStorage` | Auto-persisted to `UserDefaults` (like `localStorage`) |
| `@Environment` | Reads a value from the SwiftUI environment (e.g. `scenePhase` = is the app foregrounded?) |

**`DispatchQueue` / `Task.detached`** — Swift's concurrency primitives. `queue.async { ... }`
runs a closure on a specific serial queue (used throughout `Networking.swift` so all socket
state is touched from one thread only — avoids race conditions). `Task.detached { ... }` in
`ControlPage.swift` kicks pose-math + network send off the ARKit callback thread so it
doesn't block frame delivery. You don't need to understand Swift concurrency deeply to
follow the logic — just know these are "run this elsewhere" wrappers.

**Protocol conformance** — `class ARStreamManager: NSObject, ObservableObject, ARSessionDelegate`
means this class implements three protocols (~= interfaces). `ARSessionDelegate` is why
methods like `session(_:didUpdate:)` exist — ARKit calls them automatically each frame.

## The core logic, file by file

### `Networking.swift` — `WebSocketMotionServer`

A hand-rolled WebSocket server using Apple's `Network` framework (`NWListener`/`NWConnection`),
not a third-party library. Key methods:

- `_start()` — opens a TCP listener on the configured port, with Nagle's algorithm disabled
  (`tcpOptions.noDelay = true`) because pose packets are small and latency-sensitive.
- `_handleNewConnection` — rejects a second simultaneous client (single-consumer only).
- `_send(pose:...)` — packs a 14-element `[Double]` array via MessagePack and sends it as a
  binary WebSocket frame. This is the motion protocol.
- `_handleMessage` / heartbeat watchdog — the *client* is expected to send a streaming
  on/off command periodically; if none arrives for 2s, the phone assumes the client died
  and disconnects (`_startHeartbeatWatchdog`).
- `arkitToROSPose(_:)` (top of file, not a method) — remaps ARKit's coordinate convention
  into the convention the receiving side expects, via manual axis swaps on a 4x4 matrix.

### `ControlPage.swift` — `ControlPage` (the view) + `ARStreamManager` (the logic)

Two things live in one file:

- **`ControlPage: View`** — the SwiftUI screen: connection status, "Set Robot Home" /
  "Sync" / "Reset Environment" / recording buttons, tool slider. Mostly declarative UI code
  — read it like a layout description, not imperative logic.
- **`ARStreamManager`** — an `ObservableObject` that owns the `ARSession`, the
  `WebSocketMotionServer`, and all the pose math. The one method that matters most:
  `session(_:didUpdate:)` (near the bottom) — called by ARKit every frame. It:
  1. reads `frame.camera.transform` (the phone's raw pose)
  2. if "Sync" is held, computes the pose *delta* since Sync was pressed, re-expressed
     relative to the calibrated robot-home pose, scaled by the Settings sliders
  3. hands the result to `wsServer.send(...)`

If you want to change the teleop math (scaling, axis mapping, clutch behavior), this is
the function to edit — the `Task.detached { ... }` block near the end of `didUpdate`.

## What to leave alone for now

- `ICMPPing.swift` — unused.
- `iLeader.xcodeproj/*` — generated/managed by Xcode; don't hand-edit `project.pbxproj`.
- The FPS/diagnostics bookkeeping in `ARStreamManager` (`arPeriodDeltasMs`, `flushArPeriodSummary`,
  etc.) — it's just latency instrumentation logged over the diagnostics channel, not part of
  the control logic.
