# iLeader — protocol v6 plan

High-level. Companion to `docs/lerobot_teleop_plan.md` (on
`lerobot-teleoperator-iphone`), which covers the host side in detail.

**In one sentence:** the app stops computing where the robot should go and
starts reporting what the phone is doing.

---

## 1. What the app does today, and what it will do

Today, every ARKit frame, the app runs eight steps before anything goes on the
wire:

1. how far the phone moved since Sync was pressed
2. how far it rotated since Sync was pressed
3. rotate that motion into the basis fixed by "Set Robot Home"
4. same for the translation
5. scale the translation per axis
6. scale the rotation per axis
7. assemble a pose
8. convert from ARKit's axis convention to the robot's

After v6 it runs **none** of them. It sends the raw camera pose, the
calibration reference, the current slider values, and the buttons. The host
does all eight.

Nothing about how the arm moves changes. This is purely about *where the
arithmetic happens*.

## 2. What the operator sees change

Essentially nothing. That is the intended outcome and the easiest way to check
the work.

- **Set Robot Home** — same button, same behaviour, still usable mid-session,
  still disabled while Sync is held.
- **Scale sliders** — same page, same effect. The operator can still drop the
  gain for fine work and the arm responds the same way.
- **Sync, Free Drive, Tool, episode buttons** — unchanged.
- **Connection status, reconnect, Bonjour discovery** — unchanged.

The one visible difference: the on-screen "sent pose" debug row currently shows
the command the phone computed. After v6 the phone has no command to show.
Either display the raw phone pose instead, or drop the row. Worth deciding
deliberately rather than letting it become meaningless.

## 3. What each file gets

| file | lines now | what happens |
|---|---|---|
| `ARStreamManager.swift` | 432 | ~60 lines of math deleted. Scale settings stop being *applied* and start being *reported*. The Sync-press reference is deleted — the host can see the Sync flag change and track it itself. |
| `Networking.swift` | 402 | Wire format grows from 17 to 24 values. The ARKit→robot axis conversion is deleted here and reappears in Python. |
| `ControlPage.swift` | 654 | Almost untouched. Buttons, gating and layout all stay. |
| `SettingsPage.swift` | 214 | Untouched. |

Net: the app gets smaller by roughly 80–100 lines and gains no new concepts.

## 4. What the phone keeps owning, and why

**The calibration reference stays on the phone.** It is a pose measured in the
phone's own coordinate frame, so the phone is its natural owner — and it is
sent on every frame rather than as a one-off event.

That last detail matters more than it looks. Under `lerobot-record` the host
process is created and destroyed once per recording session, while the app runs
for hours. If the host owned the calibration, every restart would lose it and
the operator would have to recalibrate. Because the phone re-sends it
continuously, a host restart costs nothing.

It also keeps the app's own UI honest: the green checkmark and the recording
button both gate on "is there a calibration", and the phone can still answer
that question without asking anyone.

**What is *not* worth persisting:** the calibration cannot be saved across app
launches, no matter where it lives. The app runs ARKit with gravity alignment,
which fixes which way is down but leaves the compass heading and the origin
arbitrary each session. A stored reference from yesterday describes a
coordinate frame that no longer exists.

## 5. What gets better

1. **The gains end up in the dataset.** Today they live in iOS settings and
   nothing else ever learns them, so a recorded episode has no record of what
   turned hand motion into arm motion. After v6 the host receives them every
   frame and can record them.
2. **One implementation of the math instead of two.** The rotation and
   quaternion helpers currently exist in both Swift and Python and have to
   agree forever.
3. **Calibration survives a host restart**, as above.

## 6. Things that must not break

Each of these is currently correct and easy to break by accident:

- **Set Robot Home stays disabled while Sync is held.** Changing the
  calibration under a live engagement changes how motion is interpreted
  mid-command and jumps the arm.
- **Telemetry stays optional.** The app must run against a host that sends no
  robot state at all. Nothing on the sending path may wait for a message to
  arrive first — that was the bug that made the app inert without telemetry.
- **Momentary buttons fire exactly once per press.** Discard / Success / Fail
  are cleared after being captured into a frame.
- **The app streams without being told to.** No host permission step.

## 7. Risks

**The axis conversion is the dangerous part.** It is nine hand-written signed
numbers, and getting one sign wrong produces an arm that moves confidently in
the wrong direction rather than one that obviously fails.

This is largely defused already. That conversion turns out to be a single
standard operation — one fixed matrix, applied one way to positions and another
way to rotations — and the equivalence was checked against the existing Swift
over 2000 random orientations with **exactly zero** difference. So the port is
one well-understood step, not nine transcriptions.

**v5 and v6 cannot interoperate.** Same message shape, different meaning. The
version number is the only thing that can catch a mismatch, and both sides
already refuse mismatched versions and say so — the host logs it once per
connection, the phone shows it on screen.

## 8. Order of work

The app keeps working throughout; nothing is deleted until its replacement is
proven.

1. **Capture reference data.** Add a temporary line to the app that writes out
   its inputs and its computed output for every frame. Run through a few
   hundred deliberate motions — each direction alone, each rotation alone, some
   combined. Save the result.
2. **Write the Python side** and check it reproduces that file.
3. **Change the wire format** on both sides together.
4. **Delete the Swift math** last.

## 9. How to check this without reading Swift

Step 1 above produces a plain table of numbers: what the phone measured, and
what it decided to send. Step 2's job is to reproduce that table exactly.

So the correctness of the risky part is verifiable by **comparing two columns
of numbers**, not by reading either implementation. If the Python reproduces
the captured file, the port is right; if it doesn't, the diff shows which axis
is wrong.

Everything else in this plan is deletion, which is verified by the app still
building and still behaving as described in §2.
