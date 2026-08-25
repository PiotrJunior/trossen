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

The one visible difference: the on-screen "sent pose" debug row used to show
the command the phone computed. It now shows the raw camera pose, there being
no command any more -- still the most useful thing in that row, since it goes
dead the moment tracking does.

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

**The axis conversion is the dangerous part.** *(Now resolved -- see §7a and
step 2 above. Kept here for the record.)* It is nine hand-written signed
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

## 7a. Findings from executing steps 1-2

Both turned up because the reference capture exists. Neither would have been
found by testing the Python against itself.

### A NaN could reach the arm (fixed)

The rotation extraction divides by the rotation's own magnitude, so a rotation
of exactly zero gives 0/0. The result was not caught by the guard immediately
below it, because comparisons against NaN are always false -- so a NaN
travelled all the way out as the commanded orientation, and nothing between
the phone and the arm checked.

Reaching it needs ARKit to hand over a frame whose rotation exactly equals the
one frozen at the Sync press. Hand-steadiness will not do that; a repeated
transform during relocalisation or degraded tracking will. Fixed in
`a570b4e`, in the app, independent of v6.

### The app scales rotations the long way round (NOT fixed -- decision needed)

Apple's quaternion type reports a rotation's angle in the range 0 to 360
degrees, and the conversion the app uses does not always pick the short way
round. Past roughly a half turn of wrist it reports, say, 198 degrees rather
than the equivalent -162.

Those describe the same orientation, so this is invisible -- until the gain is
applied. At a gain of 2, 198 becomes 396, which wraps back to 36 degrees;
-162 becomes -324, which does not. So beyond about half a turn of wrist, what
the arm does depends on which of two equivalent representations the conversion
happened to produce.

This was disagreeing on **104 of the 431 reference cases**. The Python port now
reproduces it deliberately, so the port is faithful.

**Worth deciding separately:** the short-way reading is the more defensible
convention, and switching to it would make large wrist rotations behave
predictably. But it changes what the arm does for real inputs, so it needs its
own hardware validation rather than riding along inside a port. Left as-is for
now.

## 8. Order of work

The app keeps working throughout; nothing is deleted until its replacement is
proven.

1. ~~**Capture reference data.**~~ **Done** (`a570b4e`), and better than
   planned: rather than instrumenting the running app and doing motions by
   hand, the math moved into `iLeader/LeaderMath.swift`, which imports nothing
   but `simd`. `tools/golden/run.sh` compiles *that file itself* into a
   command-line program and generates 431 cases covering each axis, each
   rotation including near a half turn, rotated calibrations, both gain modes,
   and 400 random poses. The fixture is therefore produced by the app's own
   code and the real compiler, and regenerating it takes seconds.

   The harness also asserts two things v6 depends on: that the calibration's
   translation is genuinely unused (so four floats is enough), and that no
   input produces a non-finite output.

2. ~~**Write the Python side.**~~ **Done** (`b25ad52`, teleoperator branch).
   All 431 cases reproduce to ~2e-5 -- the residual is the phone computing in
   32-bit where the host uses 64-bit, so the port is the more precise of the
   two. Any sign or axis error would miss by orders of magnitude, not 2e-5.

3. ~~**Change the wire format** on both sides together.~~ **Done.** 16 wire
   elements -> 27: raw camera pose, calibration rotation, a validity flag, and
   the six live gains. Host half on the teleoperator branch, app half here.

4. ~~**Delete the Swift math.**~~ **Done**, with one adjustment. The pipeline
   moved to `tools/golden/reference.swift` rather than being deleted outright:
   the app no longer ships it, but it still compiles, so the fixture pinning
   the Python port stays regenerable. A frozen table of numbers nobody can
   reproduce is a much weaker check than one anybody can. Verified that the
   fixture regenerates byte-identical after the move.

### What is left

Hardware. Nothing in v6 has driven the arm. The app builds and the host tests
pass, which between them prove the pieces are self-consistent, not that the
arm moves the way a hand does.

The single most valuable first check is a sign test: engage Sync, push the
phone along each axis in turn, and confirm the arm goes the same way. The port
is verified against 431 reference cases, so a whole-axis error is unlikely --
but that check costs a minute and rules out the class of error that matters
most.

### A sequencing consequence of one-branch-per-package *(resolved)*

Resolved by moving the host Python out of `iphone-leader/` and into the
teleoperator package, where it always belonged. `iphone-leader/` is the iOS app
now, and nothing else. The note below is kept because the reasoning is what
led to that move.

Steps 3 and 4 straddle two packages. The phone and `iphone_leader_server.py`
live here; the ported math lives in the teleoperator package on its own branch.
Once the phone stops computing poses, the only thing that can drive the arm is
the host-side port -- so `teleop_control.py` has to reach across that boundary.

So steps 3-4 cannot land cleanly while the two are separate. Either the
teleoperator package gets built out far enough to own the teleop path
end-to-end and `teleop_control.py` starts importing from it, or the branches
merge first. Worth choosing deliberately rather than discovering mid-change.

## 9. How to check this without reading Swift

Step 1 above produces a plain table of numbers: what the phone measured, and
what it decided to send. Step 2's job is to reproduce that table exactly.

So the correctness of the risky part is verifiable by **comparing two columns
of numbers**, not by reading either implementation. If the Python reproduces
the captured file, the port is right; if it doesn't, the diff shows which axis
is wrong.

Everything else in this plan is deletion, which is verified by the app still
building and still behaving as described in §2.
