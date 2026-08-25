# `lerobot_teleoperator_iphone` — low-level design

Companion to `docs/lerobot_robot_plan.md` (on `lerobot-robot-wxai-cartesian`)
and `docs/ileader_v6_plan.md` (on `iphone-leader-optional-telemetry`).

Targets **motion protocol v6**, in which the phone becomes a pose sensor and
all teleop math moves to the host.

---

## 1. Scope, and where the cut falls

> **Teleoperator: phone frame → robot-relative motion.
> Processor: relative motion → absolute target.**

The boundary is not arbitrary. `Teleoperator.get_action()` receives no
observation — that is fixed by the ABC — so anything needing the robot's pose
cannot live there. Everything the phone does today (delta since press,
conjugation into the calibration basis, scaling, axis remap) needs only phone
state, so all of it fits. The single remaining step, re-anchoring onto the
arm's actual pose, is exactly the step that needs `obs`.

Consequence worth stating: **the teleoperator is fully testable with no robot
and no arm.** Feed it recorded frames, assert on the deltas.

## 2. Wire format (v6)

**27** float64 elements, msgpack array. `MOTION_PROTOCOL_VERSION = 6`,
`MOTION_FRAME_LEN = 27`. Implemented -- this is the layout, not a sketch.

| idx | field |
|-----|-------|
| 0 | `version` (6) |
| 1-3 | `tx, ty, tz` — raw ARKit camera translation |
| 4-7 | `qx, qy, qz, qw` — raw ARKit camera rotation |
| 8-11 | `hqx, hqy, hqz, hqw` — calibration reference, **rotation only** |
| 12 | `home_valid` |
| 13 | `sync` |
| 14 | `tool` (0..1) |
| 15-19 | `recording, discard, free_drive, success, fail` |
| 20-22 | `tscale_x, tscale_y, tscale_z` — resolved gains |
| 23-25 | `rscale_x, rscale_y, rscale_z` |
| 26 | `src_ts` |

Three deliberate choices:

**The calibration reference is a rotation, not a pose.** Only `rot(robotHome)`
is ever consumed today; the translation is discarded. Sending four floats
instead of seven makes that explicit rather than leaving a trap for whoever
next reads the code and assumes the position matters.

**No `set_home` event flag.** The phone sends the reference continuously, so
the host sees it change and derives the event. Continuous send is also what
makes calibration survive a host restart — under `lerobot-record` the host
process is recreated for every session, while the phone app runs for hours.

**Gains resolved phone-side.** The unified/per-axis toggle is a UI mode; the
host receives three numbers per channel and never learns the mode exists.

## 3. Package layout

```
packages/lerobot_teleoperator_iphone/
  pyproject.toml                    # dist name == module name (plugin discovery)
  src/lerobot_teleoperator_iphone/
    __init__.py                     # imports config + class -> registration
    config_iphone.py
    iphone.py                       # IPhoneTeleoperator
    server.py                       # moved from iphone-leader/
    transforms.py                   # ARKit -> ROS, rotvec helpers
    processor.py                    # ReanchorStep
    record.py                       # custom entry point
  tests/
    test_transforms.py              # golden vectors -- see §11
    test_server_frame.py            # v6 frame decoding
    test_teleoperator.py            # fed synthetic frames, no hardware
```

Status: `server.py`, `transforms.py`, `test_transforms.py` and
`test_server_frame.py` exist and pass (445 tests). `config_iphone.py`,
`iphone.py`, `processor.py` and `record.py` are still design.

`pyproject.toml` mirrors the robot package: setuptools, `where = ["src"]`,
`requires-python = ">=3.12,<3.13"`.

## 4. `transforms.py` — and the finding that de-risks it

This is the module where a sign error would hide, so it gets treated
accordingly.

### 4.1 The axis remap is a conjugation

`arkitToROSPose` in `Networking.swift` writes nine signed matrix entries by
hand. It is exactly conjugation by one constant matrix:

```python
# ARKit -> ROS.  (x, y, z) -> (-z, -x, y)
P = np.array([[0, 0, -1],
              [-1, 0, 0],
              [0, 1, 0]], dtype=float)

translation = P @ v
rotation    = P @ M @ P.T          # operator, so conjugation not rotation
```

Verified against a literal transcription of the Swift over 2000 random
rotations: **max absolute difference 0.0** — bit-identical, not merely close.
`det(P) = 1` and `P Pᵀ = I`, so it is a proper rotation as required.

This matters a lot for the port. Instead of transcribing nine signed entries
into Python — nine chances to flip a sign, each producing an arm that moves
confidently in the wrong direction — the port is one matrix used two ways. The
`P @ v` / `P @ M @ P.T` distinction (vector vs. operator) is the only thing to
get right, and it is a distinction that has a name and a test.

Keep the literal transcription in the test file as the reference
implementation. It is the thing the constant is checked against.

### 4.2 Function list

As implemented:

```python
P: np.ndarray                    # the constant above
quat_to_matrix(qx, qy, qz, qw) -> 3x3
matrix_to_quat(R) -> (4,)        # (x, y, z, w); matches simd's branch selection
simd_axis_angle(R) -> (3,)       # bug-compatible with the phone; range [0, 2pi)
matrix_to_rotvec(R) -> (3,)      # canonical, range [0, pi]
rotvec_to_matrix(v) -> 3x3
scale_axes(v, gains) -> (3,)
leader_motion(...) -> (translation, rotvec)
```

The separate `arkit_to_ros_*` helpers were not worth their names: `P @ v` and
`P @ R @ P.T` read more clearly inline, at the one place each is used.

**Why there are two rotation extractors** is the important entry. simd's
`.angle` is `2*acos(w)` and `simd_quatf(matrix)` does not canonicalise to
w >= 0, so past roughly a half turn the phone reads a rotation the LONG way
round. Identical orientations, until a gain is applied — see §11.1.

`matrix_to_rotvec` and `rotvec_to_matrix` duplicate `kinematics.py` in the
robot package. Deliberate: a leader plugin must not depend on a specific
follower plugin. Forty lines of numpy is a smaller cost than that coupling, or
than a third package with its own release cycle.

### 4.3 The per-axis gain permutation

The Swift applies gains named for output axes to a vector still in the
calibration basis:

```swift
SIMD3(v.x * scaleY, v.y * scaleZ, v.z * scaleX)
```

That permutation is not a typo — it is the `P` mapping expressed in index form
(ROS x ↔ ARKit z, ROS y ↔ ARKit x, ROS z ↔ ARKit y).

The plan here was to port it as "remap first, then multiply component-wise",
which reads better. **That was not done**: the two orderings are not
interchangeable once the rotation branch of §11.1 is in play, and the fixture
is the authority. The Swift's form is kept verbatim, with the reasoning in the
docstring.

## 5. `server.py`

Moved from `iphone-leader/iphone_leader_server.py`, not copied — two copies of
a wire format is how the tool-default bug happened. `teleop_control.py` imports
from the installed plugin afterwards.

**Done.** Moved, and on v6: unpacks 27 elements, `LeaderState` carries the
calibration quaternion, `home_valid` and the six gains, and
`MOTION_PROTOCOL_VERSION` is 6. Arrived with the freshness guard
(`STALE_AFTER_S = 0.2`) and WebSocket ping keepalive already in place.

`position`/`orientation` became `camera_position`/`camera_orientation`. The
numbers mean something entirely different under v6 — a sensor reading rather
than a command — and a rename makes every caller stop and look.

## 6. `config_iphone.py`

```python
@TeleoperatorConfig.register_subclass("iphone")
@dataclass
class IPhoneTeleopConfig(TeleoperatorConfig):
    host: str = "0.0.0.0"
    port: int = 50051
    connect_timeout_s: float = 10.0
    stale_after_s: float = 0.2
    gripper_range_m: tuple[float, float] = (0.0, 0.04)
```

No gains — they arrive per frame. `gripper_range_m` *is* here: "full slider
travel = this much opening" is a teleop-side choice about the operator's
control, not a property of the arm.

## 7. `iphone.py`

### 7.1 Action features

```
delta.x  delta.y  delta.z  delta.rx  delta.ry  delta.rz  gripper.pos  sync
```

Matches `WXAICartesian.action_features` under `action_space="delta"` exactly,
which is what makes Mode A (§8) work with no glue at all.

`gripper.pos` is emitted in **metres**, mapped from the slider via
`gripper_range_m`. Emitting normalised units would be cleaner in the abstract,
but it would not match the robot's feature space, and matching is the entire
point of the delta keys.

### 7.2 `get_action()`

Per frame, in order:

1. `state = server.get_state()` — already freshness-guarded
2. no fresh state, or `not home_valid` → return zeros with `sync=0.0`
   (never the last value: a repeated stale frame is a command)
3. track the `sync` rising edge; on the edge, freeze the phone pose as
   `leader_origin`
4. `dp = t_now - t_origin`; `dR = R_now @ R_origin.T`
5. conjugate into the calibration basis: `R_rel = R_h.T @ dR @ R_h`,
   `p_rel = R_h.T @ dp`
6. remap to ROS: `P @ p_rel`, `P @ R_rel @ P.T`
7. apply per-axis gains (§4.3)
8. `matrix_to_rotvec` → `delta.r*`
9. gripper from `tool`

Must not block — it runs in the hot loop at fps. The `get_state()` read is
lock-protected and returns immediately.

### 7.3 Lifecycle

| method | behaviour |
|---|---|
| `connect()` | bind, advertise Bonjour, wait for phone; timeout → `DeviceNotConnectedError` |
| `is_connected` | server running **and** a phone attached — not freshness |
| `calibrate()` | documented no-op |
| `is_calibrated` | `True` |
| `configure()` | no-op |
| `send_feedback()` | implemented but never called (hardcoded to `unitree_g1` upstream) |
| `disconnect()` | stop server, unregister Bonjour, join thread |

`calibrate()` is a no-op on purpose, and the docstring should say why:
`worldAlignment = .gravity` leaves ARKit's yaw and origin arbitrary per
session, so there is nothing persistable to calibrate. The realign is an
operator input that happens many times a session, not a device ceremony.

`connect()` blocking up to ~2s is expected — the phone's reconnect timer is
what closes the loop, and the host is the short-lived side.

## 8. The two modes

**Mode A — stock `lerobot-record`.** `--robot.action_space=delta`. The
teleoperator's features and the robot's features are identical, identity
processors pass frames straight through, the robot re-anchors in
`send_action`. Nothing custom. Dataset records deltas.

**Mode B — `record.py`.** `--robot.action_space=absolute`.
`ReanchorStep` converts deltas to absolute before the frame is recorded *and*
before it reaches the robot. Dataset records absolute targets.

**The teleoperator does not know which mode it is in, and does not need to.**
It emits deltas either way. `robot.action_space` is the single switch, and it
governs both what the robot consumes and the dataset schema.

That is more load-bearing than it looks, because `teleop.action_features` is
**never read** by `lerobot-record` or `lerobot-teleoperate` -- both derive
everything from `robot.action_features`. The teleoperator's declared features
are documentation. The enforced contract is the missing-keys check in the
robot's `send_action`.

Which is why the key names are disjoint: that check is the only thing standing
between a mismatched pairing and motion silently read as coordinates. It raises
on the first frame in both directions.

## 9. `processor.py`

```python
class ReanchorStep(RobotActionProcessorStep):
    def action(self, action: RobotAction) -> RobotAction:
        obs = self.transition[TransitionKey.OBSERVATION]
```

`RobotActionProcessorStep` sets `_current_transition` before calling `action()`,
so `self.transition` is how the observation arrives. Only two methods are
abstract on `ProcessorStep`: `__call__` (provided by the base) and
`transform_features`.

Responsibilities, in order:

1. rising edge of `sync` → snapshot the robot's `ee.*` from `obs` as the origin
2. `sync == 0` → release, so resuming re-anchors
3. compose origin ∘ delta → absolute target (`EngagementAnchor`, imported from
   the robot package — same arithmetic, one implementation)
4. **clamp to the workspace box here**
5. `transform_features`: **identity** -- see below

`transform_features` returning features unchanged is not an oversight. The
dataset schema is seeded from the ROBOT, not the teleoperator:

```python
initial_features=create_initial_features(
    action=robot.action_features
),  # TODO(steven, pepijn): in future this should be come from teleop or policy
```

So in Mode B the initial features are already `ee.*` -- renaming `delta.*` to
`ee.*` would transform keys that were never present. `build_dataset_frame`
iterates the schema and pulls from the values, so the extra `sync` key this
step passes through is simply ignored; the requirement runs one way only, that
the schema be a subset of what the step outputs.

Step 4 is not optional. `robot_action_processor`'s output is not recorded and
`send_action`'s return value is discarded, so clamping anywhere else records
targets the arm never reached — a policy trained on that learns to command
through the wall.

Note this imports `EngagementAnchor` from `lerobot_robot_wxai_cartesian`, which
is the one place the leader does depend on the follower. Acceptable because it
is only the *processor* — a Mode B convenience — not the teleoperator itself.
If that coupling ever bites, copy the forty lines.

## 10. `record.py`

```python
@parser.wrap()
def main(cfg: RecordConfig):
    register_third_party_plugins()      # not automatic on import
    record(cfg, teleop_action_processor=build_pipeline(cfg))
```

`RecordConfig` is untouched, so every existing CLI flag still works. `cfg` is
in scope, so the workspace box comes from `cfg.robot.safety` — no coupling
between the two plugins at configuration time.

Requires lerobot **≥ 0.6.0**: in 0.5.1 `record()` takes no processor arguments
and builds them internally. `record_loop()` accepts them in both, as a fallback.

## 11. Validation plan

### 11.1 Golden vectors — do this first

**Property tests cannot catch the failure that matters here.** Round-trip and
orthogonality tests pass perfectly under a consistently-wrong axis
permutation; they check that the port is self-consistent, not that it agrees
with the Swift.

So, before deleting any Swift:

1. add a temporary diagnostics line dumping
   `(raw transform, home quat, gains) → (sent pose)` as CSV
2. run the app through a few hundred real motions: each axis alone, each
   rotation alone, combined, and some near a half-turn
3. freeze as a test fixture
4. the Python port must reproduce it to float tolerance

Roughly an hour, and it converts "port the subtlest code in the project" into
a checkable step.

### 11.2 Other tests

- `P` against the literal Swift transcription (already done: max diff 0.0)
- rotvec round-trips, using `geodesic_angle` rather than component comparison
  — see the `ROTATION_ATOL_RAD` note in the robot package's test suite
- teleoperator fed synthetic `LeaderState` sequences: rising edge anchors,
  stale frame yields `sync=0`, released engagement re-anchors
- Mode A/B feature-set agreement, asserted against the robot's
  `action_features` so the two cannot drift

### 11.3 Sequencing

Golden capture → Python port verified against it → app deletions **last**. The
phone stays working until the port is proven, so there is never a moment where
both sides are unverified.

## 12. Open items

- **Free Drive.** Exclude from the record path: backdriving mid-episode
  records frames where the action did not cause the observation. It is
  genuinely wanted during the *reset* phase between episodes, but the
  teleoperator cannot tell which phase it is in.
- **Episode buttons.** `events` is created inside `record()` and is not
  injectable, so Recording/Discard/Success/Fail have no supported path.
  Monkeypatching `init_keyboard_listener` in `record.py` is ~10 lines. Defer;
  use the keyboard first.
- **`send_feedback` upstream.** Worth a PR to drop the `unitree_g1` guard on
  its own merits, but off the critical path.
- **lerobot not yet in `uv.lock`.** Nothing here has been run against a real
  install; the 0.6 signature is from reading GitHub, the 0.5.1 in the uv cache
  differs. Sync before implementing.
