# LLD: `lerobot_robot_wxai_cartesian`

A LeRobot robot plugin for the WidowX AI arm driven in **Cartesian** space
(`set_cartesian_positions`, IK in firmware), with a selectable 3-DOF / 6-DOF
action space and an optionally-disabled gripper.

Status: design only. Nothing implemented.

---

## 1. Package layout

Distribution name must equal the module name and start with `lerobot_robot_`
(LeRobot does `importlib.import_module(dist.metadata["Name"])`). Underscores,
not hyphens.

    lerobot_robot_wxai_cartesian/
    |-- pyproject.toml
    |-- README.md
    |-- LICENSE
    `-- src/
        `-- lerobot_robot_wxai_cartesian/
            |-- __init__.py                  # re-exports BOTH classes (fires the decorator)
            |-- config_wxai_cartesian.py     # WXAICartesianConfig
            |-- wxai_cartesian.py            # WXAICartesian
            |-- kinematics.py                # pure math, no driver import -> unit-testable
            `-- driver_session.py            # connect / speed cap / error recovery

Class naming is load-bearing: device class == config class minus the `Config`
suffix (`WXAICartesianConfig` -> `WXAICartesian`).

`__init__.py`:

```python
from .config_wxai_cartesian import WXAICartesianConfig
from .wxai_cartesian import WXAICartesian

__all__ = ["WXAICartesianConfig", "WXAICartesian"]
```

`pyproject.toml`:

```toml
[build-system]
requires = ["setuptools>=68", "wheel"]
build-backend = "setuptools.build_meta"

[project]
name = "lerobot_robot_wxai_cartesian"
version = "0.1.0"
requires-python = ">=3.12,<3.13"        # matches Trossen's plugin pin
dependencies = ["lerobot[core-scripts]>=0.6.0", "trossen_arm>=1.9.0", "numpy"]

[tool.setuptools.packages.find]
where = ["src"]
include = ["lerobot_robot_wxai_cartesian"]
```

---

## 2. Config

### 2.1 `max` vs `tolerance`

Two different jobs. This is the single most important thing to get right.

| | Applies to | Effect |
|---|---|---|
| **`*_max` / `*_min`** | the command **you send** | silently **clipped** into range |
| **`*_tolerance`** | the value the **motor reports back** | **error + idle** if outside `max + tolerance` |

    # command path -- silent
    position = clip(position, position_min, position_max)
    velocity = clip(velocity, velocity_max)
    effort   = clip(effort,   effort_max)

    # feedback path -- fatal
    trip if feedback position >  position_max + position_tolerance
    trip if feedback position <  position_min - position_tolerance
    trip if feedback velocity >  velocity_max + velocity_tolerance
    trip if feedback effort   >  effort_max   + effort_tolerance

`max` shapes behaviour. `tolerance` decides how twitchy the alarm is.
**They are always read as a pair** -- see 2.4.

### 2.2 Factory defaults (WidowX AI v0)

Verbatim from `default_configurations_wxai_v0.yaml`. These are the config
defaults: the plugin writes absolute values, it never scales whatever it
reads back.

| Joint | pos_min | pos_max | pos_tol | vel_max | vel_tol | eff_max | eff_tol |
|---|---|---|---|---|---|---|---|
| 0 | -3.1416 | 3.1416 | 0.20 | 6.2832 | **0** | 27 | 5.4 |
| 1 | 0 | 3.1416 | 0.20 | 6.2832 | **0** | 27 | 5.4 |
| 2 | 0 | 2.3562 | 0.20 | 6.2832 | **0** | 27 | 5.4 |
| 3 | -1.5708 | 1.5708 | 0.40 | 9.4248 | **0** | 7 | 1.4 |
| 4 | -1.5708 | 1.5708 | 0.40 | 9.4248 | **0** | 7 | 1.4 |
| 5 | -3.1416 | 3.1416 | 0.40 | 9.4248 | **0** | 7 | 1.4 |
| gripper | 0 | 0.04 | 0.004 | 0.25 | **0** | 100 | 300 |

rad / rad·s⁻¹ / N·m, gripper in m / m·s⁻¹ / N.
`algorithm_parameter.singularity_threshold: 0.01`.

Effort values are **nominal**; the controller applies
`effort_max_actual = effort_max_nominal / effort_correction`, and
`effort_correction` is per-arm calibration (range 0.2-5.0). So a written 27
is not exactly 27 N·m on your unit.

### 2.3 The config

```python
@dataclass
class JointLimit:
    position_min: float
    position_max: float
    position_tolerance: float
    velocity_max: float
    velocity_tolerance: float
    effort_max: float
    effort_tolerance: float


# Verbatim factory table; see 2.2. A module-level CONSTANT -- never mutated,
# never read back from the arm. This is what the scales below multiply.
WXAI_V0_FACTORY_JOINT_LIMITS: list[JointLimit] = [
    JointLimit(-3.1415927, 3.1415927, 0.2,   6.2831855, 0.0, 27.0,  5.4),
    JointLimit( 0.0,       3.1415927, 0.2,   6.2831855, 0.0, 27.0,  5.4),
    JointLimit( 0.0,       2.3561945, 0.2,   6.2831855, 0.0, 27.0,  5.4),
    JointLimit(-1.5707964, 1.5707964, 0.4,   9.4247780, 0.0,  7.0,  1.4),
    JointLimit(-1.5707964, 1.5707964, 0.4,   9.4247780, 0.0,  7.0,  1.4),
    JointLimit(-3.1415927, 3.1415927, 0.4,   9.4247780, 0.0,  7.0,  1.4),
    JointLimit( 0.0,       0.04,      0.004, 0.25,      0.0, 100.0, 300.0),
]


@dataclass
class SafetyConfig:
    """Everything here is enforced in SOFTWARE by this plugin.

    The plugin deliberately writes NO controller configuration: joint limits,
    tolerances and singularity_threshold are left at their factory values
    (2.2), which reset on every power-cycle and are therefore always
    self-consistent. See 2.3.1 for the knobs that were considered and deferred.
    """

    # END-EFFECTOR (tool-frame) speeds in the base frame, NOT joint speeds --
    # see 2.6. max_ee_angular_speed_rad_s is the magnitude |omega| about the
    # instantaneous rotation axis, not a per-axis budget. 1.5 rad/s ~ 86 deg/s,
    # so a 90 deg wrist reorientation takes ~1.05 s.
    max_ee_linear_speed_m_s: float = 0.25
    max_ee_angular_speed_rad_s: float = 1.5

    # Axis-aligned box in the ROBOT BASE frame, metres, applied to the TOOL
    # ORIGIN only. None on either bound disables the check. See 2.7.
    workspace_min_m: tuple[float, float, float] | None = None
    workspace_max_m: tuple[float, float, float] | None = None


@RobotConfig.register_subclass("wxai_cartesian")
@dataclass
class WXAICartesianConfig(RobotConfig):
    ip_address: str

    dof: int = 6
    fixed_orientation_rotvec: tuple[float, float, float] = (0.0, 0.0, 0.0)
    gripper_enabled: bool = True
    gripper_fixed_position_m: float = 0.0

    safety: SafetyConfig = field(default_factory=SafetyConfig)

    # InterpolationSpace for set_cartesian_positions. "cartesian" makes the
    # tool follow a straight line and an orientation geodesic, which is what
    # the EE speed pacing in 2.5 assumes. "joint" interpolates in joint space
    # instead: smoother through singularities, but the tool traces a curved
    # path and its instantaneous speed can exceed the configured ceiling.
    interpolation_space: Literal["cartesian", "joint"] = "cartesian"

    loop_rate: int = 30
    home_joints: list[float] = field(
        default_factory=lambda: [0.0, pi / 2, pi / 2, 0.0, 0.0, 0.0, 0.0]
    )
    home_goal_time_s: float = 2.0
    cameras: dict[str, CameraConfig] = field(default_factory=dict)
```

CLI:

```
--robot.interpolation_space=joint
--robot.safety.max_ee_linear_speed_m_s=0.1
--robot.safety.workspace_min_m='[0.15, -0.35, 0.02]'
--robot.safety.workspace_max_m='[0.55,  0.35, 0.45]'
```

**The plugin writes no controller configuration at all.** `connect()` calls
`driver.configure()` and leaves every joint limit, tolerance and algorithm
parameter at its factory value. That is the simplest possible contract: the
arm always runs the table in 2.2, those values reset on power-cycle, and there
is no way for one run to leave state that changes the next one's behaviour.

Worth recording why, since an earlier draft did the opposite: it scaled
whatever `get_joint_limits()` returned. Because limits survive
`driver.configure()` and reset only on controller power-cycle, running twice
in one power cycle compounded the scale (0.4 -> 0.16 -> 0.064) silently, and
the arm simply got mysteriously sluggish. If scaling is ever reinstated
(2.3.1), scale the `WXAI_V0_FACTORY_JOINT_LIMITS` constant -- never live state.

### 2.3.1 Deferred -- candidates for later

Not implemented. Listed so each is a decision on record rather than an
oversight, with enough reasoning to pick it up later.

**`velocity_max_scale` / `effort_max_scale` (+ `*_tolerance_frac`)**
Multiply the `WXAI_V0_FACTORY_JOINT_LIMITS` constant to lower the
controller-side ceilings, with tolerances derived as a fraction of the scaled
max. Deferred because EE speed pacing (2.5) already governs how fast the arm
moves, and a scaled `velocity_max` is only a tripwire -- one that must be
paired with a raised tolerance or it becomes a hair trigger (2.4). Add it when
a hard controller-side ceiling is wanted independent of host software, e.g.
before running an untrusted policy. **If added: scale the constant, never the
readback, and never ship a reduced max with a zero tolerance.**

**`max_relative_target_m` / `max_relative_target_rad`**
Clamp on per-command displacement -- how far one action may move the arm from
where it is now. Distinct from both other limits: the workspace box bounds
*where* the tool may be, the speed caps bound *how fast* it gets there, and
neither stops a large jump *within* the box. Note the speed cap does not
reject a big move, it stretches the time: a bogus 0.65 m target at 0.25 m/s
just becomes a 2.6 s trajectory to the wrong place.

Would catch: corrupted or wild actions (units bugs, bad decodes, an
undertrained policy at eval time); teleop discontinuities such as ARKit
relocalising or a re-anchoring bug -- the 0.651 m jump measured on this arm is
exactly this; and loop stalls, where a tick late by 500 ms arrives as one
large delta. It is also an independent speed ceiling
(`max_relative_target_m * loop_rate`) that holds even if the `goal_time` logic
is wrong.

**If added:** set it well above normal motion. It *truncates* the target, so
the arm lags and rubber-bands rather than slowing smoothly; set too tight it
becomes a stealth speed limit, and because `send_action` records post-clamp
values (2.7) the dataset would then contain that truncated, laggy behaviour
for a policy to imitate. It is a backstop, not a throttle.

Note Trossen's own equivalent is per **joint** (their actions are joint
positions); ours would be on the **EE pose**. An EE clamp does not bound joint
motion, so near a singularity a small EE delta can still be a large joint move
(2.6). Their defaults are also not uniform: `WidowXAIFollowerConfig` ships
`max_relative_target = 5.0` while `BiWidowXAIFollowerRobotConfig` ships
`None`, so "enabled by default" is only half true -- and 5.0 rad of joint
travel per step is a very loose bound in any case.

**`singularity_threshold`** -- stays at factory `0.01`. The guard still runs;
it is just not tunable from here.

**`num_trajectory_check_samples`** -- driver default `0`, i.e. **no pre-flight
feasibility check**. Infeasible trajectories fail partway through instead of
being rejected up front. Accepted risk; revisit if mid-move faults appear.

**`joint_overrides`** -- a one-off tweak such as widening the gripper's
`position_min` after calibration drift has no config path.
`examples/gripper_limits.py` covers it out-of-band. If it recurs, add a single
`gripper_position_min_m: float | None` rather than a nested dict.

### 2.3.2 `__post_init__` validation

| Check | Action |
|---|---|
| `dof not in (3, 6)` | raise `ValueError` |
| `dof == 6` and `fixed_orientation_rotvec != (0,0,0)` | log WARNING: ignored in 6-DOF |
| `gripper_enabled` and `gripper_fixed_position_m != 0.0` | log WARNING: ignored when enabled |
| `norm(fixed_orientation_rotvec) > pi` | log WARNING: non-canonical rotvec, still valid |
| exactly one of `workspace_min_m` / `workspace_max_m` set | raise `ValueError` -- ambiguous |
| any `workspace_min_m[i] >= workspace_max_m[i]` | raise `ValueError` |
| `safety.max_ee_linear_speed_m_s <= 0` or `max_ee_angular_speed_rad_s <= 0` | raise `ValueError` |
| `interpolation_space` not in `{"cartesian", "joint"}` | raise `ValueError` |
| `interpolation_space == "joint"` | WARN: EE speed caps become approximate (2.6) |
| `len(home_joints) != 7` | raise `ValueError` |

Range-checking `gripper_fixed_position_m` needs `get_joint_limits()`, so it
happens in `connect()`, not here.

---

### 2.4 Why factory ships `velocity_tolerance = 0` but `position_tolerance = 0.2`

The pairing only makes sense when you read `max` and `tolerance` together.

**Velocity: huge max, zero tolerance.** `velocity_max` is 6.28 rad/s -- a full
revolution per second, far beyond anything teleop produces. Normal motion is
nowhere near it, so a zero tolerance never fires in practice. It is a
tripwire for genuinely wild behaviour, and it wants to be exact.

**Position: tight max, generous tolerance.** `position_min/max` is the real
mechanical travel, and the arm operates *right up against* it. The tolerance
is not slack for tracking error -- it only applies past the ends of travel.
A joint overshooting its limit by a few degrees while decelerating is normal
and harmless, so 0.2 rad (~11.5 deg) of grace avoids nuisance trips at the
extremes.

**Effort: 20% tolerance.** Effort spikes transiently on every start, stop, and
contact. 5.4 of 27 absorbs the spikes while still catching a sustained stall.

So the rule is not "position strict, others loose." It is:

> A tolerance of zero is only safe when the `max` has generous headroom.
> Shrink a `max` and you must open its `tolerance` by the same logic.

**This is exactly the bug already hit on this arm.** Scaling `velocity_max`
to 20% gave 1.2566 rad/s, but `velocity_tolerance` stayed at the factory 0 --
so a routine move overshooting by 0.0010 rad/s (0.08%) tripped it:

    Joint 2 velocity limit exceeded: expected in range [-1.256637, 1.256637],
    motor reported 1.257631

An earlier draft of this plan defaulted a `velocity_max_scale` to 0.4, which
would have walked straight back into it. Hence the current design: the plugin
writes no joint limits at all, so the factory max/tolerance pairing stays
intact by construction. If scaling is reinstated (2.3.1), the tolerance must
be reopened alongside the max.

### 2.5 How to actually slow the arm down

Lowering `velocity_max` is the wrong tool, and this is worth being blunt
about: **limits are a fence, not a throttle.** They clip and they trip; they
do not produce smooth, slower motion.

The throttle is **`goal_time`**. `set_cartesian_positions(..., goal_time=t)`
tells the controller how long the move should take, and it plans the
trajectory to fit. `_goal_time_for()` sets `t` from the distance and the
Cartesian speed ceiling:

    t = max(linear_distance  / max_ee_linear_speed_m_s,
            angular_distance / max_ee_angular_speed_rad_s,
            1 / loop_rate)

Move the phone fast and the per-tick distance grows, so `t` grows, so the arm
still travels at `max_ee_linear_speed_m_s`. It never approaches `velocity_max`,
which is why that can stay at its factory value as a backstop.

**So: to slow the arm, lower `safety.max_ee_linear_speed_m_s` and
`max_ee_angular_speed_rad_s`.** Those are the speed control. Everything else is
a guard rail.

Three caveats:

- **Slower means laggier.** With streaming teleop at `loop_rate`, each command
  supersedes the last before it completes, so a low ceiling shows up as the
  arm trailing the phone. Same tradeoff as Trossen's
  `min_time_to_move_multiplier`.
- **Cartesian speed is not joint speed.** Near a singularity a modest EE
  velocity demands enormous joint velocity, so `velocity_max` can still trip
  even with a low Cartesian cap. That is what `singularity_threshold` guards.
- **A per-command displacement clamp would be a separate, harder bound** --
  it truncates the target rather than stretching the time, so the arm lags in
  steps instead of slowing smoothly. Deferred; see 2.3.1.

### 2.6 EE speed is not joint speed

`_goal_time_for` paces the **tool frame**, because that is the only thing it
can see: `get_cartesian_positions()` returns the tool pose in the base frame,
so `goal[3:]` and `current[3:]` are EE orientations and their geodesic
distance is an EE rotation.

The two speed domains are related by the Jacobian:

    v_ee    = J_v(q) . qdot          linear
    omega_ee = J_omega(q) . qdot     angular

`J` depends on configuration `q`, so there is **no fixed conversion**. The
same 1.5 rad/s of EE rotation costs modest joint velocity in a well-
conditioned pose and unbounded joint velocity near a singularity -- that is
what a singularity *is*: `J` loses rank, so finite EE motion demands infinite
joint motion.

Consequences:

- Capping EE speed does **not** cap joint speed. `velocity_max` can still trip
  even at a low `max_ee_angular_speed_rad_s`.
- Wrist singularities are the usual culprit (joints 3/5 aligned), and a 3-DOF
  config that pins orientation can sit in one for a whole episode.
- The controller's `singularity_threshold` is the guard: it errors when
  `min|pivot|/max|pivot|` of the Jacobian QR drops below the threshold,
  before joint velocities blow up. We do not configure it (2.3.1), so it runs
  at the factory `0.01`.
- We also leave `num_trajectory_check_samples` at the driver default `0`, so
  there is no pre-flight feasibility check: an infeasible trajectory fails
  partway through rather than being rejected up front.
- `interpolation_space="joint"` is the escape hatch if a particular task keeps
  running into wrist singularities -- at the cost of the EE-speed guarantee
  below.

Also note `max(...)` in `_goal_time_for` treats the two ceilings
**independently** rather than as a combined screw/twist norm: whichever is
more demanding sets the time. A pure translation is paced only by the linear
cap, a pure rotation only by the angular one. This is deliberate and matches
how the two are perceived during teleop.

One assumption to preserve: this reasoning holds only for
`interpolation_space="cartesian"` (the default), where the EE follows a
straight line and an orientation geodesic, so its speed really is
`distance / goal_time`. Under `"joint"` the EE traces a curved path and its
instantaneous speed can exceed the configured ceiling even though the
endpoints are correct -- the speed caps degrade from a guarantee to a
rough pacing heuristic. Log a warning at connect when the non-default is
selected.


### 2.7 Workspace bounding box

The controller has no concept of a workspace box, so this is **purely
software** -- it lives in `send_action()` and protects nothing if the arm is
moved by any other path (Free Drive, another process, a direct driver call).

**Shape.** Axis-aligned, **absolute robot base frame**, metres, applied to the
**tool origin only**. `None` on either bound disables it.

Absolute rather than relative to the zero pose, for two reasons: a box guards
a physical table or wall, which are fixed in the world, so the bound belongs
in the frame bolted to the world; and it is then invariant to end-effector
changes, whereas a zero-relative box would silently move whenever
`t_flange_tool` did. Since the bounds need nothing from the arm, they resolve
at construction rather than at connect.

For orientation when choosing values: at `ZERO_JOINTS` the tool sits at about
`[0.518, 0.0, 0.428]` m, with base +z up, +x forward, +y left.

**Clamp, do not reject.** Clamping the target keeps teleop usable -- the arm
slides along the invisible wall and stays responsive. Raising instead would
kill the episode on a fingertip overshoot. Clamp, and log at DEBUG (per-tick
WARN would flood).

**Record the clamped value.** `send_action` returns the action it actually
commanded, and that is what should be reported; the dataset must contain what
the arm was told, not what the phone wanted. Otherwise a policy trains on
targets that were never executed.

**Ordering matters** -- box first, then rate limit, then timing:

    1. box clamp        absolute constraint: where the tool may be
    2. relative clamp   rate constraint: how far it may move this tick
    3. _goal_time_for   timing, computed from the FINAL target

Box before relative so the rate limiter paces the real move. Timing last so
`goal_time` reflects the distance actually being travelled -- computing it
from the unclamped target would ask for a move shorter than planned and
overspeed the tail of it.

**Caveats to state plainly:**

- It bounds the **tool origin, not the arm**. The elbow can swing well
  outside the box. This is not a safety cage.
- With `dof=3` and a pinned orientation, a clamped `xyz` may still be
  unreachable at that orientation; the box does not imply reachability.
- The tool frame includes `t_flange_tool`, so the box is measured to the
  configured tool point, not the flange.
- The **home** pose may fall outside the box. Validate at connect and raise
  with both poses in the message, rather than clamping the homing move.
- The **zero** pose may also fall outside it. That one warns rather than
  raises: the arm has to pass through zero to reach a known configuration.
  But the moves to and from zero are joint-space and do NOT consult the box,
  so the tool does leave it during startup and shutdown -- say so plainly
  rather than implying the box is always in force.

Clamping is per-axis and independent, which is correct for an axis-aligned
box: `p = min(max(p, workspace_min_m), workspace_max_m)`. (Contrast with the
relative-target clamp, which scales the whole vector to preserve direction.)


## 3. Feature dicts

These are **properties computed from config**, which is what makes the DOF and
gripper switches work.

```python
@property
def action_features(self) -> dict:
    feats = {"ee.x": float, "ee.y": float, "ee.z": float}
    if self.config.dof == 6:
        feats |= {"ee.rx": float, "ee.ry": float, "ee.rz": float}
    if self.config.gripper_enabled:
        feats["gripper.pos"] = float
    return feats
```

| `dof` | `gripper_enabled` | action dim | keys |
|---|---|---|---|
| 6 | True  | 7 | x y z rx ry rz gripper |
| 6 | False | 6 | x y z rx ry rz |
| 3 | True  | 4 | x y z gripper |
| 3 | False | 3 | x y z |

`observation_features` is deliberately **not** reduced in the same way:

```python
{
  "joint_0.pos" ... "joint_5.pos": float,     # ALWAYS - see 7.2
  "ee.x" ... "ee.rz": float,                  # ALWAYS full 6, even in 3-DOF
  "gripper.pos": float,                       # only if gripper_enabled
  **{name: (h, w, 3) for name in cameras},
}
```

Rationale: observations are cheap and keeping them full-rank preserves the
option to re-train in a different action space without re-collecting data.
The gripper is excluded when disabled because it would be a constant column.

---

## 4. Lifecycle

### `connect(calibrate: bool = True)`

1. `driver.configure(Model.wxai_v0, StandardEndEffector.wxai_v0_follower, ip, clear_error=True)`
   - `clear_error=True` so a prior crash doesn't block startup.
2. *(nothing)* -- the plugin writes no controller configuration; factory
   limits stand (2.3). Log the limits read back at INFO so the values actually
   in force appear in the episode log.
   **Runtime-only: joint limits reset on controller power-cycle, so this must
   run on every connect.** Factory `velocity_tolerance` is ~0 by design, which
   is why the cap alone previously tripped "velocity limit exceeded".
3. Validate `gripper_fixed_position_m` against `get_joint_limits()[-1]` when
   the gripper is disabled; raise if out of range.
3b. If a workspace box is set, check the tool pose implied by
   `home_joints` lies inside it; raise with both poses if not (2.7).
4. Move to `home_joints`, `goal_time = home_goal_time_s`. (No scale divisor is
   needed now that `velocity_max` stays at factory.)
   The division matters: a fixed deadline is unreachable at reduced speed.
5. If `not gripper_enabled`: `set_gripper_position(gripper_fixed_position_m)` once.
6. Connect cameras.
7. Cache `_last_observation_cartesian = None`.

### `configure()`
Idempotent re-application of steps 2, 3, 5. Called by `connect()` and by
error recovery so there is one code path.

### `calibrate()` / `is_calibrated`
No-op / always `True`. The WidowX AI calibrates in firmware; LeRobot's
motor-calibration flow does not apply. Document this in the docstring so it
does not read as an unfinished stub.

### `disconnect()`
Move to home, `Mode.idle`, `driver.cleanup()`, disconnect cameras. Must be
safe to call twice.

---

## 5. `get_observation()`

```
joints = driver.get_all_positions()          # 7: 6 joints + gripper carriage
cart   = driver.get_cartesian_positions()    # 6: [x y z rx ry rz]
self._last_observation_cartesian = cart      # cache for send_action
self._last_observation_t = time.monotonic()
frames = {name: cam.async_read() for name, cam in self.cameras.items()}
```

Assemble per `observation_features`.

---

## 6. `send_action(action)`

```
1. goal_xyz = [action["ee.x"], action["ee.y"], action["ee.z"]]
2. goal_rot = ([action["ee.rx"], ...] if dof == 6
               else list(config.fixed_orientation_rotvec))
3. goal = np.array([*goal_xyz, *goal_rot])           # ArrayDouble6
3b. reject non-finite: if any component of `goal` (or the gripper value) is
    NaN or +/-inf, raise before touching the driver. Clamping does NOT catch
    this -- `min(max(nan, lo), hi)` propagates NaN straight through, and the
    Trossen docs list non-finite input as a distinct fault class.
4. current = self._current_cartesian()               # cache or fresh read
5. goal = _clamp_workspace(goal)                     # absolute box  (2.7)
6. t = _goal_time_for(current, goal)                 # from the FINAL goal
7. driver.set_cartesian_positions(goal, self._interpolation_space,
                                  goal_time=t, blocking=False)
8. if gripper_enabled: driver.set_gripper_position(action["gripper.pos"])
9. return the clamped action dict -- post-clamp values, so the dataset
    records what the arm was actually told (2.7)
```

`blocking=False` is mandatory -- LeRobot owns the loop timing.

### 6.1 `_current_cartesian()` and the cache

LeRobot's record loop calls `get_observation()` immediately before
`send_action()` every tick, so reusing that read avoids a second round-trip.
But do **not** depend on it blindly:

```python
if (self._last_observation_cartesian is None
        or time.monotonic() - self._last_observation_t > 1.5 / self.config.loop_rate):
    return self.driver.get_cartesian_positions()
return self._last_observation_cartesian
```

Stale-cache fallback keeps the class correct if called outside that loop
(e.g. `lerobot-replay`, or a future async path).

### 6.2 `_goal_time_for` (port of `goal_time_for` in teleop_control.py)

```python
linear = norm(goal[:3] - current[:3])
relative_rotation = rotvec_to_matrix(goal[3:]) @ rotvec_to_matrix(current[3:]).T
angular = norm(matrix_to_rotvec(relative_rotation))
return max(linear / safety.max_ee_linear_speed_m_s,
           angular / safety.max_ee_angular_speed_rad_s,
           1.0 / loop_rate)
```

Rotation distance MUST go through matrices. `norm(goal[3:] - current[3:])` is
wrong: rotation vectors are not a vector space, and +pi vs -pi about the same
axis is the same orientation but differs by 2*pi as vectors.

In 3-DOF mode `goal[3:] == current[3:]` only in steady state; on the first
tick after connect the arm may be at a different orientation than
`fixed_orientation_rotvec`, so the angular term is what paces that initial
re-orientation. Do not special-case it away.

### 6.3 `_clamp_workspace`

Per-axis, independent, on the tool origin only:

```python
p = np.minimum(np.maximum(goal[:3], workspace_min_m), workspace_max_m)
```

Per-axis is correct for an axis-aligned box -- it slides the tool along the
wall. (A deferred per-command displacement clamp would instead scale the whole
delta vector to preserve direction: different constraint, different geometry.
See 2.3.1.) No-op when either bound is `None`. Rotation is not bounded.

## 7. Consequences to design around

### 7.1 The action space is part of the dataset schema
`action_features` changes with `dof` and `gripper_enabled`, so:
- datasets recorded under different settings **cannot be merged**;
- `lerobot-replay` and eval must use the **same** `--robot.dof` /
  `--robot.gripper_enabled` as recording.

Mitigation: encode the mode in `repo_id` (`...-3dof-nogrip`) and assert on
load. Consider a startup log line stating the resolved action space.

### 7.2 IK branch flips
`set_cartesian_positions` solves IK in firmware; a solution branch change
(elbow up/down) produces a large reconfiguration that the Cartesian action
stream never expressed and a policy cannot predict. This is why joint
positions are always in the observation: it makes flips detectable after the
fact and keeps a joint-space retrain possible without recollecting.

### 7.3 `gripper_enabled=False` is NOT `StandardEndEffector.no_gripper`

Two different things, and conflating them breaks gravity compensation:

- `gripper_enabled=False` (this config): the gripper is **physically
  attached**; we simply stop commanding it and pin it to
  `gripper_fixed_position_m`. The end effector stays
  `wxai_v0_follower` so its mass and inertia are still compensated.
- `StandardEndEffector.no_gripper` (driver, new in 1.8.3): the gripper
  assembly has been **physically removed**. The controller detects the absent
  gripper motor at startup. Passing this while the gripper is still bolted on
  means inverse dynamics under-compensates by the end effector's mass, and the
  arm will sag.

If a user actually removes the hardware, that is a different end-effector
config, not this flag. Consider validating at connect: if
`gripper_enabled=False` but the controller reports no gripper motor, raise
with a message pointing at the end-effector setting.

### 7.4 3-DOF is not automatically safer
Pinning orientation means the IK must satisfy it at every commanded position.
Some `(xyz, fixed_orientation)` combinations that are individually fine are
jointly unreachable, so 3-DOF mode can hit workspace limits that 6-DOF would
have avoided by tilting the wrist. Expect to tune
`fixed_orientation_rotvec` per task.

---

## 8. Error recovery

Wrap every driver call. On `trossen_arm` error:
1. `driver.clear_error()` (internally `cleanup()` + `configure(clear_error=True)`).
2. Re-run `configure()` -- speed cap and fixed gripper position are runtime
   state and are lost.
3. Restore `Mode.position`.
4. Retry with backoff; surface as an exception after N attempts so LeRobot
   can stop the episode rather than silently recording garbage.

---

## 9. Test plan

**No hardware** (`kinematics.py` is pure, import it directly):
- `_goal_time_for` never exceeds either ceiling: 20k random pose pairs.
- `_goal_time_for` returns ~`1/loop_rate` for +pi -> -pi about one axis
  (the case naive subtraction gets wrong by 4.19 s).
- `_clamp_workspace` clamps per-axis, is a no-op inside the box, and a no-op
  when either bound is None.
- `action_features` matches the 4-row table in section 3 for all four
  config combinations.
- rotvec <-> matrix round-trip to 1e-9 over random rotations.
- `connect()` leaves `get_joint_limits()` byte-identical to the factory table
  in 2.2 -- the regression test proving the plugin writes no controller config.
- `joint_overrides` win over `safety.joint_limits`, and only for the fields
  they name.
- `__post_init__` warns on reduced `velocity_max` with `velocity_tolerance == 0`
  (the 2.4 trap) and stays silent when the tolerance is raised too.
- `_goal_time_for` honours `max_ee_linear_speed_m_s`: a 1 m step at 0.25 m/s
  yields t = 4.0 s, not `1 / loop_rate`.
- `goal_time` is computed from the boxed target, so a target outside the box
  yields the time for the clamped distance, not the raw one.
- non-finite action components (NaN, +/-inf) raise before any driver call,
  including the case where clamping would otherwise silently pass them.

**Hardware, staged:**
1. `connect()` / `disconnect()` only -- homing, speed cap, gripper pinning.
2. `lerobot-replay` on a hand-authored trajectory, 6-DOF, gripper on.
3. Same trajectory, `--robot.dof=3` -- confirm orientation holds.
4. `--robot.gripper_enabled=false --robot.gripper_fixed_position_m=0.02`.
5b. Set a tight `workspace_min_m` / `workspace_max_m` and drive the phone
   past the wall: the tool should slide along it and stay responsive, and
   the recorded actions should be the clamped values.
6. Halve `max_ee_linear_speed_m_s` and confirm the arm slows smoothly rather
   than tripping or lagging in steps.
7. Induce a fault mid-trajectory (e-stop / unplug) and confirm recovery
   re-applies the full safety pass and the pinned gripper position.

---

## 10. Open questions

- ~~Does `RobotConfig` define `id` / `calibration_dir`?~~ **Resolved: yes.**
  `RobotConfig` is `@dataclass(kw_only=True)`, inherits `draccus.ChoiceRegistry`
  and `abc.ABC`, and declares `id: str | None = None` and
  `calibration_dir: Path | None = None`. Do NOT redeclare them; `--robot.id=`
  works for free. Two consequences: (a) `kw_only=True` is why our required
  `ip_address` can follow the base's defaulted fields without the usual
  "non-default argument follows default argument" TypeError; (b) the base
  defines `__post_init__`, so ours MUST call `super().__post_init__()` or base
  validation is silently skipped.
- Exact expected return type of `send_action` -- dict matching
  `action_features` is assumed; the record loop discards it, but
  `lerobot-teleoperate` may not.
- ~~Whether `get_all_positions()` is the right driver call.~~ **Resolved:**
  `get_all_positions() -> VectorDouble` returns all joints, "rad for arm joints
  and m for the gripper joint" -- the 7-vector, one round-trip.
  `get_cartesian_positions() -> ArrayDouble6` is "translation + angle-axis of
  the rotation" in the base frame, matching `cartesian_to_matrix`'s layout.
