# triq-algorithm-path-managers

Path managers: from a mission's waypoints to where a vehicle should be at each moment. So far
the crate has the legs of a path. The route that flies a mission leg after leg, and the
[triq](https://github.com/Derekbenj/triq) node, come next.

A leg is the way from one place to the next, as a function of the time since it began. Given
where it starts and ends and the limits it must keep, it knows how long it takes, and is
sampled as a `triq_message_types::Trajectory`: position, velocity, acceleration, jerk, snap,
yaw, yaw rate and yaw acceleration. A leg that is not smooth enough to have a jerk or a snap
leaves them zero. It leaves `time` zero too, for whoever sends the sample to fill in.

Positions are metres north, east and down. A yaw is radians, positive to the right seen from
above. A leg turns the short way to its end heading and does not wrap its yaw, which runs on
past a half turn so that it never jumps.

| File | Leg | What it is |
| --- | --- | --- |
| `pose.rs` | `Pose`, `nearest_heading`, `Error` | where a leg starts and ends, the short way to a heading, and what can be wrong with a leg |
| `quintic.rs` | `QuinticLeg` | rest to rest along a straight line by ROScopter's smoothstep `s = t³(10 - 15t + 6t²)` |
| `linear.rs` | `LinearLeg` | a straight line at constant acceleration between two speeds |
| `trapezoidal.rs` | `TrapezoidalLeg` | rest to rest at a speed and an acceleration limit: speed up, cruise, slow down |
| `bernstein.rs` | `Bernstein` | polynomials in Bernstein form: where they are, their derivatives, their halves, and bounds over their whole time |
| `transition.rs` | `QuinticTransition` | from a moving start, through acceleration, to rest, as a quintic in Bernstein form |
| `spline.rs` | `SplineLeg`, `SplineLimits`, `MotionBounds` | from a moving start, through snap, to rest, as a degree-9 polynomial, admitted only when its whole curve keeps its limits |
| `profile.rs` | `Profile`, `Leg` | which kind of leg a mission flies, as a setting, and one type that is any kind of leg |

`Profile` is a setting, as JSON `"quintic"` (the default), `"trapezoidal"`, or
`{"spline": {"max_jerk": 20, "max_snap": 100, "max_yaw_rate": 0.3, "max_yaw_acceleration": 0.5}}`
with any of the spline's limits, the others taking those defaults. `Leg::new(profile, start,
finish, max_speed, max_acceleration)` makes the leg a profile flies from a start, at rest or
moving.

```sh
cargo test -p triq-algorithm-path-managers
```

Each leg's tests check it against its closed form, worked out by hand. `tests/legs.rs` tries
three hundred pseudo-random legs of each kind: each starts and ends where it was told, each
rate is the derivative of what it is the rate of by central differences, and, sampled finely,
none passes its limits.

## What was checked and changed

The legs are ported from flightstack's `crates/navigation/src/` (`trajectory.rs`, `linear.rs`,
`trapezoidal.rs`, `bernstein.rs`, `transition.rs`, `spline.rs`, `profile.rs`), itself a port of
ROScopter's `roscopter/src/navigation/path_manager.cpp`. Each equation was derived again.

### Agrees with the reference, derived again

- **Quintic duration** (`path_manager.cpp:141-144`, `trajectory.rs:90-91`): `max(1.875 d / v,
  √(10/√3 · d / a))`. The smoothstep's rate `30t²(1 - t)²` peaks halfway at 30/16; its
  acceleration `60t(1 - t)(1 - 2t)` peaks where `1 - 6t + 6t² = 0`, at `t = (3 ∓ √3)/6`, where
  it is `±10/√3`. Tests show the peaks touch the limits exactly.
- **Linear leg** (`linear.rs`): `T = 2L/(v₀ + v₁)` and `a = (v₁ - v₀)/T`, the same as ROScopter's
  `σ'' = (v₁² - v₀²)/2L²` integrated by RK4 at its callback rate in f32 (`path_manager.cpp:243-317`),
  here in closed form. Both speeds zero is refused: one acceleration cannot leave rest and come
  back. Sampling after the end is refused, since the leg is still moving then; ROScopter holds
  its last, moving, command (`path_manager.cpp:254-256`).
- **Trapezoid** (`trapezoidal.rs:53-59`): it reaches its speed limit when `L > v²/a`, and otherwise
  peaks at `√(aL)` halfway. Its duration is `L/v_peak + v_peak/a` either way, so the two shapes
  meet where `L = v²/a`. Position and velocity are continuous at the joins; acceleration is not.
- **Bernstein bounds** (`bernstein.rs:35-53`, `71-85`): a polynomial in Bernstein form lies in the
  convex hull of its control points, and halving by de Casteljau's construction gives the
  control points of each half. A piece's ends are on the curve, so an end past the limit is a
  breach. Tested on a thousand random curves against dense sampling, and on a hump whose ends
  are zero.
- **Transition control points** (`transition.rs:26-44`): a quintic's rate at its start is
  `5(b₁ - b₀)/T` and its acceleration `20(b₂ - 2b₁ + b₀)/T²`, giving `b₁ = vT/5` and
  `b₂ = 2vT/5 + aT²/20`; three equal last points end it at rest. Checked against the quintic in
  powers of time solved by hand from the same six conditions.
- **Spline control points** (`spline.rs:79-96`): the k-th derivative of a degree-9 polynomial at
  its start is `9!/(9 - k)!` times the k-th forward difference over `Tᵏ` (9, 72, 504, 3024),
  giving `b₁ = v`, `b₂ = 2v + a`, `b₃ = 3v + 3a + j`, `b₄ = 4v + 6a + 4j + s` with each rate
  scaled by `Tᵏ` over those; five equal last points end it at rest through snap. From rest it
  is `126u⁵ - 420u⁶ + 540u⁷ - 315u⁸ + 70u⁹`, which is `630u⁴(1 - u)⁴` integrated, and the test
  checks that.
- **The duration search** (`transition.rs:127-185`, `spline.rs:357-404`): it begins at an estimate
  and grows by a quarter, 64 times at most, until the whole curve keeps its limits; if none
  does, it is `Error::NoDuration`. Tests check that each term of the estimate counts, that the
  growth is by quarters, and that the leg found keeps its limits when sampled finely.

### Changed

- **Heading** (`path_manager.cpp:219-221`, `282-283`). ROScopter interpolates raw headings, so
  +2.9 to -2.9 turns 5.8 rad the long way. flightstack fixed this (`trajectory.rs:17-38`), and this
  crate does as it does: within half a turn the heading is kept exactly; beyond, whole turns are
  taken off by an exact remainder, so that a whole turn where a leg stands is no turn. A
  reduction by `(turn + π) rem 2π - π` is off by 4e-15 after five turns; a test pins this. Each
  kind of leg has a test of +2.9 to -2.9.
- **Linear yaw acceleration** (`path_manager.cpp:284`). ROScopter reports zero. Yaw is
  `ψ₀ + Δψ s/L`, so `ψ' = Δψ v/L` and `ψ'' = Δψ a/L`; this crate, like flightstack (`linear.rs:104`),
  reports `Δψ a/L`, and a test checks it against the derivative of the yaw rate.
- **A turn with no length to turn over.** A quintic leg's time comes from its length. With none,
  ROScopter's `t / T` is infinite and it keeps its previous command, never turning
  (`path_manager.cpp:201-202`); flightstack's leg takes no time and jumps to the new heading
  (`trajectory.rs:90-99`); its trapezoid refuses (`trapezoidal.rs:43-49`). Here both the quintic and
  the trapezoidal leg refuse, with `Error::NoLength`, so that no leg jumps. A transition or a
  spline can turn in place.
- **The trapezoid's cruise** (`trapezoidal.rs:56`, `74`). flightstack sets a short leg's ramp to
  exactly half the way, and builds a cruise when the ramp is less. Here one formula, `v²/2aL`,
  gives the ramp of both shapes, and the property test found that on a short leg it can round a
  hair short of a half, building a cruise of no length, which a linear leg refuses. So the
  cruise is built only when its two ends are apart. By the same rounding flightstack can build
  one just past `L = v²/a`; that is worked through, not run. The clamp
  `.min(leg.duration())` (`trapezoidal.rs:108`) is gone: `elapsed < fl(began + d)` implies
  `elapsed - began ≤ d` after rounding, so it never acts.
- **Bernstein machinery** (`bernstein.rs:57-69`). The bound takes no `min` with the hull, as halving
  never loosens it: each half's control points are averages of the whole's. A proof is limited by
  depth alone, ten halvings or 2047 pieces, in place of a budget of 2048 nodes as well. A control
  point that is not finite makes the bound infinite; flightstack's `fold(0.0, f64::max)` passes
  over a NaN, which is harmless there only because a finiteness check comes first.
- **The spline's yaw** (`spline.rs:15-16`, `324`, `382`). A `Trajectory` carries no yaw jerk or snap,
  so a spline's yaw starts with neither.
- **Sampling at the start** (`transition.rs:196-198`, `spline.rs:431-433`). flightstack returns the
  start as given. Here the curve itself is evaluated: position and yaw are exact, the rates are
  within rounding, and a transition reports the zero jerk and snap it has.
- **One `Leg::new`** (`profile.rs:67-141`). flightstack has `Leg::new` from a pose and
  `Leg::from_velocity`, which flies a transition when the velocity is not zero. Here the start is
  a `Trajectory`, and a quintic or trapezoidal profile flies a transition when the velocity,
  acceleration, yaw rate or yaw acceleration is not zero, so that a start turning on the spot
  does not jump its yaw rate to zero.
- **Errors** are an enum that says what was wrong, in place of one `NavigationError`.

### Left out

Checkpoints; `QuinticTransition::brake`, `SplineLeg::brake` and its refinement of the duration
by halving, and `Leg::brake_and_return` (`profile.rs:35-65`), which belong to braking on a lost
command, a later stage; the route-level `MotionAdmission` (`admission.rs`). The spline keeps
its admission hook, `SplineLeg::with_admission`, with `MotionBounds` defined here.

### Limits worth knowing

- A transition or spline from a start that accelerates may have no duration at all: the start's
  acceleration, jerk and snap enter the control points as `T²`, `T³` and `T⁴`, so a longer leg
  starts faster. Of random transitions accelerating at up to 0.3 of the limit, 13 in 100 find
  none; of splines from a sample anywhere along another spline to a random place, 13 in 100
  find none. In a trial of two hundred, not kept as a test, every such spline found one when
  replanned to its own end, or further along, or from its velocity alone. flightstack replans
  only from a velocity.
- The quintic and trapezoidal legs do not limit their yaw: it follows the distance along, so a
  short leg with a large turn turns fast.
- The spline's default limits are those flightstack flew it with
  (`config/noisy-rectangle-spline.toml`). A yaw rate of 0.3 rad/s takes over ten seconds for a
  half turn.
