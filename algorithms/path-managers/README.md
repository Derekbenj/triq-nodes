# triq-algorithm-path-managers

Path managers: from a mission's waypoints to where a vehicle should be at each moment. So far
the crate has the legs of a path. The route that flies a mission leg after leg, and the
[triq](https://github.com/Derekbenj/triq) node, come next.

A leg is the way from one place to the next, as a function of the time since it began. It knows
how long it takes, and is sampled as a `triq_message_types::Trajectory`: position, velocity,
acceleration, jerk, snap, yaw, yaw rate and yaw acceleration. A leg that is not smooth enough to
have a jerk or a snap leaves them zero. It leaves `time` zero too, for whoever sends the sample
to fill in.

Positions are metres north, east and down. A yaw is radians, positive to the right seen from
above. A leg turns the short way to its end heading and does not wrap its yaw, which runs on
past a half turn so that it never jumps.

| File | What it is |
| --- | --- |
| `error.rs` | `Error`: what can be wrong with a leg |
| `limits.rs` | `Limits`: how fast every leg may go and turn, and how hard it may accelerate |
| `pose.rs` | `Pose`, `nearest_heading`, and the way between two poses |
| `quintic.rs` | `QuinticLeg`: rest to rest by ROScopter's smoothstep `s = u³(10 - 15u + 6u²)` |
| `trapezoidal.rs` | `TrapezoidalLeg`: rest to rest at its limits: speed up, cruise, slow down |
| `bernstein.rs` | `Bernstein`: polynomials in Bernstein form, and bounds over their whole time |
| `spline.rs` | `SplineLeg`, `SplineLimits`, `MotionBounds`: rest to rest through snap, admitted only when its whole curve keeps its limits |
| `brake.rs` | `Brake`: a moving start brought to rest where it naturally stops |
| `profile.rs` | `Profile`, `Leg`: which kind of leg a mission flies, as a setting, and one type that is any kind of leg |

## How a mission is flown with them

`Leg::new(profile, start, finish, limits)` is a leg from rest to rest. A moving start is never
flown to a place in one curve: `Leg::brake(profile, &start, limits)` brings it to rest where it
naturally stops, and the next leg starts from that brake's `Leg::finish()`.

`Profile` is a setting, as JSON `"quintic"` (the default), `"trapezoidal"`, or
`{"spline": {"max_jerk": 20, "max_snap": 100}}` with either of the spline's limits, the other
taking its default. A name or a field it does not know is an error, not a default.

## From rest to rest, along a line and round a turn

`Limits` holds a speed, an acceleration, a yaw rate and a yaw acceleration, and every profile
keeps all four. A leg from rest to rest goes a fraction s of the way along its line, length L,
and round its turn at once, so it goes at s'L and turns at s'|turn|. It keeps its limits while
s' ≤ min(v/L, ω/|turn|) and s'' ≤ min(a/L, α/|turn|): whichever of its line and its turn is the
tighter holds it back. A leg with no length is a turn where it stands, timed by its yaw limits;
a millimetre that turns 1.5 rad turns no faster than ω. The quintic's constants and the
trapezoid's three pieces apply to s unchanged, and the spline is the degree-9 smoothstep on s,
with jerk and snap limits on its line.

A line within four of the smallest steps its positions can take, 8ε times the largest
coordinate, has no positions along it and is no line: a leg along it stays at its start and is at
its finish when it ends. A turn within 8ε of the larger heading is no turn, which is what
rounding leaves of whole turns about 2% of the time.

## Brakes

A brake's motion and turn each come to rest in their own time, which depends on how fast it
goes and turns, and its end is where that leaves it. Its time is chosen, not searched, so a
brake from a start within its limits always exists. A start over a limit by more than a
billionth, more than rounding, is `StartBeyondLimits`.

Each part of a brake is `settle`: a value x₀ and its rate x₁ brought to rest together as the
cubic x₀h₁ + x₁T h₂, h₁ = (1 - u)²(1 + 2u), h₂ = u(1 - u)², the smoothest stop (least ∫(x'')²)
whose end is free. With k = |x₀|/T and m = |x₁|, its rate's size is at most
6u(1 - u)k + m|(1 - u)(1 - 3u)|: m at its start, and a second peak (3k + m)²/(3(2k + m)) past
u = 1/3. That keeps within the rate limit L while k ≤ ((L - m) + √(L² + Lm))/3, which is
flightstack's T = 1.5|x₀|/L when m = 0. With no value, T is m/L of the limits' own time. Then:

- its rate keeps L;
- its value is at most (4 - 2√2) = 1.172 times its limit, reached at u = 3 - 2√2 from a start at
  the limit still rising at the limit, and no more than |x₀| when m = 0;
- its integral is no more than (3/(2√2) + 3/8) = 1.436 times the value limit² over L.

**The quintic and trapezoidal profiles' brake** settles the velocity from the start's velocity
and acceleration, and the yaw rate from its yaw rate and yaw acceleration. It keeps the
acceleration and yaw acceleration limits. Its speed passes its limit by 1.172 times at most, and
not at all from a start that is not accelerating; its yaw rate likewise. It stops within
1.436 v²/a of its start and turns no more than 1.436 ω²/α. A start's jerk and snap it does not
match.

**The spline profile's brake** is smooth through snap, in up to three steps. First it settles
its jerk from the start's jerk and snap. Then its acceleration falls as 1 - S₅, whose jerk and
snap peak at 15/8 and 10/√3 over T and T². Then its velocity falls as 1 - S₇,
S₇ = 35u⁴ - 84u⁵ + 70u⁶ - 20u⁷, whose rates peak at 35/16, 84/(5√5) and 105/2: flightstack's
spline brake. A single degree-9 curve from such a start cannot do it: the start's jerk and snap
act over a time set by its speed. Timed to keep each limit against the start's lower rates, such
a curve from a start at every limit at once reached 54 times the speed limit and 34 times the
acceleration limit under flightstack's flown limits. This brake:

- keeps the snap limit;
- passes the jerk limit by 1.172 times at most, and only from a start with a snap;
- passes the acceleration limit by 1.436 j²/s at most, and only from a start with a jerk or a
  snap, as a jerk that must be unwound at a limited snap goes on accelerating while it is;
- goes no faster than v + A(3/√2 · j/s + T₂/2), with A = a + 1.436 j²/s and
  T₂ = max(15/8 · A/j, √(10/√3 · A/s)), and from a velocity alone keeps every limit and slows
  all the way;
- stops within that speed times the three steps' longest times;
- turns as the quintic brake does.

A start at every limit at once reaches these jerk and acceleration bounds exactly. With
flightstack's flown limits, (3, 2, 20, 100), that is 7.7 m/s² of acceleration: unwinding a jerk of
20 m/s³ at 100 m/s⁴ cannot take less than 2 m/s² more.

```sh
cargo test -p triq-algorithm-path-managers
```

Each leg's tests check it against its closed form, worked out by hand. `tests/legs.rs` tries
three hundred pseudo-random legs and brakes of each kind under random limits: each starts and
ends where it was told, each rate is the derivative of what it is the rate of by central
differences, and, sampled finely, none passes what it says it keeps. Each brake's pieces are
worked out by hand there too, and its duration must match.

## What was checked and changed

The legs are ported from flightstack's `crates/navigation/src/` (`trajectory.rs`, `linear.rs`,
`trapezoidal.rs`, `bernstein.rs`, `transition.rs`, `spline.rs`, `profile.rs`), itself a port of
ROScopter's `roscopter/src/navigation/path_manager.cpp`. Each equation was derived again.

### Agrees with the reference, derived again

- **Quintic duration** (`path_manager.cpp:141-144`, `trajectory.rs:90-91`): the smoothstep's
  rate `30u²(1 - u)²` peaks halfway at 30/16 = 1.875; its acceleration `60u(1 - u)(1 - 2u)` peaks
  where `1 - 6u + 6u² = 0`, at `u = (3 ∓ √3)/6`, where it is `±10/√3`. Tests show the peaks touch
  the limits exactly.
- **The linear leg's arithmetic** (`linear.rs`): `T = 2L/(v₀ + v₁)` at a constant acceleration,
  ROScopter's `σ'' = (v₁² - v₀²)/2L²` (`path_manager.cpp:243-317`) in closed form. It lives on in
  the trapezoid's three pieces; see below for the leg itself.
- **Trapezoid** (`trapezoidal.rs:53-59`): it reaches its peak rate when the way is longer than
  rate²/acceleration, and otherwise peaks halfway; its duration is `1/peak + peak/acceleration`
  of s either way, so the two shapes meet.
- **Bernstein bounds** (`bernstein.rs:35-53`, `71-85`): a polynomial in Bernstein form lies in the
  convex hull of its control points, and halving by de Casteljau's construction gives each half's.
  A piece's ends are on the curve, so an end past the limit is a breach. Tested on a thousand
  random curves against dense sampling; the bound after k halvings of a bend is worked out by hand
  as √(9/8 + 4⁻ᵏ/2) and pinned.
- **The spline's smoothstep** (`spline.rs:79-96`, from rest): five control points at 0 and five
  at 1, `126u⁵ - 420u⁶ + 540u⁷ - 315u⁸ + 70u⁹`, the integral of `630u⁴(1 - u)⁴`; its rates peak at
  315/128, (315/8)(216/343)/√7, 315/4 and where 35x⁴ - 30x² + 3 = 0, x = 1 - 2u, derived beside
  the code.
- **The spline brake from a velocity alone** (`spline.rs:202-289`): flightstack's 1 - S₇, with its
  time from the exact peaks 35/16, 84/(5√5) and 105/2 rather than from bounds found by halving.
- **The quintic brake from a velocity alone** (`transition.rs:49-105`): flightstack's shape and
  time, 1.5 v/a, without its search, since the time is exact.

### Changed

- **Heading** (`path_manager.cpp:219-221`, `282-283`). ROScopter interpolates raw headings, so
  +2.9 to -2.9 turns 5.8 rad the long way. flightstack fixed it (`trajectory.rs:17-38`), and so
  does this crate: within half a turn the heading is kept exactly, beyond it whole turns are taken
  off by an exact remainder. A turn that is not a finite number is `NotFinite`, as flightstack's
  was (`trajectory.rs:20-22`); the first port dropped that check, so that 1.7e308 and -1.7e308
  made a leg sampled as NaN.
- **Every leg times its turn.** In ROScopter and flightstack the yaw follows the fraction of the
  line, so a short leg with a big turn spins (a millimetre turning 1.5 rad at 37 rad/s), and a
  turn with no length takes no time: ROScopter never turns (`path_manager.cpp:201-202`),
  flightstack's quintic jumps (`trajectory.rs:90-99`), its trapezoid refuses
  (`trapezoidal.rs:43-49`). Here every rest-to-rest leg holds s to its line and its turn together.
- **Linear yaw acceleration** (`path_manager.cpp:284`). ROScopter reports zero; flightstack
  (`linear.rs:104`) reports `Δψ a/L`, which differentiating ψ = ψ₀ + Δψ s/L gives. Here yaw is
  s × turn throughout, so its acceleration is always s'' × turn.
- **No linear leg.** No profile flies one, and its time comes from two given speeds, so it cannot
  time a turn. Its arithmetic is the trapezoid's, in closed form on s rather than as three linear
  legs, which drops flightstack's `push` check (`trapezoidal.rs:86-94`) that each piece add time
  to the sum: a ramp too short to add to a very long cruise is sampled at the resolution such
  times have.
- **A moving start brakes; it is not flown to a place in one curve.** flightstack's
  `QuinticTransition::new` and `SplineLeg::with_admission` from a moving start to a place search
  for a duration, but the start's acceleration raises the peak speed as the duration grows while
  the distance needs a long one, and often none fits: replanning from a moving leg to a place
  100 m on, a review found none for 178 in 300 transitions and 248 in 300 splines. Both are gone; a brake and
  then a leg from rest replace them.
- **Brakes match the start's acceleration, jerk and snap**, which flightstack's brakes
  (`transition.rs:49-105`, `spline.rs:202-289`) set to zero, and stop the turn too, which they did
  not; `settle` is the cubic with a free end that matches them. The spline brake is three steps,
  not one curve, as above. flightstack's spline brake refined its duration by halving against an
  admission test; a brake here has no admission test, since it must always exist.
- **Bernstein machinery** (`bernstein.rs:1-69`). flightstack proves a limit with up to 12 halvings
  under a shared budget of 2048 pieces, and tightens a bound with 4. Here both halve ten times,
  2047 pieces at most, the same work with one limit, and so a bound is never more than a limit
  that a proof passed: every piece at the full depth lies inside a proven piece, and halving never
  loosens a hull. The `min` with the limit (`spline.rs:179-188`) is not needed. A control point
  that is not finite makes the bound infinite; flightstack's `fold(0.0, f64::max)` passes over a
  NaN, harmless there only because a finiteness check comes first. A polynomial with no control
  points is zero, not an index out of bounds.
- **The spline's estimate.** flightstack begins at the quintic leg's time. Here it begins at the
  time the tightest of all six limits needs at the smoothstep's peak rates, so the search never
  needs more than a growth or two without an admission test.
- **The spline's yaw** (`spline.rs:15-16`). A `Trajectory` carries no yaw jerk or snap, and the
  yaw limits are a rate and an acceleration; the spline's yaw is s × turn.
- **Settings refuse what they do not know.** flightstack's `SplineLimits` had
  `deny_unknown_fields`; the first port dropped it, so that `max_jrek` was a silent default.
- **One `Leg`, `Leg::new` from rest and `Leg::brake` from moving**, in place of flightstack's
  `Leg::new`, `from_velocity` and `brake_and_return` (`profile.rs:35-141`). `StopThenReturn` is not
  here: a brake and then a leg back is the route's to make.
- **Errors** are an enum that says what was wrong, in place of one `NavigationError`.

### Left out

Checkpoints, and the route-level `MotionAdmission` (`admission.rs`). The rest-to-rest spline
keeps its admission hook, `SplineLeg::with_admission`, with `MotionBounds` defined here.

### Limits worth knowing

- A brake's bounds from a start that is accelerating, or jerking, are what that start makes
  unavoidable for these curves, and can be large under limits of very different sizes: a jerk of
  50 m/s³ unwound at 0.05 m/s⁴ takes a thousand seconds, accelerating all the while.
- A brake refuses a start beyond its limits by more than rounding. A measured velocity over the
  speed limit, after a gust, would be refused; the route must clamp it or say what to do.
- The spline's default limits are those flightstack flew it with
  (`config/noisy-rectangle-spline.toml`), jerk 20 and snap 100; the yaw limits are the route's.
