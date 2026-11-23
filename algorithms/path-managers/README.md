# triq-algorithm-path-managers

Path managers: from a mission's waypoints to where a vehicle should be at each moment. So far
the crate has the legs of a path and the brakes between them. The route that flies a mission leg
after leg, and the [triq](https://github.com/Derekbenj/triq) node, come next.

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
| `limits.rs` | `Limits`: how fast every leg may go and turn, and how hard it may accelerate; a setting |
| `pose.rs` | `Pose`, `nearest_heading`, and the way between two poses |
| `quintic.rs` | `QuinticLeg`: rest to rest by ROScopter's smoothstep `s = u³(10 - 15u + 6u²)` |
| `trapezoidal.rs` | `TrapezoidalLeg`: rest to rest at its limits: speed up, cruise, slow down |
| `bernstein.rs` | `Bernstein`: polynomials in Bernstein form, their derivatives and integrals |
| `spline.rs` | `SplineLeg`, `SplineLimits`, `MotionBounds`: rest to rest through snap, timed from its exact peaks |
| `brake.rs` | `Brake`: a moving start brought to rest where it naturally stops |
| `profile.rs` | `Profile`, `Leg`: which kind of leg a mission flies, as a setting, and one type that is any kind of leg |

## How a mission is flown with them

`Leg::new(profile, start, finish, limits)` is a leg from rest to rest. A moving start is never
flown to a place in one curve: `Leg::brake(profile, &start, limits)` brings it to rest where it
naturally stops, and the next leg starts from that brake's `Leg::finish()`.

Both are settings. `Profile` is `"quintic"` (the default), `"trapezoidal"`, `"spline"`, or
`{"spline": {"max_jerk": 20, "max_snap": 100}}` with either of the spline's limits. `Limits` is
`{"max_speed": 3, "max_acceleration": 5, "max_yaw_rate": 0.3, "max_yaw_acceleration": 0.5}`
with any of them. Those defaults are flightstack's: its `RouteConfig` flies at 3 m/s and
5 m/s², and its spline was flown at 0.3 rad/s, 0.5 rad/s², 20 m/s³ and 100 m/s⁴. A name or a
field it does not know is an error, not a default, and a limit that is not a finite number more
than zero is refused by its name: "max_snap is 0: it must be a number more than zero".

## From rest to rest, along a line and round a turn

A leg from rest to rest goes a fraction s of the way along its line, length L, and round its turn
at once, so it goes at s'L and turns at s'|turn|. It keeps its limits while
s' ≤ min(v/L, ω/|turn|) and s'' ≤ min(a/L, α/|turn|): whichever of its line and its turn is the
tighter holds it back. A leg with no length is a turn where it stands, timed by its yaw limits,
and a millimetre that turns 1.5 rad turns no faster than ω. The quintic's constants and the
trapezoid's three pieces apply to s unchanged.

The spline is the degree-9 smoothstep on s, with jerk and snap limits on its line. Its rates
peak at 315/128, (315/8)(216/343)/√7, 315/4 and (315/2)x(1 - x²)(18 - 42x²), the last where
35x⁴ - 30x² + 3 = 0 with x = 1 - 2u. So it takes exactly the time its tightest limit needs,
reaches that limit, and passes none; its `MotionBounds` are those peaks. An admission test may
refuse it, and then it takes a quarter longer, and so on.

A line or a turn too small to hold or to time is none: no more than a trillionth of a metre or a
radian, or no more than 4ε times the largest coordinate or heading, which is 4 to 8 of the
smallest steps numbers so large can take. A leg along no line stays at its start and is at its
finish when it ends; no turn is what rounding leaves of whole turns about 2% of the time.

## Brakes

A brake's motion and turn each come to rest in their own time, which depends on how fast it goes
and turns and on nothing it is to do next, and its end is where that leaves it. Its time is worked
out, not searched, and it never refuses a finite start: a start beyond a limit, after a gust or
within another brake, brakes with its own value standing for that limit. A rate too small to time
is none.

A brake hands over from what its profile's legs keep continuous, and no more. What it does not
match jumps at the hand-over, to rest, by the start's own value.

| Profile | Continuous at the hand-over | Jumps, by no more than |
| --- | --- | --- |
| quintic, trapezoidal | position, velocity, yaw, yaw rate | acceleration: the start's, its limit if within it; yaw acceleration: likewise |
| spline | position, velocity, acceleration, yaw, yaw rate | jerk, snap and yaw acceleration: the start's, their limits if within them |

**Quintic and trapezoidal** (`Brake::cubic`): its velocity falls as 1 - 3u² + 2u³, whose rate
6u(1 - u) peaks at 1.5 halfway, over 1.5|v|/a, as flightstack's brake: its deceleration reaches
its limit exactly there. It goes on 0.75 v|v|/a, never faster than it started nor back. Matching
the acceleration would bring a brake near a leg's end to rest behind where it started: from
0.1 m/s still slowing at 2 m/s², 0.30 m behind; this one goes on 3.75 mm. From a leg's own state
its acceleration jumps by no more than its limit, the most a leg's acceleration can be.

**Spline** (`Brake::spline`): first its acceleration falls to rest as 1 - S₅, S₅ the quintic
smoothstep, whose rates peak at 15/8 and 10/√3, over T₁ = max(15/8 |a| / j, √(10/√3 |a| / s)).
Then its velocity falls as 1 - S₇, S₇ = 35u⁴ - 84u⁵ + 70u⁶ - 20u⁷, as flightstack's spline brake,
whose rates peak at 35/16, 84/(5√5) and 105/2. It keeps the jerk and snap limits, and the
acceleration limit but for a start beyond it. Its speed passes its start's only by what the
start's acceleration adds while it is brought to rest, |a|T₁/2, the integral of 1 - S₅ being 1/2:
from a start within its limits by no more than 15a²/16j or (a/2)√(10a/(√3 s)), the larger. It goes
on vT₁ + aT₁² × 5/14 + v₁T₂/2, with v₁ = v + aT₁/2 and ∫∫(1 - S₅) = 5/14.

From every limit at once, at (3 m/s, 2 m/s², 20 m/s³, 100 m/s⁴), it takes 4.0 s over 7.2 m at no
more than 3.34 m/s; at (3, 2, 50, 50), 4.3 s over 8.2 m at 3.48 m/s. The three-step brake it
replaces, which matched jerk and snap as well, reached 8.3 m/s, 7.7 m/s², 45 m and 10 s at the
first, and 26 km at the second. From 5000 states along five spline legs at the first limits, no
brake ended behind its start, its speed passed the start's by at most 0.21 m/s, and its jerk and
snap jumped by at most 2.1 of 20 and 2.9 of 100. A start slowing at its limit with almost no
speed, which no leg reaches, can end behind it: by 0.18 m at those limits.

**Their turn**, for either profile, comes from the yaw rate alone, as the cubic brake's motion
does: over 1.5|r|/α, 0.75 r|r|/α round, never faster nor back. The yaw limits are a rate and an
acceleration only, so there is nothing to time a yaw acceleration's coming to rest by.

```sh
cargo test -p triq-algorithm-path-managers
```

Each leg's and brake's tests check it against its closed form, worked out by hand, and where a
brake ends against a sum worked out by hand. `tests/legs.rs` tries three hundred pseudo-random
legs and brakes of each kind under random limits, a quarter of the brakes from starts beyond
them: each starts and ends where it should, each rate is the derivative of what it is the rate of
by central differences, and none passes what it says it keeps. Each spline leg must reach its
tightest limit to a billionth where its rate peaks, and each stretch of a brake must reach a limit
where one of its rates peaks: so each is as short as it can be.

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
- **The spline's smoothstep** (`spline.rs:79-96`, from rest): five control points at 0 and five
  at 1, `126u⁵ - 420u⁶ + 540u⁷ - 315u⁸ + 70u⁹`, the integral of `630u⁴(1 - u)⁴`.
- **The brakes from a velocity alone** (`transition.rs:49-105`, `spline.rs:202-289`): flightstack's
  shapes, 1 - 3u² + 2u³ and 1 - S₇, with their times from the exact peaks rather than from bounds
  found by halving and a search.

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
  `QuinticTransition::new` and `SplineLeg::with_admission` from a moving start search for a
  duration, but the start's acceleration raises the peak speed as the duration grows while the
  distance needs a long one, and often none fits: replanning from a moving leg to a place 100 m
  on, a review found none for 178 in 300 transitions and 248 in 300 splines. Both are gone.
- **A brake matches what its profile keeps continuous, and never refuses.** flightstack's brakes
  match the velocity alone and refuse a start over its speed limit. Here the spline's brake
  matches the acceleration too, as its legs keep it continuous, and no brake refuses a finite
  start.
- **No bounds by hulls.** flightstack proves a limit over a whole curve by halving it up to 12
  times under a budget of 2048 pieces (`bernstein.rs:1-85`), and tightens a bound with 4. A proof
  by hulls cannot show that a curve which touches its limit keeps it, so a spline leg it timed
  always grew past the time it needs: legs bound by acceleration reached 0.64 of it, by snap
  0.41. Here the spline's peaks are exact and the brakes are timed in closed form, so none of
  that machinery is needed: a full bound cost 173 µs, and a spline leg 0.87 ms.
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
