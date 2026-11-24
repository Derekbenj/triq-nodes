# triq-algorithm-path-managers

Path managers: from a mission's waypoints to where a vehicle should be at each moment, as a
[triq](https://github.com/Derekbenj/triq) node. The crate has the legs of a path and the brakes
between them, the route that flies a mission leg after leg, and the node `path_manager` around it.

```
path_planner ─▶ mission ([Waypoint], header Mission) ─▶ path_manager ─▶ trajectory (Trajectory)
                                       estimate (Motion) ─▶ path_manager ─▶ navigation (Navigation)
```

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
| `route.rs` | `Route`, `RouteSettings`, `Action`, `Refusal`: the mission flown leg after leg, and what it is told to do |
| `route/node.rs` | `ManagerNode`, `ManagerPorts`: the route as the node `path_manager` |
| `bin/triq-algorithm-path-managers.rs` | a program that offers `path_manager` nodes |

## The route

`Route` is a plain struct, stepped with the estimates it hears (`step`) and the missions it hears
(`hear`), and told what to do by its settings (`set`). The node around it is thin.

It is always on its way to a goal, or staying at one: the height it takes off to, a waypoint,
where it was told to hold, above where it started, or the ground. On its way it brakes from what
it was sending (`Leg::brake`, which takes no time from rest) and then flies one leg from where
the brake stops (`Leg::new`). **The reference goes on by time.** A leg takes the time it takes,
and a stay begins the moment its leg ends, whether or not the vehicle has kept up: keeping up is
the follower's work. How far along it is comes from the estimates' times alone, never the wall
clock. So the timetable of a mission can be worked out from its legs' durations, and
`tests/route.rs` does.

For each estimate it sends one `Trajectory` and one `Navigation`, both with the estimate's
`time`, while it has something to send. **It is silent** before it flies its first mission, and
once it has landed. In between it always sends, in the air.

- **Starting.** It starts from the vehicle as the estimate has it, braking from the estimate's
  velocity first, so that the first trajectory is where the vehicle is and as fast. Where it
  starts is where it returns to. It faces the way the vehicle faces: the heading of the body's
  front, which is not defined at ±90° of pitch.
- **On the ground** is an estimate no more than `ON_THE_GROUND`, 0.2 m, above the ground, whose
  down is the setting `ground`: flightstack lands within as much. A multirotor 0.2 m tall rests
  with its centre 0.1 m up. A mission that starts on the ground climbs `takeoff_height` above where
  it stands (`TAKING_OFF`), holds there `takeoff_hold_seconds` (`TAKEOFF_HOLDING`), and flies to the
  first waypoint. One that starts in the air flies to the first waypoint at once.
- **A waypoint.** The leg to it flies no faster than its `speed` or the limits' `max_speed`,
  whichever is less, and turns to its `yaw` the short way as it goes (`FLYING`). It holds there
  for `hold_seconds` (`HOLDING`), or until told `go_on` if `hold_forever`. After the last, a
  mission that repeats goes to the first again; one that does not holds at the last, in the air,
  for ever. A lap of a repeating mission that took less than a millisecond is not flown again:
  one of a single waypoint with no hold, or of waypoints all in one place, would go round for ever
  within one estimate. A single waypoint that holds goes round as a hold there again and again.
- **Yaw** is never wrapped. Every hold is at the end of its leg, and every leg starts where the
  hold is, so the yaw runs on past a half turn and never jumps; a repeating mission that turns all
  the way round gains 2π a lap. After a landing, it takes off again from the heading of the
  estimate taken on the branch it landed on.
- **Landing** comes down to the ground below where it is (`LANDING`), and goes on sending the
  ground until the estimate is on it too. Then it sends one trajectory at rest on the ground with
  `LANDED`, and nothing after: the follower stops, and so does the vehicle. It never stops
  sending while the estimate is in the air.
- **A mission** of the revision it already has is the same mission, and changes nothing: a
  planner sends its mission again every second. Any other revision, higher or lower, is a new
  mission, flown from its first waypoint: at once, braking from the last trajectory sent, while it
  is told to fly; once it has taken off, while it is taking off; and when it is told to fly, while
  it holds, returns or lands, or is silent. A mission it cannot fly is refused by name, as a
  `Refusal`, reported on the node, and what it was doing goes on: one with no waypoints
  (`the mission has no waypoints`), a waypoint with a number that is not finite, a speed of zero
  or less, or a hold of less than no time.
- **Time that goes back**, as when the world starts again, starts it again as a new one: it
  forgets its mission and where it started, and is silent until it hears a mission, whatever its
  revision. An estimate whose time, position, velocity or attitude is not a number is refused.
  A gap in the estimates is a gap in what it sends: the reference went on meanwhile, and the next
  trajectory is where the timetable says. Behind its timetable by more than 100 000 hand-overs from
  one step to the next, it catches up over the estimates that follow.
- **Phases** are those of `triq_message_types::phases`, and the waypoint is the number of the
  one it is flying to or staying at, from 0; -1 while it takes off, holds where it was told,
  returns or lands. `WAITING` is not used: nothing in this workspace takes command away from a
  path manager.

## What it is told

Its action is the setting `action`: `"fly"` (the default), `"hold"`, `"go_on"`, `"return"` or
`"land"`. It says what the route is to be doing. An action is done when the setting changes to
it, from the last trajectory sent and at that trajectory's time, so that what a follower is told
never jumps: a moving reference is braked first. `"go_on"` is done every time settings arrive
that say it, so that it can be told again at the next waypoint that holds for ever; change it
back to `"fly"` before other settings at such a hold, or they will go on too. A mission heard
while it holds, returns, lands or is landed is kept, and flown when it is told to fly.

| Phase | `fly` | `hold` | `go_on` | `return` | `land` |
| --- | --- | --- | --- | --- | --- |
| silent, before it flew | sets off at the next estimate, taking off if on the ground | nothing | as `fly` | nothing | nothing |
| `TAKING_OFF` | nothing | brakes, holds there | nothing | brakes, returns above where it started at that height | brakes, lands |
| `TAKEOFF_HOLDING` | nothing | holds there until told to fly | flies to the first waypoint now | holds there: it is above where it started | lands |
| `FLYING` | nothing | brakes, holds there | nothing | brakes, returns | brakes, lands |
| `HOLDING` at a waypoint, for its time | nothing | holds there until told to fly | flies to the next waypoint now | returns | lands |
| `HOLDING` at a waypoint, until told | nothing | holds there until told to fly | flies to the next waypoint, or at the last of a mission that does not repeat, nothing | returns | lands |
| `HOLDING`, told to | flies to the waypoint it was flying to or holding at, whose hold comes again | — | as `fly` | returns | lands |
| `RETURNING` | brakes, flies to its waypoint | brakes, holds there | as `fly` | — | brakes, lands |
| `HOLDING`, returned | flies to its waypoint | holds there: nothing changes | as `fly` | — | lands |
| `LANDING` | brakes, flies to its waypoint | brakes, holds there | as `fly` | brakes, returns | — |
| `LANDED`, silent | takes off at the next estimate from where it is, and flies to its waypoint | nothing | as `fly` | nothing | — |

"—" is the action it is doing already. "Its waypoint" is the one it was flying to or holding at
when it was told to hold, return or land. Whenever it flies on from a hold, a return or a landing,
it takes off first if the estimate is on the ground, as it does from the ground at the start.
Returning is to the north and east where it started, at the height it is at once braked, facing
the way it started; from low in a takeoff or a landing, that is low. `tests/actions.rs` tries
every cell but the dashes.

## Settings

`{"profile": "quintic", "limits": {...}, "action": "fly", "ground": 0, "takeoff_height": 2,
"takeoff_hold_seconds": 1}`, with any of them; each is checked when it arrives, and refused
settings change nothing, an action beside them included. A name it does not know is an error.

| Setting | Default | Unit | Must be |
| --- | --- | --- | --- |
| `profile` | `"quintic"` | | see below |
| `limits` | flightstack's | | see below |
| `action` | `"fly"` | | one of the five |
| `ground` | 0, the world's origin | metres down | finite |
| `takeoff_height` | 2, flightstack's and ROScopter's | metres above where it stands | more than zero |
| `takeoff_hold_seconds` | 1, flightstack's and ROScopter's | seconds | 0 or more |

A new profile or new limits apply from the next leg and its brake: the leg being flown goes on as
it was planned, to its end. The takeoff climbs and the landing descends under the same limits as
every leg.

## The node

`offer(&runtime)` registers the kind `path_manager` (`MANAGER`). Its ports are
`estimate: Input<Motion>` (a body's truth or an estimator's estimate), `mission:
Input<[Waypoint], Mission>`, and `trajectory: Output<Trajectory>` and `navigation:
Output<Navigation>`. It runs when either input has something: it takes the newest mission, then
answers every estimate waiting, in order. A refused mission or estimate is the node's error.

```sh
cargo run -p triq-algorithm-path-managers      # a runtime that offers path_manager nodes
```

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

`tests/route.rs` steps a `Route` by hand against a timetable worked out from the legs' durations,
and through each rule above; `tests/actions.rs` tells each action from each phase;
`tests/handovers.rs` flies a mission told a new mission and every action, in mid-leg and in
mid-brake, with every profile, and checks that nothing it sends moves further between two
estimates a millisecond apart than its limits allow; `tests/offer.rs` does it over triq.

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

## What was checked and changed in the route

The route is ported from flightstack's `crates/navigation/src/mission.rs` and ROScopter's
`roscopter/src/navigation/path_manager.cpp`; their behaviour, not flightstack's machinery
(checkpoints, waypoint identities, motion authority, admission).

- **Arriving.** ROScopter goes on to the next waypoint when the estimate is within 1 m of it
  (`path_manager.cpp:68`), mid-leg or not, and starts a hold's wall-clock timer on entering the
  same radius, never cancelled (`:82-91`). flightstack holds only when its leg has ended and the
  estimate is within 0.5 m and 0.035 rad (`mission.rs:1013-1043`, `1105-1109`), and starts the
  hold again whenever it leaves; a vehicle that never arrives is never taken further. Here the
  reference goes on by time, as decided: a hold begins when its leg ends. So a vehicle that
  cannot keep up, for its own speed or a wind, is left behind and catches up only during holds:
  with no holds the follower's error can grow along a whole mission. That is the follower's to
  answer, and one with a timeout gives up when its error does not matter to it.
- **Taking off.** flightstack's takeoff is an option of its settings, off by default, and is not
  decided by the ground: when on, every first waypoint is preceded by a climb to the ground's down
  less the height, or none if higher (`mission.rs:943-948`, `1111-1122`), and its hold ends after
  the estimate has been within 0.15 m and 0.2 m/s for the hold time (`952-999`). ROScopter's is in
  its controller's state machine, from disarmed to a fixed down at 0.5 m/s until within 1 m, then a
  timed hold (`controller_state_machine.cpp:105-154`). Here a mission that starts on the ground
  takes off, and one in the air does not; it climbs from where it stands, and goes on by time.
- **Landing.** flightstack's landing aims 0.5 m below the ground, for ground effect
  (`mission.rs:917-925`), and is landed when the estimate has been within 0.2 m of the ground and
  slower than 0.1 m/s for a second (`927-935`, `1088-1094`); its `docs/navigation.md` says 0.05 m,
  and its code 0.2. ROScopter never lands (`controller_state_machine.cpp:77`). Here the landing
  aims at the ground, as the physics has no ground effect, and it is landed when its leg has ended
  and the estimate is within 0.2 m of the ground; there is no settling time, as what it sends
  then stops and so does the vehicle.
- **Yaw across a half turn.** ROScopter interpolates the headings as typed
  (`path_manager.cpp:219-221`), the long way round from +2.9 to -2.9. flightstack turns each leg the
  short way, but holds after the last waypoint at the waypoint as typed
  (`mission.rs:1035-1036`) and starts each next leg from it (`1031-1033`), while its leg ended on
  the branch it turned to: there its yaw jumps by 2π. Its `hold` takes the estimate's pose
  (`637-640`), and the yaw and position jump to it. Here every hold is at its leg's end and every
  leg starts at the hold, and the yaw never jumps (`tests/route.rs`, `tests/handovers.rs`).
- **`Route::hold_from_velocity`** (`mission.rs:597-622`) brakes from the estimate's pose and
  velocity, with no acceleration, to where it stops, and then flies back to where it was told
  (`profile.rs:35-63`); flightstack's ordinary `hold` sends the estimate's pose at rest, so the
  velocity a follower is told jumps to zero. Here a hold brakes from the last trajectory sent, with
  `Leg::brake`, and holds where the brake stops: nothing jumps, and it does not turn back. Going
  back is the plan's brake-then-return on command loss, an extra not in this crate.
- **A mission that changes in flight.** flightstack starts a new mission's first leg from the
  estimate at rest (`mission.rs:464-502`, `880-915`): the reference jumps from its old leg to the
  vehicle, and its velocity to zero. While it holds, returns, lands or takes off it keeps doing so,
  and at the end of a mission that does not repeat it keeps holding ("an edit preserves that
  hold by policy"). Here a new mission while flying, or holding at a waypoint or at the last,
  brakes from the last trajectory sent and flies the new one; while taking off, holding when
  told, returning or landing, it keeps doing that, and flies the new mission when it is told to.
  flightstack reconciles a mission's waypoints by identity (`517-580`); here a revision is a whole
  mission.
- **`repeat` on a mission of one waypoint.** ROScopter stays (`path_manager.cpp:108-110`).
  flightstack goes round with a leg of no length (`mission.rs:1022-1033`): its hold again, or with
  no hold a new leg every step. Here it stays, holding there; a lap of no hold is not flown again.
  ROScopter repeats unless `hold_last` is set (`:112-117`); here a mission repeats only if it says so.

### Left out of the route

flightstack's `Waiting` phase and motion authority, checkpoints and saving, admission of spline
legs against a vehicle's envelope (`with_acceleration_limit`, `with_admission`), waypoint
identities and staged missions, `ReturnAndLand` (return, then land, are two actions here), and
`Release` (here `go_on`).
