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
where it was told to hold, above where it started, or below the ground. On its way it brakes from
what it was sending (`Leg::brake`, which takes no time from rest) and then flies one leg from
where the brake stops (`Leg::new`). **The reference goes on by time.** A leg takes the time it
takes, and a stay begins the moment its leg ends, whether or not the vehicle has kept up: keeping
up is the follower's work. How far along it is comes from the estimates' times alone, never the
wall clock. So the timetable of a mission can be worked out from its legs' durations, and
`tests/route.rs` does.

**A brake keeps the plan of what it brakes out of.** Each leg and brake keeps the profile and
limits it was planned with, and a brake out of it brakes with those; new settings apply to what is
planned after them. So a brake always starts from a state its own profile and limits made: a
quintic hop at 5 m/s², told in mid-leg to hold under a spline of jerk 2 m/s³, stops 0.18 m on with
its own brake, where a spline's brake from that state ran to 12.8 m/s and 88.8 m.

For each estimate it takes it sends one `Trajectory` and one `Navigation`, both with the
estimate's `time`, from when it first flies a mission. **It is silent** only before then. **Its
end is said, for as long as it lasts:** once it has landed it says so for every estimate, with
`LANDED` and a trajectory that says it has `landed`, at rest where its landing ends, its depth
under the ground, until it is told to fly again, and no other trajectory says so; a follower that
was busy, paused, or came to listen late still hears it. **It takes two to end a flight:** it judges
a landing by how the vehicle moves, and a vehicle that hovers moves as one that stands, so whoever
follows it lets go only once it sees for itself that the ground carries the vehicle, and until then
follows that trajectory down. A manager that goes quiet, paused or dead in the air, has failed, and
its follower holds the place it was told last. It answers every estimate but these: one of the
same time as the last, or less than a second before it, which is passed over; one that is not a
number, which is refused; and one a second or more before the last, of another world, after which
it is silent until it hears a mission. It has landed by the vehicle's stopping, so an estimate that
reads the vehicle more than 0.48 m lower than it is has it landed that much less 0.48 m up (see
Landing below).

- **Starting.** It starts from the vehicle as the estimate has it, braking from the estimate's
  velocity first, so that the first trajectory is where the vehicle is and as fast. Where it
  starts is where it returns to. It faces the way the vehicle faces: the heading of the body's
  front, which is not defined at ±90° of pitch.
- **Taking off needs no decision.** The height it takes off to is `takeoff_height` above the
  ground, whose down is `ground`. A mission that begins lower climbs there first, straight up from
  where its brake stops, at no more than `takeoff_speed` (`TAKING_OFF`), holds there
  `takeoff_hold_seconds` (`TAKEOFF_HOLDING`), and then flies to its waypoint. One that begins at
  that height or above flies at once. So does every setting off again, told to fly from a hold, a
  return or a landing, and a new mission heard in flight. No estimate within some distance of the
  ground decides it: from 0.19 m and from 0.21 m up alike, it climbs to 2 m.
- **Heights from where the vehicle starts.** Every height above is measured from the ground, and
  an estimate's height is off by metres where a vehicle starts, as its receiver's altitude is:
  read 11 m high, a vehicle standing on the ground is taken for one in the air, higher than it
  takes off to, and is sent down to its first waypoint with no takeoff. But an estimate's height
  moves far less than that in a flight. So the path manager can be told how high the vehicle is
  when it first hears of it, `start_height`: 0 for one that stands on the ground, or how high its
  centre rests; 20 for one put 20 m up, which in a simulator is its body's own place. It then
  takes the first estimate's height to be that, and every estimate's to be off by as much as that
  one's was: it takes that much from each estimate's height and adds it to all it sends, so that
  whoever follows it on the same estimate is where the path manager means. The same flight is
  then flown however far off the estimate's height is where it starts (`tests/start_height.rs`),
  and what is left is how far the estimate moves after. It learns this once: from the first
  estimate, from the first of a world that started again, and from the next estimate after it is
  given a new `start_height`, as a person does who has moved the vehicle and tells it where that
  is. Not given, as by default, the estimate's height is taken as it is. A path manager made
  again in flight must be told how high it is, or left untold: told that it stands on the
  ground, it takes where it is for the ground.
- **What it learned there, it lets go of.** What an estimate's height is off by wanders: a
  receiver's slow error comes back to nothing over a quarter of an hour, so what it was where the
  vehicle started says less of it as the flight goes on, and held to for good it is itself an
  error, as large in the end as the one it took out. Given a `start_memory`, in seconds, the path
  manager takes an estimate's height t seconds after it learned it to be off by e^(−t/memory) of
  what it was off by then. How long that should be is whoever estimates the height's to say
  (`triq-algorithm-estimators`' `height_memory`). Only places are moved by it: what it sends
  stays at rest where the route is at rest, and comes down by millimetres a second at the most
  as it lets go. An estimate whose height is off by something that does not wander, as with a
  world's origin given wrong, is taken to be off by less and less. Not given, what was learned
  is kept for good.
- **A takeoff from where the vehicle stands is over where the estimate has it, and no lower.** An
  estimate wanders while its vehicle stands, a tenth of a metre in a second by a barometer's walk,
  and a takeoff's leg starts more gently than that: 2 m at 0.5 m/s is 5 cm up after a second, and
  13 m, as a vehicle that flies on a receiver's altitude is given, 1 cm. Measured from where the
  estimate was when it began, the takeoff is then under its vehicle, which is asked for less than
  its weight and stands until the leg has come past, with its loops learning an error the ground
  holds it to: flown on its own estimate it stood up to 13 s, and once lifted off sideways at
  0.5 m/s. So while the vehicle has not moved, slower than `settle_speed`, the takeoff it woke to is
  moved to where the estimate has it now: over it, and raised to it wherever the leg is lower, so
  that it is asked to rise as the leg rises, from where it is. What the takeoff is moved by is
  less as its leg goes on and nothing where it ends, and once the vehicle moves it is what it was
  then: the takeoff ends where its leg does. A vehicle that is still again under way has its
  takeoff raised to it again, though not moved over it: one that had left the ground, and whose
  estimate then wandered up past a leg that had hardly begun to climb, was asked for less than its
  weight and set down again, and flown on the estimator that reads the GPS's altitude one seed of
  sixteen stood eight of its takeoff's first ten seconds so. It is only ever raised, and by no
  more than the estimate is above the leg, so a vehicle that follows what it is sent exactly, or
  never moves at all, is sent the leg as it was planned (`tests/takeoff.rs`). This is the one place where what it
  sends follows the estimate. A takeoff from a hold in the air, or one begun by a vehicle that
  already moves, is as it is planned.
- **A waypoint.** The leg to it flies no faster than its `speed` or the limits' `max_speed`,
  whichever is less, and turns to its `yaw` the short way as it goes (`FLYING`). It holds there
  for `hold_seconds` (`HOLDING`), or until told `go_on` if `hold_forever`. After the last, a
  mission that repeats goes to the first again; one that does not holds at the last, in the air,
  for ever. A single waypoint that repeats and holds goes round as its hold there again and again.
- **Yaw** is never wrapped. Every hold is at the end of its leg, and every leg starts where the
  hold is, so the yaw runs on past a half turn and never jumps; a repeating mission that turns all
  the way round gains 2π a lap. After a landing, it takes off again from the heading of the
  estimate taken on the branch it landed on.
- **Landing** comes down from where it is, at no more than `landing_speed`, to `landing_depth`
  below the ground (`LANDING`), so that a vehicle whose estimate reads it lower than it is still
  comes down. It has landed once its reference has reached the ground and the estimate has moved
  slower than `settle_speed` for `settle_seconds`. Then it says `LANDED`, with a trajectory that
  says it has `landed`, at rest where the landing ends, `landing_depth` under the ground below
  where it landed, for every estimate until it is told to fly. A follower that has pressed the
  vehicle onto the ground for a settle second, as in an ordinary landing it has, lets go at once,
  and the controller after it, and the body stops its rotors. A vehicle that hovers, as one whose
  follower has failed does, is as slow, and is declared landed too, at any height: nothing a path
  manager hears tells the two apart. Its follower, back, is told the vehicle has landed, follows
  the trajectory down to the landing's depth under the ground, and lets go only once it sees the
  ground carry the vehicle. Read high, the vehicle meets the ground before its reference does,
  stops, and has landed a second after its reference reaches the ground: read 1 m high, 3.9 s
  after it touched, from 3 m up (`tests/ground.rs`). Read low, it comes down to the ground if by
  no more than about 0.48 m with the defaults: the depth, less the 1.7 cm its reference still has
  to go when the vehicle has been slower than 0.1 m/s for a second. Read 1 m low, it has landed
  0.52 m up, and drops that far (`tests/ground.rs`). With 0.1 m of noise in the estimate's height,
  it always takes off and lands on the ground; with noise in its velocity of 0.04 m/s or more, at
  400 Hz, it never has the vehicle slower than 0.1 m/s for a second, and never lands (flown, not
  pinned).
- **The same mission** is the same revision, the same `repeat` and the same waypoints, and
  heard again changes nothing: a planner sends its mission again every second. Anything else is a
  new mission: other waypoints under any revision, as from a planner that started again and counts
  from 0, or the same waypoints under another revision, which says to fly them again. A new mission
  is flown from its first waypoint: at once, braking from the last trajectory sent, while it is
  told to fly; once it has taken off, while it is taking off or holding there; and when it is told
  to fly, while it holds, returns or lands, or is silent.
- **The ground is not a place to hold.** It holds and flies no lower than `min_height` above the
  ground, half a metre by default; only a landing goes lower. A mission with a waypoint lower is
  refused when it is heard, by the waypoint's number, saying to land instead; a `takeoff_height`
  lower is refused with the settings. Settings are checked as settings, alone, and never refused
  for the mission: whatever a leg or a stay is planned for lower than `min_height`, as under a
  ground or a least height that came after the mission, is planned at it, and the node says it
  flies a waypoint of its mission at that height once, when it becomes so, and never in place of a
  refusal. When settings arrive, a stay or a leg
  they leave lower is planned again at that height: it climbs. Told to hold lower, as in a
  landing's last half metre or a takeoff's first, it brakes and climbs straight up to that height
  at no more than `takeoff_speed`, and holds there: a hold told in a landing stops the landing and
  climbs there, if it is lower. Told to return lower, it climbs so first, and then goes home at
  that height. **A leg ends no lower**, and stops there by itself; but a brake goes on further
  than a leg's own stop (a cubic brake 0.75·v·|v|/a, where a trapezoid stops in v²/2a), so where
  a brake from the leg in flight would take it down to lower than `min_height`, as in a descent to
  a waypoint at that height, there is no brake: the leg is let finish, and what it is told, a
  hold, a return, a landing or a new mission, is done from its end, at rest. A landing's leg ends
  under the ground, and is braked; so is a climb, which a brake takes up.
- **A mission it cannot fly** is refused by name, as a `Refusal`, reported on the node, and what
  it was doing goes on: one with no waypoints (`the mission has no waypoints`); a waypoint lower
  than `min_height`; a waypoint with a number that is not finite, a speed of zero or less, or a hold
  of less than no time; a leg from one
  waypoint to the next, or round to the first if it repeats, that cannot be made under the
  settings of the moment, by the waypoint it goes to, as 10 km at 1e-305 m/s, which would take
  longer than any time there is; and a repeating mission that would go round in no time, its
  waypoints all one place, facing one way, with no holds. Each leg is tried when the mission is
  heard. 10 km at 1e-300 m/s can be made, and takes 1.9e304 s: nothing refuses a leg for being slow.
- **Stuck.** The leg from where it is to its next waypoint, as from the height it took off to, is
  only known on the way, and under settings that change. If it cannot be made, the route holds
  where it is (`HOLDING`, -1), answers the estimate, and says why on the node, until it is told to
  fly again, when it tries again: told to fly with the same settings, the try fails, and those
  settings are refused.
- **Time.** An estimate of the same time as the last, or less than a second before it, is passed
  over: nothing is sent for it, and nothing changes. One a second or more before it is of another
  world, which started again: it forgets its mission and where it started, and is silent until it
  hears a mission, whatever its revision. The followers and controllers keep the same rule
  (`triq-algorithm-controllers`' README); so every node passes over the time already flown,
  sending nothing, and a step back of more than a quarter second stops the vehicle's rotors, as
  the body stops them a quarter second after its last wrench. A gap in the estimates is a gap in
  what it sends: the reference went on meanwhile, and the next trajectory is where the timetable
  says. Behind its timetable by more than 100 000 hand-overs from one step to the next, it catches
  up over the estimates that follow.
- **Phases** are those of `triq_message_types::phases`, and the waypoint is the number of the
  one it is flying to or staying at, from 0; -1 while it takes off, holds where it was told or is
  stuck, returns or lands. `WAITING` is not used: nothing in this workspace takes command away from
  a path manager.

## What it is told

Its action is the setting `action`: `"fly"` (the default), `"hold"`, `"go_on"`, `"return"` or
`"land"`. It says what the route is to be doing. `hold`, `return` and `land` are done when the
setting changes to them, from the last trajectory sent and at that trajectory's time, so that what
a follower is told never jumps: a moving reference is braked first. `go_on` is done every time
settings arrive that say it, so that it can be told again at the next waypoint that holds until
told: **every settings message that says `go_on` goes on again**, so change it back to `fly`
before other settings at such a hold. A mission heard while it holds, returns, lands or is landed
is kept, and flown when it is told to fly.

| Phase | `fly` | `hold` | `go_on` | `return` | `land` |
| --- | --- | --- | --- | --- | --- |
| silent, before it flew | sets off at the next estimate | nothing | as `fly` | nothing | lands from where the estimate is, at the next estimate, if the action changes to `land` |
| `TAKING_OFF` | nothing | brakes, holds there, or at `min_height` if lower | nothing | brakes, returns above where it started at that height, or at `min_height` if lower | brakes, lands |
| `TAKEOFF_HOLDING` | nothing | holds there until told to fly | flies to the first waypoint now | holds there, if it started at rest | lands |
| `FLYING` | nothing | brakes, holds there; or, coming down to `min_height`, lets its leg finish and holds there | nothing | brakes, returns; or, coming down to `min_height`, from its leg's end | brakes, lands; or, coming down to `min_height`, from its leg's end |
| `HOLDING` at a waypoint, for its time | nothing | holds there until told to fly | flies to the next waypoint now | returns | lands |
| `HOLDING` at a waypoint, until told | nothing | holds there until told to fly | flies to the next waypoint, or at the last of a mission that does not repeat, nothing | returns | lands |
| `HOLDING`, told to | flies to the waypoint it was flying to or holding at, whose hold comes again | — | as `fly` | returns | lands |
| `HOLDING`, stuck | tries again the way on that could not be made | holds there | as `fly` | returns | lands |
| `RETURNING` | brakes, flies to its waypoint | brakes, holds there | as `fly` | — | brakes, lands |
| `HOLDING`, returned | flies to its waypoint | holds there: nothing changes | as `fly` | — | lands |
| `LANDING` | brakes, flies to its waypoint | brakes, holds there, or at `min_height` if lower | as `fly` | brakes, returns, no lower than `min_height` | — |
| `LANDED`, saying so | sets off at the next estimate, from where it is | nothing | as `fly` | nothing | — |

"—" is the action it is doing already. "Its waypoint" is the one it was flying to or holding at
when it was told to hold, return or land. Whenever it sets off again, it climbs first to the height
it takes off to if it is lower, as it does at the start: from a landing, and from a hold low in a
takeoff, it takes off again. Returning is to the north and east where it started, at the height it
is at once braked, facing the way it started; from low in a takeoff or a landing, it climbs
straight up to `min_height` first, and then goes home at that height. A hold from lower climbs to
`min_height` first, straight up, and is `HOLDING` all the while (`tests/heights.rs`). In a
`TAKEOFF_HOLDING`, it is above where it started only if it started at rest: where it started is
where the estimate was, and the climb starts where the brake from there stopped.
`tests/actions.rs` tries every cell but the dashes and the stuck row, whose `fly` `tests/route.rs`
tries.

**A path manager made again** while its vehicle flies is silent, as before its first mission, and
its follower holds the place it was told last. Told to land, a change of its action, it lands at
the next estimate from where the estimate has the vehicle, braking from the estimate's velocity
first; on the ground that is a landing that ends at once, and harms nothing. Told to hold or to
return, it does nothing: the follower already holds, and a standing vehicle told to hold must not
hop. Settings given at the start, or again unchanged, do nothing: so a vehicle whose manager was
made again with `land` in its settings is landed by telling it `hold`, and then `land`. A manager
made again that hears a mission flies it from its first waypoint, on the ground or in the air,
whatever the vehicle was doing: made again with `fly` in its settings, it does so as soon as its
planner sends the mission again (`tests/actions.rs`).

## Settings

**Change one setting with `triq change`.** `triq change <runtime>/manager '{"action": "land"}'`
changes the settings it names and leaves the rest as they are (`Runtime::change_params`).
`triq set` gives the node all of its settings, and what it leaves out is its default again: the
same message sent with `set` also puts `ground`, the takeoff and landing settings, the profile and
the limits back to their defaults. Each is checked when it
arrives, and refused settings change nothing, an action beside them included. A name it does not
know is an error.

| Setting | Default | Unit | Must be |
| --- | --- | --- | --- |
| `profile` | `"quintic"` | | see below |
| `limits` | see below | | see below |
| `action` | `"fly"` | | one of the five |
| `ground` | 0, the world's origin | metres down | finite |
| `takeoff_height` | 2, flightstack's | metres above the ground | more than zero |
| `takeoff_speed` | 0.5, flightstack's | metres per second | more than zero |
| `takeoff_hold_seconds` | 1, flightstack's | seconds | 0 or more |
| `landing_speed` | 0.4, flightstack's | metres per second | more than zero |
| `landing_depth` | 0.5, flightstack's | metres below the ground | 0 or more |
| `settle_speed` | 0.1, flightstack's | metres per second | more than zero |
| `settle_seconds` | 1, flightstack's | seconds | 0 or more |
| `min_height` | 0.5 | metres above the ground | more than zero, and no more than `takeoff_height` |
| `start_height` | `null`: the estimate's height is taken as it is | metres above the ground the vehicle is when it is first heard of | 0 or more, or `null` |
| `start_memory` | `null`: what was learned there is kept for good | seconds over which it is let go of | more than zero, or `null` |

**`min_height`** is chosen here, as neither reference has one, for clearance: the reference quad's
centre rests 0.1 m up, so half a metre is 0.4 m clear of resting, four times the tenth of a metre
of noise an estimate of height has (`tests/ground.rs` flies with it). The ground's effect on its
rotors is no reason for it: by Cheeseman and Bennett's 1/(1 − (R/4z)²), with R = 0.19 m, it is 0.91%
of their thrust there, and would be 2.6% at 0.3 m, still nothing. A vehicle of another size gives
its own.

A new profile or new limits apply to what is planned after them, and a brake out of what is being
flown brakes as that was planned. Every leg keeps its limits, the takeoff and the landing their
speeds as well. A brake keeps the acceleration and yaw limits, but not quite the speed: a spline's
brake passes its start's speed by what its acceleration adds while it is brought to rest, up to
0.475 m/s at the defaults. A scan of spline legs from 3 m to 40 m, each told to hold at 400 moments,
found its brakes past `max_speed` by no more than 0.016 m/s, as a leg's speed is highest where its
acceleration is least.

## The node

`offer(&runtime)` registers the kind `path_manager` (`MANAGER`). Its ports are
`estimate: Input<Motion>` (a body's truth or an estimator's estimate), `mission:
Input<[Waypoint], Mission>`, and `trajectory: Output<Trajectory>` and `navigation:
Output<Navigation>`. It runs when either input has something: it takes the newest mission, then
answers every estimate waiting, in order. A refused mission or estimate is the node's error, and
so is why it is stuck, while it is. That it flies a waypoint at `min_height`, lower under settings
that came after its mission, is said once, when it becomes so; in a run that refuses something,
the refusal is said, and that in the next.

```sh
cargo run -p triq-algorithm-path-managers      # a runtime that offers path_manager nodes
```

## How a mission is flown with them

`Leg::new(profile, start, finish, limits)` is a leg from rest to rest. A moving start is never
flown to a place in one curve: `Leg::brake(profile, &start, limits)` brings it to rest where it
naturally stops, and the next leg starts from that brake's `Leg::finish()`.

Both are settings. `Profile` is `"quintic"` (the default), `"trapezoidal"`, `"spline"`, or
`{"spline": {"max_jerk": 20, "max_snap": 100}}` with either of the spline's limits. `Limits` is
`{"max_speed": 3, "max_acceleration": 2.5, "max_yaw_rate": 0.3, "max_yaw_acceleration": 0.5}`
with any of them. Those defaults are flightstack's, but for the acceleration: its `RouteConfig`
flies at 3 m/s, and its spline was flown at 0.3 rad/s, 0.5 rad/s², 20 m/s³ and 100 m/s⁴. Its
5 m/s² is more than the cascade's quadcopter has: (0.85 / 0.65 - 1) g = 3.0 m/s² up at its most
throttle, 3.8 down at its least, and 4.6 across at its 25° of tilt; 2.5 m/s² is less than all
three. A name or a field it does not know is an error, not a default, and a limit that is not a
finite number more than zero is refused by its name: "max_snap is 0: it must be a number more
than zero".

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

**A brake goes on further than a leg's own stop**, so the route takes none that would come down
lower than `min_height` (above, "The ground is not a place to hold"). At the defaults, coming down
9.5 m at 3 m/s a trapezoid stops in 1.8 m at 2.5 m/s², and its brake from the end of its cruise
goes on 2.7 m.

```sh
cargo test -p triq-algorithm-path-managers
```

`tests/route.rs` steps a `Route` by hand against a timetable worked out from the legs' durations,
and through each rule above; `tests/actions.rs` tells each action from each phase;
`tests/handovers.rs` flies a mission told a new mission and every action, in mid-leg and in
mid-brake, with every profile, and checks that nothing it sends moves further between two
estimates a millisecond apart than its limits allow; `tests/ground.rs` takes off and lands a
vehicle whose estimate of its height is biased or noisy; `tests/start_height.rs` flies the same
flight on estimates whose heights are metres off, told where the vehicle starts; `tests/takeoff.rs` takes off a vehicle
whose estimate wanders while it stands; `tests/heights.rs` holds it no lower than
`min_height`; `tests/settings_in_flight.rs` tells it new
settings in mid-leg and mid-brake, and a random walk of settings, actions and missions in which
nothing passes the larger of two sets of limits; `tests/offer.rs` does it over triq.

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
  timed hold (`controller_state_machine.cpp:105-154`). Here, as flightstack, a mission that begins
  lower than the takeoff height above the ground climbs there and holds, and one at it or above
  flies; so does every setting off again, which mends a hold in mid-takeoff that then flew on
  without the rest of its climb. The first port decided it by an estimate within 0.2 m of the
  ground, so that an estimate's bias or noise decided whether it took off: the review found that
  with 0.1 m of noise a mission on the ground skipped the takeoff 17% of the times, and that from
  0.21 m up it flew a straight line off the ground. Its hold goes on by time, not by the estimate settling.
- **Landing.** flightstack's landing aims 0.5 m below the ground, for ground effect
  (`mission.rs:917-925`), and is landed when the estimate has been within 0.2 m of the ground and
  slower than 0.1 m/s for a second (`927-935`, `1088-1094`); its `docs/navigation.md` says 0.05 m,
  and its code 0.2. ROScopter never lands (`controller_state_machine.cpp:77`). Here, as flightstack,
  the landing aims 0.5 m below the ground, at 0.4 m/s, and it has landed once its reference has
  reached the ground and the vehicle has been slower than 0.1 m/s for a second, but not by a height:
  so an estimate that reads low still comes down, and one that reads high does not push into the
  ground for ever. The first port landed by an estimate within 0.2 m of the ground, and went silent
  a metre up with an estimate a metre low. Landed, what it sends stops, and so does the vehicle.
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
- **A brake keeps the plan of what it brakes out of.** The first port braked with the settings of
  the moment. Settings are replaced whole, so `{"action": "land"}` told to a spline made it a
  quintic, and a spline of another jerk braked a quintic's state, which no spline made: the review
  found a 2 m hop at 5 m/s² told `{"profile": {"spline": {"max_jerk": 2}}, "action": "hold"}` at
  its most acceleration run to 12.8 m/s and hold 88.8 m on, and told to land end 89.4 m away. Here each
  leg and brake keeps its plan, and a brake out of it brakes with that.
- **Time.** The first port started again on any estimate older than the last, and went silent in
  the air for a step back of a microsecond. Here only one a second or more older is of another
  world; one less older, or of the same time, is passed over, as the cascade's node does.
- **What the defaults ask of a vehicle**, now that `max_acceleration` is 2.5 m/s², below the
  cascade quadcopter's 3.0 up, 3.8 down and 4.6 across. A takeoff of 2 m at 0.5 m/s takes 7.5 s,
  at no more than 0.21 m/s²; a quintic hop of 1 m takes 1.52 s, at 2.5 m/s² and 1.23 m/s; a landing
  from 2 m, 2.5 m at 0.4 m/s, takes 11.72 s, at 0.11 m/s², and passes 0.1 m above the ground at
  0.33 m/s, where the first port passed it at 0.93 m/s. A quintic brake from 3 m/s takes 1.8 s and
  2.7 m at 2.5 m/s², a spline's 2.6 s and 3.9 m. Every quintic leg shorter than 5.9 m uses all of
  its 2.5 m/s², where at 5 m/s² every one shorter than 3.0 m used all of 5.
- **A mission that changes in flight.** flightstack starts a new mission's first leg from the
  estimate at rest (`mission.rs:464-502`, `880-915`): the reference jumps from its old leg to the
  vehicle, and its velocity to zero. While it holds, returns, lands or takes off it keeps doing so,
  and at the end of a mission that does not repeat it keeps holding ("an edit preserves that
  hold by policy"). Here a new mission while flying, or holding at a waypoint or at the last,
  brakes from the last trajectory sent and flies the new one; while taking off, holding when
  told, returning or landing, it keeps doing that, and flies the new mission when it is told to.
  flightstack reconciles a mission's waypoints by identity (`517-580`); here a mission is a whole,
  the same only when its revision, its repeat and its waypoints are. The first port took the same
  revision for the same mission, so that a planner started again, counting from 0, was not heard.
  Each leg between its waypoints is tried when it is heard, as flightstack's `Mission::validate`
  checks its waypoints (`34-40`, `77-82`), so that one that cannot be made is refused at once,
  not found at its hand-over in the air.
- **`repeat` on a mission of one waypoint.** ROScopter stays (`path_manager.cpp:108-110`).
  flightstack goes round with a leg of no length (`mission.rs:1022-1033`): its hold again, or with
  no hold a new leg every step. Here one that holds stays, its hold again and again, and one with
  no hold, which would go round in no time, is refused when it is heard, as is any repeating
  mission whose waypoints are all one place, facing one way, with no holds. ROScopter repeats unless
  `hold_last` is set (`:112-117`); here a mission repeats only if it says so.

- **A silence is not a goodbye.** Landed, the first port went quiet, and that was all it had to say
  the flying was over; a manager paused, or whose program died, in the air said the same, and its
  follower, then the controller, let go, and the vehicle fell: silent for 2 s at 3 m up, it hit the
  ground at about 7 m/s. Then the trajectory sent with `LANDED` said it had `landed`, once; the
  review of that found that one message is one chance: a follower paused at touchdown acted on it
  30 s late, the rotors stopping 0.98 m up, and a follower busy across `LANDED` with its manager's
  program stopped just after never heard it. Now it says so for every estimate while it is landed,
  and the followers hold the place they were told last on a silence (`triq-algorithm-controllers`'
  README says what a vehicle then does). It said `LANDED` of a vehicle hovering with a failed
  follower; mended, for one round, to say it only of a vehicle no higher than the landing's depth,
  that guarded nothing where it was needed: with the depth of 12 m a flight on a receiver's
  altitude needs, the follower paused in a 12 m hold, it said `LANDED` 57 s after it was told to
  land, and the follower, back, let the vehicle fall 21.3 m with the estimate 9 m low, 11.9 m with
  it right, and 2.5 m with it 9 m high; and an estimate reading the vehicle 0.4 m high never landed.
  Now it takes two to end a flight: the manager says `LANDED` of a vehicle that has stopped, at any
  height, at rest where its landing ends, its depth under the ground; a follower lets go only once
  it sees for itself that the ground carries the vehicle, and until then follows that down. Where
  it said `LANDED` at rest where its reference was as the vehicle settled, just under the estimated
  ground, a follower whose estimate read the vehicle low pressed it so gently that its rotors turned
  on the ground for 11 s (read 0.15 m low) to 111 s (0.45 m low) before it saw the ground; and one
  brought back to a false `LANDED` with its estimate 3 m or 9 m low was brought down only to the
  estimated ground, and hovered there. A manager paused in the last half metre of a landing leaves
  the vehicle hovering a few decimetres up, or on the ground with its rotors turning, until it is
  resumed; one that dies there, for good: from the ground it cannot be told apart.
- **A brake that would end too low.** Told to hold, to return or a new mission while coming down
  to a waypoint at `min_height`, it braked, and the brake went on further than the leg's own stop:
  its reference went down to 0.31 m with the quintic profile from 3 m, to -0.34 m (under the
  ground) with the trapezoidal from 10 m, and to -0.44 m with the spline from 3 m; flown, the
  vehicle hit the ground at 1.39 m/s, and then climbed back to 0.5 m. Now where a brake would come
  down lower than `min_height`, there is none: the leg in flight, which ends no lower, is let
  finish, and what was told is done from its end. Told so at every moment of such descents, with
  each profile, from 10 m and from 3 m, its reference goes no lower than half a metre
  (`tests/heights.rs`); flown, the vehicle no lower than 0.50 m. The decision said "where the brake
  from here would end lower than the least height"; it is taken here only of a brake that comes
  down, as a descent's does. A brake from a climb, as in a takeoff told to hold 0.2 m up, ends
  lower than the least height too, but above where it began, and is taken: the hold then climbs to
  the least height, as before, where letting the takeoff finish would have climbed on to 2 m.
- **A manager made again in the air** was silent, as before its first mission, and from silence
  `land`, `hold` and `return` did nothing: with `land` or `hold` in its settings the vehicle hovered
  for ever where its follower held it, and telling it to land changed nothing. Now from silence an
  action that changes to `land` lands from where the next estimate has the vehicle. Flown, made
  again 6.6 m up in a leg with `hold` in its settings and then told to land, it comes down and
  lands; with `land` in its settings it hovers until told `hold` and then `land`.
- **The node's report of a low waypoint** was said in every run, up to 400 times a second, and
  over a refusal of the same run; removed altogether, no test noticed. Now it is said once, when
  it becomes so, and never in place of a refusal (`tests/offer.rs`).
- **Resuming makes the vehicle lunge.** The timetable runs on while the manager, or its follower,
  is paused, and when it is resumed the vehicle chases its reference: the review measured up to
  7.6 m/s after a leg and 9.5 m/s after a climb, past the tilt limit (27.8° against 25°), with a
  step of up to 13 N of thrust. How a reference that has run away is taken up again is this
  crate's to decide, and is not decided here.

- **The ground is not a place to hold.** The manager landed by coming down below the ground until
  the vehicle stopped, and nothing else it did knew where the vehicle rests. So when the whole
  stack was flown together, a waypoint at a down of 0, which is the path planner's default
  `position`, took off to 2 m, came back down to the ground, and sat there at rest with its rotors
  at 375 rad/s (about 32 N), `HOLDING` for ever and never `LANDED`; and `hold` told in the last
  centimetres of a landing did the same, at 386 rad/s. Nothing was refused or reported. Now it
  holds and flies no lower than `min_height` (above): that waypoint is refused, saying to land
  instead, and that hold stops the landing and climbs to half a metre. The path planner's default
  waypoint is now one the manager refuses: a default of the takeoff height, a down of -2, would
  take off and hold there. Its review found three faults more, mended: a return told 0.3 m up,
  home 30 m away, flew all of 1,264 samples between 1 m and 29 m out under half a metre, lowest
  0.27 m, where it now climbs first; new settings with `min_height` 1 m, or `ground` -0.3, left a
  hold at 0.665 m where it was, where it now climbs; and `{"action": "land", "min_height": 1}`, with
  a waypoint at 0.6 m in the mission, was refused whole, where now settings are never refused for a
  mission.

### Left out of the route

flightstack's `Waiting` phase and motion authority, checkpoints and saving, admission of spline
legs against a vehicle's envelope (`with_acceleration_limit`, `with_admission`), waypoint
identities and staged missions, `ReturnAndLand` (return, then land, are two actions here), and
`Release` (here `go_on`).
