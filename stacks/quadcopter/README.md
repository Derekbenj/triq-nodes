# triq-stack-quadcopter

One program that hosts a physics world and every kind of node of a flight stack on one runtime,
and offers a whole quadcopter, its body and its stack, as one kind: `quadcopter_truth`. Each one
made is another quadcopter in the same world, with its own stack.

```
                     ┌──────────────────────── alpha, a quadcopter_truth ────────────────────────┐
alpha.planner ─mission─▶ alpha.manager ─trajectory─▶ alpha.follower ─command─▶ alpha.cascade ─wrench─▶ alpha.body
                            ▲ estimate                  ▲ estimate                ▲ estimate               │
                            └───────────────────────────┴─────────────────────────┴──────── state ◀────────┘
```

Every node that wants an estimate hears the body's own `state`: the truth. A kind that flies on
an estimator's estimate is the same wiring with the estimate in place of the state
(`Quadcopter::flown` in `src/quadcopter.rs`), and is not here yet.

```sh
cargo run --release -p triq-stack-quadcopter [runtime name]     # runtime "quadcopter" by default
cargo test -p triq-stack-quadcopter
cargo run --release -p triq-stack-quadcopter --example cost      # what quadcopters cost, below
```

In a program of your own, `runtime(name)` makes a runtime with the pool the stacks run in, and
`offer(&runtime, WorldSettings::default())` offers every kind and gives back the world to step:

```rust
let runtime = triq_stack_quadcopter::runtime("quadcopter")?;
let mut world = triq_stack_quadcopter::offer(&runtime, Default::default())?;
world.run() // or world.step() from a loop of the program's own
```

## From nothing to two quadcopters

Each of these was typed against the program, with the `triq` tool built from the triq this
workspace pins (`cargo build --release -p triq --bin triq`), on runtimes of other names; the Bevy
simulator was one started as `triq-simulator-bevy <name> --headless`, so whether it draws them
was not seen, only that its `bodies` node heard the world's lists and reported nothing wrong.

```sh
cargo run --release -p triq-stack-quadcopter                      # runtime "quadcopter"
cargo run --release -p triq-simulator-bevy                        # runtime "bevy", a window
triq connect quadcopter/world/bodies bevy/bodies/bodies           # Bevy draws every body of the world

triq spawn quadcopter quadcopter_truth alpha                      # alpha.body, alpha.planner, ... on the ground at the origin
triq spawn quadcopter quadcopter_truth bravo                      # beside it, 1.07 m east: it stands with its rotors still
triq set quadcopter/alpha.planner '{"waypoints": [{"position": [5, 0, -3], "hold_seconds": 5}, {"position": [5, -4, -3]}]}'
triq set quadcopter/bravo.planner '{"waypoints": [{"position": [5, 5, -2], "hold_seconds": 5}, {"position": [0, 5, -2]}]}'
```

Within a second each planner sends its mission, and each quadcopter takes off to 2 m up, holds a
second, flies its waypoints and holds at its last for ever. Places are metres north, east and
down from the world's origin, so 3 m up is a down of -3. Then:

```sh
triq set quadcopter/alpha.manager '{"action": "land"}'            # it comes down where it is, lands, and its stack goes quiet
triq set quadcopter/alpha.manager '{"action": "fly"}'             # it takes off again, to the waypoint it was at
triq remove quadcopter/bravo.body                                 # and bravo.planner, bravo.manager, bravo.follower, bravo.cascade
```

The manager's other actions are `"hold"`, `"go_on"` and `"return"`, as
`algorithms/path-managers`' README says.

**Settings are replaced whole.** Until triq can change one setting at a time, a `triq set` gives a
node all of its settings, and what it leaves out is its default again. The commands above work
because the planner's settings are its mission, and the group gives the manager every one of its
defaults: `{"action": "land"}` changes the action and nothing else. A set of the follower must
carry `"induced_drag": 0.05` with it, which the group gives it (below).

**Names.** A quadcopter called `alpha` is the nodes `alpha.body`, `alpha.planner`,
`alpha.manager`, `alpha.follower` and `alpha.cascade`, in the group `alpha`. triq's whole name of a
node is at most 32 characters, so a quadcopter's name is at most 23 (`LONGEST_NAME`), 32 less
`.follower`. A longer one is refused, by the member that does not fit, and nothing is made:
`node name "a_name_far_too_long_to_use.planner" must be 1 to 32 letters, digits, '_', '-' or '.'`.
triq removes a node at a time, so a quadcopter is removed by removing its five.

## The kind and what it gives each node

A node of a group takes the settings its group gives it, not those of the request that made the
group, so a quadcopter is made with these (`Quadcopter::default()`), standing on the ground at the
world's origin, or east of whatever stands there (the world moves a body that would start inside
another east by its size). Its planner has no waypoints, so nothing flies until it is given a
mission. The body is the world's to run, on the program's own thread; the other four run in the
pool `stack`.

| Node | Kind | Crate | Settings the group gives it that are not its crate's default |
| --- | --- | --- | --- |
| `body` | `multirotor` | `triq-physics-rapier` | none: the reference multirotor, 3.5 kg, at the origin, `timeout` 0.25 s |
| `planner` | `path_planner` | `triq-algorithm-path-planners` | none: no waypoints |
| `manager` | `path_manager` | `triq-algorithm-path-managers` | none, so that a person's `{"action": ...}` keeps the rest |
| `follower` | `trajectory_follower` | `triq-algorithm-controllers` | `induced_drag` 0.05 s/m, the body model's own, in place of 0: it feeds the rotors' drag forward |
| `cascade` | `controller_cascade` | `triq-algorithm-controllers` | none |

**Why the follower feeds the drag forward.** The reference multirotor's rotors hold it back by
their thrust times 0.05 s/m times its speed across their discs, c = 0.49 m/s² per m/s near hover.
Fed nothing of it, the follower holds the vehicle on its path only by falling behind it, c·v over
its position loop's 1.5 m/s² per m, and its integral, 0.01 per m s, learns what it fell behind.
Fed the body's `induced_drag`, what is left is the cascade's lag in tilting. Flown as plain structs
(`tests/flights.rs`), the farthest from the reference:

| Flight | Fed nothing | Fed the drag |
| --- | --- | --- |
| the square of 5 m at 3 m up, at the default limits, 400 Hz | 0.556 m | 0.301 m |
| the same at 100 Hz; at 400 Hz a step late; at 100 Hz a step late | 0.555, 0.557, 0.563 m | 0.300, 0.306, 0.321 m |
| told to return in mid-leg, to hold and to go on | 0.664 m | 0.301 m |
| 30 m north at the default speed | 0.994 m, and 6.2 cm past the waypoint 6 s into its hold, 3.8 cm after 80 s | 0.064 m, and within 5 mm of it |

What it costs: fed the drag, the vehicle no longer lags its path, and so arrives past a waypoint by
the cascade's lag, 0.25 m at the end of a 5 m leg against 0.47 m short with none; it is within 5 cm
of it 2.5 s into its hold, against 3.7 s. It tilts 21° at most on the square, against 18°. A wrong
value is worse than none (`algorithms/controllers`' README): the setting is the body model's own,
taken from `BodySettings::default()`, so a body made with another `induced_drag` needs the follower
given the same.

## What was checked

For every pair of nodes on one wire, that what one sends is what the other takes, and that every
default is one the reference vehicle can fly.

| Wire | What fits |
| --- | --- |
| `planner/mission` → `manager/mission` | `[Waypoint]` with `Mission`, once a second of the wall clock, the same revision again and again; the manager takes the same revision, waypoints and repeat as the same mission. Both refuse a waypoint whose numbers are not finite, whose speed is not more than 0 or whose hold is less than none. The planner is the only node on the wall clock: a mission reaches the manager up to a second after it is set. |
| `body/state` → `manager/estimate` | a `Motion` every step, its `time` the world's; the manager's heading is the body front's, as the follower's and the cascade's are. Its `ground` is 0, where the world's ground is, and the body's centre rests 0.1 m above it: the manager takes off to 2 m above the ground, which puts the body's underside 1.9 m up, and takes a body resting there as a vehicle read 0.1 m high, as its README allows. Landing, its reference passes the centre's resting height and goes on to the ground, which it reaches 0.36 s later, and the vehicle has stood still since it touched: it has landed a second after that, 1.36 s after touching down (worked out, and flown). |
| `manager/trajectory` → `follower/trajectory` | a `Trajectory` for each estimate, with its time, north-east-down, its yaw unwrapped, which the follower brings within half a turn of the heading. The follower follows one until it is 0.5 s old in the estimates' time; the manager sends one for every estimate while it flies, and none once it has landed. |
| `body/state` → `follower/estimate`, `cascade/estimate` | the same `Motion`. Each takes `dt` from the estimates' times, up to 0.1 s: a step is 2.5 ms at 400 Hz and 10 ms at 100 Hz. |
| `follower/command` → `cascade/command` | mode `ATTITUDE_YAW_RATE_THRUST`: roll, pitch, a yaw rate about the body's down and a thrust in newtons, as the cascade takes them. Both are for 3.5 kg under 9.81 m/s², the body model's mass and the world's gravity. The cascade holds roll and pitch to 25°, the yaw rate to 60°/s and the thrust from 21.13 to 44.90 N (its throttle from 0.4 to 0.85 where 0.65 hovers), and the follower's loops are held to what those make level. The cascade follows a command for 0.5 s. |
| `cascade/wrench` → `body/wrench` | force `[0, 0, -thrust]` and torque along the body's axes, as the multirotor takes them; the body acts on the newest for its 0.25 s. Its rotors make up to 35.9 N each, 143.8 N in all, so the cascade's most thrust is 31% of them, and its least, 21.13 N, is more than the 0 they can make. At hover they make 6.1 N m about the front or the right, and 0.64 N m about down, without changing their thrust; past that the allocation raises the thrust to make the torque. The cascade may ask 10 N m about each axis; on the flights here it asked at most 0.66 N m about the front and right and 0.05 N m about down, at 32.7 to 37.8 N of thrust. |

**The path legs against the vehicle.** The legs' 2.5 m/s² is less than the 3.0 m/s² up its most
thrust makes, the 3.77 m/s² down its least lets it fall at, and the 4.57 m/s² across its 25° of tilt
makes; at their 3 m/s the rotors' drag is 1.47 m/s² more across, which the follower now asks for.
On the square it tilts 21° at most. A landing comes down at no more than 0.4 m/s and 0.11 m/s²
(`algorithms/path-managers`' README), far within what its least thrust lets it.

**How it comes down on rapier's ground.** The world's ground is stiff: a body landing on it is
stopped within the step it touches in, or the one after. So a quadcopter touches down at the speed
its reference has where it passes the centre's resting height: told to land from 3 m up, 3.5 m in
16.41 s, 0.289 m/s, which the plain flights fly (0.2894 m/s); from 2 m up, 2.5 m in 11.72 s,
0.334 m/s, which rapier's world over triq flies (`tests/quadcopters.rs`, 0.3344 m/s on each of
five runs). It rests 0.1 m up, and does not tip: to lift a corner at the cascade's least thrust
takes about (34.3 − 21.1) N times 0.37 m, 4.9 N m, and no flight here asks for more than
0.66 N m. Landed from 3 m up over triq, it tilted 5e-4 rad as it touched, and then lay level to
1e-17 rad and still to 1e-15 m/s.

**What was found, and how it stands.**

- The follower's default feeds no drag forward, and with the legs' default speed that left the
  vehicle 0.56 m behind its path, and 6 cm past a waypoint for over a minute after a long leg, as
  its integral learned the drag. Resolved: the group gives it the body's `induced_drag` (above).
- Over triq the body's state reaches the manager, the follower and the cascade at once, and each
  answers it at once: the follower with the trajectory worked out from the state before, and the
  cascade with the command worked out from the state before. The plain flights fly that too
  (`Delivery::Late`): 5 mm more at 400 Hz, 20 mm at 100 Hz. It stands.
- The world's ground is at down 0 and the body's centre rests 0.1 m above it, which the manager's
  default `ground` takes as a vehicle read 0.1 m high: it lands 1.36 s after touching down. A
  `ground` of -0.1 would land it 0.36 s sooner, but would be undone by the first `{"action": ...}`
  a person sets, as settings are replaced whole. It stands.
- `triq-algorithm-controllers` keeps the rule its nodes follow for time and timeouts
  (`following.rs`) to itself, so the plain flights say it again (`tests/support/plain.rs`,
  `Following`): if the crate's rule changes, this copy will not. It stands.
- The cascade's 10 N m about down is far more than the rotors make there, 0.40 N m at its least
  thrust: asked for more, as after a large error of heading, the allocation raises the thrust to
  make it, and the vehicle climbs. Nothing flown here comes near (0.05 N m). It stands.
- `Physics::run`, woken late, steps without waiting until it has caught up, and the stacks do not
  answer between those steps: the body flies them on the wrench it heard last. The stacks answer a
  step in a tenth of a millisecond (below), so it matters only when the program is not run for some
  milliseconds. It stands.
- triq refuses a name too long for the group by the first member that does not fit, not by the
  23 characters a quadcopter has, and removes a quadcopter only node by node. They stand.

## What it costs

A quadcopter is no threads of its own. The program has six however many quadcopters it has: its
own, which steps the world, triq's, which serves requests, and the pool's four (`THREADS`), one for
each node of a quadcopter that the runtime runs, so that one quadcopter's four answer together;
more quadcopters share them, each node keeping one thread. A quadcopter's step costs the world
about 5 µs, standing on the ground (its contacts) or flying, and its stack answers within a tenth
of a millisecond after it, where at 400 Hz a step is 2.5 ms. From `--example cost`, which steps the
world as fast as the stacks answer, 2,000 steps standing and 4,800 flying, on an Apple M5 that was
running other builds (load 5 to 10):

| Quadcopters | Threads | Standing: a step | Flying: a step | Flying: after the step, until every stack has answered |
| ---: | ---: | --- | --- | --- |
| 1 | 6 | 12 µs, p99 17 | 9 µs, p99 43 | 1 µs, p99 21, most 40 |
| 5 | 6 | 26 µs, p99 34 | 24 µs, p99 29 | 12 µs, p99 32, most 53 |
| 20 | 6 | 104 µs, p99 127 | 93 µs, p99 111 | 22 µs, p99 65, most 173 |

The first step, which seats each body east of those already there, is the slowest: 0.7 ms for one,
0.8 ms for five and 3.4 ms for twenty. At a load of 50 the answers took 23 to 35 µs, p99 under 0.11 ms.

## How it is proven

**The flights, as plain structs** (`tests/flights.rs`, `tests/support/plain.rs`), deterministic,
with no runtime and no clock: the reference multirotor of `triq-models`, `multirotor::step` on
`rigid::step`, and the planner's `Plan`, the manager's `Route`, the `Follower` and the `Cascade`,
each with what `Quadcopter::default()` gives it, stepped together at 400 Hz. Every node hears the
body's motion as its estimate, the follower and the cascade with their nodes' rule for time, the
planner sends its mission once a second, and a person's commands are given as `triq set` gives
them, the rest of the settings their defaults. `rigid.rs` has no ground, so the loop has one: after
a step, a body whose box would reach below down 0 is put on the ground as rapier's stiff contact
leaves a box resting on it, level, facing as it did, its centre half its height up, and still. That
stops a landing within the step, as the world does, and holds the body while its thrust is less
than its weight.

| Flight | Promised | Flown |
| --- | --- | --- |
| standing, no mission | nothing sent, rotors still | nothing, 0 rad/s, the body unmoved |
| the square: four waypoints 5 m apart at 3 m up, each held 5 s | its phases; within 0.35 m of its reference; within 5 cm of each hold by its end | 0.301 m; 0.9 cm at most |
| the same at 100 Hz, and with each node a step late, at either rate | the same | 0.300, 0.306, 0.321 m |
| told to land 5 s into the last hold | touches down at 0.289 m/s ± 0.01; landed 1.361 s after ± 0.05; the last command 0.5 s and the last wrench 1.0 s after; the rotors under 0.01 rad/s 1.5 s after; at rest on the ground | 0.2894 m/s, as promised |
| told to return in mid-leg, to hold on the way home, and to go on | its phases; each place nearer home; the bounds above | 0.301 m |
| a second mission in mid-leg | its new waypoints held, facing their yaws within 0.02 rad | 0.301 m |
| 30 m north | the bounds above | 0.064 m |

The bound of 0.35 m is worked out, not flown: the follower's position loops as a linear system
asking, through the cascade's attitude loop (ω_n = 7.9 rad/s, ζ = 0.63) and the rotors' 0.02 s,
for the acceleration of a quintic leg at the default limits and the drag fed forward, fall at most
0.303 m behind it, along legs of 4.5 to 5.1 m; a step late at 100 Hz, 0.327 m. Each flight is
flown again with the wrench's thrust pushing down, with each torque the other way round, and with
the trajectory's down taken for up, and every one of those fails what its flight promises.

**Over triq** (`tests/offer.rs`, `tests/quadcopters.rs`), on runtimes of the tests' own, named by
the process, with the library's own `offer` and the world stepped by the test. Each step waits
until every quadcopter that answered the step before has answered it, for up to 2 s, so that a
flight does not hang on how busy the machine is: idle it answers in a tenth of a millisecond.
Each test's other deadlines are in its file: ten seconds for a planner, which sends once a second,
to have its mission heard; a minute of world time for a flight of some fifteen seconds; five
minutes of the wall clock for any flight.

- The kind is offered with every kind it is made of; one made is its five nodes in its group,
  wired as the diagram says, its four in the pool and its body the world's, each showing the
  settings `Quadcopter::default()` gives it.
- A name of 23 characters is made; one of 24 is refused, saying why, and leaves nothing.
- A runtime with no pool `stack` is refused by `offer`.
- Two stand apart, 1.0655 m, and each flies to its own waypoint and holds there within 5 cm, while
  the other stands unmoved and its stack sends nothing; both are in the world's list.
- One told to land, as the README tells it, touches down at its reference's speed, rests on the
  ground, and its last wrench is a second after it landed.
- One removed, node by node, is gone from the world's list and from the runtime.

## Files

| File | What it is |
| --- | --- |
| `src/lib.rs` | `offer()`, `runtime()`, `QUADCOPTER_TRUTH`, `POOL`, `THREADS` |
| `src/quadcopter.rs` | `Quadcopter`, the settings the group gives each node, and its wiring: `on_truth()`, by way of `flown()` |
| `src/bin/triq-stack-quadcopter.rs` | the program |
| `examples/cost.rs` | the measurements above |
| `tests/flights.rs` | the flights as plain structs; `tests/support/plain.rs` is the loop |
| `tests/offer.rs`, `tests/quadcopters.rs` | the kind over triq; `tests/support/bench.rs` is the test's node and its waits |

## Left out

The sensors and the estimator, and the kind that flies on the estimate; the flatness follower and
the quaternion controller, which would be a kind of their own; the fixed wing; views; flying by
hand with the Xbox controller.
