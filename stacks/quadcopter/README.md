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
for node in body planner manager follower cascade; do triq remove quadcopter/bravo.$node; done
triq shutdown quadcopter                                          # the program stops, and clears its files away
```

Stop the program with `triq shutdown`. Ctrl-C stops it too, but leaves its files in `/tmp/iceoryx2`
(36 of them, tried) until the next program of triq's clears them away.

The manager's other actions are `"hold"`, `"go_on"` and `"return"`, as
`algorithms/path-managers`' README says.

**Settings are replaced whole.** Until triq can change one setting at a time, a `triq set` gives a
node all of its settings, and what it leaves out is its default again. The commands above work
because the planner's settings are its mission, and the group gives the manager every one of its
defaults: `{"action": "land"}` changes the action and nothing else. A set of the follower must
carry `"induced_drag": 0.05` with it, which the group gives it (below).

**Names.** A quadcopter called `alpha` is the nodes `alpha.body`, `alpha.planner`,
`alpha.manager`, `alpha.follower` and `alpha.cascade`, in the group `alpha`. Its name is one triq
takes for a node, letters, digits, `_`, `-` and `.`, not beginning with `_`, but shorter: the whole
name of a node is at most 32 characters, so a quadcopter's is at most 23, 32 less `.follower`
(`longest_name()` works it out from a kind's nodes). A longer one is refused, by the node that
does not fit, and nothing is made: `node name "a_name_far_too_long_to_use.planner" must be 1 to
32 letters, digits, '_', '-' or '.'`. A dot is a name like any other: `d.e` is the nodes
`d.e.body` and so on, in the group `d.e`. triq removes a node at a time, so a quadcopter is removed
by removing its five, as the line above does.

## The kind and what it gives each node

A node of a group takes the settings its group gives it, not those of the request that made the
group, so a quadcopter is made with these (`Quadcopter::default()`), standing on the ground at the
world's origin, or east of whatever stands there: the world moves a body that would start inside
another east by its size. Only one it would start inside: a quadcopter made under one that hovers
over the origin stands there, and when the one above lands, it comes to rest on top of it, has
landed, and stops its rotors there (the review's). Its planner has no waypoints, so nothing flies
until it is given a mission. The body is the world's to run, on the program's own thread; the other four run in the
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
the cascade's lag, 0.25 m at the end of a 5 m leg against 0.47 m short with none (below, "How it
is proven"); it is within 5 cm of it 2.5 s into its hold, against 3.7 s. It tilts 21° at most on the square, against 18°. A wrong
value is worse than none (`algorithms/controllers`' README): the setting is the body model's own,
taken from `BodySettings::default()`, so a body made with another `induced_drag` needs the follower
given the same.

## What was checked

For every pair of nodes on one wire, that what one sends is what the other takes, and that every
default is one the reference vehicle can fly.

| Wire | What fits |
| --- | --- |
| `planner/mission` → `manager/mission` | `[Waypoint]` with `Mission`, once a second of the wall clock, the same revision again and again; the manager takes the same revision, waypoints and repeat as the same mission. Both refuse a waypoint whose numbers are not finite, whose speed is not more than 0 or whose hold is less than none. The planner is the only node on the wall clock: a mission reaches the manager up to a second after it is set. |
| `body/state` → `manager/estimate` | a `Motion` every step, its `time` the world's; the manager's heading is the body front's, as the follower's and the cascade's are. Its `ground` is 0, where the world's ground is, and the body's centre rests 0.1 m above it: the manager takes off to 2 m above the ground, which puts the body's underside 1.9 m up, and takes a body resting there as a vehicle read 0.1 m high, as its README allows. Landing, its reference passes the centre's resting height and goes on to the ground, and the vehicle has stood still since it touched: it has landed a second after the reference reaches the ground. From 3 m up that is 0.36 s after it touched, so it has landed 1.36 s after touching down (worked out, and flown); from 2 m up 1.31 s, and from 20 m up 1.96 s (flown), as the reference comes down the last 0.1 m slower the longer its leg. |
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
five runs). A landing is a quintic leg from where it is to 0.5 m below the ground, its speed
peaking at 0.4 m/s halfway, so it takes 1.875 × its length / 0.4 m/s and is slowest at its ends:
from 20 m up, 20.5 m in 96 s, it touches at 0.11 m/s and has landed 83 s after it was told, 13 s
before its reference would have reached its end. It rests 0.1 m up, and
does not tip: to lift a corner at the cascade's least thrust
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
  (`Delivery::OVER_TRIQ`): 5 mm more at 400 Hz, 20 mm at 100 Hz; and an estimate a step late, as
  an estimator's will be, 1 mm and 4 mm more. It stands.
- The world's ground is at down 0 and the body's centre rests 0.1 m above it, which the manager's
  default `ground` takes as a vehicle read 0.1 m high: it lands 1.31 to 1.96 s after touching down.
  A `ground` of -0.1 would land it sooner, but would be undone by the first `{"action": ...}` a
  person sets, as settings are replaced whole. It stands.
- `triq-algorithm-controllers` kept the rule its nodes follow for time and timeouts
  (`following.rs`) to itself, so the plain flights said it again. Resolved: the crate offers it,
  `Following`, and the plain flights follow through it, as the nodes do; every flight flew the
  same to the last digit printed.
- `Physics::run`, woken late, steps without waiting until it has caught up, and the stacks do not
  answer between those steps: the body flies them on the wrench it heard last. On a quiet machine
  the stacks answer within the step; on a busy one they and the world are late together (below,
  "What it costs"). It stands.
- triq refuses a name too long for the group by the first node that does not fit, not by the 23
  characters a quadcopter has, and removes a quadcopter only node by node. They stand.

**Being mended in the crates they belong to.** The review found these, and they are as they are
today; each is being changed where it belongs, not worked round here.

- A node of the stack that goes silent in the air drops the vehicle. Silence is the stack's only
  way to say stop, which is right after a landing and wrong anywhere else: the cascade lets go
  after its 0.5 s, and the body stops its rotors after its 0.25 s. With the manager paused for 2 s
  at 3 m up, the vehicle hit the ground at about 7 m/s; the follower silent for 2 s, or the cascade
  for 0.6 s, did the same, and nothing said so (the review's). The managers and the controllers are
  to be given a way to tell an end from a failure.
- The cascade asks for up to 10 N m about down, where the rotors make 0.40 N m at its least thrust
  and 0.64 N m at hover without raising their thrust: asked for more, the allocation raises the
  thrust to make it, and the vehicle climbs. It is a spin that asks for it, not an error of
  heading (a heading 3 rad off asks 0.52 N m, and does not climb): knocked into a spin of 5 rad/s
  it climbed 3.4 m, and in collisions over triq 1.2 to 2.9 m; at 0.39 N m it climbs under 2 mm (the
  review's). The cascade's default is to change in its crate. No flight here spins, and every one
  checks that the rotors make what is asked without raising their thrust.
- A reference at or below where the body's centre rests leaves the vehicle on the ground with its
  rotors near hover for ever: a waypoint at a down of 0, which is the planner's default `position`,
  or `hold` told in the last centimetres of a landing. The path manager is to be told how low it
  may hold.

## What it costs

A quadcopter is no threads of its own. The program has six however many quadcopters it has: its
own, which steps the world, triq's, which serves requests, and the pool's four (`THREADS`), as many
as a quadcopter has nodes that the runtime runs, so that one quadcopter's planner, manager,
follower and cascade answer its body together; more quadcopters share them, each node keeping one
thread. Twenty fly on one thread as well: the pool's size is how soon the answers come, not
whether they do, and nothing here depends on it.

`--example cost` steps the world as fast as the stacks answer, 2,000 steps standing and 4,800
flying, and times each step, and then how long after it every quadcopter's stack has answered it:
its manager's trajectory, its follower's command and its cascade's wrench, each worked out from the
body's state of that step. (The cascade answers at once with the command it already has, so its
wrench alone, which the first version of this table timed, says nothing of the manager and the
follower, whose answers it takes at the next step.) At 400 Hz each answer must come within the
step, 2.5 ms, to be heard at the next. On an Apple M5 with other work at a load of 8 to 14, three
runs, the middle one:

| Quadcopters | Pool's threads | Threads | Standing: a step | Flying: a step | Flying: until every stack has answered | Answered later than 2.5 ms |
| ---: | ---: | ---: | --- | --- | --- | ---: |
| 1 | 4 | 6 | 8 µs, p99 11 | 6 µs, p99 10 | 15 µs, p99 24, most 38 | 0 of 4,800 |
| 5 | 4 | 6 | 29 µs, p99 39 | 23 µs, p99 29 | 17 µs, p99 33, most 48 | 0 |
| 20 | 4 | 6 | 106 µs, p99 128 | 101 µs, p99 123 | 70 µs, p99 147, most 321 | 0 |
| 20 | 2 | 4 | 80 µs, p99 159 | 74 µs, p99 178 | 77 µs, p99 289, most 2,171 | 0 |
| 20 | 1 | 3 | 73 µs, p99 80 | 64 µs, p99 78 | 110 µs, p99 132, most 178 | 0 |

The other two runs were alike but for bursts, when the machine did not run the program for some
milliseconds: up to 32 steps of the 4,800 answered later than 2.5 ms and the most was 56 ms, on
four threads as on two. The first step, which seats each body east of those already there, is the
slowest: 0.2 to 0.6 ms for one and 3.1 to 3.6 ms for twenty. On four threads a quadcopter costs the world some
5 µs a step, and its stack's answers some 4 µs more.

At a load of 85 to 90 the whole program is late, not the stacks alone: twenty took 0.12 ms a step
at the median and 34 ms at the 99th percentile, and their answers 0.3 ms at the median and 71 ms at
the 99th percentile, the most 0.17 s, with 7 to 8% of the steps answered later than 2.5 ms; on two
threads and on one alike. On the wall clock, `Physics::run` then flies those steps on the wrench
it heard last and catches up, and a body that hears no wrench for its 0.25 s of steps stops its
rotors (above, being mended).

## How it is proven

**The flights, as plain structs** (`tests/flights.rs`, `tests/support/plain.rs`), deterministic,
with no runtime and no clock: the reference multirotor of `triq-models`, `multirotor::step` on
`rigid::step`, and the planner's `Plan`, the manager's `Route`, the `Follower` and the `Cascade`,
each with what `Quadcopter::default()` gives it, stepped together at 400 Hz. Every node hears the
body's motion as its estimate, the follower and the cascade through `Following`, as their nodes, the
planner sends its mission once a second, and a person's commands are given as `triq set` gives
them, the rest of the settings their defaults. `rigid.rs` has no ground, so the loop has one: after
a step, a body whose box would reach below down 0 is put on the ground as rapier's stiff contact
leaves a box resting on it, level, facing as it did, its centre half its height up, and still. That
stops a landing within the step, as the world does, and holds the body while its thrust is less
than its weight.

Every flight promises its phases; to be within its bound of its reference; to be within 5 cm of
each place it stays by the end of its stay; that no node refuses anything; and that no limit is
reached: the body tilts less than the 25° the follower's loops are held to, no torque the cascade
asks reaches its 10 N m, and the rotors make every wrench as it is asked, each strictly between
none of its thrust and all of it, without the allocation raising the thrust to make a torque.

| Flight | Promised besides | Flown |
| --- | --- | --- |
| standing, no mission | nothing sent, rotors still | nothing, 0 rad/s, the body unmoved |
| the square: four waypoints 5 m apart at 3 m up, each held 5 s | within 0.35 m | 0.301 m; 0.9 cm from each stay at its end |
| the same at 100 Hz; each node a step late, at 400 and 100 Hz; the estimate a step late, at 400 and 100 Hz; both, at 400 Hz | within 0.35 m | 0.300; 0.306, 0.321; 0.302, 0.304; 0.307 m |
| the same, both a step late at 100 Hz | within 0.37 m | 0.325 m |
| told to land 5 s into the last hold, on time and with the estimate a step late | first touches down at 0.289 m/s ± 0.01; landed 1.361 s after ± 0.05; the last command 0.5 s and the last wrench 1.0 s after, within two and a half steps; the rotors under 0.01 rad/s 1.5 s after; at rest on the ground at the end | 0.2894 m/s; with the estimate late it touches again a step later at 0.4 mm/s |
| told to return in mid-leg, to hold on the way home, and to go on | within 0.35 m; each place nearer home | 0.301 m |
| a second mission in mid-leg | within 0.35 m; its new waypoints held, facing their yaws within 0.02 rad | 0.301 m |
| 30 m north | within 0.1 m | 0.064 m |

The bounds are worked out, not flown: the follower's position loops as a linear system, asking,
through the cascade's attitude loop (ω_n = 7.9 rad/s, ζ = 0.63) and the rotors' 0.02 s, for the
acceleration of a quintic leg at the default limits with the drag fed forward, against the
rotors' drag and the body's. Along a leg of 4.5 to 5.1 m it is at most 0.303 m from its reference;
with a step more of lag 0.309 m at 400 Hz and 0.327 m at 100 Hz, and with two at 100 Hz 0.352 m;
along 30 m, 0.074 m. That is not behind its reference. As it speeds up it lags, up to 0.27 m
behind (0.22 m flown), and its loops ask for more to catch up, so that it goes faster than its
reference, 3.13 m/s where that peaks at 2.79; then it brakes 0.18 s late, and as the leg ends it is 0.30 m past its
reference, and past its waypoint, which it comes back to within 5 cm 2.5 s into its hold. The
plain flight flies all of that: 0.30 m past at 12.22 s, 3.126 m/s. The bound along 30 m is what the
drag fed forward wrongly breaks: at 0.8 of it a leg of 30 m is 0.23 m off, and at 1.2 of it 0.17 m
(and the square 0.46 m). Each flight is flown again with the wrench's thrust pushing down, with
each torque the other way round, and with the trajectory's down taken for up, and every one of
those fails what its flight promises.

**Over triq** (`tests/offer.rs`, `tests/quadcopters.rs`), on runtimes of the tests' own, named by
the process, with the library's own `offer` and the world stepped by the test. Each step waits
until every quadcopter that answered the step before has answered it, for up to 2 s, so that a
flight does not hang on how busy the machine is: idle it answers in a tenth of a millisecond.
Each test's other deadlines are in its file: ten seconds for a planner, which sends once a second,
to have its mission heard; a minute of world time for a flight of some fifteen seconds; five
minutes of the wall clock for any flight.

- The kind is called `quadcopter_truth` and its pool `stack`, as a person types them, and the
  pool has four threads, each node keeping one.
- The kind is offered with every kind it is made of; one made is its five nodes in its group,
  wired as the diagram says, its four in the pool and its body the world's, each showing its
  crate's default settings but for the follower's `induced_drag` of 0.05, written as the number.
- A name of 23 characters is made; one of 24 is refused, saying why, and leaves nothing. A name
  with a dot is a quadcopter of that name.
- A runtime with no pool `stack` is refused by `offer`.
- Two stand apart, 1.0655 m, and each flies to its own waypoint and holds there within 5 cm, while
  the other stands unmoved and its stack sends nothing; both are in the world's list.
- One told to land, as the README tells it, touches down at its reference's speed, rests on the
  ground, and its last wrench is a second after it landed. A touchdown is the body's centre coming
  within a millimetre of where it rests from 2 mm or more above it, at the speed it had there:
  rapier stops it within a step or over two, so its speed is no sign of having touched. Run thirty
  times, at loads from 84 to 95, it passed each time, touching at 0.3344 to 0.3349 m/s.
- One removed, node by node, is gone from the world's list and from the runtime.

## Files

| File | What it is |
| --- | --- |
| `src/lib.rs` | `offer()`, `runtime()`, `QUADCOPTER_TRUTH`, `POOL`, `THREADS` |
| `src/quadcopter.rs` | `Quadcopter`, the settings the group gives each node, and its wiring: `on_truth()`, by way of `flown()`; `longest_name()` of a kind |
| `src/bin/triq-stack-quadcopter.rs` | the program |
| `examples/cost.rs` | the measurements above |
| `tests/flights.rs` | the flights as plain structs; `tests/support/plain.rs` is the loop |
| `tests/offer.rs`, `tests/quadcopters.rs` | the kind over triq; `tests/support/bench.rs` is the test's node and its waits |

## Left out

The sensors and the estimator, and the kind that flies on the estimate; the flatness follower and
the quaternion controller, which would be a kind of their own; the fixed wing; views; flying by
hand with the Xbox controller.
