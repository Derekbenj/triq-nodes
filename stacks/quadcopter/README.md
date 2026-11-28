# triq-stack-quadcopter

One program that hosts a physics world and every kind of node of a flight stack on one runtime,
and offers a whole quadcopter, its body and its stack, as one kind, in two ways: `quadcopter`,
which flies on its own estimate, from its own sensors, and `quadcopter_truth`, which flies on its
body's own state. Each one made is another quadcopter in the same world, with its own stack.

```
                     ┌──────────────────────── alpha, a quadcopter_truth ────────────────────────┐
alpha.planner ─mission─▶ alpha.manager ─trajectory─▶ alpha.follower ─command─▶ alpha.cascade ─wrench─▶ alpha.body
                            ▲ estimate                  ▲ estimate                ▲ estimate               │
                            └───────────────────────────┴─────────────────────────┴──────── state ◀────────┘
```

In `quadcopter_truth` every node that wants an estimate hears the body's own `state`: the truth.
`quadcopter` is the same stack with an IMU, a satellite receiver, a barometer and a magnetometer
on the body's mount, and an estimator that hears them, whose estimate the stack hears in the
state's place (`Quadcopter::on_estimate`, by way of `flown()` in `src/quadcopter.rs`):

```
                     ┌───────────────────────────── alpha, a quadcopter ─────────────────────────────┐
alpha.planner ─mission─▶ alpha.manager ─trajectory─▶ alpha.follower ─command─▶ alpha.cascade ─wrench─▶ alpha.body ─mounts─▶ alpha.imu, alpha.gnss, alpha.baro, alpha.mag
                            ▲ estimate                  ▲ estimate                ▲ estimate                                         │ readings
                            └───────────────────────────┴─────────────────────────┴─────────── estimate ◀── alpha.estimator ◀───────────┘
```

```sh
cargo run --release -p triq-stack-quadcopter [runtime name]     # runtime "quadcopter" by default, at the wall clock's pace
cargo run --release -p triq-stack-quadcopter -- --speed 5        # at five times the wall clock's pace
cargo run --release -p triq-stack-quadcopter -- --lock-step      # as fast as every quadcopter answers
cargo test -p triq-stack-quadcopter
cargo run --release -p triq-stack-quadcopter --example cost      # what quadcopters cost, below
cargo run -p triq-stack-quadcopter --example watch               # a line of text a second for each quadcopter, below
```

In a program of your own, `runtime(name)` makes a runtime with the pool the stacks run in, and
`offer(&runtime, WorldSettings::default())` offers every kind and gives back the world to step:

```rust
let runtime = triq_stack_quadcopter::runtime("quadcopter")?;
let mut world = triq_stack_quadcopter::offer(&runtime, Default::default())?;
world.run() // or world.step() from a loop of the program's own
```

`triq_stack_quadcopter::run(&runtime, &mut world, in_step)` is the program's own loop: `run()`, or
in step with its quadcopters (below, "Faster than the wall clock").

## From nothing to two quadcopters

Each of these was typed against the program, with the `triq` tool built from the triq this
workspace pins (`cargo build --release -p triq --bin triq`), on runtimes of other names; the Bevy
simulator was one started as `triq-simulator-bevy <name> --headless`, so whether it draws them
was not seen, only that its `bodies` node heard the world's lists and reported nothing wrong.

```sh
cargo run --release -p triq-stack-quadcopter                      # runtime "quadcopter"
cargo run --release -p triq-simulator-bevy                        # runtime "bevy", a window
triq connect quadcopter/world/bodies bevy/bodies/bodies           # Bevy draws every body of the world

triq spawn quadcopter quadcopter alpha                            # alpha.imu, alpha.gnss, ... on the ground at the origin, on its estimate
triq spawn quadcopter quadcopter_truth bravo                      # beside it, 1.07 m east, on its body's state
triq change quadcopter/alpha.planner '{"waypoints": [{"position": [10, 0, -10], "hold_seconds": 5}, {"position": [10, 10, -10]}]}'
triq change quadcopter/bravo.planner '{"waypoints": [{"position": [5, 0, -3], "hold_seconds": 5}, {"position": [5, 5, -3]}]}'
```

Each stands with its rotors still until it is given a mission; alpha's estimator finds itself a
second after it is made, and until then its stack has nothing to answer. Within a second each
planner sends its mission. bravo takes off to 2 m up, holds a second, flies its waypoints and holds
at its last for ever. alpha does the same on its estimate, no lower than 7.26 m above the ground
it stood on and taking off to 8.76 m (below, "The kind `quadcopter`"): it climbs for some 32 s, at
the 0.5 m/s a takeoff keeps to. Places are metres north, east and down from the world's origin,
so 10 m up is a down of -10. Then:

```sh
triq change quadcopter/alpha.manager '{"action": "land"}'         # it comes down where it is, lands, and its rotors stop
triq change quadcopter/alpha.manager '{"action": "fly"}'          # it takes off again, to the waypoint it was at
triq change quadcopter/bravo.manager '{"action": "land"}'         # the same on its body's state
for node in imu gnss baro mag estimator body planner manager follower cascade; do triq remove quadcopter/alpha.$node; done
triq shutdown quadcopter                                          # the program stops, and clears its files away
```

Stop the program with `triq shutdown`. Ctrl-C stops it too, but leaves its files in `/tmp/iceoryx2`
(36 of them, tried) until the next program of triq's clears them away.

The manager's other actions are `"hold"`, `"go_on"` and `"return"`, as
`algorithms/path-managers`' README says.

**Watching one without a window.** `cargo run -p triq-stack-quadcopter --example watch` is a
runtime of its own, `watch`, that prints a line a second for each quadcopter connected to it:
where it truly is, what its manager is doing, the thrust asked of its rotors or that they have
stopped, and where it takes itself to be.

```sh
triq connect quadcopter/alpha.body/state watch/watch/state
triq connect quadcopter/alpha.manager/navigation watch/watch/navigation
triq connect quadcopter/alpha.cascade/wrench watch/watch/wrench
triq connect quadcopter/alpha.estimator/estimate watch/watch/estimate
```

```
alpha   60.1 s  north 10.66 east  9.89 up  9.47  holding, waypoint 1  thrust 34.3 N  | by its estimate north 10.01 east 9.97 up 10.45
alpha  124.4 s  north 10.44 east 10.36 up  0.10  landed, waypoint -1  no wrench since 123.5 s: rotors stopped  | by its estimate north 10.23 east 9.94 up 1.42
```

Those two lines are from one of each kind flown so by hand: alpha, on its estimate, took off,
flew both waypoints above, a metre from them across by its receiver's error and 9.5 m up where
10 m was asked, its estimate's height having moved half a metre since it stood; it was told to
land at 79 s, was on the ground 41 s later and had landed 3 s after that; bravo, on its body's
state, held each waypoint within 2 cm, and had landed 13 s after it was told to. Every node of
both was running at the end with nothing to report, and none had lost a message from another.

**Changing a setting.** `triq change <runtime>/<node> '<json>'` changes the settings it names and
leaves the rest, as every command here does. `triq set` gives a node all of its settings, and
what it leaves out is its default again: `triq set quadcopter/alpha.manager '{"action": "land"}'`
would also put the heights the group gives a quadcopter on its estimate back to the manager's own,
which are for a height known to a tenth of a metre, and it would hold as low as half a metre up by
an estimate that may move metres in a flight; and it would no longer be told where its body
started, and take a height that may be 12 m off for the truth.

**Watching one through a camera that follows it.** The program offers two kinds that say where
to look from (`algorithms/viewpoints`' README): `chase`, a camera's place behind or around
whatever motion it is wired to, and `shown`, a body drawn where a motion says. Neither draws
anything: a camera of the Bevy simulator rides the chase's one mount as it rides a body's, and
the simulator draws a shown body as it draws a world's.

```sh
cargo run --release -p triq-simulator-bevy                          # runtime "bevy": the scene
cargo run --release -p triq-simulator-bevy --bin triq-simulator-bevy-views   # runtime "bevy-views": shows pictures
triq connect quadcopter/world/bodies bevy/bodies/bodies             # the world's bodies are drawn

triq spawn quadcopter chase eye                                     # 4 m behind and 20° above what it follows
triq connect quadcopter/alpha.body/state quadcopter/eye/motion      # which is alpha's body
triq spawn bevy camera view --params '{"mount": 0}'
triq connect quadcopter/eye/mounts bevy/view/mounts                 # a camera rides it
triq spawn bevy-views frame_view picture
triq connect bevy/view/image bevy-views/picture/image               # and its pictures are shown

triq change quadcopter/eye '{"follows_heading": false, "distance": 8}'   # on one side of it, further off
triq spawn xbox xbox pad1 --params '{"device": 0}'                 # a controller, of the id `triq list` shows for it
triq connect xbox/pad1/state quadcopter/eye/controller              # its right stick takes the camera round

triq spawn quadcopter shown ghost --params '{"name": "alpha by its estimate", "shape": "ball", "size": 0.5}'
triq connect quadcopter/alpha.estimator/estimate quadcopter/ghost/motion
triq connect quadcopter/ghost/bodies bevy/bodies/bodies             # where alpha takes itself to be, beside where it is
```

**Flying one by hand over its mission.** The program offers `pilot_override`
(`algorithms/controllers`' README): the commands of a quadcopter's follower go through it to
its cascade, and it passes them on until a stick of a game controller is moved. While one is,
and for two seconds after, the quadcopter is flown by hand: the left stick forward and to the
right of where it faces, the right stick's left and right to turn, the right trigger up and
the left down. Then it flies its mission again, from where it was left.

```sh
triq spawn quadcopter pilot_override pilot
triq connect quadcopter/alpha.estimator/estimate quadcopter/pilot/estimate   # bravo.body/state for one on its body's state
triq connect xbox/pad1/state quadcopter/pilot/controller
triq connect quadcopter/alpha.follower/command quadcopter/pilot/mission
triq connect quadcopter/pilot/command quadcopter/alpha.cascade/command
triq disconnect quadcopter/alpha.follower/command quadcopter/alpha.cascade/command
```

A controller that the chase camera hears too turns the quadcopter and takes the camera round
with the same stick, the right one: give the camera another, or take its wire off. Tried on
this program with a stand-in for the controller, on a quadcopter that held a waypoint on its
body's state: pushed 8.6 m away in four seconds and let go, it was its mission's again two
seconds later and back on its waypoint six seconds after that.

The chase follows whatever `Motion` it is wired to: the body's `state`, which is the truth, or
the estimator's `estimate`, which is all there is of a real vehicle. Tried by hand against the
program and a simulator with no window: the chase heard every state of a flying quadcopter and
the simulator's camera every mount of the chase, 8852 of them with none lost; a shown body was
drawn from a second list beside the world's; and the chase's settings were changed as it flew.
Whether the picture is as it should be was not seen: where the camera is and which way it
looks is what `algorithms/viewpoints`' tests hold.

**Starting one in the air.** A quadcopter's body hangs where it starts until its stack first
drives it (`hangs`, a setting of every body of `triq-physics-rapier`, which the group gives as
true): gravity does not pull it until it hears its first wrench. On the ground that changes
nothing. Put in the air, it stays there, still, feeling what a body standing there would, and its
stack is told nothing of it: the estimator finds itself where it hangs, the path manager sets off
from where the estimate has it, and the first wrench, which carries its weight, lets it go. It
sinks some centimetres as its rotors come up to speed.

```sh
triq change quadcopter/bravo.body '{"position": [0, 5, -20]}'     # bravo hangs 20 m up, 5 m east
triq change quadcopter/bravo.planner '{"waypoints": [{"position": [5, 5, -20]}]}'   # and flies from there
triq change quadcopter/bravo.manager '{"start_height": 20}'       # on its estimate, if its manager should learn again how high it is
```

The first two are all there is to it for either kind. On its estimate the estimator must find
itself where the body now is, and the group's does, left running: every fix and every pressure of
the new place is refused for 5 s, its `lost_after`, and then it takes the pressures for what its
barometer is off by and the fix for where it is and how high, and says so as its node's error.
Its path manager is told nothing: what it learned on the ground of how far the estimate's height
is off is as true where the body is put. Tried by hand, on a quadcopter that stood on the ground
with its estimate 0.6 m high: moved 20 m up, its estimate stayed where it had been for 5 s and
then had it 20.4 m up, where the body hung at 20.00 m; given a waypoint 5 m east at 20 m twelve
seconds after the move, it flew there with no takeoff, 19.8 to 19.9 m up truly; told then how
high it truly was, as the watcher had it, 19.86 m, it held on there; and told to land it was on
the ground 80 s later and had landed 2 s after that, its rotors stopped. A new place while
its stack is flying it lets it go there at once, and the stack flies it back.

A quadcopter whose body starts in the air, as one of a kind registered so when the program
starts ("One description of the airframe"; `tests/aloft.rs` makes one), has a path manager told
so by its group. The third line is for a path manager that should learn again: one whose
estimator was changed for another, or one made again in the air, which is otherwise told that it
stands on the ground. In a simulator the height to give it is the body's own, which the watcher
prints.

ROScopter's own estimator, put in the group's place (below, "Either estimator"), has its height
from its barometer alone: left running across such a move it takes the fix for where it is, north
and east, takes the fall in pressure for the weather, and goes on saying it is as high as it was
(tried, at 20 m: 0.5 m). It is paused across the move, `triq pause quadcopter/alpha.estimator`
and `triq resume` a second or more after, so that it starts again and finds itself there.

**Names.** A quadcopter called `alpha` is the nodes `alpha.body`, `alpha.planner`,
`alpha.manager`, `alpha.follower` and `alpha.cascade`, and on its estimate `alpha.imu`,
`alpha.gnss`, `alpha.baro`, `alpha.mag` and `alpha.estimator` besides, in the group `alpha`. Its
name is one triq takes for a node, letters, digits, `_`, `-` and `.`, not beginning with `_`, but
shorter: the whole name of a node is at most 32 characters, so a quadcopter's is at most 23 on the
truth, 32 less `.follower`, and 22 on its estimate, 32 less `.estimator` (`longest_name()` works it
out from a kind's nodes). A longer one is refused, by the node that does not fit, and nothing is
made: `node name "a_name_far_too_long_to_use.planner" must be 1 to 32 letters, digits, '_', '-' or
'.'`. A dot is a name like any other: `d.e` is the nodes `d.e.body` and so on, in the group `d.e`.
triq removes a node at a time, so a quadcopter is removed by removing its five, or its ten, as the
line above does.

## Faster than the wall clock

Nothing in a quadcopter measures time by the wall clock: every message carries the world's time,
and every node takes its step from that. So the world may go faster, in two ways, and its
quadcopters fly as they do at the wall clock's pace.

**`--speed <times>`** steps the world at so many times the wall clock's pace (`WorldSettings`'
`speed`). Each stack then has a step's time over the speed to answer a step in, 0.5 ms at five
times the pace, and nothing waits for it: asked for more than the machine does, the stacks fall
behind the world and fly on what they heard last. Tried by hand at five times the pace, on a
debug build: a quadcopter took off, flew and landed as at the wall clock's pace, ten seconds of
the world's time to two of the wall clock's.

**`--lock-step`** steps the world in step with its quadcopters: it takes each step when every
node that answers has answered the last (`Answers`, `src/answers.rs`). Those are each manager's
trajectory, each follower's command, each cascade's wrench and each estimator's status, all of
the step's time; which nodes there are is read from the runtime's inventory, by kind, when the
program starts and whenever the runtime changes, so that a quadcopter made later is waited for
too (tried by hand), as is any node of those kinds, whatever it is called. Each is waited for as often as it has shown it
answers: an estimator whose IMU reads at half the world's rate is due every other step. So the
world goes as fast as the slowest of them, and none falls behind: flown so, one quadcopter on its
estimate goes at 20 times the wall clock's pace on a debug build and 61 times on a release build,
loses no reading, and its estimator says nothing (`tests/in_step.rs`). A node that has not
answered for two seconds of the wall clock has gone quiet, as a cascade does when its quadcopter
has landed: the world waits those two seconds once, and then goes on without it until it has
answered twice again. With no one answering, as with nothing but quadcopters on the truth that
stand, there is nothing to be in step with, and the world keeps the wall clock's pace. Tried by
hand: a quadcopter given its mission flew 190 s of the world's time in the fourteen seconds
before it was told to land, landed, and stopped its rotors.

**A change has the world's attention.** Faster than the wall clock either way, the world keeps
the wall clock's pace for five seconds after anything is changed on its runtime, a node made, a
connection, a setting, a mission given, or a node saying that something new is wrong, and then
goes on as fast as before (`triq-physics-rapier`'s README, "Time"). What a person types is done
and seen at a person's pace: by hand, the watcher's lines went a second of the world's time for
each second of the wall clock for five seconds after each command, and twenty after. It looks ten
times a second. What stays in the wall clock's time whatever the world does: a controller in a
person's hands, which is best flown at the wall clock's pace, and the planner, which sends its
mission once a second of the wall clock, so that a mission given is heard within a second of it.

## The kind `quadcopter_truth` and what it gives each node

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
| `body` | `multirotor` | `triq-physics-rapier` | `hangs` true: it stays where it starts until its stack first drives it, which on the ground changes nothing (above, "Starting one in the air"); the reference multirotor, 3.5 kg, at the origin, `timeout` 0.25 s |
| `planner` | `path_planner` | `triq-algorithm-path-planners` | none: no waypoints |
| `manager` | `path_manager` | `triq-algorithm-path-managers` | none |
| `follower` | `trajectory_follower` | `triq-algorithm-controllers` | `mass` and `induced_drag`, the body model's own (below, "One description of the airframe"): 3.5 kg, its default too, and 0.05 s/m in place of 0, so that it feeds the rotors' drag forward |
| `cascade` | `controller_cascade` | `triq-algorithm-controllers` | `mass`, and `max_torque` about down, from the body's model: for the reference both are its defaults |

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
whatever body the kind is made with.

## One description of the airframe

The body's model, `Quadcopter::body.model` (`triq_models::multirotor::Settings`: mass, inertia,
rotors, their constants, drag), is the one description of the airframe. The numbers of it that
the stack's nodes repeat in their own settings are worked out from it where the group is put
together, on both kinds, so that a quadcopter made from another airframe is not flown by a stack
that was told of the old one (`src/quadcopter.rs`, `tests/settings.rs`):

| Node | Setting | From the airframe |
| --- | --- | --- |
| `follower` | `mass` | `mass` |
| `follower` | `induced_drag` | `induced_drag` |
| `cascade` | `mass` | `mass` |
| `cascade` | `max_torque` about down | the lesser of what it is given, 0.39 N m, and `torque_constant`/`thrust_constant` times the least thrust it asks, the weight times `min_throttle`/`equilibrium_throttle`: 0.3953 N m for the reference |

Every gain and every other limit is what `Quadcopter::follower` and `Quadcopter::cascade` hold;
the vehicle's numbers in those two are not read. The cascade's limits about the front and the
right stay as they are given: there the body's allocation raises the rotors' thrust to make what
is asked, by design, where about down that is a vehicle that climbs when it is told to turn
(`algorithms/controllers`' README).

An airframe that cannot be flown makes no quadcopter, and says why when the group is made, not
in the air: one its model refuses, and one too heavy for its rotors, where the most thrust the
cascade asks, the weight times `max_throttle`/`equilibrium_throttle`, is more than they make at
their top speed. The reference's four make 143.7 N, so it is flown up to 11.2 kg.

A quadcopter carrying 1.75 kg more at its centre, said in its body's model and nowhere else,
flies the square on its estimate within the bounds the reference keeps (`tests/flights.rs`). With
its stack left on the reference's 3.5 kg it never leaves the ground: the most its cascade then
asks is 44.9 N, and it weighs 51.5 N.

It is a kind's description, not one quadcopter's. A group takes no settings when one is made
from it, so another airframe is another kind, registered when the program starts:

```rust
let mut heavy = Quadcopter::default();
heavy.body.model.mass = 5.25;
runtime.register_group("quadcopter_heavy", heavy.on_estimate()?)?;
```

A quadcopter that is running is not put in step again: `triq change` of its body's `model`
leaves its follower and its cascade with the numbers they were made with. Change `mass` on
both, `induced_drag` on the follower and `max_torque` on the cascade by hand, or make another
kind. Mending that would take the body saying what it is on a wire, for the controllers to
hear; that is not here.

## The kind `quadcopter`: on its own estimate

The same quadcopter, with four sensors in its group, each riding the body's one mount, at its
centre (its settings give it none, and a body of the world has one there then), and an
estimator, which hears them and which the manager, the follower and the cascade hear in place of
the body's state. The estimator is the one that reads the GPS's altitude all the way,
`estimator_gps_height`; ROScopter's own, `estimator_roscopter`, is offered beside it and may be
put in its place (below, "Either estimator"). The sensors, the estimator and the stack run in the pool `stack`; the body is
the world's.

| Node | Kind | Crate | Settings the group gives it that are not its crate's default |
| --- | --- | --- | --- |
| `body`, `planner`, `follower`, `cascade` | as `quadcopter_truth`'s | | as `quadcopter_truth`'s |
| `manager` | `path_manager` | `triq-algorithm-path-managers` | `start_height` 0.1 m, where its body's centre rests on the ground, or where its body is put if that is in the air; `start_memory` 3038 s, the estimator's memory of what its height is off by; `min_height` 7.26 m, `takeoff_height` 8.76 m and `landing_depth` 7.26 m: its own 0.5, 2 and 0.5 m, each raised by the margin of the estimate's height, 6.76 m (below) |
| `imu` | `imu` | `triq-algorithm-sensors` | `hz` the world's rate, which is its own 400 in the program's world |
| `gnss` | `gnss` | `triq-algorithm-sensors` | none |
| `baro` | `barometer` | `triq-algorithm-sensors` | none |
| `mag` | `magnetometer` | `triq-algorithm-sensors` | none |
| `estimator` | `estimator_gps_height` | `triq-algorithm-estimators` | worked out from the four sensors' (below), which at their defaults is its own but for `gnss_velocity_noise`, 0.0100001 m/s where its own is 0.01: the receiver's default density is 0.01/√10 to five figures |

**The IMU reads at the world's rate.** The estimator answers every IMU reading with an estimate and
the stack answers every estimate, so the IMU's rate is the rate the vehicle is flown at. `offer`
gives the IMU the rate of the world it offers: in a world of 250 Hz it reads 250 times a second
(`tests/offer.rs`), and the estimator, whose IMU noises are densities, is told the same of it at
any rate. The other sensors keep their own, 10, 100 and 50 Hz, which a world of 100 Hz or more
steps at least as often; a slower world was not tried.

**What must agree is made to agree in one place.** `Quadcopter::estimator()` works the
estimator's settings out from the sensors', as the estimators' README pairs them: its `origin` is
the receiver's, which the barometer's and the magnetometer's must be too; its `date` the
magnetometer's; its IMU noises and gyroscope walk the IMU's own; its `bias_deviation` the
gyroscope's `bias_range` over √3, the deviation of a bias drawn evenly within it; the receiver's
slow error as it is; each white noise its density times the square root of its sensor's rate,
the deviation of a reading; and the magnetometer's wandering error, of deviation σ and time
constant τ, the white noise it amounts to read at f, σ·√(2τ·f). The rest are the estimator's own.
`tests/settings.rs` shows that at the sensors' defaults it gives the estimator's own default, and
that it follows each of those settings and nothing else. A quadcopter whose sensors do not agree
on where the world is makes no group, and `on_estimate` says which; nor does one whose receiver
has a latency, as the estimator refuses every fix that comes after the IMU reading after its time
(below, "What was checked"), or whose gyroscope has no bias, as the estimator refuses a starting
deviation of none.

**A sensor changed on a running quadcopter**, by `triq change`, starts again with its new
settings, and the estimator does not hear of it. Change the estimator's setting that goes with it
as well, as above: `triq change quadcopter/alpha.baro '{"bias_walk": 2}'` and then
`triq change quadcopter/alpha.estimator '{"barometer_bias_walk": 2}'`. A new origin starts the
estimator again, and must be given to all four sensors and to it. A change of the receiver's
`vertical_sigma` or of the barometer's `bias_walk` moves the margin, and the manager's three
heights should be moved by as much: a running manager is not told.

**Every quadcopter of the kind has the same seeds**, 0, as a group gives every one the same
settings. Two of them have the same errors at the same times: the same biases, the receiver off the
same way and wandering the same way, the barometer walking the same way: two that stand side by side
are estimated off the same way, and fly the same mission off the same way. A person gives one its
own by changing the seed of each of its four sensors, `triq change quadcopter/alpha.imu
'{"seed": 1}'` and so on, at once after it is made, since each starts again with it: after the
estimator has found itself, a receiver that starts again moves its fixes by its new error at once,
some 2 m, and the estimator refuses them until its way back takes them, 5 s later (the estimators'
README). That was not tried.

### Either estimator

The estimators crate offers two kinds with the same ports and the same settings (its README has
what each does and how far each is off). The group's is `estimator_gps_height`, which reads the
GPS's altitude with every fix and weighs it against the barometer. `estimator_roscopter` is
ROScopter's own, whose height is the barometer's from where it started. The program offers both,
and either is put where the other stands with the `triq` tool, in a quadcopter that is flying,
with nothing restarted:

```sh
triq json                                                         # alpha.estimator's "params": the settings to give the other
triq spawn quadcopter estimator_roscopter alpha.other --pool stack --params '<those settings>'
triq group quadcopter/alpha.other alpha
triq connect quadcopter/alpha.imu/reading quadcopter/alpha.other/imu
triq connect quadcopter/alpha.gnss/reading quadcopter/alpha.other/gnss
triq connect quadcopter/alpha.baro/reading quadcopter/alpha.other/barometer
triq connect quadcopter/alpha.mag/reading quadcopter/alpha.other/magnetometer
# a second later it has found itself: the stack hears it, and then no longer the first
for node in manager follower cascade; do triq connect quadcopter/alpha.other/estimate quadcopter/alpha.$node/estimate; done
for node in manager follower cascade; do triq disconnect quadcopter/alpha.estimator/estimate quadcopter/alpha.$node/estimate; done
triq remove quadcopter/alpha.estimator
```

Tried by hand so, on a quadcopter holding 13 m up by its estimate, 12.3 m truly: the estimate
its stack heard stepped half a metre up, as the new estimator started at the GPS's altitude as it
was then and the first had learned a part of what that is off by, and the vehicle came down
0.5 m in two seconds to hold its 13 m by the new one. Given a second waypoint it flew there on
ROScopter's own, and told to land it was on the ground 58 s later and had landed 4 s after that,
its rotors stopped. In the half minute after the change its height moved 1.4 m against the
truth: the barometer's walk on that seed, 1.35 m between 90 and 110 s when the same sensors are
replayed standing still. No node reported anything, and none lost a message from another. Between
the connecting and the disconnecting the stack hears both estimates and answers each.

The path manager keeps what it learned from the first estimator of where its body started (the
next section): after such a change its heights are off by what the two estimates differ by, that
half metre, until it is told how high the vehicle is, `triq change quadcopter/alpha.manager
'{"start_height": 12.3}'`. And the margin and the memory of the next section are the group's
estimator's: ROScopter's own, whose height moves as the barometer walks, 2.33 m of deviation in
ten minutes, does not come back to anything, so that its path manager should keep what it
learned, `triq change quadcopter/alpha.manager '{"start_memory": null}'`, and the margin is
then less than three deviations. `tests/flights.rs` flies the square and a landing on
ROScopter's own in the group's place, on four seeds.

### Its heights

The estimate's height is off by metres where a vehicle starts. It is the receiver's altitude,
whose slow error has a deviation of 2.9666 m by default, and on one of the sixteen seeds flown
here it reads 11 m high: taken as it is, a vehicle that stands on the ground is then in the air,
higher than it takes off to, and is sent down to its first waypoint with no takeoff. But the
estimate's height moves far less than that in a flight. So the group tells the path manager how
high its body starts, `start_height`: 0.1 m, where its centre rests on the ground, or where the
body is put if that is in the air (`Quadcopter::start_height`). The manager takes the first
estimate's height to be that, and every estimate's to be off by as much as that one's was, and
measures every height from there (`algorithms/path-managers`' README). A waypoint 10 m up is
then flown 10 m above the ground the quadcopter stood on, and every takeoff climbs the same 8.7 m.

What the height was off by where it stood says less of it as the flight goes on. The receiver's
slow error comes back to nothing, and held to for good, what the manager learned would itself be
an error in the end, 4.2 m of deviation, as far as the receiver's error at two times differ. So
the group gives the manager the estimator's memory of it as well, `start_memory`: 3038 s at the
defaults, over which the manager lets go of what it learned (`height_memory` of the estimator's
settings; the estimators' README has why it is that long). What is left is how far the
estimate's height strays from what is so expected of it, by the barometer's walk and the
receiver's wander, which the estimator weighs: 1.69 m of deviation ten minutes on, 2.44 m after
thirty, and never more than the receiver's own 2.97 m (`height_error_after`). Flown, it is
1.2 m after ten minutes and 1.5 m after thirty and after an hour.

The margin, `Quadcopter::height_margin()`, is `height_deviations` of that, four by default, for
a flight of `flight_seconds`, ten minutes by default: M = 4 × 1.691 = 6.76 m. One flight in 370
strays more than three deviations, and one in 16 000 more than four. The manager is given its own
heights raised by the margin: it holds and flies no lower than 7.26 m, takes off to 8.76 m, and
lands to 7.26 m below the ground. A mission lower than 7.26 m is refused, by the waypoint, as
the path manager refuses one lower than its least height, and nothing flies
(`tests/flights.rs`). A quadcopter of another margin is a kind of the program's own, registered
with another `height_deviations` or `flight_seconds` when the program starts, as "One
description of the airframe" shows for another airframe; a running one's manager is given other
heights with `triq change`. For a flight of half an hour the margin is 9.8 m, and for one
however long, `flight_seconds` infinite, it is four of the receiver's own, 11.87 m.

On the sixteen seeds the square at the least height, 7.26 m, was flown 6.3 to 7.7 m above the
ground, the one whose altitude reads 11 m high among them. What the margin is for no seed flies
in these minutes: an estimate whose height has strayed M from what the manager takes it to be.
The flights fly its two ends with the height's error forced from the start and the manager not
told of it:

| Rule | Moved M high | Moved M low |
| --- | --- | --- |
| a waypoint at the least height, 7.26 m | truly 0.5 m up | truly 14.0 m up |
| a hold, or a return from lower, climbs first to 7.26 m | truly 0.5 m up at least | truly 14.0 m up at least |
| setting off again from a hold at the least height | climbs 1.5 m to 8.76 m first, holds 1 s, and flies on, as from the ground | the same |
| the landing, to 7.26 m under the ground | touches 0.4 m into its leg; its reference comes down 14 m more | touches 0.6 m from its leg's end |
| what says `LANDED`: its reference on or under the ground, and the vehicle slower than 0.1 m/s for a second | the reference half way down, 34.0 s into the leg, 24.7 s after it touched | a second after it touched |
| the follower letting go, once the ground carries the vehicle | at `LANDED` | 0.16 s after `LANDED` |

None of these does the wrong thing with an estimate that has strayed less than M; 0.5 m is the
clearance the manager's own least height has over an estimate good to a tenth of a metre. The
setting off again is the manager's rule for any hold lower than the height it takes off to, as on
the truth between 0.5 and 2 m. The landing is below, "Landing on its estimate".

A quadcopter moved by hand keeps what its manager learned where it stood, which is still so
where it is put: its receiver is off as it was. One whose manager should learn again is told how
high it is, as "Starting one in the air" does with the height the watcher has for it.

### Finding itself

It finds itself 1.0 s after it is made: its window begins with the first fix, read at the first
mounts, and ends with the first fix after 100 pressures, those of 0 to 0.99 s, at whose IMU reading
it starts (`tests/flights.rs`, on sixteen seeds). Over triq it does too, but a fix later, at
1.1 s, when a busy machine holds a reading back past the IMU's (below, "What was checked"). Until then it has no estimate and
the stack hears nothing: the manager says and sends nothing, so nothing reaches the rotors, which
stand still. What a person sees meanwhile is the estimator's `status`, sent for every IMU reading
from the first, `located: false`, its gyroscope's bias zero and every variance infinite; the
node's error is nothing, unless it cannot find itself, when it says why (a fall, a stalled sensor;
the estimators' README). A mission given before then is heard and kept, and flown from the first
estimate: the plain flights are given theirs at 0 s.

On sixteen seeds, standing still for 10 s, its estimate was never further from the truth than
four deviations of what the sensors allow of each state (`tests/flights.rs`, `STANDING`): north
and east the receiver's slow error, 4 × 1.5575 m; down, its vertical error, 4 × 2.9666 = 11.87 m;
velocity, a fix's, 0.04 m/s; tilt, the accelerometer's bias, which the estimator has no
state for and takes for tilt, 0.05/9.81, and four deviations of the start's own, 12.2 mrad; yaw,
what that tilt makes of the compass, tan 65.23° of it, and four of the start's heading, 38.4 mrad.
Measured, the most of each: 2.91 m north or east; 11.03 m down, on the seed whose receiver has
its altitude 3.7 of its deviations off; 0.030 m/s; 9.7 mrad of tilt; 20.0 mrad of yaw.

### Flying on its estimate

The square of 10 m at the least height, given before it found itself, taking off, holding a second
and flying the four corners, each held 5 s, flown on sixteen seeds, and with the height's error
forced to each end of ±M and the manager not told of it (`tests/flights.rs`):

| What | Bound, and why | Flown |
| --- | --- | --- |
| the estimate from its reference, from the moment its takeoff begins | 0.55 m: the stack's own tracking along a leg of 10 m, 0.21 m or less by the linear system below, and three deviations of what the estimate's wander leaves, 3 × 0.103 m | 0.325 m; 0.407 m told to return, hold and go on |
| the same on the truth, in the same loop, the stack hearing the body | | 0.147 m |
| the estimate from where it stays, at the end of each stay | 0.4 m: three deviations of the wander, and 5 cm | 0.218 m; 0.218 m |
| the truth from its reference, which is for the estimate as it reads, over the whole flight | 14.2 m: 0.55 m, and three deviations of the receiver's slow error north and east and four of its altitude's, √(2·(3 × 1.5575)² + (4 × 2.9666)²) = 13.59 m | 11.39 m on the seeds, on the one whose altitude is 3.7 deviations off; 6.94 m forced |
| the estimate's height against the truth, from what the manager takes it to be off by, at the end of each stay on a seed | 3 m: three deviations of how far it strays in three minutes, 1.0 m | the truth 6.3 to 7.7 m above the ground at the 7.26 m asked |
| the truth above the ground, once it has taken off | 0.25 m at least: 7.26 m less M, less three deviations of the height's wander, 3 × 0.058 m | 6.29 m at the least on the seeds; 0.47 m moved M high |
| the truth below its estimate at the end of each stay, the error forced | the forced error, within 0.4 m | within 0.03 m: 6.75 to 6.78 m below it moved M high, 6.74 to 6.78 m above it moved M low |

**The estimate's wander.** The estimate's north and east are the receiver's account of where the
vehicle is, and wander as the receiver's slow error does, of deviation σ and time constant τ, at
σ·√(2/τ) = 0.0664 m/√s on each axis. Its down is what the estimator makes of the barometer and the
GPS's altitude together, whose errors wander too: the barometer's bias at 1 Pa/√s over
10.493 Pa/m, 0.0953 m/√s, and the receiver's vertical error at 2.9666·√(2/1100) = 0.1265 m/√s;
weighed as their variances say, 0.0761 m/√s. The follower holds the estimate on its reference
with its position loop, kp and kd, through the estimate's velocity, which does not wander; so a
wander n of density q leaves the estimate off by n·(s² + kd·s)/(s² + kd·s + kp), of variance
q²·(1/(2·kd) + kd/(2·kp)). Across, kp = 1.5 and kd = 1: 0.0606 m; down, kp = 4 and kd = 3.5:
0.058 m; together 0.103 m. On ROScopter's own estimator, whose down is the barometer's alone,
that was 0.0726 m down and 0.112 m together, and held at one place for 100 s, on thirty-two
seeds, it was off 0.066, 0.065 and 0.074 m: the cascade's lag adds a little across.

**How hard its rotors work for it.** In its last hold, over 4 s, the thrust it asks for wanders
with a deviation of 0.23 to 0.45 N, of the 34.3 N that hovers, and each torque 0.021 to
0.025 N m; on the truth, in the same loop, 2e-8 N and 1e-15 N m: there nothing moves it. The rotors make every wrench as it
is asked, with none clipped, and it tilts less than 25° (`within_limits`).

**Taking off on an estimate.** The manager takes off from where the estimate is when it first hears
one, and the reference climbs from there, slowly at first, as a quintic leg does: its 8.7 m are
2 cm up after two seconds and 13 cm after four. Meanwhile the estimate wanders, its height by
some 0.17 m in 5 s, while the ground holds the body where it is. So while the vehicle is still,
the path manager keeps its takeoff no lower than where the estimate has it, and over it until it
first moves (`algorithms/path-managers`' README): the vehicle is asked to rise as the leg rises,
from wherever its estimate has wandered to. It leaves the ground once it is asked for some half a
newton more than its weight, which is when the leg has risen a centimetre or two above it: on
sixteen seeds it stands 0.2 to 1.9 s after its takeoff begins, and 1.7 s where its height is
forced to read M low and its manager is not told, whose leg is 15.4 m, its estimate within
0.29 m of its reference as it takes off; `tests/flights.rs` holds it to 4 s, and
to the flight's 0.55 m from the moment the takeoff begins. Measured from where the estimate had been when the takeoff began, it stood up to
13.3 s, its estimate 0.60 m from its reference, and on one seed of sixty-four its loops, having
learned what the ground stopped them doing, lifted it off sideways at 0.5 m/s. And while a
takeoff was raised to a vehicle only until it first moved, one seed of the sixteen left the
ground, was set down again as its estimate wandered up past the leg, and stood 7.9 of its first
10.4 s.

Told to return 1.5 s into the leg to the second corner, to hold 3.5 s into its return, and to go on
8 s into that hold, it does so within the same bounds, each place nearer home than the last, and from
the hold, which is at the least height, it climbs to the height it takes off to before it flies on
(the table above).

### Landing on its estimate

Told to land, `triq change quadcopter/alpha.manager '{"action": "land"}'`, it comes down from where
it is to 7.26 m under the ground it stood on, at no more than 0.4 m/s: from its least height a
quintic leg of 14.52 m, 68.1 s, which is fastest half way, where the ground is. It takes two to
end a flight. The manager says `LANDED` once its reference is on or under the ground and the
vehicle has been slower than 0.1 m/s for a second, and from then on says so for every estimate,
at rest 7.26 m under the ground. The follower, told so,
lets go once it sees for itself that the ground carries the vehicle: it has asked no more than
0.95 g of a vehicle slower than 0.1 m/s for a second. Then the cascade sends nothing, and the body
stops its rotors 0.25 s after the last wrench. Flown as plain structs, on sixteen seeds, and with
the height's error forced to each end of ±M and the manager not told of it (`tests/flights.rs`):

| What | Bound, and why | Moved M high | Moved M low | On the seeds |
| --- | --- | --- | --- | --- |
| how fast it touches down | 0.62 m/s: the leg's 0.4 m/s at most, and three deviations of how fast the truth moves up and down as it holds its wandering estimate, 0.075 m/s measured in a hold on ROScopter's own estimator, which wanders the more | 0.13 m/s | 0.14 m/s | 0.33 to 0.52 m/s, about half way down its leg |
| on the ground with its rotors turning, before `LANDED` | from a second to half its leg and a second, 35.0 s | 24.7 s | 1.0 s | 1.0 to 2.9 s |
| what it asks of its rotors there | less than its weight, 34.3 N | 23.4 N on the whole, and no less than the cascade's least, 21.13 N | 31.4 N on the whole | 24.2 to 27.0 N on the whole, 31.2 N at the most |
| `LANDED` | only with the body still on the ground | so | so | so; 35.0 to 37.3 s after it was told to land |
| the follower letting go | within a second of `LANDED` | at `LANDED` | 0.16 s after | at `LANDED`, or within a step |

Then every trajectory says it has landed, the follower's every command is not valid, the cascade
sends nothing, and its rotors are under 0.01 rad/s 0.75 s after its last wrench, as on the truth.
Standing on the ground, its estimate's velocity is 12.5 mm/s rms on sixteen seeds, far quieter
than the 0.04 m/s that would keep the manager from ever saying `LANDED`.

**How deep it lands to.** Its estimate reading low by e, the vehicle on the ground is 0.1 m − e up
by its estimate, and its landed reference 7.26 m under the ground. Its follower's down loop, of
4 m/s² per m, asks no more than 0.95 g with its reference 0.12 m under the vehicle or more; so it
sees the ground carry the vehicle for e up to 0.1 + 7.26 − 0.12 = 7.24 m, 0.48 m more than M.
What follows was flown when the margin was 11.32 m, and is of how far past the margin the error
is, which the landing's last half metre and the follower's rule make, not the margin's size.
Flown with the error forced past M: by 0.1 m, it lands as at M; by 0.2 to 0.4 m, the manager says
`LANDED` while the vehicle still comes down slowly, 0.11 to 0.27 m up, and the follower, which has
not seen the ground, brings it down, at 0.42 to 0.27 m/s, and lets go once it has stood a second,
12 s after at 0.4 m; by 0.45 m it is never let go, and its rotors push at about its
weight on the ground for as long as it is flown; by 0.7 m its reference is above where it rests,
and it hovers. So the depth is deep enough by some 0.4 m, and `LANDED` is said on the ground only
to M + 0.1 m.

**What the plain ground gives the IMU.** A body the ground stops within a step feels the stop, its
change of velocity over the step less gravity's, as the world's mounts say; without it the estimator
took a vehicle that had touched down at 0.27 m/s for one still coming down, and the follower held
it at about its weight. And it is put flat at once, a turn of some hundredths of a radian in one
step, which the IMU reads as a rate of a few radians a second, and the cascade answers for a step
or two with up to 6 N m, more than its rotors make without raising their thrust: the limits are
held over the flight until it touches. Rapier tips a box onto its face over a few steps.

Over triq (`tests/quadcopters.rs`), one flying its mission and told to land as above touched down
before `LANDED`, was let go 0.3 s after it, and rests on the ground with nothing sent; on the
default seeds it touched at 0.06 m/s and landed a second later.

## What was checked

For every pair of nodes on one wire, that what one sends is what the other takes, and that every
default is one the reference vehicle can fly.

| Wire | What fits |
| --- | --- |
| `planner/mission` → `manager/mission` | `[Waypoint]` with `Mission`, once a second of the wall clock, the same revision again and again; the manager takes the same revision, waypoints and repeat as the same mission. Both refuse a waypoint whose numbers are not finite, whose speed is not more than 0 or whose hold is less than none. The planner is the only node on the wall clock: a mission reaches the manager up to a second after it is set. |
| `body/state` → `manager/estimate` | a `Motion` every step, its `time` the world's; the manager's heading is the body front's, as the follower's and the cascade's are. Its `ground` is 0, where the world's ground is, and the body's centre rests 0.1 m above it: the manager takes off to 2 m above the ground, which puts the body's underside 1.9 m up, and takes a body resting there as a vehicle read 0.1 m high, as its README allows. Landing, its reference passes the centre's resting height and goes on to the ground, and the vehicle has stood still since it touched: it has landed a second after the reference reaches the ground. From 3 m up that is 0.36 s after it touched, so it has landed 1.36 s after touching down (worked out, and flown); from 2 m up 1.31 s, and from 20 m up 1.96 s (flown), as the reference comes down the last 0.1 m slower the longer its leg. |
| `manager/trajectory` → `follower/trajectory` | a `Trajectory` for each estimate, with its time, north-east-down, its yaw unwrapped, which the follower brings within half a turn of the heading. The follower follows one until it is 0.5 s old in the estimates' time, and then holds its place. The manager sends one for every estimate from its first mission on, and once it has landed one that says so, at rest its landing's depth, 0.5 m, under the ground, until it flies again; the follower lets go once it sees for itself that the ground carries the vehicle, having asked no more than 0.95 g of a vehicle slower than 0.1 m/s for a second, which pressed onto the ground since it touched it has done by then. |
| `body/state` → `follower/estimate`, `cascade/estimate` | the same `Motion`. Each takes `dt` from the estimates' times, up to 0.1 s: a step is 2.5 ms at 400 Hz and 10 ms at 100 Hz. |
| `follower/command` → `cascade/command` | mode `ATTITUDE_YAW_RATE_THRUST`: roll, pitch, a yaw rate about the body's down and a thrust in newtons, as the cascade takes them. Both are for 3.5 kg under 9.81 m/s², the body model's mass and the world's gravity. The cascade holds roll and pitch to 25°, the yaw rate to 60°/s and the thrust from 21.13 to 44.90 N (its throttle from 0.4 to 0.85 where 0.65 hovers), and the follower's loops are held to what those make level. The cascade follows a command for 0.5 s, and then holds the vehicle still; one that is not valid lets it go, and it sends nothing. |
| `cascade/wrench` → `body/wrench` | force `[0, 0, -thrust]` and torque along the body's axes, as the multirotor takes them; the body acts on the newest for its 0.25 s. Its rotors make up to 35.9 N each, 143.8 N in all, so the cascade's most thrust is 31% of them, and its least, 21.13 N, is more than the 0 they can make. At hover they make 6.1 N m about the front or the right, and 0.64 N m about down, without changing their thrust; past that the allocation raises the thrust to make the torque. The cascade may ask 10 N m about the front and the right and 0.39 N m about down; on the flights here it asked at most 0.66 N m about the front and right and 0.05 N m about down, at 32.7 to 37.8 N of thrust. |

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
  A `ground` of -0.1 would land it sooner, but would be undone by the first `triq set` of the
  manager a person types. It stands.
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

**On its estimate**, `quadcopter`'s wires besides, and what the stack hears in place of the state:

| Wire | What fits |
| --- | --- |
| `body/mounts` → `imu/mounts`, `gnss/mounts`, `baro/mounts`, `mag/mounts` | a `Mounts` every step, of the world's time; each sensor rides mount 0, the body's one, at its centre, facing its way. Its rates and specific force are the world's means over the step, as the IMU takes them: it reads at the world's rate, so each reading is the mean of one step, as the estimator takes a reading. The body's `mounts` has room for 32 hearers. |
| `imu/reading` → `estimator/imu` | an `Imu` every step, along the body's axes; 256 wait for the estimator, 0.64 s at 400 Hz, so none is lost to a busy machine for less. |
| `gnss/reading` → `estimator/gnss` | a `Gnss` ten times a second, of the moment it was read, fix `FULL`, from the same origin as the estimator's: the group gives both the receiver's. With a latency the estimator would refuse every fix as late, so the group refuses a receiver with one. |
| `baro/reading` → `estimator/barometer` | a `Barometer` a hundred times a second; the estimator anchors it where it starts and keeps what it is off by since as a state, so its constant bias, up to 500 Pa, some 48 m, does not matter; its noise and its walk are the estimator's. |
| `mag/reading` → `estimator/magnetometer` | a `Magnetometer` fifty times a second, in tesla along the body's axes, of the field at the same origin on the same `date` as the estimator's. |
| `estimator/estimate` → `manager/estimate`, `follower/estimate`, `cascade/estimate` | a `Motion` for each IMU reading, of its time, the world's step's, once it has found itself: position from the world's origin, velocity along the world's axes, attitude, rates the gyroscope's less its bias, specific force the accelerometer's, as the body's own `state` is. The estimate has room for 32 hearers. |

What was found on its estimate, and how it stands:

- The estimator's settings must agree with its sensors', and nothing made them: each crate's
  defaults agree, but a group whose sensors were changed in the source would have had an
  estimator that did not know. Resolved: `Quadcopter::estimator()` works them out from the
  sensors', and a test holds them there (above, "The kind `quadcopter`").
- A receiver with a latency, which its settings allow up to 1 s, has every fix refused by the
  estimator, which puts a reading in only before it has stepped past the IMU reading after its
  time, and never finds itself. It stands: the group gives the receiver none, and refuses a
  quadcopter whose receiver has one. An estimator that kept a history would take them.
- Over triq the IMU's readings and the other sensors' come from four nodes, in no order between
  them, and the estimator refuses a fix, a pressure or a field that comes after the IMU reading
  after its time, or more than 0.1 s before the IMU's. Stepped by the tests, each step waiting for
  every answer, it refused 0 to 2 fixes, 10 to 21 pressures and 2 to 9 fields in a flight of
  65 s, three runs at a load of 35, and in one of them found itself a fix late, at 1.1 s. On
  the wall clock, in the program, with a
  quadcopter of each kind on four threads at a load of 10 to 20, it refused 73 fixes, 826
  pressures and 500 fields in 275 s, some 3% of each: corrections not made, which the estimate
  rode through. Which of the two refused them was not told apart. It stands.
- The estimate's height is off by metres, which a manager that trusts it would fly into the
  ground at its own least height of half a metre. Resolved, as far as heights above where the
  world's origin is go: the group raises the manager's heights by the margin (above, "Its
  heights"). A mission lower than 7.26 m is refused.
- The estimate's height where a vehicle starts is the receiver's altitude, 3 m and on one seed
  11 m off, and a manager that took it as it was flew a mission that much higher or lower than
  asked, climbed up to 25 m to take off, and kept a margin of 11.87 m for it. Resolved: the group
  tells the manager how high its body starts, and it measures heights from there. A mission is
  flown as high above the ground it stood on as it asks, give or take how far the estimate's
  height strays in the flight: 6.3 to 7.7 m where 7.26 m was asked. What it learned there it
  lets go of over the estimator's memory of it, so that the height is never further from what
  is expected of it than the receiver's own altitude is off, however long the flight.
- Taking off on an estimate, the vehicle stood on the ground for up to 13 s after its takeoff
  began while its estimate wandered, and once lifted off sideways (above, "Taking off on an
  estimate"). Resolved in the path manager: while the vehicle has not moved, its takeoff is over
  where the estimate has it, and whenever it is still, no lower.
- The estimator had its height from the barometer alone once it had started: off by what the
  GPS's altitude was off by then, and by the barometer's walk since, without end; a vehicle moved
  by hand to another height took the change of pressure for the weather. Resolved: the group's
  estimator is `estimator_gps_height`, which reads the altitude of every fix (above, "Its
  heights"; below, "Either estimator").
- A `date` wrong by the magnetic model's whole five years turns the estimator's heading by 7.6 mrad
  at the default origin (3.8 mrad for two and a half years at the place the elsewhere flight
  flies), less than its own error of yaw, 20 mrad at most standing: no flight here catches it, and
  `tests/settings.rs` holds the date to the magnetometer's. The origin is caught by the flights.
- A hold at the least height is lower than the height the manager takes off to, so it sets off
  from there by way of that height, as from the ground: 1.5 m up and a second's hold before it
  flies on (above, the table of heights). It is the manager's rule, as on the truth between 0.5
  and 2 m. It stands.
- The margin is worked out at the origin's altitude, where the air's slope is: a quadcopter whose
  sensors are 100 m higher has a margin 4.3 cm greater, 11.37 m, and refuses a mission at the
  other's least height. The flights give each its own.
- The estimator has no state for the accelerometer's bias, which it takes for tilt: 9.7 mrad of
  tilt at most standing, of which up to 5.1 mrad is the bias. It is being given a deviation for
  it, which the group will work out from the IMU's `accelerometer_bias_range`.

**Mended in the crates they belong to.** The review found these, and they are now as follows.

- The cascade asked for up to 10 N m about down, where the rotors make 0.40 N m at its least thrust
  and 0.64 N m at hover without raising their thrust: asked for more, the allocation raised the
  thrust to make it, and a vehicle knocked into a spin climbed. The cascade's default about down is
  now 0.39 N m. Every flight here holds each torque under the cascade's own limit on its axis, and
  checks that the rotors make what is asked without raising their thrust.
- A reference at or below where the body's centre rests left the vehicle on the ground with its
  rotors near hover for ever. The path manager now holds and flies no lower than its `min_height`,
  0.5 m by default, and refuses a waypoint lower.

- A node of the stack that went silent in the air dropped the vehicle, as silence was the stack's
  only way to say stop (the review's). An end is now said, `landed` and a command that is not
  valid, and a silence is held: the follower holds the place it was told last, and the cascade the
  vehicle still (`algorithms/controllers`' README). What a silence costs a quadcopter here is not
  flown yet.

## When two collide

`tests/collisions.rs` flies two quadcopters at each other in rapier's world, over triq, each on
its body's own state, and says what becomes of each. Each flies a straight leg through one
place in the air, timed so that both are there at the leg's fastest; a quadcopter collides as
its box, 0.74 by 0.74 by 0.2 m. They are watched for 25 s after they meet.

```sh
cargo test --release -p triq-stack-quadcopter --test collisions -- --ignored --nocapture
```

prints a line for each of 70 of them, in some three minutes. One run, of which another differs
in the numbers but not in who flies on:

| Where and how | How many | What became of them |
| --- | --- | --- |
| 10 m up; each at 1, 2, 3 and 5 m/s; head on, 90° and 30° apart, and one staying at the place; through the other's middle, 0.5 m to its side, and 0.15 m above it | 48 | every one of the 96 flies on to the end of its leg. Thrown over by 159° at the most, two of them past 90° and thirteen past 60°; the lowest any came was 4.0 m, head on at 5 m/s each |
| 5, 3 and 1.5 m up; head on at 2, 3 and 5 m/s; through the middle and 0.15 m above | 18 | every one of the 36 flies on. Four came down onto the ground, all of them at 5 m/s each, thrown over by 121° to 160° on the way, and took off from it again |
| two sent to hold at one place, 10 and 3 m up, a minute on | 2 | both hold beside each other at it, tilted 12° at the most as they came together |
| four sent to hold at one place, the same | 2 | one or two hold at it and the others hover against them, further than half a metre from it; none comes down |

None of the nodes of any of them said that anything was wrong. The one head on at 3 m/s each is
held as a test, `two_quadcopters_that_meet_head_on_at_the_speed_of_a_mission_both_fly_on`.

So a collision in the air is not what leaves a quadcopter on the ground: the cascade rights one
thrown over by more than a right angle, given the height it loses meanwhile, and one that came
down level takes off again. What was seen by hand and is not among these: of twelve flown on
crossing missions for some minutes, four lay on the ground afterwards, two on their backs, one
tipped 130° and one leaning 50° on another, their stacks running and asking their rotors for
their least thrust or their most. A quadcopter on its back asks its least thrust, which presses
it down, and nothing in the stack turns it over or says that it lies there. How one comes to
lie so has not been flown here.

## What it costs

A quadcopter is no threads of its own. The program has six however many quadcopters it has: its
own, which steps the world, triq's, which serves requests, and the pool's four (`THREADS`), as many
as answer a step of one quadcopter together: on the truth its planner, manager, follower and
cascade, and on its estimate its four sensors, which read the body's mounts together before the
estimator and then the stack answer; more nodes share them, each keeping one thread. Twenty fly on
one thread as well: the pool's size is how soon the answers come, not whether they do, and nothing
here depends on it.

`--example cost` steps the world as fast as the stacks answer, 2,000 steps standing and 4,800
flying, and times each step, and then how long after it every quadcopter's stack has answered it
(and on its estimate its estimator, whose status answers every step from the first):
its manager's trajectory, its follower's command and its cascade's wrench, each worked out from the
body's state of that step. (The cascade answers at once with the command it already has, so its
wrench alone, which the first version of this table timed, says nothing of the manager and the
follower, whose answers it takes at the next step.) At 400 Hz each answer must come within the
step, 2.5 ms, to be heard at the next. On an Apple M5 with other work at a load of 8 to 14, three
runs, the middle one (measured with ROScopter's own estimator in the group, when its filter kept
twelve numbers and not fourteen; not measured again since):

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

On its estimate, `quadcopter`, three runs at a load of 13 to 27, the middle one; flying is the
first 12 s of its takeoff:

| Quadcopters | Pool's threads | Threads | Standing: a step | Flying: a step | Flying: until every estimator and stack has answered | Answered later than 2.5 ms |
| ---: | ---: | ---: | --- | --- | --- | ---: |
| 1 | 4 | 6 | 10 µs, p99 12 | 8 µs, p99 12 | 21 µs, p99 32, most 48 | 0 of 4,800 |
| 5 | 4 | 6 | 52 µs, p99 70 | 37 µs, p99 69 | 84 µs, p99 143, most 2,931 | 1 |
| 20 | 4 | 6 | 199 µs, p99 1,199 | 209 µs, p99 1,173 | 201 µs, p99 3,883, most 23,735 | 131 |
| 20 | 2 | 4 | 104 µs, p99 176 | 88 µs, p99 106 | 174 µs, p99 270, most 291 | 0 |
| 20 | 1 | 3 | 84 µs, p99 94 | 76 µs, p99 224 | 330 µs, p99 1,575, most 8,321 | 22 |

A quadcopter on its estimate costs the world some 10 µs a step, as the world sends its mounts to
four sensors besides, and its sensors', estimator's and stack's answers some 10 µs more. Twenty
were answered later than 2.5 ms at 128, 131 and 343 steps of the 4,800 on four threads in the three
runs, at 231, 0 and 12 on two and at 11, 22 and 0 on one, and the other two runs had bursts of up
to 0.7 s: at these loads the late steps are the machine's bursts as much as the program's, which
pool is best for twenty was not settled, and a quieter machine was not to be had.

The estimator's own time for one IMU reading (`--example estimator`, a minute of readings standing,
the fixes, pressures and fields put in on the way): optimised, 1.9 to 2.8 µs on the whole, the
median 1.5 to 1.7 µs and the 99th percentile 5 to 12 µs, at loads of 13 and 32; the workspace's own
profile optimises the estimator and nalgebra in a build without `--release` too, and it takes the
same. Not optimised (`--config 'profile.dev.package.triq-algorithm-estimators.opt-level=0'
--config 'profile.dev.package.nalgebra.opt-level=0'`), 0.6 to 1.0 ms on the whole, the median 0.30
to 0.37 ms: two hundred times as long, a quarter to two fifths of a thread for one quadcopter at
400 Hz.

At a load of 85 to 90 the whole program is late, not the stacks alone: twenty took 0.12 ms a step
at the median and 34 ms at the 99th percentile, and their answers 0.3 ms at the median and 71 ms at
the 99th percentile, the most 0.17 s, with 7 to 8% of the steps answered later than 2.5 ms; on two
threads and on one alike. On the wall clock, `Physics::run` then flies those steps on the wrench
it heard last and catches up, and a body that hears no wrench for its 0.25 s of steps stops its
rotors.

## How it is proven

**The flights, as plain structs** (`tests/flights.rs`, `tests/support/plain.rs`), deterministic,
with no runtime and no clock: the reference multirotor of `triq-models`, `multirotor::step` on
`rigid::step`, and the planner's `Plan`, the manager's `Route`, the `Follower` and the `Cascade`,
each with what `Quadcopter::default()` gives it, stepped together at 400 Hz. Every node hears the
body's motion as its estimate, the follower and the cascade through `Following`, as their nodes, the
planner sends its mission once a second, and a person's commands are given as `triq change` gives
them, the rest of the settings as they were. `rigid.rs` has no ground, so the loop has one: after
a step, a body whose box would reach below down 0 is put on the ground as rapier's stiff contact
leaves a box resting on it, level, facing as it did, its centre half its height up, and still. That
stops a landing within the step, as the world does, and holds the body while its thrust is less
than its weight.

Every flight promises its phases; to be within its bound of its reference; to be within 5 cm of
each place it stays by the end of its stay; that no node refuses anything; and that no limit is
reached: the body tilts less than the 25° the follower's loops are held to, no torque the cascade
asks reaches its limit on its axis, 10, 10 and 0.39 N m, and the rotors make every wrench as it is
asked, each strictly between none of its thrust and all of it, without the allocation raising the
thrust to make a torque.

| Flight | Promised besides | Flown |
| --- | --- | --- |
| standing, no mission | nothing sent, rotors still | nothing, 0 rad/s, the body unmoved |
| the square: four waypoints 5 m apart at 3 m up, each held 5 s | within 0.35 m | 0.301 m; 0.9 cm from each stay at its end |
| the same at 100 Hz; each node a step late, at 400 and 100 Hz; the estimate a step late, at 400 and 100 Hz; both, at 400 Hz | within 0.35 m | 0.300; 0.306, 0.321; 0.302, 0.304; 0.307 m |
| the same, both a step late at 100 Hz | within 0.37 m | 0.325 m |
| told to land 5 s into the last hold, on time and with the estimate a step late | first touches down at 0.289 m/s ± 0.01; landed 1.361 s after ± 0.05, still on the ground; from then every trajectory saying so, at rest 0.5 m under the ground; the follower letting go at once, its last valid command and the last wrench answering the estimate of `LANDED` or the one before, two steps later at most a step late; the rotors under 0.01 rad/s 0.75 s after; at rest on the ground to the end | 0.2894 m/s; with the estimate late it touches again a step later at 0.4 mm/s |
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

**On its estimate, as plain structs** (`tests/flights.rs`, from "On its estimate";
`plain::fly_on_estimate`): the same loop, with the body's mount, at its centre, read by the four
sensors' plain structs, `Imu`, `Gnss`, `Barometer` and `Magnetometer`, the estimator, `Roscopter`,
hearing them as its node does, every IMU reading first, then the others, and stepping to the IMU's,
and the stack hearing its estimate when there is one. The mount's rates and specific force are the
means over the step, as the world's are; the body's own state, which the plain flights on the truth
hear, has its rates of the step's end. Every node has the settings the group gives it, the
estimator's from `Quadcopter::estimator()` and the manager's from `manager_on_estimate()`. Each
flight is flown on sixteen seeds, every sensor of a flight the same one as a group gives them: each
seed draws the receiver's slow error once, so sixteen draws of what puts the truth off its
reference, and tens of thousands of each noise, which the bounds on the estimate's own tracking are
of; and, where it flies, with the height's error forced to each end of ±M and the manager not told
where its body starts, as a flight whose estimate has moved M since the manager learned it: the
receiver reading its altitude 6.76 m high or low with no slow error of its own and the barometer's
bias not walking, so that its estimate's height is off by M and stays so.

| Flight | Promised | Flown |
| --- | --- | --- |
| standing, 10 s | it finds itself at 1 s; until then no estimate and the status says so; nothing sent, rotors still, the body unmoved; its estimate within four deviations of what its sensors allow of each state | at 1.0 s on every seed; the most above, "Finding itself" |
| the square of 10 m at the least height, given before it found itself | its phases; nothing refused; no limit reached; the bounds of the table above, "Flying on its estimate" | as there |
| told to return in mid-leg, to hold on the way home and to go on | the same, by way of the height it takes off to from the hold; each place nearer home | the estimate 0.425 m from its reference at most, 0.227 m from each stay at its end |
| ROScopter's own estimator in the group's place, on four seeds: the square, and then told to land | its phases; nothing refused; the estimate within 0.55 m of its reference until it is told to land; a touchdown no faster than 0.62 m/s; on the ground at the end with its rotors still; and its height not the group's estimator's, by a millimetre and more | so |
| a mission 2 m up | refused, as lower than its least height; nothing flies | refused, on each forced flight |
| its sensors 1.1 km away and 100 m higher, two and a half years on, on four seeds | the square, as at home | as at home |
| told to land 5 s into a hold at its least height | the bounds of "Landing on its estimate"; in the air, no limit reached | as there |

Each is caught when the quadcopter is put together wrongly, tried by changing the library or the
loop and running these and `tests/settings.rs` and `tests/offer.rs`:

| Put together wrongly | Caught by |
| --- | --- |
| the stack hearing the body's state | in the loop, the square with the height forced, the truth at the corners themselves and not M off them; in the group, `tests/offer.rs`' wiring |
| the estimator given its own origin, not its sensors' | the flight elsewhere, its estimate 1.1 km and 100 m off: it asks its rotors for less than none; `tests/settings.rs` |
| the estimator given its own date, not its magnetometer's | `tests/settings.rs` alone: no flight here can tell (above, "What was checked") |
| the manager left with its own heights | the mission 2 m up, taken and flown; the square, the return and the flight elsewhere, flown at its own least height of 0.5 m, where a vehicle whose estimate reads it high is driven into the ground and the cascade asks for its most torque; `tests/settings.rs`, `tests/offer.rs` |
| the manager not told where its body starts | the square, the return and the landing, on the seed whose estimate reads it 11 m high: higher than it takes off to, it sets off at once for a waypoint lower with no takeoff, and pushes into the ground; over triq, its estimate is not where its manager is taken to have it; `tests/settings.rs`, `tests/offer.rs` |
| the body's start taken for where it rests, wherever it is put | `tests/aloft.rs`: a kind made 20 m up takes off from there; `tests/settings.rs` |
| the margin three deviations, and not four | `tests/settings.rs` alone: the flights fly whatever margin the quadcopter has |
| the group's estimator ROScopter's own again | `tests/offer.rs`, by its kind; no flight here can tell in the minutes it flies |
| the receiver's velocity noise given as its density, not a reading's deviation | standing, its estimate past what its sensors allow; `tests/settings.rs` |
| no check that the sensors agree on the origin | `tests/settings.rs` |
| the IMU at its own rate, not the world's | `tests/offer.rs` |

**Over triq** (`tests/offer.rs`, `tests/quadcopters.rs`), on runtimes of the tests' own, named by
the process, with the library's own `offer` and the world stepped by the test. Each step waits
until every quadcopter that answered the step before has answered it, for up to 2 s, so that a
flight does not hang on how busy the machine is: idle it answers in a tenth of a millisecond. On
its estimate that is its estimator's status as well as its cascade's wrench, so that the world
does not run ahead of the IMU's readings while nothing flies. Each test's other deadlines are in
its file: ten seconds for a planner, which sends once a second, to have its mission heard; a minute
of world time for a flight of some fifteen seconds, and two minutes for one on its estimate, which
takes off for some 50 s; five minutes of the wall clock for any flight.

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
  ground, and its last wrench answers the estimate of `LANDED` or one of the two after it. A touchdown is the body's centre coming
  within a millimetre of where it rests from 2 mm or more above it, at the speed it had there:
  rapier stops it within a step or over two, so its speed is no sign of having touched. Run thirty
  times, at loads from 84 to 95, it passed each time, touching at 0.3344 to 0.3349 m/s.
- One removed, node by node, is gone from the world's list and from the runtime.
- `quadcopter` is offered beside it, with every kind it is made of; one made is its ten nodes in
  its group, wired as the diagram says, its nine in the pool and its body the world's, each showing
  the settings its group gives it: the manager's heights raised by the margin, the estimator's
  worked out from its sensors'. In a world of 250 Hz its IMU reads at 250 Hz.
- A name of 22 characters is made; one of 23 is refused, saying why, and leaves nothing.
- One on its estimate finds itself within 3 s of world time, sending nothing meanwhile (1.0 s,
  or 1.1 s on a busy machine); given a waypoint at the least height, it takes off and holds there
  by its estimate within 0.4 m, the truth within the 13.6 m its sensors allow: on the default
  seeds, 0.17 to 0.19 m and 0.79 to 0.80 m five seconds into its hold. What its estimator refused
  is said, not promised, as it is the machine's.
- One on its estimate, flying its mission and told to land with `change_params`, touches down
  before `LANDED`, within 90 s of world time, as its landing leg takes 68.1 s; its last
  wrench is within a second of `LANDED` and a step or two, and three seconds later it rests on the
  ground, its centre within 2 mm of where it rests and still, with nothing sent.
- One of each kind in one world: the one on its estimate given a mission takes off and holds while
  the other stands unmoved and sends nothing, and the one on the truth given one flies to it while
  the other holds where it was sent.

## Files

| File | What it is |
| --- | --- |
| `src/lib.rs` | `offer()`, `runtime()`, `run()`, `QUADCOPTER_TRUTH`, `QUADCOPTER`, `POOL`, `THREADS` |
| `src/answers.rs` | `Answers`: the nodes that answer the world's steps, heard over triq; `Awaited`: who is waited for, with no runtime |
| `src/quadcopter.rs` | `Quadcopter`, the settings the group gives each node, and its wiring: `on_truth()` and `on_estimate()`, by way of `flown()`; what must agree, `estimator()`, `height_margin()` and `manager_on_estimate()`; `longest_name()` of a kind |
| `src/bin/triq-stack-quadcopter.rs` | the program |
| `examples/cost.rs` | what quadcopters cost, above |
| `examples/estimator.rs` | the estimator's own time for one IMU reading |
| `tests/flights.rs` | the flights as plain structs, on the truth and on its estimate; `tests/support/plain.rs` is the loop |
| `tests/settings.rs` | the estimator's settings from its sensors', and the margin and the heights |
| `tests/awaited.rs`, `tests/in_step.rs` | who a world in step waits for, with no runtime; and a quadcopter flown in step over triq |
| `tests/offer.rs`, `tests/quadcopters.rs` | the kinds over triq; `tests/support/bench.rs` is the test's node and its waits |
| `tests/collisions.rs` | two flown at each other, and what becomes of each: a report, and one of them held as a test |

## Left out

A second estimator; heights measured from where it took off (above, "Its heights"); a quadcopter
that is running put in step again when its body's model changes; the flatness follower and the quaternion controller, which would be a kind of their
own; the fixed wing; views; flying by hand with the Xbox controller.
