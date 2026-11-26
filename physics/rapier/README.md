# triq-physics-rapier

One physics world, stepped at a fixed rate by the program that hosts it, whose bodies are triq
nodes that the program runs itself. A body's kind is its model, from `triq-models`: it is driven
by what it hears, and sends how it moves. The world's own node, `world`, lists every body each
step, for whatever draws them.

```rust
let runtime = Runtime::new("physics")?;
let mut physics = triq_physics_rapier::offer(&runtime, WorldSettings::default())?;
// the program may offer other crates' kinds on the same runtime, and groups of them
physics.run()?; // steps on the wall clock, at its speed, until the runtime is asked to stop
// or physics.run_in_step(answered)?: as fast as whatever drives its bodies answers
// or, in a test or a program with a loop of its own: physics.step()? as often as it likes
```

```sh
cargo run -p triq-physics-rapier [runtime name]     # a world on a runtime of its own, "physics" by default
cargo test -p triq-physics-rapier
```

## Kinds

| Kind | Hears | Its body |
| --- | --- | --- |
| `single_integrator` | `velocity: Velocity` | a ball whose velocity is set each step: forces do not move it, gravity does not pull it, and it goes through the ground. It pushes whatever it runs into aside, as though it had no end of mass. |
| `double_integrator` | `acceleration: Acceleration` | a ball that gravity does not pull, pushed by the force and torque that give it the acceleration it hears |
| `unicycle` | `drive: Drive` | a box that starts on the ground and cannot leave it, roll or pitch: it only goes north, east and turns. Its collider has no friction: its tyres' forces are its model's. |
| `multirotor` | `wrench: Wrench`, `rotors: Rotors` | a box pushed by its rotors and held back by the air, as its model says |
| `fixed_wing` | `surfaces: Surfaces` | a capsule, its fuselage, pushed by the air and its propeller as its model says, with its surfaces and throttle set as it hears. Started at a speed, it starts trimmed for it (see [The fixed wing](#the-fixed-wing)). |

Each sends `state: Motion`, how it moves, and `mounts: Mounts`, how each place on it where sensors
and cameras sit moves; each allows 32 inputs. Where a body is, how fast it goes and which way it
faces are of the end of the step; how it turned and what it felt are means over the step (see
[What a body feels](#what-a-body-feels-and-how-it-turns)). `world` sends `bodies: [Body] + World`:
every body, paused or not, with its name, its shape (the `shapes` constant of its kind), its size
and where it is. Its size is the width of the smallest ball about its centre that holds its
collider; a fixed wing's is the longer of its span and its length, as its wing is wider than the
fuselage it collides as. An empty world sends an empty list.

A body acts on the last thing each input heard, until it has heard nothing on it for its `timeout`.
Then its model is told nothing: the single integrator stands still, the double integrator stops
accelerating and coasts, the unicycle brakes and stops turning, a multirotor's rotors spin down,
and a fixed wing's surfaces centre and its throttle closes, so that it glides. A multirotor's two
inputs are timed apart: it makes the wrench on top of the throttles while both are heard, and
either alone while only it is.

## Settings

Each body's, as JSON; anything left out keeps its default, and a field that is not known is an
error:

```json
{ "position": [0, 0, -1], "yaw": 0.5, "speed": 2.0, "timeout": 0.25, "mounts": [{ "position": [0.1, 0, 0], "pitch": -0.3 }], "model": { "mass": 2.0 } }
```

**Change one setting with `triq change`.** `triq change physics/quad '{"timeout": 0.5}'` changes
the settings it names and leaves the rest as they were given, the start among them, so the body
flies on (`tests/settings.rs`). `triq set` replaces them all, and anything it leaves out is its
default again: set only `{"timeout": 0.5}`, a body flying at `[3, 4, -20]` is put on the ground at
the origin, at rest: a new start. The settings the runtime shows for a node are all of them; set
back unchanged, they change nothing.

| Field | Default | What it is |
| --- | --- | --- |
| `position` | `[0, 0, 0]` | where it starts, metres north, east and down of the world's origin: no more than 1e6 m from it along each, where a place still holds to a ten-billionth of a metre |
| `yaw` | 0 | which way it faces at the start, radians to the right of north; it starts level, but for a fixed wing at a speed |
| `speed` | 0 | how fast it goes at the start, metres a second along the way it faces, 0 or more. A fixed wing at more than 0 starts trimmed for it. A single integrator goes at the velocity it hears, and still when it hears none, so it is given no speed: any but 0 is refused. |
| `hangs` | false | whether it hangs where it starts: gravity does not pull it until its model is first told something, as if it hung from a hook that lets go when it is first driven. It stays where it is put, and feels what a body standing there would, its weight carried. It is how a vehicle is started in the air: whatever flies it takes its weight when it is ready to. A new start hangs it again, and settings that say it does not hang let it go (`tests/hangs.rs`). |
| `timeout` | 0.25 | seconds an input may be quiet before what it heard is not there: counted in steps, `timeout / dt` to the nearest step, and at least one |
| `mounts` | none, which is one at its centre of mass facing its way | at most 8 (`triq_models::mount::Mount`), sent in this order |
| `model` | the model's defaults | its model's own settings, as its model says (`triq_models::<kind>::Settings`) |

Where a body starts is where it is asked to, but for these:

- A body held to the ground starts on it, whatever down says, level and facing its way, with no
  velocity down.
- A body that collides with the ground does not start in it: asked to, it starts resting on it. The
  default position puts every body but the single integrator resting on the ground at the origin.
  A multirotor in the air or on the ground is only a matter of its position.
- A body that would start inside another moves east by its own size, as many times as it takes to
  touch none. Two vehicles made from one group, which cannot be told apart where they start, start
  side by side. Touching counts as inside: two balls asked for one place end up two of their widths
  apart, as one width puts them exactly touching. Each body asked for one place is tried against
  every body at each place it tries, so the time grows as the cube of how many: 100 multirotors
  asked for one place took 32 ms, 200 took 0.11 s and 400 took 0.7 s, all within one step.

Settings are checked as they arrive, with the model's own blueprint, and a new start as its kind
starts it: a fixed wing's speed with its trim. A field that is not known, or not of its type, is
refused by the runtime: no node is made, or its settings stay as they were.
Settings that cannot be a body when the node is made leave a node with no body, which says why on
the node and is made when settings that can be arrive. Settings that cannot be a body later are
said on the node, and the body keeps those it had. (The runtime still shows the ones it was given.)

A body starts moving at its `speed`, level and along the way it faces: what it feels from the first
step is what it feels going at that speed, with no spike from being put there. Told nothing, a
double integrator coasts on, a unicycle brakes, and a multirotor whose rotors are still falls as it
goes. A fixed wing at a speed starts as its trim says instead.

New settings while it runs: a new `position`, `yaw` or `speed` puts the body there, moving at that
speed, with what its model remembers as at the start. New `model` settings make the body again
where it is, moving as it is, with what its model remembered that still fits: a multirotor keeps its
rotors turning, if it has as many as before, and starts them from still if not, and a fixed wing
keeps its surfaces where they are. How it would start is not asked: a fixed wing flying at 20 m/s
may be made heavier than it can be trimmed at there, and flies on so, where the same settings for
a new body are refused. A body made again is seated as a new start is: a body held to the ground
stands on it, and one that is now in it is lifted out to rest on it. New `mounts` or `timeout` are
taken as they are.

Pause holds a body where it is, keeping its velocity: it is still listed, sends nothing, and nothing
moves or touches it: other bodies go through it. It keeps hearing, so that what it heard before is
as old as it is when it resumes. Resume carries on from there; but a body resumed with another inside
it pushes it out violently: a multirotor that fell through a paused one onto the ground felt up to
1190 m/s² when the other was resumed. Remove takes the body out of the world and ends the node.

## Time

The world's time is its steps times its step, `dt = 1 / rate_hz` (`WorldSettings`: from 1 to
10,000 Hz, 400 by default), exactly: every message a body or the world sends carries it as `time`. Nothing in the
world measures time by the wall clock, and nothing downstream should: a node takes `dt` from the
times of two messages. The `time` of what a body hears is not used: it acts on what it heard at
the world's step when it heard it.

`run()` takes each step once the wall clock reaches the world's time after it, so the world is
never ahead. Woken late, it steps without waiting until it has caught up, as long as it is no more
than a tenth of a second behind. Further behind, it lets that time go, and the world's time slips
behind the wall clock's: a world that cannot keep up would otherwise fall further behind with
every step it raced to catch up. When it steps next is `next_step()`, a plain function, tested
with no clock (`tests/pacing.rs`); `tests/run.rs` asks of `run()` only what holds however busy the
machine is. `step()` is the same step with no clock at all.

There are three ways to keep time, and the world's own time is the same in each:

- **The wall clock's pace**, by default: `run()` with a `speed` of 1.
- **So many times the wall clock's pace**: `run()` with `WorldSettings`' `speed`, more than 0 to
  1,000, which the program takes as `--speed`. A step then takes its time over the speed, and
  whatever drives the bodies has that long to answer it: 0.5 ms at five times the pace at
  400 Hz. Nothing waits for an answer that comes later: the body acts on what it heard last.
- **In step**: `run_in_step(answered)` takes each step when the last has been answered. After a
  step it asks `answered`, with the step's time and how long it has waited, a few times at once
  and then every 20 µs, and is told to wait, to go, or that no one answers. So it goes as fast as
  it is answered, however fast or slow, and nothing that answers falls behind it. Who answers is
  the program's to say: this crate does not know what flies its bodies
  (`triq-stack-quadcopter`'s `Answers` does for its quadcopters). Told that no one answers, there
  is nothing to be in step with, and it keeps the wall clock's pace.

**A change has the world's attention.** A world faster than the wall clock, by its speed or in
step, keeps the wall clock's pace for five seconds (`ATTENTION`) after something was changed on
its runtime: a node made or removed, a connection, settings, or a node saying that something new
is wrong, which is whatever moves the runtime's revision. What a person does with a tool is then
done, and seen, at a person's pace, and the world goes on faster by itself after. It looks ten
times a second, so it may go on at its own pace for a tenth of a second of the wall clock after
the change. What is in the wall clock's time otherwise stays so: a controller in a person's
hands, and whatever a node does on a timer of triq's.

## Files

| File | What it is |
| --- | --- |
| `src/lib.rs` | `offer()`, `WorldSettings`, the kinds' names, and `Settings`: a body's settings |
| `src/world.rs` | `World`: rapier, and nothing else. Bodies made from a blueprint, pushed by an actuation, read back as a motion. No triq and no model. |
| `src/physics.rs` | `Physics`: the world and its bodies as nodes. `step()`, `run()` and `run_in_step()`, and the attention a change gets |
| `src/kinds.rs` | `Kind`, what a kind of body is, and `BodiesOf` a kind, its nodes: what is asked of them, how they are driven, and what they send; the step goes through every kind's as `Bodies` |
| `src/kinds/<kind>.rs` | each kind: its ports, its model, and how what it hears becomes what its model is told; and how it starts, how large it is drawn and what its model keeps when its settings change, where it is not as every kind is |
| `src/held.rs` | what an input last heard, and at which step |
| `src/bin/triq-physics-rapier.rs` | a program that hosts a world |
| `tests/world.rs` | the world alone, flown with the models: no triq |
| `tests/flight.rs` | a fixed wing flown in the world alone, from its trim: no triq |
| `tests/pacing.rs` | when `run()` steps next, how long a step takes at a speed, and how long a change has its attention, with no clock |
| `tests/in_step.rs` | `run_in_step()`: it waits to be answered, goes as fast as it is, and keeps the wall clock's pace for a change or for no one |
| `tests/{offer,inputs,settings,pause,groups,run,fixed_wing}.rs` | the nodes over triq, a file for each subject; `tests/support/bench.rs` is the node they drive them with |

## The world

rapier runs in the world's own axes, north, east and down: gravity is `(0, 0, +9.81)`, the
earth's `triq_models::earth::GRAVITY`, which is the number a fixed wing's trim is told as well; and
the ground is everything below down = 0, a half space. Nothing is converted. rapier's angular velocity
is along the world's axes; a body's rates are about its own, and are the mean of its turning over
the step (below).

Each step the world pushes each body as its model asked, steps rapier by `dt`, and forgets the
pushes: a push lasts one step. A body is made with its blueprint's mass and inertia about its
centre; its collider has none. Bodies never sleep. A collider's friction is its blueprint's:
frictions multiply, and the ground's is 1. A body whose velocity is imposed is a velocity-based
kinematic body; one held to the ground has its down, roll and pitch locked.

A body made again from new settings is rapier's same body with a new mass, inertia, shape and
friction, so that its contacts keep what they had worked out. Made from nothing, a box resting on
the ground made heavier felt 0.3 m/s² from one g for a step; changed in place, made 14% heavier, it
feels up to 3 mm/s² for two steps while its contact closes on its new weight (tested within 1e-2
for two steps and 1e-3 after).

### What a body feels, and how it turns

A world goes by steps. A body's `state` says where it is, how fast it goes and which way it faces
when a step ends, and how it turned and what it felt over the step, along its own axes, as means:
what a gyroscope and an accelerometer riding it would sum over the step, over the step's time, as
`Motion` says. Below, `R₀` and `R₁` are its attitudes when the step began and ended, `v₀` and `v₁`
its velocities, and `h = dt / 4` is rapier's substep.

**Its rates** are the turn it made over the step, about its own axes, over the step's time:

```
θ = log(R₀⁻¹ R₁),   rates = θ / dt
```

the shorter way round, so that turning at them for the step takes it from `R₀` to `R₁`, to
rounding. rapier's turning at the end of the step, `R₁⁻¹ ω₁`, is not that. In each substep rapier
adds the substep's spin-up to `ω`, and then turns the body by `2 atan(|ω| h / 2)` about it. So a body
turning steadily turns `(|ω| h)² / 12` of its turning slower than `ω` says, 8 · 10⁻⁹ of it at
0.5 rad/s and 400 Hz, and at 496 rad/s for a spin of 500; and one spun up at `α` turns over the
step at `ω₀ + ⅝ α dt`, `⅜ α dt` short of the turning it ends with: first order in the step.

An attitude says where a turn ends, not how many times round it went. So `θ` is taken the way round
nearest the turn rapier makes over a step at the turning the body ends with, `2 atan(|ω₁| h / 2)` a
substep about `ω₁`, from which the turn it made is no further than its turning changed in the step,
`|ω₁ − ω₀| dt`: a fraction of a turn, unless its turning changes by `π / dt` within a step. A spin
of more than half a turn a step, `π / dt` (314 rad/s at 100 Hz), reads its rate: 447 and 952 rad/s
for spins of 500 and 2000 rad/s at 100 Hz, where the shorter way round reads −181 and −305
(`tests/world.rs`).

**What it feels.** Over the step its velocity changes by `v₁ − v₀ = ∫ (a + g) dt`, with `a` its
acceleration less gravity's along the world's axes, so `ā = (v₁ − v₀) / dt − g` is the mean of `a`
over the step, whatever made it: a push, the ground, another body. An accelerometer feels `a` along
its own axes, and the mean of that over the step is

```
f̄ = (1/dt) ∫ R(t)⁻¹ a(t) dt
```

Write `R(t) = R½ E(s)`, with `R½` its attitude halfway through the step and `s` the time from then,
from `−dt/2` to `dt/2`. Turning steadily at `ω` about its own axes, `E(s) = exp(s [ω]×)`, and with
`a` held still in the world, as rapier holds a push,

```
f̄ = (1/dt) ∫ E(s)⁻¹ ds · R½⁻¹ ā = (I + (dt² / 24) [ω]×² + …) R½⁻¹ ā
```

for the odd powers of `s` cancel over a step centred on `s = 0`. So `R½⁻¹ ā` is the mean to second
order in the turn: it is off by `(|ω| dt)² / 24` of `ā` across `ω`. Turned by the end's attitude
instead, `R₁ = R½ E(dt/2)`, it is off by `|ω × ā| dt / 2`: first order. When the rate or the push
changes smoothly over the step, `E(s)` is still `I + s [ω½]×` and `a(t)` still `ā` to first order
in `s`, so the terms of first order still cancel, and what is left is of order `dt²`; and the
halfway turn `R₀ exp(θ / 2)` is the attitude at the step's middle to `|α| dt² / 8` of a turn,
which costs as little. The order is lost only where the turning or the push changes at once within
the step: a landing, a knock. So its specific force is

```
f = R½⁻¹ ((v₁ − v₀) / dt − g),   R½ = R₀ exp(θ / 2)
```

and what it feels, turned back by `R½` and summed over the steps with gravity, is how its velocity
changed, to rounding: an estimator that takes each reading to hold over its step, along the axes of
the step's middle, comes to the world's velocity. A ball spinning at 2 rad/s and pushed along its
own front says what it feels to within `(|ω| dt)² / 24` of it: 1.7 · 10⁻⁴, 4.2 · 10⁻⁵ and
1.0 · 10⁻⁵ m/s² of its 10 m/s² at 100, 200 and 400 Hz (`tests/world.rs`).

In free fall `v₁ − v₀ = g dt` and it feels nothing; at rest on the ground it feels `−g`, one g
upward. `g` is the world's whether gravity pulls the body or not: a weightless body is held up by
something the world does not show, and feels what holds it up, as a hovering vehicle does. At rest
it feels one g upward too, which is what an estimator riding a double integrator expects.

**Its spin-up.** Its turning along its own axes is `ω_b = R⁻¹ ω`, with `ω` along the world's axes,
and the mean over the step of how fast that grows is its change over the step:

```
α = (R₁⁻¹ ω₁ − R₀⁻¹ ω₀) / dt
```

With `Ṙ = R [ω_b]×`, the derivative of `R⁻¹` is `−[ω_b]× R⁻¹`, so
`d/dt (R⁻¹ ω) = R⁻¹ ω̇ − ω_b × (R⁻¹ ω) = R⁻¹ ω̇`: turning along the body's axes changes as the
world's does, turned into the body's. But the body turns under `ω₀` through the step, so
`R₁⁻¹ (ω₁ − ω₀) / dt`, the world's change turned by the end's attitude, is that mean only to first
order: they part by `⅝ dt ω × α` with rapier's substeps, 0.016 rad/s² for a ball turning at 1 rad/s
and spun up at 10 rad/s² about another axis, at 400 Hz (`tests/world.rs`).

All three are of the whole step, whatever made the change. A body that lands during a step feels
the ground's whole stop in that step: dropped onto it at 5 m/s and stopped within the step, it feels
5 m/s over 2.5 ms, 2000 m/s² upward, where a real accelerometer would feel a shorter, sharper knock
with the same change of velocity. A single integrator whose velocity is set anew feels the change in
one step the same way.

`v₀`, `R₀` and `ω₀` are what the last step ended with, or what the body was last put at: a new
start's velocity and attitude and no turning, and a body made again or paused keeps its own. So a
new start, a pause and a resume show no spike, and until a new start has stepped it has no step
behind it: it says it turns at nothing and feels nothing. They are kept rather than read from rapier
as a step begins, because a single integrator's velocity is set before the step.

rapier holds a push still in the world over the step, as the body faced when the step began, while
the body turns `|ω| dt` under it. So the push a body is given is not quite its model's: along the
axes it turns through, it averages its model's turned back by half the step's turn, `|ω| dt / 2` of
it across, 0.025 m/s² of a 10 m/s² push at 2 rad/s and 400 Hz. Its `state` says what it was given.
So does its spin-up: rapier adds a torque's in its substeps as the body turns under it, so over the
step it is its model's turned back by ⅜ of the step's turn, `⅜ |ω| |α| dt` from what the model
asked: a double integrator spun up about one axis while turning about another reads it to 0.94 mrad
of it at 1 rad/s and 400 Hz (the test allows five times that).

A mount's motion is `World::mount`: `triq_models::mount::at` of the body's motion and this spin-up,
but for its velocity. Its rates are its body's along its own axes, and turn it from where it faced
to where it faces exactly, as it is fixed to the body. What it feels is the body's
`f + α × r + ω × (ω × r)` along its axes: `f` and `α` are the means over the step, and so is
`ω × (ω × r)` at the mean rates, to second order. Its velocity is of the moment, as the body's is:
the body's, and its place turning at the body's turning at the end of the step, `v + ω₁ × R r`.
`mount::at` has only a motion, whose rates are the mean over the step, and would leave it
`⅜ α dt × r` behind, 9.4 mm/s a metre out on a body spun up at 10 rad/s², jumping when the spin-up
changes at once. rapier's velocities at a step's end are those of its last substep, half a substep
before the end: a difference of places over two steps puts the body's velocity `a dt / 8` behind the
derivative of its place, and so the mount's, and the mount's place's turning `α dt / 8` behind too,
to second order (`tests/world.rs`). For the same reason what a mount feels and the change of its
velocity over a step part by about `(dt / 4) |α × (ω × r)|`: in each substep rapier turns the body
at the turning after the substep's spin-up, from a place whose velocity is of the turning before it.
That is 4.4 · 10⁻³ m/s² a metre in front of a ball turning at 1 rad/s and spun up at 10 rad/s² about
its right, at 400 Hz, where the end's spin-up and the mean rates made it 1.3 · 10⁻².
`tests/world.rs` checks that a mount's velocity and specific force are those of its place by
differences over a step, on a body spun up about its front and then, at once, about two other axes.

### rapier's settings, checked

| Setting | rapier's | Here | Why, and the test |
| --- | --- | --- | --- |
| contact softness | 30 Hz (60 Hz against the ground), ζ = 10 | 1 MHz, ζ = 1, for both | soft, a box dropped 5 cm sinks 0.22 mm, and a quarter of a second after it was dropped feels 3 mm/s² from one g; stiff, it rests on the ground and feels one g to 1e-12. The box test asks for no more than 0.01 mm and 1e-3 m/s². |
| friction combined | the average | the product, with the ground's 1 | so a body has its own against the ground: a box of friction 0.5 holds against a push of 0.4 of its weight and slides at 0.1 g under 0.6 |
| angular speed | at most an eighth of a turn a step (314 rad/s at 400 Hz) | not limited | a spin of 500 rad/s keeps its speed, and turns at the 496 rad/s rapier's substeps give it (tested) |
| contact passes | 1 a substep | 4 | with one, a box resting on another box felt up to 7.7 m/s² from one g, at 100 Hz and at 400; with four, both feel one g within 1e-3 at either (tested) |
| gyroscopic | on | on | a body tumbling with no torque keeps its angular momentum to `|ω|² dt T` of it, from rapier's explicit first-order step (tested). Measured: 4.0e-4 over 10 s at 400 Hz for diag(1, 2, 3) kg m² and ω = (1, 0.1, 1) rad/s, and 1.6e-3 at 100 Hz: first order. Its energy is not kept, and drifts at first order too: 6.3e-4 of it over the same 10 s, and at ω = (10, 1, 10) rad/s, 6.3% (its momentum 4.0e-3). `rigid.rs`'s RK4 does far better; this is rapier's. |
| substeps | 4 a step | 4 | semi-implicit Euler: a fall is ahead of ½gt² by ½gt·dt/4; the test asks for no more than ½gt·dt |
| turning | a substep turns by 2 atan(ωh/2) | the same | (ωh)³/12 short each substep: 4e-9 rad over 0.5 rad at 400 Hz. A body's rates are what it turned (tested) |
| linear speed | at most 400 m/s, without saying so | not limited | held to 400 m/s, a double integrator told 100 m/s² for 6 s went at 400 m/s and felt no acceleration; now it goes at 600 m/s and feels it (tested) |
| sleeping | allowed | never | |
| continuous collision | against the ground for fast bodies, one substep | the same | the ground is a half space, so nothing goes through it |

### Landing hard

Nothing goes through the ground: it is a half space, all of it below down = 0. But a hard landing is
taken in steps, and a coarse step takes it roughly. The default multirotor dropped level onto the
ground, with its rotors still, measured:

| Rate | Landing at | Hops up at | Tips by | Its centre below where it rests, at most |
| --- | --- | --- | --- | --- |
| 400 Hz | 2 m/s | 0.07 m/s | 0° | 0 |
| 400 Hz | 5 m/s | 0.19 m/s | 0.4° | 0 |
| 400 Hz | 10 m/s | 0.34 m/s | 1.1° | 0 |
| 400 Hz | 50 m/s | 3.7 m/s | over: it flips | 0.05 m |
| 100 Hz | 5 m/s | 1.4 m/s | 20° | 0.01 m |
| 100 Hz | 10 m/s | 2.2 m/s | over: it flips | 0.02 m |
| 100 Hz | 50 m/s | 3.7 m/s | over: it flips | 0.22 m, for a step, and its state says so |

The same world stepped twice from the same start gives the same numbers, in one build on one
machine (tested). rapier's `enhanced-determinism`, for the same numbers across machines, is not on.

A body whose motion stops being a number is taken out of the world, and its node says so. rapier
itself stops a body whose motion would not be a number and holds it where it last was; the world
takes it out then too. Nothing that is not a number is given to rapier: a push with such a part,
or one too large for a number once turned into the world's axes, is not made, and a model treats a
command with such a part as none. A mount whose motion is not a number takes its body out with it.
A body spun at 1e155 rad/s is still a number to rapier, and so are its mounts, as its rates are the
turn it makes in a step, which is at most half a turn; spun up at 1e308 rad/s², rapier's own motion
of it stops being a number, and it is taken out (tested over triq).

## The fixed wing

Its model is `triq_models::fixed_wing`: the air's force and moment and its propeller's, with its
surfaces following what it is told through a lag of 0.01 s, as that crate's README says. Here it is
a free body whose collider is its fuselage, a capsule 1.2 m long and 0.2 m thick by default; its
wing is in its model, not its collider. It is drawn as large as its span, 2.08 m.

**Its start.** With a `speed` of 0 it starts level and still, as any body does, and falls. With more,
it starts trimmed for it: `trim(settings, speed, GRAVITY)` against the world's own gravity, its
attitude and velocity those of the trim (which faces north) turned to its `yaw`, and its surfaces
where the trim holds them, so that told the trim's own command it flies on straight and level.
Started on the ground, it rests the lowest point of its pitched fuselage on it, its centre 0.1178 m
up at 20 m/s, and skims it held up by its wing, the ground pushing it not at all. The trim is
worked out when it starts, and only then. A speed it cannot be trimmed at is refused with the
trim's reason, such as `a fixed wing with these settings cannot fly straight and level at 5 m/s:
its wing would be stalled, ...`, and no body is made, or the body keeps the settings it had. The
default trims from 10.3 to 30 m/s. At 20 m/s its angle of attack is −0.0357 rad (−2.04°), its bank
−4.4 · 10⁻⁴ rad, and its command aileron 0.0047, elevator 0.337, rudder −0.00076 and throttle 0.664.

**It stays trimmed.** Started at 20 m/s, 200 m up, and told its trim's command every step for 10 s,
facing 0, 0.7, π/2, π, −2.5 and 4.0 rad, it strays from its start by no more than this, the worst
of those yaws and the yaw it is at:

| | Height | Airspeed | Heading |
| --- | --- | --- | --- |
| 400 Hz | none | 7.1 · 10⁻¹⁵ m/s (−2.5) | 1.7 · 10⁻¹³ rad (0) |
| 100 Hz | none | 2.0 · 10⁻¹³ m/s (4.0) | 1.7 · 10⁻¹³ rad (0) |
| `rigid.rs` (RK4), 400 Hz, facing 0 and 0.7 | none | 3.6 · 10⁻¹⁵ m/s (0.7) | 1.7 · 10⁻¹³ rad (0) |

Its height does not change at all: its velocity down, under 10⁻¹⁶ m/s, moves it less in a step than
a number at 200 m can show. Over 60 s its heading strays at most 2.6 · 10⁻¹¹ rad (0, 400 Hz), as
its spiral takes up what rounding leaves. Facing 0 and 0.7 rapier at 400 Hz and `rigid.rs` stray by
the same numbers to the last figure shown: at an equilibrium nothing changes for the order of a
step to get wrong, and both are at rounding. `tests/flight.rs` asks, at five of those yaws, for
10⁻⁶ m, m/s and rad/s and 10⁻⁵ rad, from what the trim may leave over (under 10⁻⁹ N and N m) and
the spiral's doubling in 11 s.

Away from an equilibrium the order shows. Kicked from that trim by the same angular impulse at each
rate, J (0, 0.1, 0) over its first step, and flown 10 s on the trim's command, its speed at 100 Hz
and at 200 Hz are at most 6.8 · 10⁻⁵ m/s apart; at 200 and 400, 3.2 · 10⁻⁵; at 400 and 800,
1.5 · 10⁻⁵. Each halving of the step halves the gap, as it does for a step of first order
(`tests/flight.rs`). One place that comes from is the push, which rapier holds still in the world as
the body faced when the step began: on average its model's turned back by half the step's turn,
0.025 m/s² of a 10 m/s² push on a body turning at 2 rad/s at 400 Hz (see [What a body
feels](#what-a-body-feels-and-how-it-turns)). Pushed instead as it faces halfway through the step,
the kicked flights' gaps are 3.7, 1.7 and 0.79 · 10⁻⁵ m/s, about half, and still halve with the
step: the rest is rapier's semi-implicit substeps and the rates a model is told, the mean over the
last step, which this does not part.

**What it feels in trimmed flight.** Level and unaccelerated, an accelerometer feels only what
holds it up: the weight's `(0, 0, g)` turned into its axes and reversed, which pitched by θ and
rolled by φ is `(g sin θ, −g cos θ sin φ, −g cos θ cos φ)`. Level with no sideslip, tan θ = tan α cos φ,
so θ is the angle of attack to φ² of it. At the 20 m/s trim that is (−0.3498, 0.00434, −9.8038)
m/s²: its nose is 2° below level, so its weight pulls it forward along its front by g sin 2°, and
what holds it in level flight pushes it back as much. Facing 0.7 rad, its `state` says
(−0.34977314511447, 0.00433863256970, −9.80376151909175) at the first step, within 4 · 10⁻¹⁵ of
that. Over 10 s and the yaws above it stays within 1.0 · 10⁻¹² of it (0.7, 100 Hz), and a gyroscope
reads nothing: its rates stay under 4.9 · 10⁻¹³ rad/s (π/2, 400 Hz).

**Told nothing.** From the 20 m/s trim with nothing heard, its throttle closes at once and its
surfaces centre in a few hundredths of a second. Its elevator had held its nose down against its
C_m0; centred, the nose comes up, to 0.50 rad (29°) at 2.06 s. Its angle of attack passes the stall,
0.18 rad, at 3.27 s; it is highest, 12.4 m up, at 3.31 s and slowest, 7.5 m/s, at 3.33 s; its angle
of attack is most, 0.325 rad, at 3.62 s. Its nose is lowest, −0.733 rad (−42°), at 4.37 s. It dives
to 19.4 m/s at 6.5 s, bottoms out 9.8 m below where it started at 7 s and climbs again: at 10 s it
is 0.8 m above its start at 8.2 m/s, 131 m north. Its heading and bank barely move, within 0.004 and
0.001 rad. At 100 Hz each of those is the same to 0.2 m and 0.15 m/s. Over 30 s it comes down 30 m,
its phugoid swinging it between 8 and 17 m/s about the 13.06 m/s of a steady glide with its surfaces
centred (L/D 11.3, sinking 1.15 m/s). Its energy falls every step, at either rate, at 13.2 W/kg over
the 30 s against that glide's 11.3. Left longer, its spiral banks it: 0.06 rad at 60 s, 0.55 at 90 s
and 0.81 at 120 s, when it is 169 m down, turning, at 17.5 m/s. It does not fly itself; whatever
flies it holds its bank.

**Each control.** A tenth more of each surface than its trim, 4°, from the 20 m/s trim at 400 Hz.
Each way does much the same with the signs turned: within 1% over the first half second.

- *Aileron*, rolls it right. Over the first step, with the aileron 22% of the way over, it spins up
  at J⁻¹ of its moment: 2.949 rad/s² of roll and 0.211 of yaw (its product of inertia couples them).
  Its roll damping meets the aileron at (C_lδa / −C_lp)(2V / b) δa = 0.4475 rad/s; it rolls at 0.417
  at 0.1 s, its roll mode's 0.034 s and the aileron's lag 93% of the way there, and then a little
  slower, 0.36 at 0.5 s, as the sideslip it makes holds it back. Banked, it turns right: 0.37 rad of
  bank and 0.039 rad of heading at 1 s, 1.19 and 0.55 at 3 s.
- *Elevator*, pitches its nose down: −1.252 rad/s² over the first step. Its short period overshoots
  to −0.194 rad/s at 0.1 s and settles on −0.118 at 0.3 s and −0.120 at 0.5 s, where the short
  period at constant speed says −0.1209; then its phugoid takes over, −0.111 at 1 s.
- *Rudder*, turns its nose left: −0.480 rad/s² of yaw and −0.075 of roll over the first step. Its
  yaw rate reaches −0.197 rad/s at 0.2 s and swings in its Dutch roll; the sideslip rolls it the
  same way through its dihedral, so it banks and turns left: −0.16 rad of bank and −0.080 of heading
  at 1 s, −0.51 and −0.40 at 3 s.

**On the ground** it is its capsule, with the friction 0.5 of its blueprint against the ground's 1.
Trimmed at 20 m/s 2 m up, with the trim's surfaces and its throttle closed, it sinks, its nose
dropping. Its nose touches first, at 2.525 s, 8° down and going 1.97 m/s down and 17.64 m/s
along, and feels 35 m/s² from one g for that step and 250 m/s² for the next; it pivots level, and
its belly lands at 2.5875 s going 0.84 m/s down, and is stopped from sinking within the step:
372 m/s² from one g, as any body here that lands feels its stop within a step (71 and 104 m/s² at
100 Hz). It bounces up at no more than 0.07 m/s, slides on, level, as its wing holds less of it up,
and stops 61 m on at 8.3 s, 5.8 s after it touched. Stopped, it lies on its round fuselage, which
nothing stops from rolling: this one went on rolling about its front at 0.011 rad/s. Its wings,
which would stop that, are not in its collider, and nor are wheels: a landing is a slide on its
belly.

## What was checked and changed

Nothing here is ported: the fixed wing's arithmetic is the models crate's, and its README records
what was checked of it against ROSflight. The plan's suspects for the fixed wing are all in that
model (parasitic drag, the rudder's filter, the stall, the aerodynamics below 2 m/s, a propeller
turning backward). Flown here: the rudder lags as the other surfaces do (its first step turns the
body as a rudder 22% of the way over would, as the aileron's does, where an unfiltered rudder would
turn it as one all of the way over); the air
is switched off at no speed, which is the model's, and a fixed wing started still falls freely in
its first step, as no air goes past it; and a closed throttle never pushes, nor does a windmilling
propeller (with nothing heard its energy falls every step).

**What a body felt was turned by its attitude at the end of the step**, `R₁⁻¹ ((v₁ − v₀) / dt − g)`
(`src/world.rs`, `step`). That is off from the mean over the step along its axes by
`|ω × f| dt / 2`, first order in the turn: for the ball of `tests/world.rs`, turning at 2 rad/s and
pushed at 10 m/s², 0.1, 0.05 and 0.025 m/s² at 100, 200 and 400 Hz, where the attitude halfway
through the step leaves 1.7 · 10⁻⁴, 4.2 · 10⁻⁵ and 1.0 · 10⁻⁵. Fed the end's, an estimator in a
flight turning at up to 1.4 rad/s, with the world and its IMU at 400 Hz, was 1.0 · 10⁻³ rad and
3.1 · 10⁻³ m/s off, against 1.9 · 10⁻⁶ rad and 7.2 · 10⁻⁶ m/s fed true means (measured with the
estimator, not here). It is turned by the attitude halfway through the step.

**Its rates were its turning at the end of the step**, `R₁⁻¹ ω₁`, which is not the turn it made:
`⅜ α dt` more while it spins up, and `(|ω| h)² / 12` of it more turning steadily. Turning at them
for a step missed where the body faces by 6.5 · 10⁻¹⁰ rad a step for the ball spinning steadily at
2 rad/s at 400 Hz, and by `⅜ α dt²` for one spun up. They are the step's turn over its time, and
miss by rounding, under 10⁻¹⁵ rad. A model is told its body's motion, so a fixed wing's damping and
a unicycle's turning are told the mean over the last step, about ⅜ of a step behind the turning at
its end: the fixed wing's numbers above are measured so. The most they moved: its roll at 0.1 s
from the aileron, 0.415 to 0.417 rad/s; its kicked flights' speeds, 8.1 to 6.8 · 10⁻⁵ m/s apart at
100 and 200 Hz; and its landing, a knock that turns on where within a step the ground is met: its
nose touches a step sooner, at 2.525 s, and its belly's knock is 372 m/s² where it was 350.

**A mount's spin-up and velocity, and a fast spin.** A mount's `α × r` took
`R₁⁻¹ (ω₁ − ω₀) / dt`, `⅝ dt ω × α` off the mean spin-up: 0.016 m/s² a metre out on a body turning
at 1 rad/s and spun up at 10 rad/s² about another axis, at 400 Hz. It takes the mean, to rounding.
A mount's velocity turned its place at the body's mean rates, `mount::at`'s, 9.4 mm/s behind the
moment for a mount a metre out on a body spun up at 10 rad/s², and swinging by twice that when the
spin-up turned about: a difference over that step read 0.16 m/s² more than the mount felt in
`tests/world.rs`. It turns at the body's turning at the step's end, to rounding. And rates of more
than half a turn a step were the shorter way round, −181 rad/s for a spin of 500 at 100 Hz; they
are the way round nearest rapier's own turn, 447.

**Left as they are, first order in the step, and rapier's own.** A push is held still in the world
as the body faced when the step began, and is on average its model's turned back by half the step's
turn; pushed as it faces halfway through the step it would be its model's to second order, and the
kicked flights above would be about twice as near each other, which would change how every body
flies. And what a mount feels parts from the change of its velocity by about
`(dt / 4) |α × (ω × r)|`, from how rapier orders a substep's spin-up and its turn (above).

## Left out

- A paused body is out of the world: others go through it (rapier disables its collider with it;
  not tested here). Holding it as a still kinematic body would let them bump into it, at the cost
  of more to keep. A body is not started inside a paused one.
- A unicycle that starts on the ground cannot be pushed off it, or lifted.
- A body made larger is lifted out of the ground, but not moved out of another body it now overlaps.
- A fixed wing's wheels, and a runway: it lands on its fuselage. Wind: the air is still.
- A body does not turn at the start: there is no setting for its rates then.
