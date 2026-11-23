# triq-physics-rapier

One physics world, stepped at a fixed rate by the program that hosts it, whose bodies are triq
nodes that the program runs itself. A body's kind is its model, from `triq-models`: it is driven
by what it hears, and sends how it moves. The world's own node, `world`, lists every body each
step, for whatever draws them.

```rust
let runtime = Runtime::new("physics")?;
let mut physics = triq_physics_rapier::offer(&runtime, WorldSettings::default())?;
// the program may offer other crates' kinds on the same runtime, and groups of them
physics.run()?; // steps on the wall clock until the runtime is asked to stop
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

Each sends `state: Motion`, how it moves, and `mounts: Mounts`, how each place on it where sensors
and cameras sit moves; each allows 32 inputs. `world` sends `bodies: [Body] + World`: every body,
paused or not, with its name, its shape (the `shapes` constant of its kind), its size (the width of
the smallest ball about its centre that holds its collider) and where it is. An empty world sends an
empty list.

A body acts on the last thing each input heard, until it has heard nothing on it for its `timeout`.
Then its model is told nothing: the single integrator stands still, the double integrator stops
accelerating and coasts, the unicycle brakes and stops turning, and a multirotor's rotors spin
down. A multirotor's two inputs are timed apart: it makes the wrench on top of the throttles while
both are heard, and either alone while only it is.

## Settings

Each body's, as JSON; anything left out keeps its default, and a field that is not known is an
error:

```json
{ "position": [0, 0, -1], "yaw": 0.5, "timeout": 0.25, "mounts": [{ "position": [0.1, 0, 0], "pitch": -0.3 }], "model": { "mass": 2.0 } }
```

**Settings are replaced whole.** New settings are all of a body's settings, and anything they leave
out is its default again. Sent only `{"timeout": 0.5}`, a body flying at `[3, 4, -20]` is put on
the ground at the origin, at rest: a new start. A change must carry `position`, `yaw` and `model` as
they are. The settings the runtime shows for a node are all of them: change those, and send them
back. Sent back unchanged, they change nothing.

| Field | Default | What it is |
| --- | --- | --- |
| `position` | `[0, 0, 0]` | where it starts, metres north, east and down of the world's origin: no more than 1e6 m from it along each, where a place still holds to a ten-billionth of a metre |
| `yaw` | 0 | which way it faces at the start, radians to the right of north; it starts level |
| `timeout` | 0.25 | seconds an input may be quiet before what it heard is not there: counted in steps, `timeout / dt` to the nearest step, and at least one |
| `mounts` | none, which is one at its centre of mass facing its way | at most 8 (`triq_models::mount::Mount`), sent in this order |
| `model` | the model's defaults | its model's own settings, as its model says (`triq_models::<kind>::Settings`) |

Where a body starts is where it is asked to, but for these:

- A body held to the ground starts on it, whatever down says.
- A body that collides with the ground does not start in it: asked to, it starts resting on it. The
  default position puts every body but the single integrator resting on the ground at the origin.
  A multirotor in the air or on the ground is only a matter of its position.
- A body that would start inside another moves east by its own size, as many times as it takes to
  touch none. Two vehicles made from one group, which cannot be told apart where they start, start
  side by side. Touching counts as inside: two balls asked for one place end up two of their widths
  apart, as one width puts them exactly touching. Each body asked for one place is tried against
  every body at each place it tries, so the time grows as the cube of how many: 100 multirotors
  asked for one place took 32 ms, 200 took 0.11 s and 400 took 0.7 s, all within one step.

Settings are checked as they arrive, with the model's own blueprint. A field that is not known, or
not of its type, is refused by the runtime: no node is made, or its settings stay as they were.
Settings that cannot be a body when the node is made leave a node with no body, which says why on
the node and is made when settings that can be arrive. Settings that cannot be a body later are
said on the node, and the body keeps those it had. (The runtime still shows the ones it was given.)

New settings while it runs: a new `position` or `yaw` puts the body there, at rest, with what its
model remembers as at the start. New `model` settings make the body again where it is, moving as it
is, with what its model remembered that still fits: a multirotor keeps its rotors turning, if it
has as many as before, and starts them from still if not. A body made again is seated as a new
start is: a body held to the ground stands on it, and one that is now in it is lifted out to rest
on it. New `mounts` or `timeout` are taken as they are.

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

## Files

| File | What it is |
| --- | --- |
| `src/lib.rs` | `offer()`, `WorldSettings`, the kinds' names, and `Settings`: a body's settings |
| `src/world.rs` | `World`: rapier, and nothing else. Bodies made from a blueprint, pushed by an actuation, read back as a motion. No triq and no model. |
| `src/physics.rs` | `Physics`: the world and its bodies as nodes. `step()` and `run()` |
| `src/kinds.rs` | `Kind`, what a kind of body is, and `BodiesOf` a kind, its nodes: what is asked of them, how they are driven, and what they send; the step goes through every kind's as `Bodies` |
| `src/kinds/<kind>.rs` | each kind: its ports, its model, and how what it hears becomes what its model is told |
| `src/held.rs` | what an input last heard, and at which step |
| `src/bin/triq-physics-rapier.rs` | a program that hosts a world |
| `tests/world.rs` | the world alone, flown with the models: no triq |
| `tests/pacing.rs` | when `run()` steps next, with no clock |
| `tests/{offer,inputs,settings,pause,groups,run}.rs` | the nodes over triq, a file for each subject; `tests/support/bench.rs` is the node they drive them with |

## The world

rapier runs in the world's own axes, north, east and down: gravity is `(0, 0, +9.81)`, and the
ground is everything below down = 0, a half space. Nothing is converted. rapier's angular velocity
is along the world's axes; a body's rates are that turned into its own.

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

### What a body feels

How fast a body's velocity changes over a step is `(v₁ − v₀) / dt`, its mean acceleration over the
step, along the world's axes. An accelerometer feels its acceleration less gravity's, along its own
axes, so its specific force is

```
f = R₁⁻¹ ((v₁ − v₀) / dt − g)
```

with `R₁` its attitude at the end of the step, the one sent beside it. In free fall `v₁ − v₀ = g dt`
and it feels nothing; at rest on the ground it feels `−g`, one g upward. `g` is the world's whether
gravity pulls the body or not: a weightless body is held up by something the world does not show,
and feels what holds it up, as a hovering vehicle does. At rest it feels one g upward too, which
is what an estimator riding a double integrator expects.

Its rates are `ω_b = R⁻¹ ω`, with `ω` along the world's axes. With `Ṙ = R [ω_b]×`, the derivative of
`R⁻¹` is `−[ω_b]× R⁻¹`, so `d/dt (R⁻¹ ω) = R⁻¹ ω̇ − ω_b × (R⁻¹ ω) = R⁻¹ ω̇`: rates along the body's
turning axes change as the world's do, turned into the body's. So its angular acceleration is

```
α = R₁⁻¹ ((ω₁ − ω₀) / dt)
```

Both are the mean over the step, whatever made the change: a push, the ground, another body. A body
that lands during a step feels the ground's whole stop in that step: dropped onto it at 5 m/s and
stopped within the step, it feels 5 m/s over 2.5 ms, 2000 m/s² upward, where a real accelerometer
would feel a shorter, sharper knock with the same change of velocity. A single integrator whose
velocity is set anew feels the change in one step the same way.

`v₀` and `ω₀` are what the last step ended with, or what the body was last put at: a new start
is at rest, and a body made again keeps its own. So a new start, a pause and a resume show no spike.
They are kept rather than read from rapier as a step begins, because a single integrator's velocity
is set before the step.

rapier holds a push still in the world over the step while the body turns under it, `|ω| dt` of a
turn. So what a body feels, read at the end of the step, is that far from what its model asked:
a double integrator spun up about one axis while turning about another reads its angular
acceleration to about `|ω| |α| dt`, 2.5 mrad of it at 1 rad/s and 400 Hz (the test allows twice
that).

A mount's motion is `triq_models::mount::at` of the body's motion and this angular acceleration.
`tests/world.rs` checks that a mount's velocity and specific force are those of its place by
differences over a step, on a body spinning up about two axes.

### rapier's settings, checked

| Setting | rapier's | Here | Why, and the test |
| --- | --- | --- | --- |
| contact softness | 30 Hz (60 Hz against the ground), ζ = 10 | 1 MHz, ζ = 1, for both | soft, a box dropped 5 cm sinks 0.22 mm, and a quarter of a second after it was dropped feels 3 mm/s² from one g; stiff, it rests on the ground and feels one g to 1e-12. The box test asks for no more than 0.01 mm and 1e-3 m/s². |
| friction combined | the average | the product, with the ground's 1 | so a body has its own against the ground: a box of friction 0.5 holds against a push of 0.4 of its weight and slides at 0.1 g under 0.6 |
| angular speed | at most a quarter turn a step (314 rad/s at 400 Hz) | not limited | a spin of 500 rad/s keeps its speed |
| contact passes | 1 a substep | 4 | with one, a box resting on another box felt up to 7.7 m/s² from one g, at 100 Hz and at 400; with four, both feel one g within 1e-3 at either (tested) |
| gyroscopic | on | on | a body tumbling with no torque keeps its angular momentum to `|ω|² dt T` of it, from rapier's explicit first-order step (tested). Measured: 4.0e-4 over 10 s at 400 Hz for diag(1, 2, 3) kg m² and ω = (1, 0.1, 1) rad/s, and 1.6e-3 at 100 Hz: first order. Its energy is not kept, and drifts at first order too: 6.3e-4 of it over the same 10 s, and at ω = (10, 1, 10) rad/s, 6.3% (its momentum 4.0e-3). `rigid.rs`'s RK4 does far better; this is rapier's. |
| substeps | 4 a step | 4 | semi-implicit Euler: a fall is ahead of ½gt² by ½gt·dt/4; the test asks for no more than ½gt·dt |
| kinematic turning | a substep turns by 2 atan(ωh/2) | the same | (ωh)³/12 short each substep: 4e-9 rad over 0.5 rad at 400 Hz |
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
command with such a part as none. A mount whose motion is not a number takes its body out with it:
spun at 1e155 rad/s, a body is still a number to rapier, but a mount a metre out is not.

## Left out

- A paused body is out of the world: others go through it (rapier disables its collider with it;
  not tested here). Holding it as a still kinematic body would let them bump into it, at the cost
  of more to keep. A body is not started inside a paused one.
- A unicycle that starts on the ground cannot be pushed off it, or lifted.
- A body made larger is lifted out of the ground, but not moved out of another body it now overlaps.
- The fixed wing, which is someone else's to add as a fifth kind: a file in `src/kinds/`, a name in
  `lib.rs` and a line in `Physics::new`.
