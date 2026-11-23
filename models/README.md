# triq-models

How vehicles move, as plain arithmetic: no triq, no physics engine and no messages. A model is a
vehicle's settings, what it remembers from one step to the next, and a function from how its body
moves now and what it is told to what it asks of whatever moves the body. A physics world asks
each of its bodies' models once a step and moves the bodies itself. The tests here fly a model
with the free rigid body in `rigid.rs` instead.

The world's axes are north, east and down; a body's own are front, right and down, from its
centre of mass. Lengths are metres, times seconds and angles radians. 3D arithmetic is glam's f64
types. `Motion` and `Wrench` here are the wire's messages of those names in glam's types and
without a time, so whatever uses both calls the wire's `wire::Motion`.

| File | What it is |
| --- | --- |
| `src/lib.rs` | `Motion`, `Wrench`, `Actuation` (a wrench, or a velocity to impose), and `Blueprint`, `Shape` and `Freedom`: what a body is, for whatever moves it, and its checks |
| `src/mount.rs` | `Mount`, a place on a body and the way it faces there, and `at()`: how it moves with the body |
| `src/rigid.rs` | a free rigid body stepped by RK4 |
| `src/single_integrator.rs` | a body that moves at the velocity it is told |
| `src/double_integrator.rs` | a mass that accelerates as it is told, and feels no gravity |
| `src/unicycle.rs` | a body held to the ground and driven by the forces of its tyres |
| `src/multirotor.rs` | a body with rotors: its settings, its state, and `step()` |
| `src/multirotor/rotor.rs` | one rotor: its lag, its thrust and its reaction torque |
| `src/multirotor/allocation.rs` | a wrench shared out among the rotors, keeping attitude control when it cannot all be had |
| `src/earth.rs` | the earth a vehicle moves over: gravity, the WGS84 ellipsoid, a `Place` on it |
| `src/earth/origin.rs` | `Origin`: where a world's origin is on the earth, and the flat map between the world's places and the earth's |
| `src/earth/atmosphere.rs` | the standard air: its pressure, density, temperature and pressure slope at an altitude, and the altitude at a pressure |
| `src/earth/magnetic.rs`, `wmm2025.rs` | the earth's magnetic field at a place and a date, from the World Magnetic Model 2025 |
| `tests/` | a file for each, `blueprint.rs` for `lib.rs` |

## A model

Each model has `Settings`, which arrive as JSON (anything left out keeps its default, a field it
does not know is an error, and the default is a vehicle that works), `blueprint(&settings)`, which
checks them and says what the body is, and the function that drives it:

```rust
single_integrator::drive(command)                                   // Command { linear, angular }: velocity
double_integrator::drive(&settings, &motion, command)               // Command { linear, angular }: acceleration
unicycle::drive(&settings, &motion, command, dt)                    // Command { speed, turn_rate }
multirotor::step(&settings, &mut state, &motion, &command, dt)      // Command { wrench, rotors }
```

Each gives an `Actuation` for the next step. A command of `None` means nothing has been heard
lately: the single integrator stands still, the double integrator stops accelerating, and the
unicycle is told speed 0 and turn 0, so it brakes. A multirotor's `Command` has a wrench, a throttle
for each rotor, both or neither; with neither its rotors spin down. A multirotor also has a `State`,
its rotors' speeds and how they share out a wrench, made by `State::new(&settings)`, which checks the
settings as `blueprint` does; a state is used with the settings it was made from.

Input that is not a number is never an accident: a command with a part that is not a number is no
command, a multirotor's wrench with one is no wrench, and a throttle that is not a number is 0.

A test flies a model like this, with no gravity for a weightless body:

```rust
let blueprint = double_integrator::blueprint(&settings)?;
let mut motion = Motion::default();
for _ in 0..steps {
    let Actuation::Wrench(wrench) = double_integrator::drive(&settings, &motion, Some(&command)) else { unreachable!() };
    motion = rigid::step(blueprint.mass, blueprint.inertia, &motion, &wrench, DVec3::ZERO, dt);
}
```

**Single integrator.** A ball whose velocity is imposed (`Freedom::Imposed`): it is told the
velocity, along the world's axes, and the turn rates, about its own. It is weightless, and its mass,
which nothing uses, is 1 kg. Its default radius, 0.1 m, is chosen here.

**Double integrator.** A weightless free ball. It asks for the force `R⁻¹(m a)` for the
acceleration `a` it is told along the world's axes, and the torque `I α` for the angular
acceleration about its own. A solid ball's inertia is the same about every axis, so `ω × Iω` is
nothing and `I α` is all the torque `α` takes. Its default, 1 kg and 0.1 m, is chosen here.

**Unicycle.** A box held to the ground plane (`Freedom::Planar`) whose collider has no friction:
its tyre forces are the model's, worked out at its centre of mass. With `u` its forward speed, `v`
its sideways speed and `r` its yaw rate, all along its own axes:

```
F_x = clamp(m (speed − u) (1 − e^(−dt/speed_time)) / dt,  ±m grip_forward)
F_y = clamp(m (r u − v / dt),                              ±m grip_sideways)
M_z = I_zz (turn_rate − r) (1 − e^(−dt/turn_time)) / dt
```

Its speed and its turn each follow what it is told as a first-order lag, `ẋ = (x* − x) / τ`, which
over a step leaves `e^(−dt/τ)` of the gap. Held over the step, a push of `(x* − x)(1 − e^(−dt/τ)) / dt`
a second lands it exactly there, whatever `τ` is and without overshoot; as `dt / τ` goes to 0 it is
`(x* − x) / τ`, which a step of no time is given.

Along axes that turn at `r`, the acceleration sideways is `v̇ + r u`, so `F_y = m (v̇ + r u)`. With
`v̇ = −v / dt` the sideways speed is gone in one step, and `r u` is the cornering force that keeps it
going where it points. It slides exactly when that needs more than `m grip_sideways`. Its turn is
not held to any grip: told to turn faster than its tyres can corner, it turns anyway and slides.
At 10 m/s turning at 1.5 rad/s with a sideways grip of 6 m/s² it goes nearly twice as far north as
`v / ω` on its first half turn (13.0 m against 6.7). With both tyre forces at their limits, nothing
in the model steers its path any more: a slide that goes on drifts across the ground rather than
settling on a circle.

Its defaults are made up, as nothing in the reference drives on wheels: 10 kg, a yaw inertia of
0.43 kg m² (a box of 10 kg, 0.6 m by 0.4 m), grips of 4 m/s² forward and 6 m/s² sideways, a speed
time of 0.5 s, a turn time of 0.25 s, and a box 0.6 by 0.4 by 0.3 m.

**Multirotor.** A free rigid body with rotors that push it up along its own axes. Each rotor has a
place on the body and a spin; they share a thrust constant `k_T`, a torque constant `k_Q`, a top
speed `ω_max` and a time constant `τ`. Each step:

1. Each throttle, held from 0 to 1, asks for the thrust `k_T (u ω_max)²`. That is where the rotors
   start from: without throttles, nothing.
2. The wrench, if there is one, is shared out on top of that (below).
3. Each rotor closes on `√(t / k_T)`, the speed at which it makes its share `t`:
   `ω += (ω_target − ω)(1 − e^(−dt/τ))`, exact whatever the step.
4. What the rotors then make, `k_T ω²` upward at their places and `k_Q ω²` against their spins
   about down, with the drag of still air, is the wrench on the body: `½ ρ C_d A |v| v` against the
   body's motion, and `T k_i (v_x, v_y, 0)` against its motion across the rotors' discs, with `T`
   the thrust they make and `v` along the body's axes.

It collides as a box, by default 0.74 by 0.74 by 0.2 m, wide enough for the reference's 0.381 m
propellers at the ends of its arms: a size chosen here, as the reference has none. Its friction, as
that of every body here but the unicycle, is 0.5, also chosen here.

The allocation works in thrust per rotor, where everything is linear and each rotor makes from 0
to `T_max = k_T ω_max²`. `B` is 4 by N: its rows are what each rotor's thrust makes of total thrust
`[1]`, roll torque `[−y_i]`, pitch torque `[x_i]` (both from `r × (0, 0, −t)`), and yaw torque
`[−spin_i κ]` with `κ = k_Q / k_T`. `B⁺ = Bᵀ(BBᵀ)⁻¹` has the columns `c_T, c_x, c_y, c_z`. Of the
wrench, the thrust is `T = −force.z` (what is asked along the front and the right, no rotor makes),
roll and pitch are `r = c_x M_x + c_y M_y` and yaw `y = c_z M_z`. With `interval(t)` the range of
`a` that keeps every `t_i + a c_T,i` from 0 to `T_max`:

```
if interval(base + r + y) is not empty:   k_rp = k_y = 1                       all of it, if it fits
otherwise:
  k_rp = the largest k in [0, 1] with interval(base + k r) not empty          roll and pitch first
  k_y  = the largest k in [0, 1] with interval(base + k_rp r + k y) not empty then yaw
(lo, hi) = interval(base + k_rp r + k_y y)
t = base + k_rp r + k_y y + clamp(T, lo, hi) c_T                              total thrust gives way last
```

If some `k` fits, every smaller one does (halfway between thrusts that fit, every rotor is still in
range), so halving finds the largest. So a wrench whose least-squares share fits on top of the
throttles is made exactly; one that does not keeps roll and pitch first, yaw next, and lets total
thrust give way. Clipping each rotor on its own would lose attitude first. No thrust with some torque
asked still spins rotors, so a landed controller sends no torque, or nothing.

Two things fall short of the best that could be done. When not everything fits, roll and pitch get
as much as fits with no yaw, which can be less than the most that some yaw would leave room for. And
only the least-squares share is tried: with more than four rotors, other thrusts make the same
wrench, so total thrust can give way although some of those would have made all of it. (A hexarotor
asked for what rotor 0 makes alone at full thrust makes the torques, and three times the thrust.)

`blueprint` refuses rotors whose `BBᵀ` is singular, that cannot make thrust and the three torques
each on its own, and rotors that cannot lift without turning the body: where some rotor's share of
total thrust, in `c_T`, is not more than 0, as when they are all ahead of the centre of mass.

### The rotor constants

The default multirotor is the reference's quad: ROSflight's simulated multirotor,
`rosflight_sim/params/multirotor_dynamics.yaml`, arms of 0.25 m at 45°, 135°, 225° and 315°
turning −1, +1, −1, +1, 3.5 kg, an inertia of diag(0.08, 0.08, 0.12). Its rotor
(`multirotor_forces_and_moments.cpp:165-231`) is a motor's electrical equation driving a propeller
whose coefficients fall with the advance ratio. In still air the advance ratio is 0, so
`C_T = CT_0` and `C_Q = CQ_0`, and at full throttle its motor turns where the propeller's torque
meets the motor's, `a ω² + b ω + c = 0`:

| | | With the reference's numbers |
| --- | --- | --- |
| `k_T` | `CT_0 ρ D⁴ / (2π)²` | 0.08729101 · 1.225 · 0.381⁴ / (2π)² = 5.7075 × 10⁻⁵ N s² |
| `k_Q` | `CQ_0 ρ D⁵ / (2π)²` | 0.00428594 · 1.225 · 0.381⁵ / (2π)² = 1.0677 × 10⁻⁶ N m s² |
| `ω_max` | `(−b + √(b² − 4 a c)) / 2a`, with `a = k_Q`, `b = K_Q² / R`, `c = K_Q I₀ − K_Q V / R` | 793.49 rad/s, with V = 24 V, R = 0.042 Ω, I₀ = 1.5 A, K_Q = 0.028937 N m/A |

So `T_max` is 35.9 N a rotor, and the four lift 4.2 times the weight. `multirotor.rs` works the same
numbers out from the YAML's in a test.

What this leaves out of the reference's rotor: the motor's electrical equation, so that here speed is
the throttle times `ω_max`, where there it is the root of the quadratic at the voltage the throttle
gives (the throttle that hovers is 0.489 here and 0.480 there); thrust and torque coefficients that
fall as air comes through the disc faster, so that here a climbing rotor loses no thrust; the
reference's floors on speed and on the coefficients; wind, here and in the body's drag, which
ROSflight works out from the airspeed; and ground effect.

It also leaves out the rotors' inertia. A rotor that changes speed pushes the body back about its
axis with `J ω̇`. flightstack's example configurations give a rotor 0.0004 kg m²
(`config/noisy-rectangle-rotors.toml` and the other `config/noisy-*.toml`; its tests use the same);
nothing in ROSflight does. A 10% step in speed at hover, 38.8 rad/s closed with τ = 0.02 s, starts
at `J Δω / τ = 0.78 N m`, against the 0.16 N m of one rotor's reaction at hover, `k_Q ω²`. So a yaw
is answered sooner, and harder at first, than this model says. Left out with it is the gyroscopic
torque of rotors spinning while the body turns, which cancels between rotors of opposite spin at the
same speed.

The time constant has no value in the reference. It is 0.02 s, a choice: about what the reference's
motor, turning a rotor of that 0.0004 kg m², takes to settle about hover,
`J / (K_Q² / R + 2 k_Q ω) = 0.019 s`.

## What was checked and changed

**Which way a rotor's reaction turns the body.** ROSflight sums `direction · C_Q ρ D⁵ ω² / (2π)²`
over the rotors and puts the negative of it about down (`multirotor_forces_and_moments.cpp:224` and
`:273`); flightstack's `motor.rs:314-315` puts `reaction_torque_sign · Q` along the thrust axis,
which is up. Both make the reaction torque about down `−direction · k_Q ω²`: `direction` is the way
the rotor turns about down, and the body is pushed the other way, as it must be. Here a rotor's
`spin` is the same thing (1 is clockwise seen from above), and its reaction about down is
`−spin k_Q ω²`, so the default quad with spins −1, +1, −1, +1 is the reference's: its front right
rotor turns counter-clockwise seen from above and turns the body clockwise. Pinned by `rotor.rs` and
`multirotor.rs` (raising the front right rotor turns the body right).

**Roll and pitch rows.** `r × (0, 0, −t) = (−y t, x t, 0)`. ROSflight's `−T d sin θ` and
`T d cos θ` (`:214-215`, with `x = d cos θ`, `y = d sin θ`) agree.

**Body drag.** ROSflight's `−½ ρ A C_D |Va|² Va / |Va|` (`:237-244`) and flightstack's
`motor.rs:321` are `−½ ρ C_d A |v| v`, as here. ROSflight's zero below 1 mm/s is left out: the
formula is already zero at rest, and continuous. Pinned by the terminal speed
`√(2 m g / (ρ C_d A)) = 26.15 m/s`, and by the drag of a hovering body going 2 m/s.

**Rotor drag across the discs.** ROSflight's `diag(−T k_i, −T k_i, 0) Va` (`:249-253`) and
flightstack's `motor.rs:324-325` are `−T k_i (v_x, v_y, 0)` with `T` the total thrust, as here. It
stands for the blades being pushed back as they cross the air sideways, which grows with the thrust:
plausible as a first model, and not checked against anything but the reference.

**Ground effect** (`:255-263`) is left out: it is a force that does not depend on the rotors, so a
multirotor with its rotors stopped would be lifted near the ground. flightstack removed it for that
reason (`docs/reference-defects.md:16`).

**The rigid body.** flightstack's `dynamics.rs:196-212` keeps velocity along the body's axes, with
`v̇ = F/m − ω × v`, and quaternions scalar first, and turns the velocity with stage quaternions that
are not unit length. Here velocity is along the world's axes, `v̇ = R F / m + g`, with no term for
the axes turning, and a stage's quaternion is made unit length before it turns the force; both are
the same equations and fourth order (halving the step cuts the error 16-fold here). Gravity is a
vector of the world's here, where the reference counts it in the wrench. The rotation,
`ω̇ = J⁻¹(τ − ω × Jω)`, agrees (`:210`). Pinned by a body that cones as Euler's equations say, and a
tumbling one that keeps its energy and its angular momentum in the world.

**The mounts.** Derived, not ported. A point fixed to the body at `r` is at `p + R r`, goes at
`v + R(ω × r)`, and accelerates at `p̈ + R(α × r + ω × (ω × r))`. Less gravity and along the
body's axes, `p̈` gives the body's own specific force `f`, so the mount's is
`q_m⁻¹(f + α × r + ω × (ω × r))`. Pinned by central differences of a mount's place, velocity and
attitude on a pushed, tumbling body.

**The unicycle.** Derived as above. Its speed and turn laws are each a first-order lag taken exactly
over a step, as the rotor's is: `(x* − x) / τ` held over a step overshoots when `τ` is less than the
step, and runs away when it is less than half of it. Pinned by a turn that closes without overshoot
for turn times from a hundredth of the step to a hundred steps. A slide goes wider than `v / ω` on
its first half turn; after that, as its turn is not held to its grip, it does not settle.

**The allocation** is new. flightstack's `motor.rs:180-207` inverts a 4 × 4 matrix in squared speed
with no limits, and `rotor_allocation.rs` finds the bounded least-squares answer offline; neither
keeps attitude first. Rotors are refused when, with each row of `B` scaled to length 1, `BBᵀ` has a
determinant under 10⁻⁶ (1 for rows at right angles): a threshold chosen here. Pinned by a pitch
that fits only with the yaw asked beside it, by a hexarotor asked for what three neighbouring rotors
make at full thrust, and by many thrusts in range asked for what they make.

**The plan's suspects** ("Math to check while porting") are all in controllers, estimators,
sensors and the fixed wing: none touches this crate's four models.

Left out of flightstack's models as its own machinery: tilted rotors, rotor faults and their
performance factors, the ground contact of `step_with_ground`, and its error type.

**The earth** (`src/earth*`).

- **Places.** flightstack turns latitude and longitude into metres on a sphere of radius
  6 378 137 m (`contracts/src/geography.rs:44`), and ROScopter on one of 6 378 145 m
  (`estimator_ros.hpp:29`). The earth is an ellipsoid: at 40° that sphere makes a degree of
  latitude 0.26% too long and one of longitude 0.14% too short, which is metres in a kilometre.
  Here a metre north or east is an angle by the WGS84 ellipsoid's meridian and prime-vertical
  radii at the origin, raised by its altitude. The map is flat: `Origin`'s doc gives how far it
  strays from the ellipsoid (7.7 cm at 1 km and 7.7 m at 10 km at the default origin, growing
  with latitude).
- **Air.** The International Standard Atmosphere's troposphere, with the standard's own
  constants. ROSflight's barometer (`standalone_sensors.cpp:305`) uses rounded ones, about 6 Pa
  off at 1 387 m. flightstack's (`apps/src/sensors.rs:247`) is a straight line from sea-level
  pressure at the world's origin, which ignores the origin's altitude. An estimator that takes
  the air's density as 1.225 kg/m³ is 13% out at the default origin's altitude: the density and
  the slope of pressure with height are here for it to use.
- **Magnetic field.** WMM2025, ported from flightstack's `estimation/src/geomagnetic.rs` and
  written with the Schmidt functions straight from their recurrence. It agrees with NOAA's
  hundred published test values to 0.001 nT, and its table with NOAA's file number for number.
- **Gravity.** `GRAVITY`, 9.81 m/s², is what every world here falls with. The standard air is
  defined with 9.806 65, and keeps it: its published pressures only come out with that value.
