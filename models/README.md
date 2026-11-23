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
| `src/fixed_wing.rs` | a fixed-wing aircraft: its settings, its state, its command and `step()` |
| `src/fixed_wing/aerodynamics.rs` | the air's force and moment: angle of attack and sideslip, the book's coefficients, and its stall |
| `src/fixed_wing/propeller.rs` | its motor and propeller: the speed where their torques meet, and the thrust and torque there |
| `src/fixed_wing/trim.rs` | what holds it in straight and level flight at an airspeed |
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

### The fixed wing

**Fixed wing.** A free rigid body pushed by the air and by its propeller: Beard and McLain's model
("Small Unmanned Aircraft", chapter 4) as ROSflight's simulator has it
(`rosflight_sim/simulators/standalone_sim/src/fixedwing_forces_and_moments.cpp`), with the Anaconda
of `rosflight_sim/params/anaconda_dynamics.yaml` as its default. The air is still. Its tests are
`tests/fixed_wing.rs`, `fixed_wing_aerodynamics.rs`, `fixed_wing_propeller.rs` and
`fixed_wing_trim.rs`.

```rust
fixed_wing::step(&settings, &mut state, &motion, command, dt)   // Command { aileron, elevator, rudder, throttle }
fixed_wing::trim(&settings, airspeed, gravity)                 // Trim { angle_of_attack, bank, command, state, motion }
```

Its coefficients come in groups, as the book's tables have them: `lift` and `pitch` (zero, alpha,
pitch_rate, elevator), `drag` (parasitic, oswald_efficiency, pitch_rate, elevator), and `side`,
`roll` and `yaw` (zero, sideslip, roll_rate, yaw_rate, aileron, rudder). A group is given whole: the
one exception here to anything left out keeping its default, as half a group would take the rest
from nowhere that is this aircraft's.

A command is the wire's `Surfaces`: each surface from −1 to 1, a positive aileron rolling it right, a
positive elevator pitching its nose down and a positive rudder turning its nose left, which is what
the book's δa, δe and δr do with the yaml's coefficients; and the throttle from 0 to 1. Having heard
nothing, or told something that is not a number, its surfaces centre and its throttle closes. Its
state is where its surfaces are. Each step:

1. Each surface closes on its command times its most deflection, 40°, with a first-order lag of
   0.01 s, taken exactly as a rotor's speed is.
2. The air. With (u, v, w) its velocity through the air along its own axes, Vₐ their length,
   α = atan2(w, u) and β = atan2(v, √(u² + w²)), which is asin(v / Vₐ) and is 0 standing still.
   Lift, drag and the pitching moment are made by the air in its plane of symmetry, (u, 0, w), at
   V = √(u² + w²) = Vₐ cos β (see below); the side force and the rolling and yawing moments by all of
   it. The rates are made dimensionless, p̂ = b p / 2Vₐ, q̂ = c q / 2V and r̂ = b r / 2Vₐ, and are 0
   where their speed is nothing, as the pressure they multiply is then:

   ```
   lift = ½ρV²S (C_L(α) + C_Lq q̂ + C_Lδe δe)            drag alike, and the pitching moment times c
   f_x  = lift sin α − drag cos α          f_z = −lift cos α − drag sin α
   f_y  = ½ρVₐ²S (C_Y0 + C_Yβ β + C_Yp p̂ + C_Yr r̂ + C_Yδa δa + C_Yδr δr)
                                                       the roll and yaw moments alike, times b
   ```

   The coefficients of the angle of attack are

   ```
   C_L(α) = (1 − σ) (C_L0 + C_Lα α) + σ 2 sin α |sin α| cos α                the book's eq. 4.9
   C_D(α) = C_Dp + (1 − σ) (C_L0 + C_Lα α)² / (π e AR) + σ 2 |sin α|³          4.11, with AR = b² / S
   C_m(α) = C_m0 + C_mα ((1 − σ) α + σ sin α)
   1 − σ(α) = s(M (α₊ − α)) s(M (α − α₋)),   s(x) = 1 / (1 + e^(−x))           4.10
   ```

   σ is the book's blend, with a stall angle of its own on each side, α₊ and α₋, where the book has
   α₀ and −α₀, and written as two logistic steps: the same function, with no exponential that can
   overflow. Past the stall the wing is a flat plate, pushed square to itself with 2 sin²α of the
   dynamic pressure; the book takes the plate's lift there, and here its drag goes with it.
3. The propeller, with the air along its shaft at u. Its motor, given the voltage throttle · V and
   turning against its back EMF K_Q Ω, draws (throttle V − K_Q Ω) / R and turns with K_Q times that
   less its no-load current I₀. The propeller takes `ρ n² D⁵ C_Q(J)`, with n = Ω / 2π, J = u / nD
   and C_Q(J) = C_Q0 + C_Q1 J + C_Q2 J², so the two meet at the larger root of
   `a Ω² + b Ω + c = 0`, with `a = ρ D⁵ C_Q0 / 4π²`, `b = ρ D⁴ C_Q1 u / 2π + K_Q² / R` and
   `c = ρ D³ C_Q2 u² − K_Q throttle V / R + K_Q I₀`. There it pushes `ρ n² D⁴ C_T(J)` along the
   front, and its motor rolls the aircraft against the propeller's turning: −Q about the front.
   Standing still at full throttle that is 1117.7 rad/s and 53.18 N, 1.2 times its weight; at
   20 m/s, 36.4 N, and at 35 m/s, nothing.

Its inertia is the yaml's: Jx = 0.24855, Jy = 0.3784, Jz = 0.618 and the book's product
Jxz = ∫ x z dm = 0.06, which the tensor holds as −0.06. It collides as a capsule along its front,
1.2 m from end to end and 0.2 m thick, of radius 0.1 m: a size chosen here, as the reference has
none, which holds its fuselage and not its wings. Its friction is the crate's 0.5.

**Its stall** is chosen here: α₊ = 0.18 rad, α₋ = −0.30 rad and M = 100. The yaml's α₀ of 3° is no
stall angle, and the reference blends nothing. A cambered wing like this one, its chord 0.235 m at a
Reynolds number of about 3 · 10⁵ (20 m/s; the yaml's OpenVSP variant says the same), reaches a lift
coefficient of about 1.3 at most: airfoils of its kind reach 1.3 to 1.5 there, and a finite wing a
little less. That is an estimate, not a measurement of this aircraft. With α₊ = 0.18 the most lift is
1.29, at 8.5°, which is 13.7° above its angle of no lift, −5.2°, about where such wings stall. Upside
down a cambered wing stalls sooner and with less lift, and holds on for 10° or more below its angle of
no lift: with α₋ = −0.30 its least lift is −0.97, at −15.7°, 10.5° below it. The book's one α₀ either
way would have stalled it at −9°, 4° below its angle of no lift, with a least lift of −0.35.
M = 100, twice the 50 of the book and the yaml, keeps the lift within 10⁻⁴ of the linear wherever a
stall angle is 0.1 rad away, as it is at every trim from 12 to 30 m/s; with 50 it would be 7 · 10⁻³.
The share of the linear lift falls from 90% to 10% over 2.5°. Level, it stalls at about 10.3 m/s.

What the blend buys and what it costs, in drag: past the stall the wing is pushed square to itself,
falling flat by 2 + C_Dp of the dynamic pressure and tail first by C_Dp alone, where the book's drag
of making lift goes on growing, to 3.7 falling flat and 14 tail first. But the flat plate's drag is
small at moderate angles, so drag falls through the stall: C_D is 0.118 at 9° and 0.066 at 12°, where
the book's rises to 0.163, and 0.123 at 20°, where a real stalled wing has about 0.35.

**Trim** solves six equations, no force and no moment over with its weight under the gravity it is
given, for six unknowns: the angle of attack, the bank, the three surfaces and the throttle, flying
level with no sideslip. The propeller's torque rolls it, so the aileron and rudder answer it, without
yawing, and the bank carries the side force they make. Newton's method solves them on `step`'s own
arithmetic, with a Jacobian by central differences and each step halved until it leaves less over,
to 10⁻¹⁰ N and N m. It starts level and centred at full throttle, where its propeller pushes at any
speed the aircraft can hold. A trim at or past either stall angle is refused as a stall, whatever
balances it there (past the stall the plate's lift grows again, to its most at 54.7°, and the
propeller can hold up the rest); so is one that needs more of a surface or of the throttle than there
is, and one that Newton's method cannot balance. Each says why. A trim between the most lift, 8.5°,
and the stall angle, 10.3°, would be on the back of the lift curve and is not refused; Newton's
method from level does not go there (at 10.3 m/s it trims at 8.25°). At 20 m/s: α = −2.04°,
elevator 0.337 (13.5°, holding the nose against C_m0 = 0.135), throttle 0.664, aileron 0.0047 and
rudder −0.00076 against the propeller's 0.15 N m, and a bank of −0.025°. It trims from 10.3 m/s to
30 m/s: slower, its wing stalls (it trims at 10.3 m/s and not at 10.25); faster, its propeller cannot
hold its drag (31 m/s would need throttle 1.03).

**Flown from trim** at 20 m/s on `rigid.rs` at 400 steps a second, it drifts 10⁻¹³ m in 30 s. Kicked
to a pitch rate of 0.1 rad/s:

- Its short period rings with a half period of 0.234 s. The estimate at constant speed,
  `s² + (Z_α − M_q) s − Z_α M_q − M_α (1 − Z_q) = 0`, gives ω = 18.98 rad/s, ζ = 0.70 and 0.232 s.
- Its phugoid swings its speed at ω = 0.552 rad/s, a period of 13.3 s, with ζ = 0.52. Lanchester's
  `√2 g / V = 0.694 rad/s` (9.06 s) holds the angle of attack. This aircraft's strong pitch damping,
  C_mq = −38.21, holds its nose back as its path curves, by `M_q / M_α` of the pitch rate, which takes
  lift away: as if its mass were `1 + ρ S c (C_Lα C_mq / C_mα − C_Lq) / 4m = 1.605` times as much, at
  any speed, so `ω = 0.694 / √1.605 = 0.548 rad/s`. Its drag, and its thrust falling as it speeds up,
  damp it.
- Its spiral grows: a bank doubles in about 11 s at 20 m/s, 6.6 s at 15 m/s and 4.1 s at 12 m/s.
  `C_lβ C_nr − C_nβ C_lr` is `(−0.13)(−0.1541) − (0.1301)(0.25) = −0.0125`, and the spiral is stable
  only when it is positive: its roll from yaw rate, C_lr = 0.25, is large beside its dihedral,
  C_lβ = −0.13. Whatever flies it holds its bank.

**Doubts about the data.** The yaml's `C_m_O`, 0.135, is ten times the Aerosonde's 0.0135
(`aerosonde_dynamics.yaml`), from which much of the yaml is taken, and the Anaconda's own analyses beside it in the params folder give
−0.010 (`openvsp_anaconda_dynamics.yaml`) and 0.003 (`xflr5_anaconda_dynamics.yaml`). It is why its
cruise trim needs 13.5° of elevator, nose down: with the XFLR5 pitching coefficients it trims at
20 m/s with 1.4°. Its `C_ell_r`, 0.25, is the Aerosonde's too, where the analyses give 0.11 and 0.13.
They are kept, as the yaml is the reference. The spiral is unstable with all three sets: the
criterion above is −0.0125 with the yaml's, −0.0109 with XFLR5's and −0.0064 with OpenVSP's.

What it leaves out: wind; the ground, and landing gear; the motor's own lag, as the reference leaves
it out, for its speed settles each step; the propeller's gyroscopic torque and its slipstream over the
tail. Past the stall only the coefficients of the angle of attack change: the elevator's and the
rates' stay the book's linear ones. And the book's flat plate is a poor stalled wing between 15° and
40°: at 20° its lift is 0.22 and the model's drag 0.123 (0.080 of it the plate's), where a real one
lifts about 0.9 and drags roughly 0.35. Square to the air it pushes with 2, where a real plate pushes
with about 1.2.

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

### The fixed wing

From ROSflight's `fixedwing_forces_and_moments.cpp` (the model at `:597-782`, its parameters at
`:62-156`) and `anaconda_dynamics.yaml`. Each of the plan's five suspects for it is below.

**Lift and drag into the body's axes** (`:726-744`). `C_X = −C_D cos α + C_L sin α` and
`C_Z = −C_D sin α − C_L cos α`, for the coefficients of α, of q and of δe alike: the book's rotation
by α of drag against the air and lift square to it. Derived and agreed: with the body going
(cos α, 0, sin α) through the air, drag is along −(cos α, 0, sin α) and lift along
(sin α, 0, −cos α), up at α = 0. Here lift and drag are worked out first and then turned, which is
the same by linearity. Pinned by projecting the force on the air's way and square to it at three
angles, and by the forces at α = 0, 20 m/s, worked from the yaml: 66.74 N of lift, 7.107 N of drag.

**The stall** (`:716-721`). The reference writes the book's σ and sets it to 0, so its lift is linear
at any α, and gives a stall angle of 0.05236 rad, 3°. Here the book's blend is on, with the stall
angles and sharpness above, and σ is written as two logistic steps, which is algebraically the same
(1 − σ = A B / ((1 + A)(1 + B)) for its two exponentials A and B) and cannot overflow. Pinned against
the book's σ as the book writes it over the whole circle, by the most and least lift and where they
are, by the plate's lift past the stall either way, and by the linear lift well short of it.

**A negative stall of its own.** New. The book's blend is symmetric about α = 0, with −α₀ for the
negative stall. This wing's lift is nothing at −5.2°, so with α₀ = 0.18 rad its least lift would be
−0.35, at −9°, 4° below its angle of no lift, where a cambered wing holds on for 10° or more. Here
the negative stall angle is a setting of its own, α₋ = −0.30 rad, in the same two logistic steps.

**Parasitic drag** (`:723`). The reference reads its parasitic drag from `C_D_p`, a name that in its
own scheme is the drag of the roll rate, never uses the `C_D_O` and `C_D_alpha` it loads (`:89-90`),
and writes the Oswald factor as 0.9 and π as 3.14159 beside a `wing_epsilon` it does not use. Here the
drag is the book's eq. 4.11, `C_Dp + (C_L0 + C_Lα α)² / (π e AR)`, the drag of making lift on top of
the parasitic: the yaml's `C_D_p` is that parasitic drag, 0.043, the same as its `C_D_O`, and the
Oswald factor is a setting, 0.9. Settings that nothing uses are not settings: `C_D_O`, `C_D_alpha`,
`wing_epsilon`, the yaml's other zero cross terms (`C_L_beta`, `C_m_p` and their like), `KV` (which is
K_Q in other units: 60 / (2π 560) = 0.017052) and `servo_refresh_rate`.

**Past the stall, drag and the pitching moment too.** New. The book blends only lift to the flat
plate. Its drag of making lift is the linear lift squared, which goes on growing: falling flat
(α = 90°) it is 3.7 and tail first (α = 180°) 14, where the plate it blends toward has 2 and nothing.
Here the same σ takes it to the plate's drag, 2 |sin α|³, so the plate is pushed square to itself in
lift and drag alike. And the book's `C_m0 + C_mα α` is not the same at α = π and α = −π, which are the
same air from behind: tail first, the wrench would jump by `C_mα 2π`, 33 N m at 5 m/s, between a hair
of downward air and a hair of upward. Here past the stall α gives way to sin α: the same either way,
C_m0 tail first, and at most `C_m0 + C_mα` square to the air. Both are choices, not from a textbook,
and pinned by falling flat, held up by `2 + C_Dp` of the dynamic pressure (no faster than 8.10 m/s),
and by tail first, held back by its parasitic drag alone with the same wrench either side of α = ±π.

**Lift, drag and the pitching moment from the air in the plane of symmetry.** New. The book gives
every coefficient ½ρVₐ²S. But α = atan2(w, u) has no value moving sideways, where u = w = 0, and with
the full pressure the force it makes jumped there: at 10 m/s along its right, a hair of air ahead or
behind, (±10⁻⁹, 10, 0) m/s, gave a vertical force of −16.7 N or 0, and a hair above or below ∓67.4 N,
three times its weight. That is a tumble or a slide now, and with wind it is an aircraft standing in
a crosswind. The air along the span slides past the wing's sections and presses on none of them: a
section's lift and moment are made by the air across it, in the plane of the front and down, as the
sweep theory of yawed wings has it (the "independence principle"). So lift, drag and the pitching
moment are taken here from the air in the plane of symmetry, (u, 0, w): at the angle of attack α, at
√(u² + w²) = Vₐ cos β, pressing with ½ρ(u² + w²)S, the book's times cos²β (1% less at β = 0.1 rad),
with q̂ made dimensionless by that speed. At β = 0 nothing changes. The side force and the rolling
and yawing moments keep all of the air. The parasitic drag of the fuselage, which in truth feels all
of the air, now feels only that in the plane: moving sideways it is held back by its C_Yβ β alone.
Pinned by the forces at β = 0.3 against cos²β of the book's, and by a hair of air either way while
moving sideways.

**Slow flight** (`:709`, `:760-775`). The reference uses the aerodynamics only above 2 m/s; below,
only the propeller's thrust (none at a throttle under 0.01) and no moment at all. Here there is no
switch: the forces go with the speed squared, a rate made dimensionless is 0 where its speed is
nothing, as the pressure it multiplies is then, α is 0 standing still, and β is atan2(v, √(u² + w²))
where asin(v / Vₐ) would be 0/0. Pinned standing still (nothing,
whatever it turns at), barely moving (finite and tiny), tail first, falling flat, and over 20 000
random flows and 20 000 random steps, none of which make a number that is not one.

**The surfaces** (`:646-659`). The reference filters the aileron and the elevator with a Tustin
form at a fixed refresh time of 0.003 s, whatever the step, and uses the rudder unfiltered
(`:741`, `:749`, `:759`). Here all three follow the same first-order lag, taken exactly over the
step's own dt. Pinned by each reaching 1 − 1/e in one time constant cut into 1, 3, 10 or 1000 steps.

**The propeller** (`:688-706`). The quadratic is the motor's torque meeting the propeller's, derived
above, and agrees with the reference's, as do its thrust and torque with n² multiplied in. Three
changes. Its speed is the reference's root, unguarded there: a negative root, or none, would turn the
propeller backward or make every force not a number; here it is 0. The reference meets the air at
Vₐ; here at u, the airspeed along the shaft, which is what the advance ratio means (at the trims from
12 to 30 m/s they differ by less than 0.3%, at 10.3 m/s by 1%). And past the advance ratio where its thrust is nothing, 0.41, the fit goes
on falling: with the throttle closed at 20 m/s the air turns the propeller at 50 rad/s, where the fit
pulls back with 23 N, which no stopped or windmilling propeller of this size does; here thrust and
torque are no less than nothing. Pinned by the motor's torque meeting the propeller's from its
coefficients at 28 throttles and airspeeds, and by the static speed and thrust worked out by hand.
At full throttle the thrust grows by 0.12 N per m/s at first, the motor speeding up as the propeller
unloads, and falls past 1 m/s: that is the reference's coefficients, kept, and worked out in the test.

**Which way the propeller rolls it** (`:750`). The reference subtracts the propeller's torque about
the front: a propeller that turns clockwise seen from behind, whose motor pushes the airframe the
other way, as it must. Kept, with no setting for the other hand. Pinned standing still at full
throttle: −1.981 N m about the front.

**The product of inertia.** ROSflight's `standalone_dynamics.cpp:114-118` puts the yaml's
`Jxz: 0.06` into the tensor as +0.06. The yaml's Jx, Jy, Jz and Jxz are the book's names, and the book
defines `Jxz = ∫ x z dm` and its tensor with −Jxz off the diagonal, as every inertia tensor has:
a point mass m at r adds `m (|r|² 1 − r rᵀ)`, whose x z element is −m x z. So here the tensor holds
−0.06. That the yaml means the book's Jxz is read from its names; it was not checked against the
airframe. The sign matters little here: linearised at 20 m/s (in a prototype of this model written
apart from it, in Python, and not part of the crate), the spiral is the same either way, and the
Dutch roll has a period of 0.77 s and ζ = 0.27 with −0.06, against 0.80 s and 0.33 with +0.06.

**Trim** is new: the reference's file has none. It takes gravity from whoever calls it, as a model
here carries none of its own. A balance at or past either stall angle is refused: past the stall the
plate's lift grows again, so a test of the lift's slope, as it was, let through a balance at 53° that
the propeller holds up, found with the Anaconda's XFLR5 pitching coefficients at 8 m/s.

**Settings that make no sense are refused**, each with its reason: stall angles of a right angle or
more either way, a negative stall angle that is not negative, a negative parasitic drag, an Oswald
factor outside (0, 1], whose 1 is the elliptic wing's least drag of making lift, and a surface's most
deflection of a right angle or more.

Left out of the reference as its own machinery: the mixer and the PWM it unmixes (`:606-631`), the
parameter callbacks, and the time stamp. Wind (`:666-675`) is left out, for now.
