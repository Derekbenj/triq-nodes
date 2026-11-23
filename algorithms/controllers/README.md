# triq-algorithm-controllers

Controllers of a multirotor, and the followers that tell them where to fly, as
[triq](https://github.com/Derekbenj/triq) nodes. There are two tracks, which take the same
`Trajectory` and send the same `Wrench`:

```
trajectory ─▶ trajectory_follower ─▶ command (ControlCommand) ──▶ controller_cascade ─▶ wrench
trajectory ─▶ flatness_follower ───▶ attitude (AttitudeCommand) ─▶ controller_quaternion ─▶ wrench
```

The first is ROScopter's: its trajectory follower and its cascade of PID loops, as flightstack
ported and corrected them, with what this port found besides put right. Inside it the attitude is
roll, pitch and yaw. The second has no Euler angles in it: the flatness follower builds the
attitude a trajectory asks for directly, with its rates and angular acceleration, and the
quaternion controller holds an attitude from the error quaternion. It cannot gimbal lock.

```sh
cargo run --release -p triq-algorithm-controllers    # runtime "controllers": offers all four kinds
cargo test -p triq-algorithm-controllers
```

## `controller_cascade`

```
estimate: Input<Motion>          how the vehicle moves: the truth from a body, or an estimate
command:  Input<ControlCommand>  four values and one of the twelve modes of triq_message_types::modes
wrench:   Output<Wrench>         force [0, 0, −thrust] and torque, body axes, with the estimate's time
```

It runs when either input has something. It takes the newest command, then answers every estimate
waiting, in order, with `dt` from the estimates' own times. The first estimate, time that goes back
(the world started again) and a gap of more than 0.1 s start the loops again, and are not
answered. An estimate of the same moment as the last, as two sources of one body would send, is
passed over and changes nothing; one whose time is not a number is refused, reported, and changes
nothing.

A command is followed until a newer one comes or it is `timeout` seconds old, counted in the
estimates' time from the first estimate after it. One that is stale, or not valid, is let go of
for good: a command from before the world started again stays stale, however far the new clock
runs. With no command to follow the node sends nothing and its loops are cleared: the body stops
its rotors by itself when it hears nothing. A step the cascade refuses (a number that is not
finite, an attitude its mode cannot work with) sends nothing and is reported as the node's error.
New settings rebuild the controller; the command and the time stay.

A mode enters the chain where its values are:

```
position ─▶ velocity ─▶ acceleration ─▶ roll, pitch ─▶ torque about the front and the right
                                    └─▶ thrust
yaw ─▶ yaw rate ─────────────────────────────────────▶ torque about down
```

| Mode | Position | Velocity | Acceleration | Roll, pitch | Yaw |
| --- | --- | --- | --- | --- | --- |
| `POSITION_YAW` | N, E, D | ← | ← | ← | yaw → rate |
| `VELOCITY_ALTITUDE_YAW_RATE` | D | N, E | ← | ← | rate |
| `ACCELERATION_YAW_RATE` | | | front, right, down | ← | rate |
| `VELOCITY_YAW_RATE` | | N, E, D | ← | ← | rate |
| `POSITION_VERTICAL_VELOCITY_YAW` | N, E | D | ← | ← | yaw → rate |
| `ATTITUDE_YAW_THROTTLE` | | | | roll, pitch | yaw → rate |
| `ATTITUDE_YAW_RATE_THROTTLE` | | | | roll, pitch | rate |
| `BODY_RATES_THROTTLE` | | | | roll and pitch rate | rate |
| `WRENCH` | | | | torque | torque |
| `ATTITUDE_YAW_THRUST` | | | | roll, pitch | yaw → torque |
| `ATTITUDE_YAW_RATE_THRUST` | | | | roll, pitch | rate |
| `BODY_RATES_THRUST` | | | | roll and pitch rate | rate |

A yaw rate is the body's own, about its down axis, as `modes` says, and goes through the yaw rate
loop. A throttle is a thrust of the weight times throttle over `equilibrium_throttle`. Every mode's
torque is limited by `max_torque`, and its thrust kept between what `min_throttle` and
`max_throttle` make, `WRENCH` too.

Inside, the attitude is roll, pitch and yaw, as ROScopter has it. So the controller is singular at
±90° of pitch, where roll and yaw are not defined: the modes that use them are refused there, with
an error and no wrench. `BODY_RATES_*` and `WRENCH` use no angles and still work. The quaternion
controller has no such place; this one is ROScopter's.

## What the nodes share

Every kind here runs when either of its inputs has something. It takes the newest of what it
follows, then answers every estimate waiting, in order, with `dt` from the estimates' own times,
and what it sends has the estimate's time. The first estimate, time that goes back (the world
started again) and a gap of more than 0.1 s start its loops again, and are not answered. An
estimate of the same moment as the last is passed over; one whose time is not a number is
refused and reported. What it follows is followed until something newer comes or it is `timeout`
seconds old, counted in the estimates' time from the first estimate after it; one that is stale,
or not valid, is let go of for good. With nothing to follow a node sends nothing and its loops are
cleared, and whoever hears it lets go in turn, down to the body, which stops its rotors. A step
the arithmetic refuses sends nothing and is reported as the node's error. New settings rebuild
the arithmetic; what it follows and the time stay. This is `src/following.rs`, which the
cascade's node uses too.

## `trajectory_follower`

```
estimate:   Input<Motion>          how the vehicle moves: the truth from a body, or an estimate
trajectory: Input<Trajectory>      where it should be, and how that is changing
command:    Output<ControlCommand> mode ATTITUDE_YAW_RATE_THRUST: roll, pitch, body yaw rate, thrust
```

ROScopter's follower, as flightstack corrected it. A PID on position along north, east and down,
damped by how far the body's velocity is from the trajectory's, plus the trajectory's acceleration,
is the acceleration to make. Less gravity, with at least `min_lift` g of it upward, it is the force
per unit of mass the thrust must make, and the body's down axis is to point against it. Along the
level front and right of the heading the body has, that is a roll and a pitch, worked out as the
cascade's `ACCELERATION_YAW_RATE` works them out: tan θ = f_front/f_down and
sin φ = f_right/|f|. The thrust makes the upward part at the tilt the body has now, the whole of
`mass·|f|` once it has the tilt asked for; upside down, none.

A PID on the heading, damped by how far its rate is from the trajectory's, plus that rate, is how
fast the heading is to turn. Its target is the trajectory's yaw, which is not wrapped, brought
within half a turn of the heading. How fast the heading turns is measured from the body's rates,
(q·right_z + r·down_z)/|front_level|², with no angle differenced. The cascade holds a yaw rate about
the body's own down: of yaw, then pitch, then roll turning at ψ̇, θ̇ and φ̇, that is
r = ψ̇ cos θ cos φ − θ̇ sin φ, with θ̇ how fast the pitch asked changes as the trajectory's jerk and
the heading's turn change the force.

It refuses a body pitched straight up or down, which has no heading, and one within 10⁻⁶ of being
on its side, where no thrust holds it up.

## `flatness_follower`

```
estimate:   Input<Motion>           how the vehicle moves
trajectory: Input<Trajectory>       where it should be, smooth through snap
attitude:   Output<AttitudeCommand> the reference the trajectory asks for, and the attitude and thrust to aim at
```

A multirotor is differentially flat: from a trajectory smooth through snap, the attitude, the body
rates and the angular acceleration that fly it follow exactly. Per unit of mass, a = g·down − T·b
with b the body's down axis, so the down axis is along g·down − a, and the thrust is the mass times
its length. The right axis is along down × heading and the front completes them, right × down: the
front is as near the heading as a direction square to the down axis can be (Mellinger and Kumar,
2011). Their first two derivatives come of jerk, snap, the yaw rate and the yaw acceleration by
the product rule, and the rates are how the axes turn into each other: about the front the right
turns toward down, ω_x = ẏ·z; ω_y = ż·x; ω_z = ẋ·y. The angular acceleration is their
derivatives, ω̇_x = ÿ·z + ẏ·ż and so on round.

That, of the trajectory alone, is `reference`. `attitude` and `thrust` are the same construction of
the acceleration the position loops correct (the trajectory follower's loops), with nothing of how
the correction changes: it is not smooth, and nothing is fed forward from it.

The construction is singular in free fall, where the thrust has no direction, and where the thrust
lies along the heading, a body pitched a quarter turn along it, where no front square to the
thrust is nearer the heading than any other. It refuses within 10⁻⁶ g and 10⁻⁶ rad of them and
sends nothing. Near them the rates grow as one over the thrust, and as one over the sine of the
angle between the down axis and the heading. Upside down is not singular: 2 g down is a body rolled
a half turn, still facing the heading.

## `controller_quaternion`

```
estimate: Input<Motion>           how the vehicle moves
attitude: Input<AttitudeCommand>  what to hold, as the flatness follower sends it
wrench:   Output<Wrench>          force [0, 0, −thrust] and torque, body axes, with the estimate's time
```

Nothing between the attitude it is given and the torque it sends is an Euler angle.

- **Error.** q_e = q_target⁻¹ ⊗ q is the turn from the target to the body; its vector part is along
  the turn's axis, which is the same in the body's axes and the target's. The error is
  2·sign(w)·(x, y, z): 2 sin(φ/2) about the axis of a turn φ, taken the short way round. At exactly
  a half turn both ways are as short, and it turns about (x, y, z) as the quaternion has it.
- **Torque.** Per axis a PID on the error, damped by the rate error ω − ω_r, where
  ω_r = RᵀR_d ω_d is the reference's rates in the body's axes. To it is added ω × Jω, which keeps
  the body turning as it does, and J(RᵀR_d α_d − ω × ω_r), which is J times how fast ω_r changes:
  Ṙ = R[ω]× and Ṙ_d ω_d = R_d(ω_d × ω_d) = 0. On the reference the body turns exactly as it does.
  The torque is limited by `max_torque`, and the loops are held within it, as the cascade's are.
- **Tilt limit.** With `max_tilt` set, a target whose down axis is further than that from the
  world's is turned back about the level axis square to its tilt until it is within it. That keeps
  its heading, the turn about down, and the way it tilts. Upside down, every level axis is square
  to its tilt, and it turns back about its own front. The thrust is then what makes the same upward
  force at the limit, T cos(tilt)/cos(max_tilt), or none if the force asked pushes down. `null` is
  no limit, for a vehicle meant to flip.
- **Thrust.** The force asked, the target's thrust along its up, made along the up the body has:
  T·(b_target · b), held between `min_thrust` and `max_thrust`.

It refuses a command that is not valid, an attitude (the body's, the target's or the reference's)
that is no rotation, a thrust less than nothing, and a number that is not finite, given or worked
out, and nothing it sends is not a number. Quaternions of either sign and of any length but none
are the rotations they point along.

## Settings

Anything left out keeps its default, and a name that is no setting is refused. New settings, as
`set_params` gives them, replace all the settings: what they leave out goes back to its default,
not to what it was. A loop, of `kp`, `ki`, `kd`, `tau` (seconds) and `min` and `max`, is given
whole, but for its limits: a limit left out, or `null`, is no limit. Every default is for the
reference vehicle, 3.5 kg with J = diag(0.08, 0.08, 0.12) kg m², and every `tau` is 0.05 s.

### `controller_cascade`

| Setting | Default | What it is |
| --- | --- | --- |
| `mass`, `gravity` | 3.5 kg, 9.81 m/s² | the vehicle's weight is their product |
| `position` | kp 0.5, 1, 1; ki 0.01, 0.01, 0; kd 0.1, 0.4, 0.4; no limits | north, east, down: m/s per m |
| `velocity` | kp 0.1, 0.1, 0.4; ki 0.01; kd 0.1; down from −1/0.65 to 0.5 | north, east, down: g per m/s |
| `attitude` | kp 5, 5, 2; ki 0, 0, 0.002; kd 0.8, 0.8, 1; ±10 | roll, pitch, yaw: N m per rad |
| `rates` | kp 0.5; ±10 | roll, pitch, yaw rate: N m per rad/s |
| `yaw` | kp 4, kd 2; ±1 | yaw to yaw rate: rad/s per rad |
| `max_angle` | 25° in radians, less than π/2 | the most roll and pitch asked for |
| `max_rate` | 60°/s in radians | the most roll, pitch and yaw rate asked for |
| `max_torque` | 10 N m | about each of the body's axes |
| `min_throttle`, `max_throttle` | 0.4, 0.85 | the least and the most thrust, as throttle |
| `equilibrium_throttle` | 0.65, between the two | the throttle that hovers |
| `timeout` | 0.5 s | how long a command is followed; 0 follows it until a newer one comes |

The gains are flightstack's `ControllerConfig` defaults.

A loop whose output nothing is added to before it is limited is held within that limit as well as
its own: the attitude and rate loops within `max_torque`; the north and east velocity loops within
±tan of the smaller `max_angle`, in g, the most a level tilt makes; the down velocity loop within
what the throttle limits make level, from 1 − `max_throttle`/`equilibrium_throttle` to
1 − `min_throttle`/`equilibrium_throttle` g, which by default is from 0.31 g up to 0.38 g down. A
loop whose own limits leave nothing of that is refused, by its name.

### `trajectory_follower`

| Setting | Default | What it is |
| --- | --- | --- |
| `mass`, `gravity` | 3.5 kg, 9.81 m/s² | the thrust is the mass times the force per unit of mass |
| `position` | kp 1.5, 1.5, 4; ki 0.01, 0.01, 0.05; kd 1, 1, 3.5; across ±4.57, down −3.02 to 3.77 | north, east, down: m/s² per m, damped per m/s of velocity error |
| `yaw` | kp 2, kd 1; ±60°/s in radians | heading to heading rate: rad/s per rad, damped per rad/s of rate error |
| `descent_window` | 3 m | the most below the body the down loop is asked to go to |
| `min_lift` | 0.4 g, more than 0 and no more than 1 | the least of the thrust asked for upward |
| `timeout` | 0.5 s | how long a trajectory is followed; 0 follows it until a newer one comes |

The gains are flightstack's `FollowerConfig` defaults. The limits are not the reference's, which
has none: they are what the cascade's default limits make level, as the cascade holds its own
velocity loops. Across, g·tan 25° = 4.57 m/s² either way; down, from g(1 − 0.85/0.65) = 3.02 m/s²
up to g(1 − 0.4/0.65) = 3.77 m/s² down; the heading's rate, the cascade's 60°/s. A vehicle with
other limits gives its loops other limits.

### `flatness_follower`

| Setting | Default | What it is |
| --- | --- | --- |
| `mass`, `gravity` | 3.5 kg, 9.81 m/s² | as the trajectory follower's |
| `position` | as the trajectory follower's | north, east, down |
| `descent_window` | 3 m | as the trajectory follower's |
| `timeout` | 0.5 s | as the trajectory follower's |

It has no heading loop: the heading is in the attitude, and the quaternion controller holds it.

### `controller_quaternion`

| Setting | Default | What it is |
| --- | --- | --- |
| `inertia` | diag(0.08, 0.08, 0.12) kg m², row by row | finite, symmetric and positive definite |
| `attitude` | kp 5, 5, 2; ki 0, 0, 0.002; kd 0.8, 0.8, 1; ±10 | about front, right, down: N m per unit of error, damped per rad/s of rate error |
| `max_torque` | 10 N m | about each of the body's axes |
| `min_thrust`, `max_thrust` | 21.13 N, 44.90 N | the least and the most thrust |
| `max_tilt` | 25° in radians, more than 0 and less than π/2; `null` for none | the most a target's down axis is from the world's |
| `timeout` | 0.5 s | how long a command is followed; 0 follows it until a newer one comes |

The loops are the cascade's attitude loops, flightstack's `ControllerConfig`, which its geometric
controller uses too; the thrust limits are what the cascade's throttle limits make, 0.4 and 0.85 of
the weight over 0.65, and the tilt limit is its 25°.

## Files

```
src/lib.rs               offer(), the kinds' names
src/following.rs         what every node does with time: dt from the estimates, the newest of what it follows
src/pid.rs               Pid: one loop
src/cascade.rs           Cascade and CascadeSettings: the modes, as a plain struct
src/cascade/node.rs      its node
src/follower.rs          Follower and FollowerSettings: ROScopter's trajectory follower
src/follower/position.rs the position loops both followers share
src/follower/node.rs     its node
src/flatness.rs          attitude_reference(), FlatnessFollower and FlatnessSettings
src/flatness/node.rs     its node
src/quaternion.rs        QuaternionController and QuaternionSettings
src/quaternion/node.rs   its node
src/bin/                 the program that offers the kinds
tests/pid.rs             each term of the loop, its limits and what it refuses
tests/cascade.rs         every mode against hand-worked wrenches, every limit, and what is refused
tests/flight.rs          the cascade in closed loops on a rigid body of the reference vehicle at 400 Hz
tests/follower.rs        the trajectory follower a step at a time
tests/flatness.rs        the flatness follower: its construction against another and against central differences
tests/quaternion.rs      the quaternion controller a step at a time
tests/tracks.rs          both tracks flying triq-models' reference multirotor at 400 Hz
tests/offer.rs           the cascade's node over triq
tests/offer_tracks.rs    the other three nodes over triq
```

## How the tracks fly

`tests/tracks.rs` flies each track on `triq-models`' multirotor with the free rigid body, so its
rotors' 0.02 s lag, their limits, the allocation that keeps roll and pitch first, and the drag of
the air are in the loop. The bounds come from the followers' position loops as a linear system with
the attitude taken as instant. Neither follower knows of the air: the rotors' drag across their
discs, the thrust times 0.05 s/m, is about c = 0.49 m/s² per m/s near hover, so a path at ω rad/s
is followed with an error of |c·iω/(−ω² + (kd + c)·iω + kp + ki/iω)| per metre of it: 0.17 m per m
across at 0.5 rad/s, 0.31 at 1 rad/s.

| Flight | Cascade track | Quaternion track | Bound, and why |
| --- | --- | --- | --- |
| hover after a shove of 0.5 m/s north and west | 0.33 m at most | 0.34 m | 0.4 m: linear, 0.29 m; then within 2 cm after 8 s |
| 2 m step north | peak 2.26 m, within 5 cm after 4.6 s | 2.26 m, 4.6 s | 2.35 m and 7 s: linear, 2.20 m and 4.9 s |
| circle, 2 m at 0.5 rad/s, heading turning at 0.3 rad/s | 0.34 m off | 0.35 m | 0.4 m: linear, 0.34 m |
| figure of eight, 2 m at 0.5 rad/s and 1 m at 1 rad/s, heading through ±π | 0.41 m | 0.50 m | 0.6 m: linear, up to 0.46 m |
| the same eight with no air | 0.18 m | 0.0004 m | see below |
| upside down, 20 m up | | falls 4.1 m, level in 0.9 s | 7 m, 2 s |
| tumbling at 720°/s | | 2.7 m away, level in 1.9 s | 4 m; still within 2.5 s; level within 5 s |
| a flip through 90° of pitch | refused at 90° | within 0.065 rad of the flip, falls 5.6 m | 0.1 rad, 7 m |

On the same smooth trajectory the quaternion track follows more closely than the cascade track, but
only where the air does not swamp both. The cascade is told roll and pitch and nothing of how they
change; its attitude loop (ω_n = 7.9 rad/s, ζ = 0.63) and the rotors lag the tilt by about 0.18 s,
which misses the path's jerk times 0.18 s of acceleration: up to 0.19 m on the eight, linear, and
0.18 m flown. The quaternion track is fed the rates and angular acceleration and misses 0.0004 m.
In the reference vehicle's air, both are some 0.4 m off from the drag alone, and the cascade's lag
is of the other sign to the drag (its error is driven by (c − 0.18·ω²)·v rather than c·v), so it
is the closer, 0.41 m against 0.50 m. Neither follower feeds the drag forward; that would need its
model, which flightstack's notes leave to later work, and this crate does too.

With the thrust, or the torque about any one axis, the wrong way round, every flight fails.

## What was checked and changed

Each change has a test that fails without it.

### The PID and the cascade

The sources are flightstack's `crates/control/src/{pid,cascade}.rs` (below, `pid.rs` and
`cascade.rs`) and ROScopter's `roscopter/src/controller/{simple_pid,controller_cascading_pid}.cpp`.

**The PID's filter** (`pid.rs:285`, `simple_pid.cpp:105-106`). The derivative is of the measurement
through s/(τs + 1), that is the lag 1/(τs + 1) on the measurement's rate. The reference discretises
it by Tustin's rule, s = (2/T)(z − 1)/(z + 1): d[n] = (2τ − T)/(2τ + T)·d[n−1] +
2/(2τ + T)·(x[n] − x[n−1]). That factor is negative when T > 2τ, so a slow estimate, or a small τ,
makes the derivative ring, changing sign every step. Here the rate over a step is the difference
quotient u = (x[n] − x[n−1])/T, held over the step, and the lag answers a held input exactly:
d[n] = a·d[n−1] + (1 − a)·u with a = e^(−T/τ), between 0 and 1 for every τ and T. A step in the
measurement is checked against this closed form with T far below τ, near it and far above it, and a
steady climb against its rate. τ = 0 makes a = 0, the difference quotient alone, and is allowed
again, as the reference allows it.

**The PID's trapezoid integral** (`pid.rs:299`) agrees, checked against sums worked by hand.

**The PID's first sample** (`pid.rs:86-91`). After a reset the reference's last measurement and
error are 0, so its first step differentiates the jump from 0 to wherever the measurement is (a
height loop 10 m up sees the height change at 2·10/(2τ + T), 195 m/s, at 400 Hz, and asks for its
`kd` of 0.4 times that) and integrates back to an error of 0. Here a history starts with its first
sample, which is neither differentiated nor integrated. A gap of more than a second
(`pid.rs:275-278`) starts it again in the same way, as the reference means it to.

**The PID's three ways of not winding up** are (a) no integration while the proportional and
derivative terms alone are past a limit (`pid.rs:295-296`, `simple_pid.cpp:114-120`), (b) cutting
the integral back to what puts the output on the limit (`pid.rs:312-317`, `simple_pid.cpp:131-136`),
and (c) discarding an integral step that pushes into a limit further down the chain
(`pid.rs:118-126`, used at `cascade.rs:244-252`). All three are for one thing: not learning what the
limits leave no room for. (a) also drops the integral from the output while it holds (its `i` is 0,
`pid.rs:290-294`), so the output jumps by the whole integral as the proportional term crosses the
limit; (b) throws away what was learned whenever a transient takes the output to the limit. Here
there is one rule, (c)'s: an integral step that would take the output further past a limit is not
taken, and one that brings it back is, at either limit.

**Limits further down the chain.** The rule only works against a limit the loop knows. flightstack
gave the torque limit to its attitude and rate loops (`cascade.rs:244-252`); here it is made their
own limit, since nothing is added to their output after them, and needs no `ControlLimit`. The
reference's north and east velocity loops are unlimited (`cascade.rs:64-65`), so their integrals
learn the whole time the tilt limit holds what they ask for, and its down velocity loop may ask
for 1/0.65 g up (`cascade.rs:66`) where the most throttle makes 0.31 g. Here both are held to what
the tilt and the thrust make, level, as the settings section says. On the defaults a 50 m step
north, most of it flown at the tilt limit, overshoots by 32% with the reference's limits and by
17% with these; as a linear system any step overshoots by 23%.

**A loop's limits** are numbers or none. The reference's unlimited loops have ±`f64::MAX`, which
JSON shows as 1.7976931348623157e308; here a limit left out, or `null`, is no limit.

**The PID's other refusals.** The reference refuses an error above 9 999 999 and a `dt` under 10 µs
(`pid.rs:243-248`, `simple_pid.cpp:78`). Here a sample is refused when it is not finite or `dt` is
not more than 0, and so is an output that overflows, as flightstack refuses it (`pid.rs:252-262`);
the C++ would pass it off as the limit.

**Settings refused** that the reference takes: a throttle that hovers outside the throttle limits,
which could not hover; a `max_angle` of π/2 or more, which could ask for the singular pitch; and a
loop whose own limits leave nothing of the limit after it, named.

**Yaw across ±π** (`cascade.rs:293-297`). In the two position modes the loop from a yaw to a yaw
rate is given no rate, so it differentiates the measured heading, which jumps by 2π where it
crosses ±π: a kick of about 2π·2/(2τ + T) through `kd` = 2. Every yaw loop here is given how fast
yaw changes, which is measured. A turn through ±π is the same turn, moment by moment, as one that
crosses nothing.

**Angle loops and body rates** (`cascade.rs:344, 361, 371`). The loops on roll, pitch and yaw are
given the body's rates p, q, r as the rates of those angles. They are the same only when the body
is level. Banked 60° and turning steadily, roll and pitch do not change, yet q is sin 60° of the
turn, so the pitch loop holds a torque against a pitch that is not moving, and settles off its
target by kd·q/kp. The loops here are given φ̇ = p + tan θ (q sin φ + r cos φ),
θ̇ = q cos φ − r sin φ and ψ̇ = (q sin φ + r cos φ)/cos θ, the map the reference has at
`cascade.rs:176-182`, which a test checks against a finite difference of glam's Euler angles. Each
angle loop still drives the body axis of its name; that is the small-angle approximation
ROScopter's design rests on, and is left.

**Acceleration to tilt and thrust** (`cascade.rs:318-336`, `controller_cascading_pid.cpp:426-449`).
Per unit of weight, a = down − T·b, with b the body's down axis, which pitch and then roll turn to
(sin θ cos φ, −sin φ, cos θ cos φ). So T = |down − a|, sin φ = a_right/T, as the reference has, and
tan θ = −a_front/(1 − a_down). The reference's pitch is sin θ = −a_front/T, which leaves out a
cos φ: 0.3 g forward and 0.4 g right with 0.2 g up wants 14.0° of pitch, and it gives 13.3°. This
port uses the exact form. Below free fall, where no upright body can make the acceleration, the
body stays upright and gets the least thrust; within 0.001 g of free fall it stays level, as the
reference has it. The thrust is the reference's: the one that makes the downward acceleration at
the tilt the body has now, T = (1 − a_down)/(cos φ cos θ) of the measured attitude, which is
|down − a| once the body has the tilt asked for. Near 90° of tilt it grows as 1/cos and is held to
the most thrust; past 90° it is negative and held to the least; with the thrust axis within 10⁻⁶
of level no thrust makes the acceleration, and the step is refused, as the reference refuses it.

**Throttle and thrust** (`cascade.rs:266, 405-408, 418-422`). `force_scale = mass·gravity /
equilibrium_throttle` is right: every throttle becomes newtons. Here it is worked as
weight·(throttle / equilibrium_throttle), so that the throttle that hovers is the weight exactly;
throttle·force_scale is not, for a 1.2 kg vehicle. The reference limits a throttle and then the
thrust it makes to the same bounds; here the thrust alone is limited, which is the same.

**The limits** flightstack says it fixed in ROScopter are fixed: angles and rates are limited in
radians (the C++ held radians against degrees, `controller_cascading_pid.cpp:446-447`), the least
thrust is kept (the C++ overwrote it before using it, `controller_cascading_pid.cpp:533-534`), and
every yaw loop takes the short way (the C++ wrapped yaw in the position modes only,
`controller_cascading_pid.cpp:359, 467`, and not at 303 or 505). The cut-out of all torque below
0.15 m of height (`controller_cascading_pid.cpp:568-572`) is left out, as flightstack left it out.

**A loop that sat out a mode.** Each loop keeps its last measurement however long it sits out, so
in the reference a loop a new mode starts using differentiates across all the time it was idle:
held over the origin, flown 100 m by velocity and asked to hold position again, the position loops
differentiate 100 m in one step. Here a change of mode starts every loop's history again, and keeps
what each has learned.

**Euler angles and ±90°.** The angles come from the rotation matrix, pitch as the atan2 of how far
the front axis points down over how far it points level, which is well conditioned near ±90°.
Within 10⁻⁶ of cos θ = 0 the modes with angles are refused, where the reference's rebase refuses
(`cascade.rs:172`); its step does not use the rates of the angles, and so did not need to. The
refusal is the narrow end of a wider band: φ̇ and ψ̇ grow as 1/cos θ, 115 times the body's rates at
89.5°, so the angle loops' damping, right as it is, swamps them within a few degrees of vertical,
and the modes with angles fly poorly there.

#### Noted and left as the reference has them

- The yaw of `ATTITUDE_YAW_THROTTLE` goes through the loop from a yaw to a yaw rate and then the
  rate loop, and the yaw of `ATTITUDE_YAW_THRUST` straight through the yaw attitude loop
  (`cascade.rs:337-348` against `365-374`). It is ROScopter's: its throttle modes went to the
  firmware's own loops.
- The position and velocity loops differentiate their measurements through the filter, as the
  reference does, though a motion has the velocity, and the position loops could have taken it.
- `WRENCH` is limited like every other mode.
- The position loops have no limit, so nothing tells them when the velocity loop below is at the
  tilt limit, and their integrals (`ki` 0.01) learn through a long flight there: the 50 m step
  north above comes within 1 m only after some 75 s, against 12 s with the integrals off.
- A long climb or descent overshoots because the position loop asks for any speed and the thrust
  brakes at no more than 0.38 g down or 0.31 g up: 12% for 50 m up, 31% for 50 m down, with or
  without the down loop's integral. It is not windup.
- The default integrals are slow: the north position loop has modes of 11 s and 48 s besides its
  0.5 rad/s pair, so a held position takes some 25 s to come within 5 cm (see `tests/flight.rs`).

### The trajectory follower

The sources are flightstack's `crates/control/src/follower.rs` (below, `follower.rs`) and
ROScopter's `roscopter/src/navigation/trajectory_follower.cpp` (below, the C++).

**The damping** (C++ `:204`, `:210`, `:224`; `follower.rs:449-454`). The C++ gives each position
loop the body's velocity as its derivative, so on a trajectory moving at v it brakes by kd·v.
flightstack damps the velocity error, v − v_trajectory, which is carried here: on a trajectory
moving at 2 m/s, going with it, nothing is asked, where the C++ asks for 2 m/s² back.

**From the acceleration to a roll, a pitch and a thrust** (`follower.rs:336-343`, C++ `:147-152`).
With f the force per unit of mass the thrust must make, the body's down axis b is along −f. Yaw,
then pitch, then roll turn the down axis to (sin θ cos φ, −sin φ, cos θ cos φ) along the heading,
so sin φ = −b_right and tan θ = b_front/b_down: the reference's `asin` and `atan` are this exactly,
for roll and pitch both large, and so is the cascade's `make_acceleration`, which a test checks they
agree with. Its `atan` of a ratio is right only while b_down > 0, which the floor below sees to.
Here they are written as `atan2`, the roll over the level part, which is better conditioned near
±90°. The thrust: the reference's is mass·|f|, the thrust once the body has the tilt asked for.
Here it is the cascade's, the upward part at the tilt the body has now, m·(−f_down)/b_z, which is
the same once the body is there and holds the height while it turns; it is what the cascade's
`ACCELERATION_YAW_RATE` would send. Upside down it is none, and the cascade gives its least.

**The heading** (`follower.rs:332-335`, C++ `:230-231`). The yaw loop is given no rate, so it
differentiates the measured heading, which jumps by 2π where it crosses ±π: through kd = 1, a
yaw rate of some 2π·2/(2τ + T) = 123 rad/s for a step at 400 Hz. Here it damps the error in the
heading's rate, as the position loops damp theirs, and the heading's rate is measured from the
body's rates, (q·right_z + r·down_z)/|front_level|², which is the Euler map's ψ̇ with no angle in it.
Its target is the trajectory's yaw, which is not wrapped, brought within half a turn of the
heading, as both sources have it. Turning through π a tenth behind the trajectory, it asks for the
same 1.1 rad/s at every step.

**The body's yaw rate** (`follower.rs:344-346`, C++ `:156`, `:163-172`). Yaw, then pitch, then roll
turning at ψ̇, θ̇ and φ̇ turn the body at (φ̇ − ψ̇ sin θ, θ̇ cos φ + ψ̇ sin φ cos θ,
ψ̇ cos θ cos φ − θ̇ sin φ) about its own axes; the third is the reference's r. Its θ̇, how fast the
pitch asked changes, the reference takes from the heading's turn alone ("assumes that the
accelerations are not a function of time", C++ `:166`). Here it is also from the trajectory's jerk,
the change of the force it feeds forward (not the feedback's, from which nothing is fed forward,
and not upward while the floor holds it). A test checks r against the turn about its own down of
the attitudes asked, by central differences, along a trajectory that rolls; without the jerk it
fails.

**The window and the floor** (C++ `:215-221` and `:135-141`; `follower.rs:443`, `:456`). The window
takes a target more than 3 m below the body as 3 m below. The down loop then asks for no more than
kp·3 m/s² of descent, and its damping holds a descent toward the target to kp·3/kd faster than the
trajectory's: 3.4 m/s on these gains, 3 m/s on ROScopter's own. That is what ROScopter says it is
for, "a controllable down velocity when descending". It acts only on a target far below, as after a
step, not on a planned descent, and only downward. It is kept, as the setting `descent_window`. The
floor keeps at least 0.4 g of the thrust upward. The conversion is to an upright body, whose thrust
points up: as the upward part goes to nothing the tilt asked goes to 90°, and past it the `atan`
form would point the thrust the wrong way. It is kept, as `min_lift`, more than 0 and no more
than 1. With the down loop held to the throttle range (below) the loops alone never reach it: it
holds what a trajectory's own acceleration asks.

**Windup** (`follower.rs:62-83`, every limit ±`f64::MAX`). Further down, the cascade holds the tilt
to 25° and the thrust to its throttle range, and the yaw rate to 60°/s. Here the position loops are
held, by default, to what those make level, as the cascade holds its velocity loops, and the yaw
loop to 60°/s: held 50 m short for twenty seconds, the north loop learns 0.0025 m/s² where it would
have learned 10. The trajectory's acceleration is added after the loops, so these limits are the
loops' own only where it is small.

### The flatness follower

The source is flightstack's `crates/control/src/flatness.rs`, and its use in `follower.rs:362-402`.

**The attitude, with no Euler angles** (`flatness.rs:86-126`). The reference turns the down axis
into a roll and a pitch along the heading, differentiates those, carries the rates to the body
through the Euler map, and builds the quaternion from the angles. Here the frame is built directly,
as above. A test builds it another way, the heading less its part along down, and the rates and
angular acceleration are checked against central differences of what it builds, h = 10⁻⁴ s, to
10⁻⁷ and 10⁻⁶, along a path with jerk, snap, yaw rate and yaw acceleration all at work.

**Which heading.** The reference's attitude has the yaw of yaw-pitch-roll: its front's level
direction is the heading. Here the front is the direction square to down nearest the heading. They
agree when the body tilts only along the heading or only across it, and part by a second-order
amount when it tilts both ways. What differs is where each is singular: the reference's with the
thrust across the heading (rolled 90°), this one with it along the heading (pitched 90°). Upside
down the reference refuses (`flatness.rs:61-63`, any thrust that does not point up); here it is a
body rolled a half turn, facing the heading. The cascade track keeps yaw-pitch-roll's heading, as
its modes say.

**The corrected target** (`follower.rs:378`, through the floor at `:456`). flightstack's geometric
follower puts the trajectory follower's 0.4 g floor on the corrected force, so its target can never
be upside down while its reference can. Here there is no floor: the loops are held to the throttle
range level, which keeps the correction upright on its own, and a flip's own acceleration turns the
target over with its reference.

### The quaternion controller

The source is flightstack's `crates/control/src/geometric.rs`, Lee, Leok and McClamroch (2011),
eq. (10).

**The error** (`geometric.rs:148-151`). Lee's ½(R_tᵀR − RᵀR_t)∨ is ½(R_e − R_eᵀ)∨ with R_e = R_tᵀR.
For a turn φ about n, R_e − R_eᵀ = 2 sin φ [n]×, so it is sin φ·n, which for q_e = (cos φ/2,
sin φ/2·n) is 2w·(x, y, z). It is φ to first order, and nothing at a half turn: a body upside down
is not turned back at all, and near it hardly. Here it is 2·sign(w)·(x, y, z), 2 sin(φ/2)·n: φ to
first order, and largest at a half turn. Tested: within 2·10⁻⁵ of Lee's at 0.01 rad, and 1.99992
against 0.0175 at 179°. q_e = q_t⁻¹ ⊗ q takes the body's axes into the target's, and leaves its
axis where it is, so the error is in the body's axes; the other order turns every torque the
wrong way, which the tests catch.

**What is fed forward** (`geometric.rs:152-162`) agrees with the derivation above. On the reference,
Euler's equations of the torque give the reference's angular acceleration, with an inertia that has
products; off it, it matches central differences of RᵀR_d ω_d.

**The tilt limit** (`geometric.rs:134-147`). The reference clips the target's roll and pitch each to
its limit and rebuilds it with its yaw: a box in two Euler angles, singular at ±90° of pitch. Here
the angle between the target's down axis and the world's is limited, keeping its heading and the
way it tilts, and the limit may be none.

**A reference past the limits** (`geometric.rs:123-133`) is refused by the reference. Refused here,
the node would send nothing and the body would stop its rotors. So the reference is fed forward as
it is, and the limit acts on what is aimed at: a path that tilts past it is the path's to fix.

**The thrust** (`geometric.rs:183`). The reference projects the thrust asked with the target before
the limit, while its error uses the target after it. Projecting the force asked onto the axis the
body has is the nearest that axis comes to it. But once the limit acts the force asked cannot be
made, and the question is which part of it to keep. Asked for two weights at 60° to hold height,
with the body at 25°, the reference's projection makes 2·cos 35°·cos 25° = 1.49 weights upward, a
climb at half a g; turning the target and keeping its thrust would make 2·cos 25° = 1.81. Here the
limit takes away force across and keeps the upward force: the target's thrust becomes
T·cos(tilt)/cos(limit), and that one force is both aimed at and projected. Once at the limit it
makes the upward force asked, as the cascade's thrust does.

**Windup** (`geometric.rs:202-204`). The reference undoes an integral step after the clip; here the
loops are held within `max_torque` by the cascade's rule. What is fed forward is added after them,
so the limit is theirs only where it is small.

**What is refused** (`geometric.rs:37-41`, `:118`). The reference refuses a `dt` under 10 µs and an
inertia more than 10⁻¹² from symmetric; here any `dt` more than 0, and an inertia that is exactly
symmetric and positive definite by Sylvester's criterion, as `triq-models` checks a body's.

#### Noted and left

- The error, as the brief prescribes it, couples the tilt and the turn about down. Tumbling at
  720°/s, the rotors stop the turn about down only slowly (at most 1.3 N m on 0.12 kg m²), so the
  error about down passes a half turn; there sign(w) turns the whole error over, the tilt with it,
  and the body tilts to 107° before it levels (`tests/tracks.rs`). An error split into a tilt and a
  turn about down, the tilt first (Brescianini, Hehn and D'Andrea, 2013), would not.
- Neither follower feeds the drag of the air forward, and on the reference vehicle it leaves either
  track some 0.35 m off a circle at 1 m/s.
- A follower follows the trajectory as it was at its own time, not carried on to the estimate's.
- While the window holds, the down loop's integral learns the window's 3 m, not the error.
- Of a heading's second derivative, the part along the heading, −ψ̇²·heading, is along the right
  axis once crossed with down, and so falls out when that is made unit length. It is kept, as the
  heading's true derivative, though no test can tell it is there.
