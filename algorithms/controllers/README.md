# triq-algorithm-controllers

Controllers of a multirotor, as [triq](https://github.com/Derekbenj/triq) nodes. So far there is
one: ROScopter's cascade of PID loops, as flightstack ported and corrected it, with what this port
found besides put right.

```sh
cargo run --release -p triq-algorithm-controllers    # runtime "controllers": offers `controller_cascade` nodes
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
an error and no wrench. `BODY_RATES_*` and `WRENCH` use no angles and still work. A quaternion
controller would have no such place; this one is ROScopter's.

## Settings

Anything left out keeps its default, and a name that is no setting is refused. New settings, as
`set_params` gives them, replace all the settings: what they leave out goes back to its default,
not to what it was. A loop, of `kp`, `ki`, `kd`, `tau` (seconds) and `min` and `max`, is given
whole, but for its limits: a limit left out, or `null`, is no limit.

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

Every `tau` is 0.05 s. The gains are flightstack's `ControllerConfig` defaults.

A loop whose output nothing is added to before it is limited is held within that limit as well as
its own: the attitude and rate loops within `max_torque`; the north and east velocity loops within
±tan of the smaller `max_angle`, in g, the most a level tilt makes; the down velocity loop within
what the throttle limits make level, from 1 − `max_throttle`/`equilibrium_throttle` to
1 − `min_throttle`/`equilibrium_throttle` g, which by default is from 0.31 g up to 0.38 g down. A
loop whose own limits leave nothing of that is refused, by its name.

## Files

```
src/lib.rs            offer(), the kind's name
src/pid.rs            Pid: one loop
src/cascade.rs        Cascade and CascadeSettings: the modes, as a plain struct
src/cascade/node.rs   the node: ports, timing, the command it follows
src/bin/              the program that offers the kind
tests/pid.rs          each term of the loop, its limits and what it refuses
tests/cascade.rs      every mode against hand-worked wrenches, every limit, and what is refused
tests/flight.rs       closed loops on a rigid body of the reference vehicle at 400 Hz
tests/offer.rs        the node over triq
```

## What was checked and changed

The sources are flightstack's `crates/control/src/{pid,cascade}.rs` (below, `pid.rs` and
`cascade.rs`) and ROScopter's `roscopter/src/controller/{simple_pid,controller_cascading_pid}.cpp`.
Each change has a test that fails without it.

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

### Noted and left as the reference has them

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
