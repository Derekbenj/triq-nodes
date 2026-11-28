# triq-algorithm-controllers

Controllers of a multirotor, and the followers that tell them where to fly, as
[triq](https://github.com/Derekbenj/triq) nodes. There are two tracks, which take the same
`Trajectory` and send the same `Wrench`:

```
trajectory ─▶ trajectory_follower ─▶ command (ControlCommand) ──▶ controller_cascade ─▶ wrench
trajectory ─▶ flatness_follower ───▶ attitude (AttitudeCommand) ─▶ controller_quaternion ─▶ wrench
controller ─▶ velocity_commander ──▶ command (ControlCommand) ──▶ controller_cascade ─▶ wrench
               signal_generator ────▶ command (ControlCommand) ──▶ controller_cascade ─▶ wrench
```

A game controller also flies over a mission, with `pilot_override` between the first track's
follower and its cascade: the follower's commands pass through it until a stick is moved.

```
trajectory ─▶ trajectory_follower ─▶ command ─▶ pilot_override ─▶ command ─▶ controller_cascade ─▶ wrench
                                   controller ─▶
```

The first is ROScopter's: its trajectory follower and its cascade of PID loops, as flightstack
ported and corrected them, with what this port found besides put right. Inside it the attitude is
roll, pitch and yaw. The second has no Euler angles in it: the flatness follower builds the
attitude a trajectory asks for directly, with its rates and angular acceleration, and the
quaternion controller holds an attitude from the error quaternion. The controller cannot gimbal
lock: no attitude, of the body or of what it is told, is singular to it. The track can still meet
a singular point, in the follower: where the thrust lies along the heading the follower's frame has
no front, so a loop is flown with its heading square to it, a roll loop, not along it.

```sh
cargo run --release -p triq-algorithm-controllers    # runtime "controllers": offers every kind
cargo test -p triq-algorithm-controllers
```

## `controller_cascade`

```
estimate: Input<Motion>          how the vehicle moves: the truth from a body, or an estimate
command:  Input<ControlCommand>  four values and one of the twelve modes of triq_message_types::modes
wrench:   Output<Wrench>         force [0, 0, −thrust] and torque, body axes, with the estimate's time
```

It runs when either input has something. It takes the newest command, then answers every estimate
waiting, in order, with `dt` from the estimates' own times, as "What the nodes share" says.

A command is followed until a newer one comes or it is `timeout` seconds old, counted in the
estimates' time from the first estimate after it. **A command that is not valid is a goodbye**: the
flying is over, and the node lets go at once, sends nothing, and clears its loops, so the body stops
its rotors by itself; it stays let go until a command that is valid comes. **One that goes stale
with no goodbye is a failure** of whoever sent it, with the vehicle in the air: from then on the
node answers every estimate holding the vehicle still, a velocity of nothing and no yaw rate
(`VELOCITY_YAW_RATE` with nothing), and says so on the node, once. It trusts the estimate's
velocity, and holds no place: what pushes the vehicle moves it, and its velocity loops' integrals,
which learn the distance since the hold began, bring it back part of the way ("How far a
controller holding with no follower drifts", below). A command that comes again is followed again.
Before its first command it sends nothing, and after the world starts again it does as "What the
nodes share" says. A step the cascade refuses (a number that is not finite, an attitude its mode
cannot work with) sends nothing and is reported as the node's error. New settings rebuild the
controller; the command and the time stay.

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
and what it sends has the estimate's time. **Time is the path manager's**: an estimate of the same
moment as the last, as two sources of one body would send, or less than a second older, is passed
over, and nothing is sent or changes; one a second or more older is of another world, which
started again (`src/following.rs`, `ANOTHER_WORLD`, and the path manager's `src/route.rs`, which
has the same rule). The first estimate, one of another world, and a gap of more than 0.1 s start
its loops again, and are not answered. One whose time is not a number is refused and reported. A
step the arithmetic refuses sends nothing and is reported as the node's error. New settings
rebuild the arithmetic; what it follows and the time stay.

**An end is said, and a failure is a silence.** That is how the two followers and the two
controllers keep the contract of `Trajectory::landed` and of `valid` (`src/following.rs`, once for
all four, through `Following` and the trait `Follows`):

- **A goodbye**, a trajectory that has landed or a command that is not valid, is said for as long
  as it is true, and **it takes two to end a flight**. A path manager judges a landing by how the
  vehicle moves, and a vehicle that hovers moves as one that stands. So a node lets go once it sees
  for itself that the flying is over (`Follows::sees_it_is_over`): a controller at once; a follower
  once it sees the ground carry the vehicle, which is when, for `settle_seconds` running, it has
  asked no more than `grounded_lift` g and the vehicle has been slower than `settle_speed`. It
  sees this at every step, whatever it is told, and afresh after a gap or a pause. Until then it
  follows the landed trajectory as any other: it is at rest where the landing ends, its depth under
  the ground, so a vehicle on the ground is pressed onto it and one still in the air is brought
  down. Let go, a follower answers every estimate with a command that is not valid, with the
  estimate's time, so that the controller after it lets go in turn, and a controller sends
  nothing, and the body stops its rotors; whatever the age of what it was told, until it is told
  something that is not a goodbye. A path manager that has landed says so for every estimate until
  it flies again, so a follower that was busy, paused, or came to listen late hears it.
- **A silence** is a failure, with the vehicle in the air: a path manager or a follower paused, or
  whose program died. What it was told last is followed until it is `timeout` seconds old,
  counted in the estimates' time from the first estimate after it, and then held, answering every
  estimate: a follower holds the place and yaw it was told last, at rest; the cascade holds the
  vehicle still, at a velocity of nothing; the quaternion controller, which has no velocity loop,
  holds it level and stops its rise or fall. The node says so, once, as its error. What comes
  again is followed again, and nothing more is said; a second failure is said again.
- **Before the first** it sends nothing. What it was told before the world started again is let go
  of, and nothing is sent until something new comes, unless it is followed until something newer
  comes: a goodbye it has let go on is said on, and under a `timeout` of 0 what it was told is
  followed on. A `timeout` of 0 follows what it is told until something newer comes.

A node resumed after a pause answers the estimates that waited for it, oldest first, with the
newest it was told, whose age it counts from the oldest of them: past `timeout` of them it holds
it, and says so, though it is fresh; from the next estimate it follows it.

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

Told the vehicle has landed, it follows that until it sees the ground carry the vehicle, and then
tells the cascade there is nothing to hold ("What the nodes share"). The lift it asks is the upward
part of the force per unit of mass, over gravity.

With `induced_drag`, the rotors' drag is fed forward: the acceleration to make has c·v more along
the trajectory's level velocity, c = `induced_drag`·g, and the jerk the pitch rate is worked from
has c times its level acceleration more. "The drag fed forward", below, says why, and what it
leaves out.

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

Told the vehicle has landed, it lets go once it sees the ground carry the vehicle, as the
trajectory follower does, the lift being the upward part of the force it aims with.

That, of the trajectory, is `reference`. `attitude` and `thrust` are the same construction of the
acceleration the position loops correct (the trajectory follower's loops), with nothing of how the
correction changes: it is not smooth, and nothing is fed forward from it.

With `induced_drag`, both are built as if the trajectory's acceleration had c·v more along its
level velocity, c = `induced_drag`·g, its jerk c times the level acceleration more and its snap c
times the level jerk: the reference is the flat attitude of a vehicle with rotor drag, its rates and
angular acceleration those of the attitude that leans into the drag (below, "The drag fed forward").

A vehicle is one of two kinds, as `max_tilt` says:

- **Kept upright**, with a tilt limit, the default. Whatever the trajectory asks, the vehicle is kept
  upright and given what it can make. The trajectory's own force is floored at `min_lift` g upward
  before the reference is built, so the reference is an attitude the vehicle can hold and turns at
  rates it can make, which grow as one over the thrust. While the floor holds, the reference's
  rates and angular acceleration are the floored force's: the upward parts of the jerk and the
  snap do not reach them, and where the floor comes and goes they step. Nothing is refused for
  asking too little thrust: the body keeps its least lift, falls behind, and catches up when the
  trajectory slows. A trajectory whose own thrust does not point up is refused, by name.
- **Flown as told**, with `max_tilt` null, for a vehicle meant to turn over. The reference is the
  trajectory's own, unfloored, so that a loop's attitude never jumps where its thrust passes level,
  and a trajectory asking for less thrust than `min_lift` of the weight is refused, by name: such a
  vehicle must be given what it can fly.

Before what it aims at is built, the corrected force is held two ways:

- Where the trajectory's own thrust points up, at least `min_lift` g of the corrected force is
  kept upward, as flightstack's geometric follower keeps it. A body that has fallen behind a dive
  it cannot keep up with would otherwise be told to turn over and push itself down to catch up.
  Only a trajectory whose own thrust points down turns the body over.
- With `max_tilt`, a corrected force that leans further from upright keeps its upward part, and
  its level part is shortened to the upward part times tan `max_tilt`, the same way. The frame is
  built from that force and the trajectory's yaw, so the heading is the one asked for. With a
  limit set, a trajectory whose own thrust does not point up is refused, by name: it needs
  `max_tilt: null`.

The construction is singular in free fall, where the thrust has no direction, and where the thrust
lies along the heading, a body pitched a quarter turn along it, where no front square to the
thrust is nearer the heading than any other. Kept upright, the follower never comes near free fall,
as the floor holds the force at least `min_lift` g up; flown as told, it refuses a trajectory below
the least lift; the function alone refuses within 10⁻⁶ g of it. Within 10⁻⁶ rad of the thrust
along the heading it refuses, and sends nothing. Near the second the rates grow as one over the
sine of the angle between the down axis and the heading, and a loop along the heading turns the
attitude a half turn about down as it passes. Upside down is not singular: 2 g down is a body
rolled a half turn, still facing the heading.

## `controller_quaternion`

```
estimate: Input<Motion>           how the vehicle moves
attitude: Input<AttitudeCommand>  what to hold, as the flatness follower sends it
wrench:   Output<Wrench>          force [0, 0, −thrust] and torque, body axes, with the estimate's time
```

Nothing between the attitude it is given and the torque it sends is an Euler angle.

- **Error.** p = q⁻¹ ⊗ q_target is the turn from the body to the target, in the body's axes, and
  d = p·ẑ the target's down axis in them. The error is split, the tilt first: p_tilt, the shortest
  arc from ẑ to d, is (−d_y, d_x, 0, 1 + d_z) made unit length, whose w = cos(α/2) is never less
  than 0; what is left, p_yaw = p_tilt⁻¹ ⊗ p, takes ẑ to ẑ and so is a turn about down alone. The
  error is −2·(p_tilt.x, p_tilt.y, sign(p_yaw.w)·p_yaw.z): 2 sin(α/2) of tilt and 2 sin(β/2) about
  down, each the short way round, and to first order −2 times p's vector part, the whole turn.
  Only the turn about down changes sign, at a half turn of heading. At a tilt of exactly a half
  turn every level axis is as short, and the tilt is taken about the body's own front.
- **Torque.** What the body needs anyway is fed forward: ω × Jω, which keeps it turning as it does,
  and J(RᵀR_d α_d − ω × ω_r), which is J times how fast ω_r = RᵀR_d ω_d, the reference's rates in
  the body's axes, changes: Ṙ = R[ω]× and Ṙ_d ω_d = R_d(ω_d × ω_d) = 0. On the reference the body
  turns exactly as it does. That is held to `max_torque` first, and per axis a PID on the error,
  damped by the rate error ω − ω_r, gives the rest, stepped within the room left,
  [−L − feed-forward, L − feed-forward] within its own limits, so it learns nothing past the limit.
- **Tilt limit.** With `max_tilt` set, a target whose down axis is further than that from the
  world's is turned back about the level axis square to its tilt until it is within it. That keeps
  the way it tilts, and the turn about down that is left once its tilt is taken off the shortest
  way. That is not the heading a flatness follower builds its target for, where the target leans
  both along that heading and across it: a target leaning 45° off its heading and clipped from
  30°, 45° and 60° to 25° comes out 1.3°, 7.0° and 16.1° off that heading. So the flatness follower
  holds the tilt itself, on the force where the heading is known, and this is a backstop for
  whoever else sends attitudes. Upside down, every level axis is square to its tilt, and it turns
  back about its own front. The thrust is then what makes the same upward force at the limit,
  T cos(tilt)/cos(max_tilt), or none if the force asked pushes down. `null` is no limit, for a
  vehicle meant to flip.
- **Thrust.** The force asked, the target's thrust along its up, made along the up the body has:
  T·(b_target · b), held between `min_thrust` and `max_thrust`.

It refuses a command that is not valid, an attitude (the body's, the target's or the reference's)
that is no rotation, a thrust less than nothing, and a number that is not finite, given or worked
out, and nothing it sends is not a number. Quaternions of either sign and of any length but none
are the rotations they point along. As a node, a command that is not valid lets it go at once; one
that goes stale with no goodbye is held: it aims at the body's own attitude with its tilt taken off
the shortest way, level and facing as it does, so that nothing about down is off and only the
damping of the rate about down acts, with the thrust that carries the weight and stops a rise or a
fall, m·(g + k·v_down) with k its `vertical_damping`, within its thrust limits. It has no loop on a
velocity across, and does not stop a drift over the ground: from a 3 m/s leg it coasts on 7.8 m,
slowed by the air alone (`tests/tracks.rs`).

## `velocity_commander`

```
estimate:   Input<Motion>          how the vehicle moves
controller: Input<XboxState>       a game controller: an xbox node's `state`
command:    Output<ControlCommand> mode VELOCITY_ALTITUDE_YAW_RATE: north and east velocity, a down to hold, a yaw rate
```

A quadcopter flown by hand. The sticks are the Bevy rig's (`simulators/bevy/src/rig.rs`), read the
same way and with the same dead zone, so a person who has flown the rig flies this alike: the left
stick moves it forward and to the right of where it faces, the right stick's left and right turn it
left and right, and the right trigger raises it and the left lowers it. The right stick's up and
down, which tilt the rig, do nothing: a quadcopter flies level. As on the rig, a stick is read as
one: its dead zone is round, a stick no longer than `deadzone` is nothing, and what is left of its
length is rescaled to run from 0 to 1, no more, so a stick in the corner of its square is no faster
than one straight out. So the right stick pushed up as well as across turns at the across part of a
stick no longer than 1, as the rig does.

**The mode.** Of the cascade's modes with a velocity north and east and a yaw rate, it sends
`VELOCITY_ALTITUDE_YAW_RATE`, with a height held, not `VELOCITY_YAW_RATE`, with a rate of climb.
Let go, the second asks for no velocity up or down, and what pushes the vehicle up or down (a wrong
mass, a gust) leaves it there, put right only as the down velocity loop's integral learns it, at
0.01 g per metre; the first holds a height, and puts it back through the position loop's 1 m/s per
metre. The triggers move the height held at the rate they ask, up to `max_climb` and `max_descent`.
While they do, the vehicle follows 1.4 s of the rate behind it, 2.8 m at 2 m/s (the down loop asks
1 m/s per metre, less 0.4 per m/s of its own speed). So when both are let go, or ask for nothing
together, the height held is where the vehicle is then: it brakes and comes back to it, rather than
going on to where the height held had got to.

The velocity is along the world's axes, turned from the stick by the estimate's heading: the level
direction of the body's front, the yaw the cascade takes. Pitched straight up or down the front
has no level part; the right axis, square to it, is then level, and the heading is a quarter turn
to the left of the right axis. For a body that only pitched, that is the way it faced before; a
roll as well turns its right about the vertical front, and the heading with it. (The cascade
refuses its velocity modes there, as it refuses every mode with angles.)

**Letting go of the left stick.** Asked for no velocity, a vehicle on the cascade's defaults does
not stop: its north and east velocity loops hold the rotors' drag in their integrals of the
velocity error, and unlearn it only as the vehicle goes, as many metres as they learned (14.3 m
after 30 s at 3 m/s, 4.7 m at 1 m/s, still within 0.1 m of where it ends only after a minute). So,
let go, it takes a place to stop at and asks for 3/s times how far that is from where the vehicle
will be a second on, at the velocity it has, k·(place − (p + τ·v)), until the stick moves again;
the triggers and the turn go on working meanwhile. The place is taken where that asks for the
velocity the vehicle has as it is let go, (1/k + τ)·v on, so nothing jumps. Why those two: to
unlearn what the integrals hold, c·v/(g·0.01) = 5 s times v after a long flight, the integral of
what the vehicle is asked less what it does must come to −5 s·v; asked as here it is
−k∫(p − place) dt less (1 + kτ)(1/k + τ)·v, and with k = 3/s and τ = 1 s the second part alone is
5.3 s·v. So the vehicle need not pass the place to unlearn it, and stops 4/3 s of its speed on.

| Let go from | after | goes on | comes back | slower than 0.1 m/s after |
| --- | --- | --- | --- | --- |
| 3 m/s (2.90 reached) | 30 s | 4.12 m | 0.26 m | 3.2 s |
| 3 m/s (1.66 reached) | 2 s | 2.26 m | 0.04 m | 2.9 s |
| 2 m/s (1.93) | 30 s | 2.75 m | 0.17 m | 3.0 s |
| 2 m/s (1.11) | 2 s | 1.51 m | 0.03 m | 2.6 s |
| 1 m/s (0.97) | 30 s | 1.37 m | 0.08 m | 2.6 s |
| 1 m/s (0.56) | 2 s | 0.75 m | 0.01 m | 2.1 s |

It goes on past the place by its attitude's lag, and creeps back onto it at no more than 3 cm/s as
the integrals unlearn what is left. The bounds asked of it (`tests/pilot.rs`) are slower than
0.1 m/s within 8 s, no more than 5 m on from 3 m/s and as much less from less, and never back by
more than half a metre. Tried from 3 m/s after 30 s: the place where the stick was let go and
k·(place − p), k = 1/s, goes 2.9 m on and comes all of that back; `POSITION_YAW` there goes 3.4 m
on (both the review's); with the place ahead but no look ahead, k·(place − p) goes 5.2 m on and
comes 2.3 m back at k = 1/s, 3.5 m and 2.4 m at 2/s, as the integrals can then be unlearned only past
the place. Of k at 0.5, 1, 1.5, 2 and 3/s, each with τ at 0, 0.5, 1, 1.5 and 2 s, two met every
bound from every speed: k = 2/s and 3/s with τ = 1 s; 3/s has the margin (4.1 m, 0.26 m back and
3.2 s from 3 m/s, against 4.8 m, 0.44 m and 3.6 s). They go with the cascade's default north and
east velocity loops, 0.1 g per m/s, 0.01 g per metre and less 0.1 g per m/s², which hold the drag
that is unlearned: a cascade tuned otherwise needs k and τ chosen again. They are constants,
`STOPPING` and `LOOKING_AHEAD` in `src/pilot.rs`. The place is held while the stick is let go: a vehicle
pushed off it, or an estimate that jumps away from it, as one may when a fix comes back after
fixes were lost, is brought back at 3 m/s a metre, but no faster over the ground than `max_speed`,
the way the law points; with `max_speed` 0, not at all. Moved 10 m off its place, it comes back at
no more than 2.25 m/s (the velocity loops never reach the 3 m/s asked in that time), within 0.1 m
after 6.9 s, past the place by 0.08 m; with no limit it was asked for 30 m/s, tilted to the
cascade's 25°, went at 4.4 m/s and was back only after 9.1 s. The limit changes none of the stops
above: from 3 m/s the most asked while stopping is the 2.90 m/s it was let go at, and the
numbers are as they were.

**Before a pilot, and without one.** Until it has heard a controller that is connected it sends
nothing, so a vehicle on the ground stays still and one a path manager flies stays the path
manager's. From then on it answers every estimate. A controller that says it is not connected (the
xbox node sends one all-zero state when its controller is unplugged), and one not heard for
`timeout` seconds of the estimates' time, counted from the first estimate after it, is taken as one
whose sticks are let go: the vehicle stops as above, and keeps the height it held, or, if the
triggers were moving that, the height it is at. A vehicle in the air must not fall because a
controller's battery died. Were this node silent the cascade would hold the vehicle still, at a
velocity of nothing, 5 m on from 3 m/s. Lost at 3 m/s it stops 4.1 m on, as if let go. A controller let go
of for its age stays let go of, as everything followed here is, until a new state is heard. With
a pilot heard and the sticks at rest on the ground, the cascade is asked to hold the vehicle where
it is, and its rotors carry the weight; the right trigger then lifts it off.

**Heard, and not.** What it holds, the height and the place, it holds while something hears it:
`Output::send` says how many inputs took a command, and when none did it holds nothing, and takes
both afresh at the next estimate. So wired late to a vehicle something else lifted, or handed back
after something else flew it, its first command heard holds the vehicle where it is then. Anything
that hears it counts, a recorder as much as a cascade.

On time it is as the other nodes are, but for two things: it answers every estimate, the first too,
once it has heard a pilot, and goes on answering without one. The first estimate, time that goes
back and a gap of more than 0.1 s take the height and the place afresh, where the vehicle is. An
estimate of the same moment as the last is passed over; one with a number that is not one is
refused, reported, and changes nothing. New settings are taken from the next estimate; what it
holds and heard stays.

**Getting into the air, and back.** Taking off and landing are not this node's: it flies a vehicle
that is in the air. Today a vehicle gets there on the first track, from a path manager's mission:
one that begins below the path manager's `takeoff_height` climbs there first, and
`"action": "hold"` holds it where it is. Then the follower's `command` is disconnected from the
cascade, and this node's connected; to land, the other way round, and `"action": "land"`. A cascade
wired to both hears both, and follows neither: each time it runs it takes the last of the commands
waiting (`Input::latest`), and triq's input hands it those in turn, one from each sender, starting
after the sender it last took from. Which sender's is last changes from one run to the next with
when each arrived; the two are different modes, the follower's `ATTITUDE_YAW_RATE_THRUST` and this
one's, and each change starts the history of every loop in the cascade again. In the review's run
over triq the cascade took the follower's command for 706 of 965 wrenches and this node's for 259:
it held its height and stayed upright, but went where neither asked. Wire one at a time; or let
`pilot_override`, below, choose between the two.

## `pilot_override`

```
estimate:   Input<Motion>          how the vehicle moves
controller: Input<XboxState>       a game controller: an xbox node's `state`
mission:    Input<ControlCommand>  what flies the vehicle while the sticks are at rest: a follower's `command`
command:    Output<ControlCommand> the mission's commands as they come, or, while the pilot has the vehicle, the commander's
```

A pilot over a mission: the vehicle flies its mission until a stick is moved, is flown by hand
while one is, and flies its mission again once they are let go. It is the velocity commander
with one input more. The sticks, the mode, the stop and every number are the commander's, above.

**Whose the vehicle is.** While every stick and trigger is at rest, each command of the mission
is passed on as it is, in whatever mode it is, and no estimate is answered. A stick or a trigger
out of its dead zone takes the vehicle, at that estimate: from then on the commander's commands
are sent, one for each estimate, and the mission's are not. What the commander reads as nothing
takes nothing: the right stick's up and down, both triggers as far as each other, a controller
that is not connected. Let go, the commander stops the vehicle where it is, as it does by
itself, and `resume_after` seconds of the estimates' time after the last estimate at which
something was moved, 2 unless told otherwise, the mission has the vehicle again. A stick touched
before then counts the time anew. A controller that is lost, unplugged or not heard for
`timeout`, is a stick let go.

**A mission with nothing to hold is not given the vehicle back.** A mission that has landed says
so with commands that are not valid, and a controller that is told so lets go: the rotors stop.
While the pilot leaves the vehicle be, those are passed on like any other. But a pilot who takes
a landed vehicle up with the right trigger and lets go would be handing it, in the air, to a
mission that lets go of it. So the mission has the vehicle again only if its newest command is
valid and no older than `timeout`; otherwise the vehicle stays the pilot's, held where it is,
until the mission flies again (`"action": "fly"` to its path manager) or is heard again.

**Why it is one node, and not a switch after a commander.** The commander holds a height, and a
place to stop at, from where the vehicle is when it begins, for as long as its commands are heard.
Behind a switch they would be heard all the while the mission flew: a stick touched an hour into
a flight would send the vehicle to the height the commander took an hour before, and, with the
left stick at rest, back to the place it stopped at then. Here the commander holds nothing while
the mission flies, and takes both afresh at the estimate at which it takes the vehicle
(`tests/overriding.rs` has the two side by side).

**What the mission does meanwhile, and what coming back is like.** The follower and the path
manager behind it go on as if they were flown: the manager's timetable runs on, and the follower
answers every estimate with a command that goes nowhere. Given the vehicle back, the mission
flies it from where the pilot left it to where the mission has got to, as fast as its loops do.
Flown on the stack's program, with a mission that holds a place: taken 8.6 m away in 4 s and let
go, the vehicle was the mission's again 2 s later, came back at up to 4 m/s, passed the place by
0.84 m and was on it 6 s after it was given back, its height within 0.14 m all the while. A
mission that has gone far on a leg meanwhile is chased the same way: "Resuming makes the vehicle
lunge", below, has what the review measured of that, 7.6 m/s after a leg and 9.5 m/s after a
climb. To have it wait instead, tell its manager `"action": "hold"` before taking the vehicle,
and `"action": "fly"` after.

```sh
triq spawn quadcopter pilot_override pilot
triq connect quadcopter/alpha.estimator/estimate quadcopter/pilot/estimate   # or alpha.body/state, for one that flies on the truth
triq connect xbox/pad1/state quadcopter/pilot/controller
triq connect quadcopter/alpha.follower/command quadcopter/pilot/mission
triq connect quadcopter/pilot/command quadcopter/alpha.cascade/command        # the cascade hears the pilot's node,
triq disconnect quadcopter/alpha.follower/command quadcopter/alpha.cascade/command   # and no longer the follower
```

## `signal_generator`

```
estimate: Input<Motion>          only its time is used, as the signal's clock
command:  Output<ControlCommand> in the mode the settings name, with the estimate's time
```

ROScopter's tuning signal generator: a known signal into one loop, to tune it. It sends a command
in `mode`, three of its values held at `defaults` and the one `value` names the default plus a
signal running from nothing to `magnitude`, peak to peak. At φ, how far along its period it is,
from 0 to less than 1, the signal is `magnitude` times:

| `waveform` | At φ | At a quarter, a half, three quarters | Its edges |
| --- | --- | --- | --- |
| `step` | 1 | 1, 1, 1 | the settings that ask for it |
| `square` | 0 while φ < ½, then 1 | 0, 1, 1 | at ½ and at the period's end; each belongs to what comes after |
| `sawtooth` | φ | ¼, ½, ¾ | at the period's end it drops back to 0: 1 is never sent |
| `triangle` | 1 − \|2φ − 1\| | ½, 1, ½ | none |
| `sine` | (1 − cos 2πφ)/2 | ½, 1, ½ | none |

Each periodic one starts at its default. Its time is the estimates': φ is the fraction of
`frequency` times the seconds since its first estimate, or, where that is more than any f64, what
the seconds leave over whole periods, as a share of one. It answers every estimate, the first too. It is a signal sampled at the estimates' times, so
one faster than half their rate aliases, and nothing refuses it, as the node does not know their
rate: 400 Hz on estimates at 400 Hz sends the default throughout, and 399 Hz a 1 Hz sawtooth running
backwards.
Time that goes back (the world started again) starts the signal again; a gap changes nothing, as
the signal is where its time says. An estimate of the same moment as the last is passed over; one
whose time is not a number is refused, reported, and changes nothing. New settings start the signal
again from the next estimate: so a step is stepped back down by settings with no magnitude, or up
again by its own settings given again.

It is wired in a follower's place, on the cascade's `command`, and so the same warning holds as for
the velocity commander: a cascade hears one sender at a time.

**Neither this node nor the velocity commander says goodbye**: neither knows when the flying is
over. With one of them paused or removed, its cascade's commands go stale, and the cascade holds
the vehicle still for ever, where before the rotors stopped within a second. Only removing or
pausing the cascade stops them. A step of yaw rate on the defaults'
`VELOCITY_YAW_RATE`, flown by the cascade on the reference vehicle, turns it at that rate, to the
right (`tests/signal.rs`).

## Settings

Anything left out keeps its default, and a name that is no setting is refused. `triq change
<runtime>/<node> '<json>'` (`change_params`) changes the settings it names and leaves the rest as
they are. New settings as `triq set` (`set_params`) gives them replace all the settings: what they
leave out goes back to its default, not to what it was. A loop, of `kp`, `ki`, `kd`, `tau` (seconds) and `min` and `max`, is given
whole, but for its limits: a limit left out, or `null`, is no limit. Every default is for the
reference vehicle, 3.5 kg with J = diag(0.08, 0.08, 0.12) kg m², and every `tau` is 0.05 s.

### `controller_cascade`

| Setting | Default | What it is |
| --- | --- | --- |
| `mass`, `gravity` | 3.5 kg, 9.81 m/s² | the vehicle's weight is their product |
| `position` | kp 0.5, 1, 1; ki 0.01, 0.01, 0; kd 0.1, 0.4, 0.4; no limits | north, east, down: m/s per m |
| `velocity` | kp 0.1, 0.1, 0.4; ki 0.01; kd 0.1; down from −1/0.65 to 0.5 | north, east, down: g per m/s |
| `attitude` | kp 5, 5, 2; ki 0, 0, 0.002; kd 0.8, 0.8, 1; ±10, ±10, ±0.39 | roll, pitch, yaw: N m per rad |
| `rates` | kp 0.5; ±10, ±10, ±0.39 | roll, pitch, yaw rate: N m per rad/s |
| `yaw` | kp 4, kd 2; ±1 | yaw to yaw rate: rad/s per rad |
| `max_angle` | 25° in radians, less than π/2 | the most roll and pitch asked for |
| `max_rate` | 60°/s in radians | the most roll, pitch and yaw rate asked for |
| `max_torque` | 10, 10 and 0.39 N m | about the body's front, right and down |
| `min_throttle`, `max_throttle` | 0.4, 0.85 | the least and the most thrust, as throttle |
| `equilibrium_throttle` | 0.65, between the two | the throttle that hovers |
| `timeout` | 0.5 s | how long a command is followed; 0 follows it until a newer one comes |

The gains are flightstack's `ControllerConfig` defaults; the limits about down are not, as the
quaternion controller's are not (below, and "What was checked and changed").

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
| `descent_window` | 0.5 m | the most below the body the down loop is asked to go to: a target further below is come down to at kp·0.5/kd = 0.57 m/s, faster than it moves by no more than that |
| `min_lift` | 0.4 g, more than 0 and no more than 1 | the least of the thrust asked for upward |
| `induced_drag` | 0 s/m, 0 or more | the rotors' drag fed forward, as the multirotor model's `induced_drag`: 0.05 for the reference vehicle; 0 feeds none |
| `timeout` | 0.5 s | how long a trajectory is followed; 0 follows it until a newer one comes |
| `grounded_lift` | 0.95 g, no less than `min_lift` | the most lift it asks of a vehicle the ground carries (below) |
| `settle_speed`, `settle_seconds` | 0.1 m/s, 1 s, the path manager's | told the vehicle has landed, it lets go once, for this long running, it has asked no more than `grounded_lift` and the vehicle has been slower than this |

The gains are flightstack's `FollowerConfig` defaults. The limits are not the reference's, which
has none: they are what the cascade's default limits make level under 9.81 m/s², as the cascade
holds its own velocity loops. Across, 9.81·tan 25° = 4.57 m/s² either way; down, from
9.81·(1 − 0.85/0.65), 3.02 m/s² up, to 9.81·(1 − 0.4/0.65), 3.77 m/s² down; the heading's rate,
the cascade's 60°/s. They are plain numbers: a follower told another gravity keeps them, and a
vehicle with other limits gives its loops its own.

`grounded_lift` is chosen here, as neither reference has one. It is as near the weight as a fall in
the air can still not be taken for the ground: asked for 0.95 g for a second, a vehicle in the air
falls at 0.49 m/s, five times `settle_speed` (a follower told it has landed pulls a vehicle in the
air down besides, so it is never slow there). And it is above what a follower presses with on the
ground: 0.86 to 0.90 g as the vehicle touches, with its reference still coming down, 0.76 g once it
is at rest at the landing's depth, 0.6 m under the resting centre by default, and 0.94 g with the
estimate reading the vehicle 0.45 m low, nearly the most a landing still comes down to the ground
with (the path manager's README). At 0.9 g a follower whose estimate read 0.15 m low went on
pressing, rotors turning on the ground, for 11 s after `LANDED`, and 0.45 m low for 111 s. A
vehicle heavier than `mass`, whose loops learned to ask more, presses with that much more.
Settings under which a vehicle in the air could look carried, (1 − `grounded_lift`)·`gravity`·
`settle_seconds` no more than `settle_speed`, are refused, as is a `grounded_lift` below `min_lift`,
which it never asks less than.

### `flatness_follower`

| Setting | Default | What it is |
| --- | --- | --- |
| `mass`, `gravity` | 3.5 kg, 9.81 m/s² | as the trajectory follower's |
| `position` | as the trajectory follower's | north, east, down |
| `descent_window` | 0.5 m | as the trajectory follower's |
| `min_lift` | 0.4/0.65 = 0.615 g, more than 0 and no more than 1 | the least lift asked for, in g of the weight: the vehicle's least thrust over its weight |
| `induced_drag` | 0 s/m, 0 or more | as the trajectory follower's |
| `max_tilt` | 25° in radians, more than 0 and less than π/2; `null` for none | the most the corrected force leans from upright: kept upright, or, `null`, flown as told |
| `timeout` | 0.5 s | as the trajectory follower's |
| `grounded_lift`, `settle_speed`, `settle_seconds` | 0.95 g, 0.1 m/s, 1 s | as the trajectory follower's; the lift is the upward part of the force it aims with |

It has no heading loop: the heading is in the attitude, and the quaternion controller holds it.
`max_tilt` is the quaternion controller's default, and `min_lift` its least thrust, 0.4 of the
throttle where 0.65 hovers, over the weight; the controller holds the thrust it sends to its own
limits. A vehicle meant to turn over gives the follower and the controller no tilt limit.

### `controller_quaternion`

| Setting | Default | What it is |
| --- | --- | --- |
| `mass`, `gravity` | 3.5 kg, 9.81 m/s² | the weight it carries while it holds the vehicle level, when its commands stop coming |
| `inertia` | diag(0.08, 0.08, 0.12) kg m², row by row | finite, symmetric and positive definite |
| `attitude` | kp 5, 5, 2; ki 0, 0, 0.002; kd 0.8, 0.8, 1; ±10, ±10, ±0.39 | about front, right, down: N m per unit of error, damped per rad/s of rate error |
| `max_torque` | 10, 10 and 0.39 N m | about the body's front, right and down |
| `min_thrust`, `max_thrust` | 21.13 N, 44.90 N | the least and the most thrust, in newtons, for the 3.5 kg vehicle |
| `max_tilt` | 25° in radians, more than 0 and less than π/2; `null` for none | the most a target's down axis is from the world's |
| `vertical_damping` | 1/s, more than 0 | how fast a hold stops a rise or fall: it dies in one over this, in seconds |
| `timeout` | 0.5 s | how long a command is followed; 0 follows it until a newer one comes |

The loops are the cascade's attitude loops, flightstack's `ControllerConfig`, which its geometric
controller uses too, but for the torque about down; the thrust limits are what the cascade's
throttle limits make, 0.4 and 0.85 of the weight over 0.65, and the tilt limit is its 25°. The
thrust limits are newtons for the 3.5 kg vehicle, not shares of a weight: a lighter vehicle on these
defaults cannot come down (a 2 kg one weighs 19.6 N, less than the least thrust), and is given its
own.

`mass`, `gravity` and `vertical_damping` are for its hold alone, when its commands stop with no
goodbye. A rise or fall dies in one over `vertical_damping` seconds, a second by default: from
3 m/s, the fastest the path legs fly by default, that asks for 3 m/s² more or less than the weight's
thrust, within both the least thrust, 3.77 m/s² below it, and the most, 3.02 above it. Faster, it
is held to those.

About down the reference has 10 N m. A quad's rotors turn it about down only by their reaction,
κ = k_Q/k_T = 0.0187 m of torque per newton of thrust: at most κ·T without raising the thrust T
they make. Asked for more, the allocation raises their thrust to make it, which lifts the body: a
half turn in place on 10 N m climbs 1.9 m. At the least thrust sent, 21.13 N, κ·T is 0.395 N m,
so the default is 0.39 N m, and no torque about down asked of the reference quad, at any thrust
this sends, raises its thrust. (0.6 N m, a little under κ·T at hovering's 34.3 N, holds a half turn
in place too, but a tumble, in which the follower asks for the least thrust, climbs 4.3 m on it.)

### `velocity_commander`

| Setting | Default | What it is |
| --- | --- | --- |
| `deadzone` | 0.12, the rig's, from 0 to less than 1 | how far a stick or trigger must move before it counts |
| `max_speed` | 3 m/s | over the ground, the left stick all the way |
| `max_climb`, `max_descent` | 2 m/s, 1 m/s | up with the right trigger all the way, down with the left |
| `max_yaw_rate` | 1 rad/s | about the body's own down, the right stick all the way across |
| `timeout` | 0.25 s, the rig's, more than 0 | how long a controller is believed after it was last heard, in the estimates' time |

The speed and the yaw rate are flightstack's `VelocityLimits`; it has no rate of climb or descent,
and those are chosen here, slower down than up as is usual, for a rotor coming down into its own
wash. Each limit may be 0, which keeps that still. The timeout may not: a controller that has gone
quiet is never believed for ever, as a command or a trajectory may be.

The limits are what the sticks ask for, and nothing here knows what the vehicle makes. A climb is
braked at no more than the cascade's least throttle gives, 0.38 g, and a descent at its most, 0.31 g,
so let go the vehicle goes on about v²/(2·3.8 m/s²) and its lag, 0.18 s of v: 0.6 m from 2 m/s,
3.3 m from 5 m/s. At `max_climb` 10 the held height runs 19 m ahead, the vehicle climbs faster than
asked as it closes on it, to 11.9 m/s, and goes on 11.5 m when let go: a climb limit is worth what
the vehicle can brake from.

### `pilot_override`

The velocity commander's settings, each as above, and one more:

| Setting | Default | What it is |
| --- | --- | --- |
| `resume_after` | 2 s, 0 or more | from when the sticks and triggers are let go to when the mission has the vehicle again, in the estimates' time |
| `timeout` | 0.25 s | as the commander's; and how old the mission's newest command may be for the mission to be given the vehicle back |

Two seconds is most of the commander's stop: from 3 m/s it has the vehicle slower than 0.1 m/s
some three seconds after the stick is let go. With 0 the mission has the vehicle at the first
estimate with nothing moved, and brakes it itself.

### `signal_generator`

| Setting | Default | What it is |
| --- | --- | --- |
| `mode` | 3, `VELOCITY_YAW_RATE` | one of the twelve `modes`: what the four values are |
| `value` | 3, its yaw rate | which of the four the signal is on, from 0 |
| `waveform` | `"step"` | `"step"`, `"square"`, `"sawtooth"`, `"triangle"` or `"sine"` |
| `defaults` | 0, 0, 0, 0 | the four values, in the mode's units |
| `magnitude` | 1 | peak to peak, in the value's units, from the default; negative goes below it |
| `frequency` | 0.2 Hz, more than 0 | periods a second; a step takes no notice of it |

ROScopter's are a step of 1 at 0.2 Hz from defaults of 0, but in mode 0, a position, on its first
value, north: a node made with nothing typed would fly a vehicle in the air to 1 m north of the
world's origin, on the ground. Here the same step is on the yaw rate of a velocity held at none, and
turns a hovering vehicle where it is at 1 rad/s, under the cascade's 60°/s.

## Files

```
src/lib.rs               offer(), the kinds' names
src/following.rs         Following, Follows, Told: what the followers and controllers do with time and with what they are told
src/pid.rs               Pid: one loop
src/cascade.rs           Cascade and CascadeSettings: the modes, as a plain struct
src/cascade/node.rs      its node
src/follower.rs          Follower and FollowerSettings: ROScopter's trajectory follower
src/position.rs          what both followers share: the position loops, the rotors' drag fed forward, what they need of a motion
src/follower/node.rs     its node
src/flatness.rs          attitude_reference(), FlatnessFollower and FlatnessSettings
src/flatness/node.rs     its node
src/quaternion.rs        QuaternionController and QuaternionSettings
src/quaternion/node.rs   its node
src/pilot.rs             Pilot and PilotSettings: a game controller turned into what the cascade flies
src/pilot/node.rs        its node, velocity_commander
src/overriding.rs        Override and OverrideSettings: the commander over a mission, and whose the vehicle is
src/overriding/node.rs   its node, pilot_override
src/signal.rs            SignalGenerator, SignalSettings and Waveform: ROScopter's tuning signals
src/signal/node.rs       its node, signal_generator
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
tests/following.rs       each follower and controller a step at a time: a goodbye, a silence held, and before the first
tests/offer_chain.rs     a follower and a cascade over triq: one paused and resumed, and the goodbye after a landing
tests/pilot.rs           the velocity commander a step at a time, and flying the reference vehicle with the cascade
tests/offer_pilot.rs     the velocity commander over triq
tests/overriding.rs      the pilot over a mission a step at a time, and a mission flown, taken away from and given back to
tests/offer_overriding.rs  the pilot over a mission over triq
tests/signal.rs          each waveform at a quarter, a half and three quarters of its period and either side of its edges; a step of yaw rate flown
tests/offer_signal.rs    the signal generator over triq
```

## How the tracks fly

`tests/tracks.rs` flies each track on `triq-models`' multirotor with the free rigid body, so its
rotors' 0.02 s lag, their limits, the allocation that keeps roll and pitch first, and the drag of
the air are in the loop. The bounds come from the followers' position loops as a linear system with
the attitude taken as instant. On their defaults neither follower knows of the air: the rotors'
drag across their discs, the thrust times 0.05 s/m, is about c = 0.49 m/s² per m/s near hover, so a
path at ω rad/s is followed with an error of |c·iω/(−ω² + (kd + c)·iω + kp + ki/iω)| per metre of
it: 0.17 m per m across at 0.5 rad/s, 0.31 at 1 rad/s. With `induced_drag` at the model's 0.05 s/m
that is fed forward, and what is left is the body's own drag, what the feed-forward leaves of the
rotors', and for the cascade track its lag.

| Flight | Cascade track | Quaternion track | Bound, and why |
| --- | --- | --- | --- |
| hover after a shove of 0.5 m/s north and west | 0.33 m at most | 0.33 m | 0.4 m: linear, 0.29 m; then within 2 cm after 8 s |
| 2 m step north | peak 2.26 m, within 5 cm after 4.6 s | 2.26 m, 4.6 s | 2.35 m and 7 s: linear, 2.20 m and 4.9 s |
| circle, 2 m at 0.5 rad/s, heading turning at 0.3 rad/s | 0.34 m off | 0.35 m | 0.4 m: linear, 0.34 m |
| figure of eight, 2 m at 0.5 rad/s and 1 m at 1 rad/s, heading through ±π | 0.41 m | 0.50 m | 0.6 m: linear, up to 0.46 m |
| the same eight with no air | 0.18 m | 0.0004 m | see below |
| the same eight, the drag fed forward | 0.144 m | 0.017 m | 0.177 m and 0.043 m: 0.79 of the cascade's 0.184 m in still air, and the air left, 0.029 m across and 0.032 m up |
| circle, 2 m at 1 rad/s, the drag fed forward | 0.127 m | 0.048 m | 0.178 m and 0.056 m: 0.79 of the cascade's 0.223 m in still air, and the air left, 0.050 m across and 0.025 m up; without it, 0.55 m and 0.70 m |
| a half turn in place | 2 mm off | 3 mm | 1 cm: no torque about down asked is more than the rotors make |
| knocked into a spin of 5 rad/s, or 2, about down | climbs nothing; back on its heading after 6.6 s, or 4.4 s | 0.2 mm; 3.0 s, or 2.3 s | 1 cm, and on its heading after 12 s: the same; on 10 N m the cascade track climbed 3.43 m, or 0.37 m |
| 20 m north-east while turning to face south | tilts 35.3° at most | 27.3° | 40° and 30°: a box of 25° by 25° is 33.4° diagonally, a cone 25° |
| a dive at 7 m/s² it cannot keep up with, on the defaults | | level, 1.14 m above at most, within 5 cm by 3.9 s | 1°, 1.5 m, within 5 cm after 7 s; with no floor on the correction and no limits it turns over, 179.6° |
| a metre down at the path legs' default limits, 5 m/s², on the defaults | | 8.9 cm off at most, below the end at 1.5 s; within 5 cm by 2.2 s | 12 cm, and 5 cm after 2.5 s: the legs ask for more than the vehicle makes either way |
| upside down, 20 m up | | falls 5.4 m, level in 1.3 s | 7 m, 2 s |
| tumbling at 720°/s about (1, 2, −2)/3 | | tilts 35.2° at most, climbs 0.54 m, 1.04 m away | 40°, 1 m, 1.5 m; still within 4 s |
| the same about (1, 0, 1)/√2 | | 33.0°, 0.04 m, 0.81 m | the same |
| a loop of 3 m at 3 rad/s across the heading, in still air | | within 0.29 m, through upside down | 0.3 m |
| a flip through 90° of pitch, the controller alone | refused at 90° | within 0.065 rad of the flip, falls 5.6 m | 0.1 rad, 7 m |
| a hover 3 m up whose trajectory stops for 2 s or 30 s | as if it had not stopped, to the last bit | the same | held at rest, the trajectory is what it was |
| a 3 m/s leg whose trajectory stops for 2 s or 30 s | 0.98 m behind; goes 1.64 m past where it stopped, within 0.1 m of it 4.8 s after, 3 cm at 30 s | the same | 2 m, and within 0.1 m after 6 s: linear, 1.32 m and 3.5 s, with the cascade's lag 1.66 m and 4.8 s |
| the follower paused for 2 s or 30 s in that leg | held still, 4.26 m or 5.02 m on; height within 1.8 cm | level, coasts 4.87 m or 7.85 m; height within 1 mm | the cascade 5.45 m: half a second at 3 m/s, its velocity loops' modes, 1.137·v, and its lag; the quaternion track 4.99 m and 7.92 m, the air alone slowing it; 0.18 m of height, both |
| the follower lost in a climb at 3 m/s | stops 3.19 m on, and creeps back toward where its hold began at no more than 2.3 cm/s | stops 4.43 m on, and is still | 3.3 m, 0.045 m/s; 4.6 m, 1 mm/s |
| held alone from upside down, 50 m up | | turns over in 0.4 s, falls 5.7 m, and is still | 50 m: aloft |
| held alone from a tumble at 720°/s | | rises 0.66 m, goes 3.9 m across, and is still | 1 m up, none down |
| hovering 12 m up, its follower told the vehicle has landed 12 m under the ground, the estimate 9 m low, right or 9 m high | comes down at 0.70 m/s at most, touches at that, and is let go a second after it rests | the same | 0.75 m/s: the descent window's kp·0.5/kd = 0.57, and what the integral learns of the window in 20 s; let go a settle second after it rests, to 2 steps |
| hovering 0.3 m up, told the vehicle has landed half a metre under the ground | touches at 0.53 m/s, let go a second after | the same | 0.6 m/s, the window's |
| resting, its follower kept from running for 0.6 s or 2 s across a landed trajectory | let go a settle second and a step after it resumes; rests throughout | the same | the same, to 2 steps; 1 mm of height |
| resting, its estimate reading it up to 0.45 m low, told it has landed | let go a settle second after its first step | the same | the same, to 2 steps: it asks 0.939 g at most, under 0.95 |
| the follower paused 2 s in a 3 m/s leg, resumed, and paused again in a still hover | moves 0.5 mm in its second hold | 0.9 mm | 5 cm; 2.0 m when the first hold's integrals were kept |

On the same smooth trajectory the quaternion track follows more closely than the cascade track, but
only where the air does not swamp both. The cascade is told roll and pitch and nothing of how they
change; its attitude loop (ω_n = 7.9 rad/s, ζ = 0.63) and the rotors lag the tilt by about 0.18 s,
which misses the path's jerk times 0.18 s of acceleration: up to 0.19 m on the eight, linear, and
0.18 m flown. The quaternion track is fed the rates and angular acceleration and misses 0.0004 m.
In the reference vehicle's air, both are some 0.4 m off from the drag alone, and the cascade's lag
is of the other sign to the drag (its error is driven by (c − 0.18·ω²)·v rather than c·v), so it
is the closer, 0.41 m against 0.50 m. On a fast path in air the quaternion track can be much the
further off: round a 2 m circle at 1.5 rad/s, 0.81 m against the cascade track's 0.30 m (in still
air 0.004 m against 1.12 m). The path asks for 4.5 m/s², a tilt of 24.6°, and the drag for more;
the quaternion track's limit is a cone of 25°, which binds at once, where the cascade's box of 25° of
roll and 25° of pitch leaves up to 33° diagonally. The roll loop above, at 9 m/s, is 6.1 m off in
the reference vehicle's air. With the drag fed forward the quaternion track is again the closer on
the eight, 0.017 m against 0.144 m, as in still air: what is left of the cascade track's error is
its lag.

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
differentiate 100 m in one step. Here a change of mode starts every loop's history again. A loop
the new mode uses keeps what it has learned; **a loop out of use forgets**: one a step does not use
starts again, and remembers nothing of an earlier use. A loop learns for the mode it serves, and
what it learned there is wrong for the next use. The second review found the velocity loops, which
on the first track a hold uses and nothing else, beginning a second hold with what the first had
learned: a follower paused 2 s in a 3 m/s leg, resumed, and paused again in a still hover flew the
vehicle 2.72 m back and kept it there, where with no hold before it stayed (`tests/tracks.rs`,
`tests/cascade.rs`).

**Euler angles and ±90°.** The angles come from the rotation matrix, pitch as the atan2 of how far
the front axis points down over how far it points level, which is well conditioned near ±90°.
Within 10⁻⁶ of cos θ = 0 the modes with angles are refused, where the reference's rebase refuses
(`cascade.rs:172`); its step does not use the rates of the angles, and so did not need to. The
refusal is the narrow end of a wider band: φ̇ and ψ̇ grow as 1/cos θ, 115 times the body's rates at
89.5°, so the angle loops' damping, right as it is, swamps them within a few degrees of vertical,
and the modes with angles fly poorly there.

**The torque about down** (`ControllerConfig`, 10 N m about each axis). A quad's rotors turn it
about down only by their reaction, κ = k_Q/k_T = 0.0187 m of torque per newton of thrust for the
reference quad: at most κ·T without raising the thrust T they make, 0.4 to 0.8 N m between the
least thrust and the most. Asked for more, the allocation raises their thrust to make it, and the
body climbs: when the whole stack was flown together, a hovering vehicle knocked into a spin of
5 rad/s about down climbed 3.43 m, its thrust raised to 50.7 N; at 2 rad/s, 0.37 m. The least thrust
the cascade sends is 0.4 over the 0.65 that hovers of the weight, 21.13 N, where κ·T is 0.395 N m. So
0.39 N m about down by default, as the quaternion controller has it, and the loops that make torque
about down, from yaw (`attitude[2]`) and from the yaw rate (`rates[2]`), are held to it by their
own limits as well. Spun at either rate it climbs nothing a test can see, and the spin stops at
0.39 N m on 0.12 kg m², 3.25 rad/s², in 1.5 s from 5 rad/s; the heading the spin carried it from is
then turned back at 60°/s. A turn asked of it at the yaw rate limit, 60°/s, is reached in 0.32 s.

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
takes a target more than `descent_window` below the body as that far below. The down loop then asks
for no more than kp times it of descent, and its damping holds a descent toward the target to
kp·window/kd faster than the trajectory's. That is what ROScopter says it is for, "a controllable
down velocity when descending". It acts only on a target far below, as after a step, not on a
planned descent, which the trajectory's own velocity flies, and only downward. It is kept, as the
setting `descent_window`, but not at ROScopter's 3 m, which is 3.4 m/s on these gains: here it is
half a metre, 0.57 m/s. A target is far below when a path has run on without the vehicle or its
landing has ended without it, and nothing here knows where the ground is: a random search of
6000 landings with the path manager or the follower paused, stopped or made again at any moment,
on both tracks, had 564 touch down faster than 1 m/s on the 3 m window, 3.8 m/s at the most, and
14 on half a metre, 1.04 m/s at the most; none of either was let go in the air. The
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
loops' own only where it is small: where a trajectory uses part of the tilt and the error the
rest, a loop can still learn past what is left. The loops are not given a limit for each step, as
the quaternion controller's are, because what limits them is the tilt of their sum, a cone or a
box across two loops at once, not a box per loop. That is a recorded limit of this crate.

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
be upside down while its reference can. Here the floor holds only where the trajectory's own thrust
points up, so a flip's own acceleration still turns the target over with its reference, and a body
that has fallen behind is never told to turn over to catch up. Without it, a dive the vehicle
cannot follow, its least thrust 21.1 N against the dive's 9.8 N, leaves the body above, the down
loop asks for all it may, and the corrected force points down: with no tilt limit the vehicle turns
right over (179.6°), and with the controller's it is pushed one way and the other at the limit.

**The tilt limit, here.** The controller's limit keeps the turn about down, not the heading the
follower built the target for; this follower knows the heading, and holds the tilt on the force,
keeping the upward part and building the frame from what is left and the trajectory's yaw.

**The reference is floored, kept upright.** flightstack's reference (`flatness.rs:59-63`) and
Mellinger and Kumar's are the trajectory's own, whatever it asks. Near free fall their rates grow
as one over the thrust: a millimetre a second squared from it, with 0.5 m/s³ of jerk, asks for
500 rad/s. And a trajectory may ask for less thrust than the vehicle makes: the reference vehicle
sinks at no more than g − 21.13/3.5 = 3.77 m/s², and the path legs' default limit is 5 m/s², so the
last metre of a landing asks for 16.8 N. Refused, it would leave the follower silent, and the
controller after it holding the vehicle level where it could not follow. Kept upright, the trajectory's own force is floored at the least lift
before the reference is built, with its upward jerk and snap dropped while the floor holds: the
reference is always one the vehicle can fly, and that metre is flown, a little behind. Flown as
told, the reference is the trajectory's own, as theirs is, and what asks for less than the least
lift is refused.

**The heading's second derivative.** ψ̈·aside − ψ̇²·ahead. Crossed with down, the second part lies
along down × heading itself, and making that unit length takes away exactly what is along it, so it
is left out. The first part, the yaw acceleration, is not: it is how ω_z changes at hover.

### The quaternion controller

The source is flightstack's `crates/control/src/geometric.rs`, Lee, Leok and McClamroch (2011),
eq. (10).

**The error** (`geometric.rs:148-151`). Lee's ½(R_tᵀR − RᵀR_t)∨ is ½(R_e − R_eᵀ)∨ with R_e = R_tᵀR.
For a turn φ about n, R_e − R_eᵀ = 2 sin φ [n]×, so it is sin φ·n, which for q_e = (cos φ/2,
sin φ/2·n) is 2w·(x, y, z). It is φ to first order, and nothing at a half turn: a body upside down
is not turned back at all, and near it hardly. Taken whole, 2·sign(w)·(x, y, z) of the error
quaternion is 2 sin(φ/2)·n, largest at a half turn, but it couples the tilt to the heading: where
the error about down passes a half turn, sign(w) turns the whole error over, the tilt with it.
Tumbling at 720°/s, while the rotors' reaction slowly stops the turn about down, the body was
tilted 107° before it levelled. Here the error is split, the tilt first (as Brescianini, Hehn and
D'Andrea, 2013, split it), so the tilt part never changes sign: the same tumble tilts 35°, one
about (1, 0, 1) 33° against 125°. Tested: within a few φ² of Lee's for a small turn about any axis,
2 sin 89.5° against sin 179° at 179° of tilt or of heading, and the roll turned back the same way
whether the heading is 170° or 190° off. p = q⁻¹ ⊗ q_t takes the target's axes into the body's;
the other order turns every torque the wrong way, which the tests catch.

**What is fed forward** (`geometric.rs:152-162`) agrees with the derivation above. On the reference,
Euler's equations of the torque give the reference's angular acceleration, with an inertia that has
products; off it, it matches central differences of RᵀR_d ω_d.

**The tilt limit** (`geometric.rs:134-147`). The reference clips the target's roll and pitch each to
its limit and rebuilds it with its yaw: a box in two Euler angles, singular at ±90° of pitch. Here
the angle between the target's down axis and the world's is limited, keeping the way it tilts and
the turn about down left once the tilt is taken off; the limit may be none. For targets from the
flatness follower the follower holds the tilt itself, keeping the heading it built for.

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

**Windup** (`geometric.rs:202-204`). The reference undoes an integral step after the clip. Here what
is fed forward is held to `max_torque` first, and each loop is stepped with `Pid::step_within` in
the room it leaves, so no loop learns past the limit: given 0.4 of 1 N m by what is fed forward, a
loop that only integrates stops at the 0.6 left. The loops are also held within `max_torque` by the
cascade's rule.

**The torque about down** (`ControllerConfig`, 10 N m about each axis). 0.39 N m here, what the
reference quad's rotors make about down at the least thrust sent without raising it, as the
settings say.

**What is refused** (`geometric.rs:37-41`, `:118`). The reference refuses a `dt` under 10 µs and an
inertia more than 10⁻¹² from symmetric; here any `dt` more than 0, and an inertia that is exactly
symmetric and positive definite by Sylvester's criterion, as `triq-models` checks a body's.

#### Noted and left

- On their defaults neither follower feeds the drag of the air forward, and on the reference
  vehicle it leaves either track some 0.35 m off a circle at 1 m/s. `induced_drag` feeds the
  rotors' drag forward; it is 0 by default, for a vehicle with none, as the behaviour was.
- Roll and pitch keep their 10 N m: asked for more than the rotors make at the least thrust, the
  allocation raises the thrust for them, as it should for the attitude, and a tumble at 720°/s
  climbs half a metre on it.
- A loop along the heading cannot be flown by the flatness follower, as the follower's section says.
- A follower follows the trajectory as it was at its own time, not carried on to the estimate's.
- While the window holds, the down loop's integral learns the window's half metre, not the error.

### The drag fed forward

Neither source feeds drag forward: flightstack's notes leave it to later work. What is fed here is
derived from the model's own drag (`models/src/multirotor.rs`, `drag()`): the rotors hold the body
back by T·k·(v − (b·v)b), their thrust T times `induced_drag` k times its velocity across their
discs, with b its down axis; and the body by ½ρC_dA|v|v.

Per unit of mass, a = g·down − (T/m)·b − (T/m)k(v − (b·v)b). Taken at hover, (T/m)k = g·k = c, and
for a body that is level, b is down and v − (b·v)b is the level velocity v_level. So the thrust must
make (T/m)·b = g·down − (a + c·v_level): the acceleration to make has c·v_level more, which leans
the thrust into the wind by the drag over the mass. Differentiated, the jerk has c·a_level more and
the snap c·j_level, which the flatness follower's rates and angular acceleration are built from:
they still match central differences of its attitude, and the trajectory follower's yaw rate those
of its, with the drag set. It is the trajectory's velocity that is fed forward, not the body's: the
difference, c times the velocity error, damps the position loops (kd + c in place of kd), as the
drag does with nothing fed forward.

Faessler, Franchi and Scaramuzza (2018) derive the flatness of a multirotor with rotor drag
−R·D·Rᵀ·v, D = diag(d_x, d_y, d_z). With d_x = d_y = d, as for these rotors, the body's x and y axes
are both square to a + g·up + d·v (in their axes), so the thrust axis lies along it exactly, the
whole velocity in it; and the thrust is the part of what gravity and the acceleration need that
lies along that axis, b·(g·down − a) here, plus d_z's part, which these rotors do not have. What is
fed here is that at hover, d = c, and with the level velocity alone. What it leaves out:

- the body's own drag, ½ρC_dA|v|v, which grows as the speed squared: 0.0144 m/s² per (m/s)² on
  the reference vehicle, 0.029 m/s² at the eight's 1.4 m/s and 0.057 at 2 m/s;
- the rotors' drag growing with the thrust, (T/m)k rather than g·k: 2% more round a circle at
  2 m/s²;
- the drag's part along the thrust: tilted, c·v_level has a part along the thrust axis, c·(b·v_level),
  which the rotors' drag, across their discs, has not. The flatness follower's thrust, the mass
  times the length of the force, counts it; Faessler's b·(g·down − a) would not. Leaning into the
  wind by c·v/g, the thrust axis has c·v/g of the velocity along it, so this is c²v²/g upward,
  which the down loop puts right at 4 m/s² per m: 0.098 m/s² and 0.025 m at 2 m/s. On the
  quaternion track it is about half of what is left: round the circle at 2 m/s, 0.043 m across and
  0.022 m up; along a line at 3 m/s, 0.047 m and 0.052 m (the review's);
- a climb's part across a tilted disc, c·v_down·(down − (b·down)b), which the level velocity leaves
  out; it is nothing while the body is level, and of the order of the tilt times the climb.

On the figure of eight the feed-forward takes the quaternion track from 0.50 m to 0.017 m, and the
cascade track from 0.41 m to 0.144 m, what is left being its lag; round a 2 m circle at 1 rad/s,
from 0.70 m and 0.55 m to 0.048 m and 0.127 m. Each bound in `tests/tracks.rs` is worked out from
what is left of the air, the cascade track's from its own lag on the same path in still air, and
the same flights fail them at half strength (0.196 m and 0.224 m for the cascade track), with the
term's sign turned round (0.89 m and 1.22 m), or with it left out of the jerk (0.062 m and 0.108 m
for the quaternion track). With `induced_drag` at 0 the trajectory is used as it is, to the last
bit, signed zeros too, and every flight is as it was; a test holds the flatness follower's
reference to `attitude_reference`'s, bit for bit, over 4,000 trajectories.

A wrong value can be worse than none. At twice the model's, 0.1 s/m, the eight is 0.59 m off on
the cascade track, where with none it is 0.41 m, and 0.48 m on the quaternion track; round the
circle 0.77 m and 0.61 m. And a vehicle fed the drag forward no longer lags its trajectory, so a
hard stop overshoots more: 1.47 m against 0.96 m with none (the review's).

### The velocity commander

The sources are flightstack's `crates/control/src/velocity.rs` and the rig's `rig.rs`. ROScopter
has no stick commander: its `velocity_manager.py` flies waypoints, and its `velocity_commander.py`
is a script that sends three velocities five seconds apart in `MODE_XVEL_YVEL_YAWRATE_ALTITUDE`,
this node's mode, with a height of 10 m held. flightstack's `TimedVelocity` is
not a stick either: a velocity north and east with an absolute down and a yaw rate, held for a time
and then zero velocity at that down, sent as `VelocityAltitudeYawRate`. Its limits, 3 m/s over the
ground and 1 rad/s, are the defaults here; its `max_abs_down` of 100 m is a bound on where it may
be sent, not a speed, and has no place here. The sticks, the dead zone and its rescaling are the
rig's, in f64.

How it flies, with the cascade on its defaults on the reference vehicle (`tests/pilot.rs`), worked
out on a level vehicle whose tilt follows what the velocity loop asks 0.18 s late, with the rotors'
drag c = 0.49 m/s² per m/s and the body's 0.0144 m/s² per (m/s)²:

| Flight | Worked out | Flown | Bound |
| --- | --- | --- | --- |
| held forward, 3 m/s asked | V/V* has poles at −0.074 and −0.67 rad/s: 1.3% short at 45 s, never over | 2.965 m/s at 45 s, never over | 2.5% short after 45 s, 1% over |
| let go after 30 s of that | a place 4/3 s of its speed on, never passed to unlearn the integrals | 4.12 m on, 0.26 m back, slower than 0.1 m/s after 3.2 s | 5 m, 0.5 m, 8 s; on the place within 5 cm after 30 s |
| forward and turning at 0.25 rad/s | its heading turns at 0.252, 1/cos 7° of it; 0.70 of 3 m/s, 2.11 m/s, round 8.4 m | 2.11 m/s round 8.37 m | 3%, 2% |
| climbing at 2 m/s, let go | 2.8 m behind; goes on 0.8 m, then back | 0.61 m, within 1.2 cm after 6 s | 0.9 m, 5 cm |

**Let go, it would go on.** In the velocity modes the cascade's north and east velocity loops hold
the drag with their integrals, at 0.01 g per metre of velocity error integrated: after 30 s at
3 m/s they have learned 14.7 m of it, 0.15 g of tilt. Asked for no speed, the vehicle goes on until
that is unlearned, and an integral of the velocity error is distance: ∫(0 − v) dt is what was
learned, less. So asked for nothing it comes to rest what was learned on: c·v/(g·ki), 15 m from
3 m/s, only after a long flight, when the integral has all of the drag; less after a short one,
4.7 m after 30 s at 1 m/s, and in either case closing at the slow pole's 13.5 s. The cascade is
left as it is, and the node holds a place instead (above). Nor can it make the cascade quicker to
a speed: 0.70 of a velocity turning at 0.25 rad/s, so a circle flown with both sticks over is
smaller than the stick's speed over its yaw rate.

### The pilot over a mission

It has no source: ROScopter and flightstack hand a vehicle between a pilot and a mission in
their firmware, by a switch on the transmitter. This is the least that does it with a game
controller: the sticks themselves are the switch.

Tried a step at a time (`tests/overriding.rs`): each control that takes the vehicle and each
that does not; the vehicle held where it is at the takeover, against a commander by itself that
holds the height of when it began; the stop and the mission after `resume_after`; a stick moved
again; a controller lost; a mission that has landed, and one gone quiet. With the line taken
out that has the commander hold nothing while the mission flies, three of those fail. Flown
(the same file): a place held by the cascade's position mode, the stick forward from 2 s to 5 s,
3.78 m away when let go and 6.21 m when given back at 7 s, back over the place by 0.7 m at 15 s
and 0.21 m off at 40 s, as that mode comes back from 6 m. Over triq (`tests/offer_overriding.rs`)
and on the stack's program, with a stand-in for the controller that pushed its stick forward for
four seconds: the numbers above. Not tried: a real controller in a hand; a mission on a leg, not
at a hold; the quadcopter that flies on its estimate. Nobody but its author has read it.

### The signal generator

The sources are ROScopter's `roscopter_tuning/src/signal_generator.cpp` and flightstack's
`crates/control/src/signals.rs`.

**What magnitude is.** ROScopter's amplitude is half the magnitude, about a centre of the default
plus that half (`signal_generator.cpp:122-139`): the signal runs from the default to the default plus
the magnitude, as its README says ("only added to the default value"), and as flightstack's header
says, peak to peak. The same here. A negative magnitude, which flightstack refuses and ROScopter
takes, runs below the default.

**Where each starts, and its edges** (`signal_generator.cpp:303-338`). Each starts at its default.
ROScopter's square is −1 then +1 about the centre, by `int(2ft) % 2`: low for the first half period,
high from exactly the half, low again from exactly the end. Its sawtooth is the centre plus twice the
amplitude times the fraction less a half: the default plus the magnitude times the fraction, which
drops back at the period's end and never sends its top. Its triangle rises from the default to the
top at the half; its sine is −cos, from the default too. flightstack's formulas agree
(`signals.rs:179-185`), but it carries its phase from sample to sample, adding each step's share of a
period, and at 400 Hz the sums' rounding lands the square's and the sawtooth's edges a sample late. Each is pinned here at a quarter, a half and three quarters of its period,
and a 256th of a second either side of each edge, at times binary fractions hold exactly.

**Its clock.** ROScopter's runs on the wall clock, at a publishing rate, less the time paused; here
it is the estimates', and each estimate is answered. Its `int` of 2ft overflows after 2³¹ half
periods, and flightstack carries the phase to avoid it; here φ is the fraction of ft in f64, which
holds to 4·10⁻⁹ of a period after a year at 1 Hz, as finely as the estimates' time itself. Where ft
is more than any f64, as at 10³⁰⁸ Hz after 2 s, it is t mod (1/f) times f, never more than 1;
t mod (1/f) is not used throughout because 1/f is seldom exact, and edges at whole periods would
then fall either side as rounding goes. A time so far from the start that the seconds between are
no number is refused.

**A frequency of 0.** ROScopter logs an error and keeps the frequency it had (`:436-441`), which is
0 if it never had one: the signal then sits at its default, and a single period never ends.
flightstack refuses it. It is refused here, by name.

**The step.** ROScopter's is toggled up and down by a service. A node here has its settings: a step
is at its top from the first estimate after they arrive, and new settings are the toggle. ROScopter's
pause, single period and reset services are left out: new settings start any signal again.

**Which value.** ROScopter's `controller_output` counts from 1, here `value` from 0, as the
command's `values` are indexed. ROScopter's `controller_mode` allows 0 to 10 (`:363-364`), leaving
out its own mode 11; here any of the twelve.

### A silence is not a goodbye

**The fault, as it was first found** when the whole stack was flown together. The stack had one way
to say that the flying is over: to stop sending. A path manager that has landed went quiet, the
follower with nothing to follow went quiet, the controller went quiet, and the body, hearing no
wrench, stopped its rotors. That is right after a landing. But a path manager that is paused, or
whose program died, with the vehicle in the air, said exactly the same, and the vehicle fell: with
the manager silent for 2 s at 3 m up it hit the ground at about 7 m/s; the follower silent 2 s, or
the cascade 0.6 s, did the same, and no node reported anything.

**What the review of the first mend found.** A controller left alone held the vehicle level with
the weight's thrust, which keeps whatever rise or fall it has, for ever: with the follower lost in
a climb at 3 m/s it climbed on at 2.6 m/s, 133 m up after 114 s; in a takeoff, 48 m after a minute;
in a brake or the last metre of a landing it sank to the ground and sat there with its rotors at
hover; from upside down at 50 m the quaternion controller levelled in 0.9 s and then fell the whole
50 m; from a tumble it was left sinking at 0.3 to 0.8 m/s. And the goodbye was one message, and one
message is one chance: with the follower paused at touchdown, its goodbye waited in its queue while
the hold lifted the vehicle slowly, and when the follower resumed the rotors stopped in the air, a
drop at 4.35 m/s from 0.98 m after a 30 s pause; and a follower busy for a tenth of a second across
`LANDED`, its manager's program stopped just after, never heard it, and the rotors turned on the
ground for good.

**What the second review found.** The path manager, mended to say `LANDED` only of a vehicle no
higher than its landing's depth, guarded nothing where it was needed. A quadcopter flown on a
receiver's altitude needs a depth of some 12 m: with that depth, its follower paused in a 12 m hold
and told to land, the path manager said `LANDED` 57 s later of the vehicle still hovering; resumed,
the follower heard it and let go, and the vehicle fell 21.3 m (17.6 m/s) with the estimate 9 m low,
11.9 m (14.0 m/s) with it right, 2.5 m (6.8 m/s) with it 9 m high; at the default depth, 0.16 to
0.52 m. And an estimate reading the vehicle more than 0.4 m high never landed.

**What changed.** The contract tells an end from a failure, and an end is said for as long as it
lasts: a path manager that has landed says so for every estimate until it flies again, and so does
whoever sends commands while it hears it; a command that is not `valid` says there is nothing to
hold. The followers and the controllers keep it, as "What the nodes share" says. A silence is held:
a follower at the place and yaw it was told last, at rest; the cascade still, at a velocity of
nothing; the quaternion controller level, stopping its rise or fall. It takes two to end a flight:
the path manager says `LANDED` of a vehicle slow for a second with its landing's reference on the
ground, whatever its height, at rest where the landing ends, its depth under the ground; a follower
told so lets go only once it sees for itself that the ground carries the vehicle, and until then
follows it down. The body is the plant, and has no judgement: a wrench that stops coming still
stops its rotors a quarter second later. Each of these has a test that fails with the rule before
it (`tests/following.rs`, `tests/tracks.rs`, `tests/offer_chain.rs`, and over triq
`tests/offer.rs` and `tests/offer_tracks.rs`, which pinned silence before).

**What a vehicle told it has landed now does.** Flown on 25 November 2026 in the second review's
loop (the whole stack as plain structs at 400 Hz, inputs that keep 32 and take the newest of what
is followed, the reference multirotor on a ground, both followers feeding the drag forward); not
pinned by a test unless one is named.
- *The sequence above, with a depth of 12 m*, the follower resumed 60 s after it was paused in the
  12 m hold and the path manager said `LANDED` of the hovering vehicle: it comes down at the
  descent window's speed, 0.78 m/s at most with the estimate 9 m low (21 m up), 0.70 m/s with it
  right, 0.61 m/s with it 9 m high (3 m up), touches at that speed, and the rotors stop on the
  ground: the follower lets go a settle second after it touches, on both tracks (flown again on
  the half-metre window; on ROScopter's 3 m these were 3.61, 3.51 and 3.33 m/s).
  `tests/tracks.rs` bounds the speed, 0.75 m/s from 12 m up, and pins the letting go.
- *At the default depth*, the follower paused for 30 s in the last half metre: the path manager
  says `LANDED` 2.9 s into the pause, of the cascade's vehicle hovering 0.33 m up, and of the
  quaternion controller's, which its hold has set down on the ground. Resumed, the cascade track
  comes down at 0.53 m/s and lets go a second after it touches; the quaternion track lets go 0.89 s
  after it resumes. `tests/tracks.rs` bounds the descent from 0.3 m up, the window's 0.6 m/s.
- *An ordinary landing*: the follower lets go at `LANDED`, on both tracks. It presses the vehicle
  onto the ground from the moment it touches, asking 0.86 to 0.90 g, so its own second ends 0.36 s
  before the path manager's, which waits for its reference to reach the ground as well. The same
  with the estimate reading the vehicle up to 0.4 m low; 0.45 m low, 0.31 s after `LANDED`.
- *The follower kept from running for 0.6 s or 2 s across `LANDED`*, the vehicle on the ground: it
  lets go 0.93 s after it resumes, seeing afresh over the 80 ms of estimates that waited for it;
  meanwhile its controller's hold carries the weight, and the vehicle rests. With none waiting, a
  settle second and a step after it resumes (`tests/tracks.rs`).
- *The path manager stopped just after `LANDED`*, the follower having heard it: the rotors stop a
  quarter second later. A landed trajectory that stops coming is held, and still lets the follower
  go once it sees the ground (`tests/following.rs`).
- *On the ground with the estimate reading it 3 m or 9 m high*, a depth of 12 m: it sits 8.9 s or
  27.4 s before `LANDED`, while the landing's reference comes down at 0.4 m/s from where the
  estimate has the vehicle to the estimated ground, and the rotors stop at `LANDED`: the follower
  has seen the ground for longer than a second by then.

**What a vehicle now does**, each node paused at 3 m up, or where the phase is, for 2 s, for 30 s,
and for ever (120 s), on both tracks. Flown on 25 November 2026, after this round's changes, in the
second review's loop: the whole stack as plain structs at 400 Hz, inputs that keep 32 and take the
newest of what is followed, a paused node taking the newest of what waited for it when it is
resumed, both followers feeding the rotors' drag forward, the path manager on its defaults, and the
reference multirotor on a ground, whose rotors stop a quarter second after their last wrench.
Heights are of the vehicle's centre, which rests 0.1 m up. Not pinned by a test unless one is
named: flown again, the numbers may move. Where the tracks differ the cascade's is first.

| Paused | hover | 3 m/s leg | 3 m/s climb | takeoff, 1 m up | brake from 2.9 m/s |
| --- | --- | --- | --- | --- | --- |
| path manager | nothing moves | 2.5 m on, and holds; height within 6 cm | stops 2.0 m on and holds | stops 0.27 m on and holds | stops 1.9 m on and holds |
| follower, 2 s | nothing moves | 4.3 m on, still going 0.9 m/s when resumed; level, 4.9 m on, 1.5 m/s | 3.1 m on; 3.8 m on, still rising 0.6 m/s | 0.49 m on; 0.65 m on, still rising | 3.3 m on, 7 cm lower; 3.5 m on, 12 cm lower |
| follower, 30 s | nothing moves | 5.0 m on at the farthest, 2.1 m on at 30 s; level, 7.8 m on and still | 3.2 m on at the farthest, 2.7 m on at 30 s; 4.4 m on and still | 0.50 m on at the farthest, 0.38 m at 30 s; 0.76 m on and still | 3.8 m on and still, 8 cm lower; 5.5 m on, 14 cm lower |
| follower, for ever | nothing moves | 1.5 m on after two minutes, where its hold began; 7.8 m on | 2.24 m on after ten, 0.74 m short of where its hold began; 4.4 m on | 0.27 m on after two minutes; 0.76 m on | 3.8 m on; 5.5 m on |
| controller | falls: 7.4 m/s | falls: 7.9 m/s | rises 1.2 m and falls: resumed after 2 s, 22.2 m up at 12.9 m/s, it is caught; after 30 s, it hit the ground at 20.2 m/s | falls: 4.5 m/s | falls: 7.6 m/s |

| Paused | last half metre of a landing | the settle second, on the ground |
| --- | --- | --- |
| path manager, 2 s or 30 s | the follower holds the last reference, 0.6 m up; resumed, the reference has gone on to its depth, and the vehicle touches at 0.66 m/s or 0.85 m/s; `LANDED` a second later, and the follower lets go at once | rotors at 33 N on the ground for the pause; resumed, `LANDED` a second later, and the follower lets go at once |
| path manager, for ever | hovers 0.6 m up, for ever | rotors at 31 N on the ground, for ever |
| follower, 2 s | the cascade stops the descent 0.26 m up, and the quaternion controller 0.15 m up; resumed before `LANDED`, the follower flies the vehicle down, touching at 0.46 m/s or 0.30 m/s, and lets go a settle second after | the rotors carry the weight on the ground for the pause; resumed, the follower is told the vehicle has landed, sees the ground afresh, and lets go 0.93 s after |
| follower, 30 s | the cascade hovers 0.25 to 0.33 m up; the quaternion controller's hold sets the vehicle down at 0.03 m/s, the rotors at the weight's thrust; `LANDED` is said 2.9 s in. Resumed, the follower is told the vehicle has landed: the cascade's comes down at 0.69 m/s and is let go a second after it touches, the quaternion controller's 0.89 s after it resumes | the same, for 30 s |
| follower, for ever | the cascade hovers 0.41 m up; the quaternion controller's sits on the ground, rotors at the weight's thrust, for ever | rotors at the weight's thrust on the ground, for ever |
| controller | drops 0.4 m: 2.9 m/s | the rotors stop |

Resumed, each flies on as its path manager says, from wherever it is. A controller resumed after
the vehicle hit the ground takes off again, as nothing in the arithmetic knows it hit.

**How far a controller holding with no follower drifts.** The cascade holds still, at a velocity of
nothing, trusting the estimate's velocity. From 3 m/s across it goes on 5.0 m at the farthest, and
its velocity loops' integrals, which learn the distance since its hold began, bring it back: 2.1 m
on at 30 s, and 1.5 m on, where its hold began, after two minutes. In a 3 m/s climb it goes on
3.2 m, and settles 2.24 m on: its down velocity loop is held at its limit, the least thrust, while
it brakes, and its integral does not learn there, so it settles 0.74 m short of where its hold
began (`tests/tracks.rs` bounds both). What pushes it moves it. The quaternion controller holds
level, which holds no place: from 3 m/s it coasts 7.8 m, slowed by the air alone, but neither rises
nor falls.

**What the holds take on trust**, recorded with the second review's numbers, flown again here alike,
and not mended:
- The quaternion controller's hold takes its weight on trust: it asks for m·(g + k·v_down) of the
  mass it is told. A vehicle 0.2 kg heavier than its settings sinks at ΔW/(m·k) = 0.56 m/s for
  ever, and one 0.2 kg lighter climbs as fast. "Neither rising nor falling" is so when the mass is
  right. The cascade's down velocity loop learns the difference, slowly: 0.2 kg heavier, it sinks
  3.1 m in 30 s, and is sinking still at 7 cm/s.
- Both holds trust the estimate's velocity: one that reads 0.5 m/s wrong drifts the cascade's hold
  at 0.5 m/s for ever, and the quaternion controller's if it is wrong up or down. In a steady wind
  of 5 m/s the quaternion hold goes downwind at 5 m/s, as it has no loop across; the cascade's
  leans into it, and in 30 s ends 23 m downwind and 2.5 m higher (the review flew it for longer:
  26.5 m and 6.3 m).
- The cascade's hold is hard on a noisy velocity, the first use of ROScopter's derivative on the
  measured velocity: with white noise of 0.1 m/s at 400 Hz its thrust has a deviation of 7.0 N, is
  at its most 13% of the time, and the vehicle sinks 2.2 m in 30 s, as the loop's limits clip the
  noise unevenly. The quaternion hold's thrust has a deviation of 0.35 N, and it does not sink.

**What a third review found**, the manager's own, on 25 November 2026: the whole stack as plain
structs in the second review's loop, hovering where its estimate says, told to land, and one of
the path manager and the follower paused (for 0.3 to 100 s), stopped or made again at a random
moment of the landing, or nothing; the estimate reading the height off by a constant, up to a
little past what the landing's depth allows for; at the default heights and at those of a vehicle
that flies on a receiver's altitude; on both tracks. Of 6000 such landings:
- **None was let go in the air.** 5132 ended on the ground with the rotors stopped. Of the 868
  that did not, 502 had a node stopped for good, and 366 an estimate that read lower than the
  landing's depth allows for (both below, "What cannot be mended here"); none was anything else.
- **564 touched down faster than 1 m/s, 3.8 m/s at the most**, each a follower coming down to a
  target far below it as fast as its window let it: a landing that had ended while it was paused,
  or a path that had run on while its manager was. With the window at half a metre, 14 do, 1.04 m/s
  at the most (above, "The window and the floor").
- **The ground is judged by the weight the follower is told, to 5%, and that is not mended.** A
  vehicle lighter than its follower's `mass` hovers on less thrust than the follower takes for its
  weight, and one 6% lighter or more on less than `grounded_lift`: hovering still, it looks like a
  vehicle the ground carries, and it is let go as soon as it is told it has landed. With nothing
  failed that is only where the path manager says `LANDED` of a vehicle still coming down, its
  estimate reading low by nearly the landing's depth or more: let go from 0.37 m at the highest,
  of 3000 landings of vehicles 6, 10 and 15% light. With the follower paused across `LANDED` it is
  from where it hovers: 4.45 m at the highest. A vehicle 10 or 20% heavier is never let go in the
  air, and is more often left on the ground with its rotors turning. The quadcopter stack gives
  its follower the mass of its body's model, so there it is right; for a vehicle whose mass or
  thrust is known less well, a lower `grounded_lift` allows for that much (0.85 for 15%), and
  needs the landing's depth deeper by a quarter of a metre for each tenth of a g. What would mend
  it is a follower that learns in flight what thrust holds its vehicle up.

**What cannot be mended here,** as it is:
- A controller that stops drops the vehicle: nothing stands between it and the rotors.
- A path manager that dies in the last half metre or the settle second leaves the vehicle on or
  just over the ground with its rotors turning, for good: nothing below it can tell the ground from
  the air.
- A follower that dies in the last half metre or the settle second leaves the rotors turning for
  good: the path manager then says `LANDED` to nobody, and the controller holds.
- A vehicle that hovers with a dead or paused follower is declared landed, at any height: nothing a
  path manager hears tells hovering from standing. Its follower, when it hears it, brings it down to
  the landing's depth under the estimated ground before it lets go; an estimate that reads the
  vehicle lower than that depth leaves it hovering where the follower brought it, for good.
- Two failures at once, a follower paused through `LANDED` and the manager's program stopped before
  the follower takes what it said: the follower never hears it, and holds the last place it knew,
  at rest. Paused just before `LANDED`, that is under the ground, and it presses the vehicle onto it
  with 26.5 N for good; paused 0.6 m or 1 m up in the landing, it lifts the vehicle back there and
  hovers.
- A goodbye can still be lost one way: triq lets go of an output, and of whatever of it an input
  had not yet taken, within a quarter second of the node behind it being removed or its program
  stopping. A manager whose program is stopped within that quarter second of landing, before the
  follower has taken any of what it said, leaves the follower holding its last reference, on the
  ground, with its rotors turning, for good. Each node otherwise takes only the newest of what
  waits for it, which skips a goodbye only for something newer, a new takeoff, which supersedes
  it; and a full input drops the oldest, never the newest.
- The velocity commander and the signal generator never say goodbye (above).
- A path manager made again with `fly` in its settings, its planner sending a mission, flies it
  from its first waypoint, in the air or from the ground.
- A stray `Trajectory::default()`, with the path manager gone, is followed to the origin's ground:
  a follower holds it at rest there, pressing the vehicle onto the ground with 32 N, for good, as
  it does not say the vehicle has landed.
- A step back of more than a quarter second in the estimates' time stops the rotors: every node
  passes over the estimates of the time already flown, sending nothing, and the body stops its
  rotors a quarter second after its last wrench. Half a second back, a hover 3 m up drops 1.5 m;
  0.9 s back, it hits the ground at 6.4 m/s. Up to a quarter second, nothing changes.

**Resuming makes the vehicle lunge.** The path manager's timetable runs on while it, or its
follower, is paused, and when it is resumed the vehicle chases its reference: the review measured up
to 7.6 m/s after a leg and 9.5 m/s after a climb, past the tilt limit (27.8° against 25°), with a
step of up to 13 N of thrust. That is the path manager's to decide, how a reference that has run
away is taken up again, and is not mended here.

**How long after `LANDED` the last wrench is sent.** A follower that has seen the ground carry the
vehicle for a settle second, as it has in an ordinary landing, answers the estimate it takes the
landed trajectory with by a command that is not valid, and the controller lets go when it has
that: the last wrench answers the estimate before `LANDED`, or `LANDED`'s own or the next if the
follower or the controller runs before the node ahead of it. At 400 Hz that is 2.5 ms either way;
it was a second, the follower's half second and then the cascade's (`tests/offer_chain.rs`). A
follower that has not yet seen the ground for a second lets go once it has.

**A step back of less than a second.** The nodes here took any step back in the estimates' time for
a world that started again, and let go of what they were told; the path manager passes over a step
back of less than a second and waits. The second review found that, together, a step back of half a
second in a hover stopped the rotors for a quarter second at 3 m. Now they do as the path manager
does (`tests/following.rs`, `tests/offer.rs`), and another world is told by the step back itself,
not by what was told being younger than the new clock.
