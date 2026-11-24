# triq-algorithm-estimators

Estimators of how a vehicle moves, as [triq](https://github.com/Derekbenj/triq) nodes. So far there
is one: ROScopter's continuous-discrete extended Kalman filter for a multirotor, as flightstack
ported it, with what this port found besides put right.

```sh
cargo run --release -p triq-algorithm-estimators    # runtime "estimators": offers `estimator_roscopter` nodes
cargo test -p triq-algorithm-estimators
```

## `estimator_roscopter`

```
imu:          Input<Imu>              what it predicts with
gnss:         Input<Gnss>             north and east from the origin, velocity north, east and down
barometer:    Input<Barometer>        changes of height, from where it started
magnetometer: Input<Magnetometer>     heading
estimate:     Output<Motion>          for each IMU reading, with its time, once it has found itself
status:       Output<EstimatorStatus> for each IMU reading, from the first
```

The estimate is a `Motion`, the message a body sends as its truth, so a controller hears either:
position from the world's origin, velocity along the world's axes, attitude as an x, y, z, w
quaternion of roll, pitch and yaw, rates the gyroscope's less the bias it has found, specific force
the accelerometer's reading, time the IMU reading's. The status has the gyroscope's bias, the
origin, the variance of each of the twelve states, how many readings of each sensor it has refused,
and whether it has found itself: until it has, `located` is false, the bias zero and every variance
infinite.

What whoever runs it should hear of is the node's error, the last of a run: an IMU reading refused,
a start again and why, a fix or a heading taken for the truth, or why it cannot find itself yet.

### Time and order

It runs on the IMU. When an IMU reading has come, it hears every IMU reading waiting, then takes
every reading of the other sensors, and steps through the IMU readings in order. A reading of
another sensor is held until the IMU reading that reaches its time, and then put in at its own time:
the filter predicts to it, corrects, and goes on to the IMU reading's time. At one time the
magnetometer goes first, then the barometer, then the fix, as ROScopter has them.

An IMU reading is taken for the mean of what the IMU felt over the interval before it, the IMU's
usual interval: the shortest it has had. A sensor that filters what changes faster than it reads
gives that. So does triq's rapier world for its own step, whose specific force is the step's change
of velocity (`physics/rapier/src/world.rs:243`), when the IMU reads at the world's rate; read more
slowly, it gives the mean of the world's last step. Each step of the state is Heun's, second order
in the step for a reading that is its interval's mean; see The step, below.

- **A gap**, more than the usual interval since the last IMU reading, is crossed with the last
  reading held over it, as if the lost readings had all been it, in steps no longer than the usual
  interval: the covariance grows over a gap as over any prediction. Readings of the other sensors
  that came within it are put in at their times on the way.
- **A gap longer than `longest_gap`**, 1 s, starts the estimator again, and says so. What it
  refused stays counted, and what it holds stays held: a reading from before the start again is
  older than the time it has reached, and refused.
- **Time that goes back** is another world: the estimator starts again as a new one, with nothing
  counted and nothing held.
- **A reading of the same time as the last of its kind** is passed over. A fix whose `fix` is not
  `fixes::FULL` is passed over, as ROScopter passes it over.

### What it refuses

It refuses, and counts in the status:

- a reading that is not a number, and a pressure of 0 Pa or less;
- a reading older than the time the filter has reached, which it cannot put in where it belongs.
  One that comes after the IMU reading of its time is still put in at its time, with the next; one
  that comes after the IMU reading after that is refused, so a receiver whose fixes come an IMU
  interval late has them all refused. That is for an estimator with a history;
- a reading held more than 0.1 s ahead of the newest IMU reading heard. The sensors read a body at
  the same times and send at once, so the IMU readings up to a reading come with it; one further
  ahead of every IMU reading heard is left over from a world that started again;
- a fix that is no place from the origin, or above the standard air while it starts; a field with
  nothing level, which gives no heading;
- a reading further from what the filter expects than `gate` standard deviations of its
  innovation, √(νᵀS⁻¹ν);
- a correction that would leave the state not a number, its pitch past 80°, or its covariance not
  positive definite.

A refused reading changes nothing: the filter is predicted to its time on a copy, which is kept
only with the correction. An IMU reading that is not a number is refused and reported as the node's
error, since `EstimatorStatus` has no count of them.

**The way back.** When every fix has been refused for `lost_after`, 5 s (PX4 takes a fix for its
position after 5 s to 7 s), the filter is the one that is wrong, not the receiver: it takes the
newest fix for where it is and how it moves. North, east and the velocity become the fix's, with the
variances a start gives them, and what the filter held of how they go with the rest is let go
(`take_fix`). When every field has been refused for as long, it takes the compass's heading for its
yaw in the same way (`take_heading`). The note says which. At rest, a receiver that steps 10 m has
its fixes refused from 3 s to 7.9 s, fifty of them, and the fix of 8 s taken; from then on the
fixes agree with it. A declination changed by 0.3 rad has every field refused for 5 s and then the
compass's heading taken. Pressures have no way back: their anchor is the start's.

### Finding itself

It sends a status for every IMU reading from the first, and an estimate once it has found itself:
when it has `pressure_readings` pressures, two fixes, the newest since the last IMU reading, and an
IMU reading and a field between them. The vehicle may be moving, turning or climbing.

- **The attitude** turns two pairs of vectors, each known in the body's axes and in the world's:
  the specific force, the accelerometer's mean since the first fix in the body and the fixes'
  change of velocity over the same time, less gravity, in the world; and the magnetic field, the
  magnetometer's mean and the earth's at the origin on `date`, turned to the declination. TRIAD
  (Black, 1964) matches the specific force exactly and takes the turn about it from the field. That
  is the attitude at the middle of that time, as the means are; it is carried to the start's time
  by the gyroscope's mean. For a vehicle that is still, that is the tilt that turns gravity into
  what the accelerometer reads, with the compass's heading; a vehicle that accelerates does not tilt
  it, as it would tilt an attitude taken from the accelerometer alone.
- **North and east** are the newest fix's, carried to the start's time by its velocity; **the
  velocity** is the fix's, turned into the body's axes.
- **Down** is the origin's altitude less the fixes' mean altitude, carried by their mean climb to
  the pressures' mean time; there the barometer's mean pressure is anchored, with the standard air's
  slope at that height. Down is then carried on to the start's time.
- **The gyroscope's bias** is zero: its mean reading is its bias only if the vehicle is not turning.

Its covariance is that of the start's errors, J·E·Jᵀ: E has each thing the start was made from with
its own deviation, `gnss_position_noise` for north and east, `gnss_altitude_noise` over √n for the
fixes' mean altitude (and their mean climb carried, besides), `gnss_velocity_noise` for the fix's
velocity, `tilt_deviation` for roll and pitch, `heading_deviation` for the heading's own error and
`bias_deviation` for the bias; J is how the start follows each. So the yaw's error goes with the
tilt's as the compass's slope in the tilt says, the body's velocity's with the attitude's as turning
the fix's velocity says, and the attitude's with the bias's, since the gyroscope carried it.

**A start in a hard turn.** The mean of a vector that turns at r for T is the middle one's, short by
(rT)²/24 across the turn, and so is the attitude TRIAD gives. Banked 27° at 10 m/s turning at
0.5 rad/s, read exactly, it starts within 0.25/24 = 0.010 rad of the truth and a millimetre of where
the fixes put it, refuses no fix, and the corrections have the attitude within 0.1 mrad from 9 s
on. A vehicle whose acceleration changes over the second the means span leans from them: by about
1° for 2 m/s², which is what the default `tilt_deviation` of 0.02 rad allows.

### The heading's gain

The heading is the compass's: the field read in the body, levelled with the filter's own roll and
pitch, less the declination. Linearised about the state, with e the state's error and n the field's,
the heading less the state's yaw is J·e + G_b·n, J one in yaw and minus the compass's slope in roll
and pitch: an error in the filter's tilt moves the heading, by up to tan(dip) of it, 2.2 at the
default origin. The innovation's covariance S = J·P·Jᵀ + R has the whole J in it, so the gate and
the gain know how far the tilt's uncertainty moves the compass.

The correction moves the yaw and the gyroscope's bias about down, and nothing else. Write the
correction's gain as K = [K_s; 0], s the states it corrects and c the rest, and P_s for the rows of
P for s. Joseph's form, P⁺ = (I − K·J)·P·(I − K·J)ᵀ + K·R·Kᵀ, is the covariance of the error after
K·ν for any gain, so the covariance stays what the errors are whatever K is. Its part for s is
P_ss − K_s·J·P_sᵀ − P_s·Jᵀ·K_sᵀ + K_s·S·K_sᵀ, whose trace is least at K_s = P_s·Jᵀ·S⁻¹: the rows
of the whole gain for s. So, given that c is not corrected, these rows are the best gain for s, and
they count c's uncertainty, in S, and c's covariance with s, in P_s. c are consider states, as in
the Schmidt filter, and as ROScopter's own `partial_measurement_update` allows for chosen states
(`ekf.cpp:106-140`, after Brink, 2017).

Why the tilt is among c: the heading is one number, the yaw and 2.2 times the tilt about the field's
level direction together, and it reads the tilt only through the filter's own levelling of it. With
fixes holding the tilt through gravity, the whole gain puts little on the tilt and does little harm.
Without them nothing else reads the tilt; fifty headings a second each move it, the levelling they
are read with moves with it, and the tilt and its covariance run away. At rest, fixes stopping at
10 s, the mean NEES of sixteen runs 5, 20 and 30 s on was 15, 35 and 105 with the whole gain, and
358 ten seconds later; with the gain kept to yaw and the bias about down it is 13.9, 12.5 and 12.3,
in the band a consistent filter's is in (see The step).

Why the bias about down is among s: near level the yaw turns with the gyroscope about down, so its
bias is what drifts the yaw between headings, and only the headings can find it. The biases about
front and right turn roll and pitch; correcting them from the heading would ask the compass for the
tilt again. Kept to the yaw alone, the bias it starts with and one that comes later are not found;
given all three biases, the outage and the noisy flights are no longer consistent.

### Down and the barometer

Pressures say how far the vehicle is from where the barometer was calibrated, as the standard air's
slope at that height has it. The anchor's own down is the start's, off by the fixes' mean altitude's
error, and its pressure is the mean of `pressure_readings` noisy ones, off by σ/√N, which is
σ/(√N·|slope|) of height: 10 Pa/√100 = 1 Pa, 0.09 m at the default origin. No state carries that
error, so after a pressure down's variance is held at no less than the anchor's own: the start's
down variance and (σ/(√N·|slope|))² together. It is a floor, where a state for the anchor's error
would carry it fully, and would know that pressures tell changes of height as well as they do; that
state is the second estimator's.

From a start at rest with every sensor noisy, the mean over sixteen runs of down's error squared
over its variance, at 5, 20, 30, 60 and 120 s, is 1.4, 1.9, 1.4, 1.2 and 1.6 with the consistency
tests' settings, whose fixes' altitudes are off by 0.5 m, and 1.6, 1.9, 1.2, 1.3 and 1.7 with the
defaults, whose are off by 3 cm. A consistent filter's mean of sixteen is between 0.22 and 2.58 but
one time in a thousand. With the defaults down's deviation is mostly the anchor's pressure, 0.09 m,
which does not average away. Before the floor, when down started at a deviation of 1 cm, it was 20
at 120 s with the defaults.

### The step

The state takes a step of Heun's method, x + (f(x, u) + f(x + f(x, u)·dt, u))·dt/2, where Euler's
x + f(x, u)·dt is ROScopter's. For a reading that is its interval's mean, Heun's is right to the
second order: halving dt quarters what a step leaves out, where Euler's halves it. Read exactly in a
flight that accelerates every way and turns about every axis at up to 0.3 rad/s, from 5 s on:

| IMU | level position | velocity | attitude |
| --- | --- | --- | --- |
| 100 Hz | 1.0e-4 m | 9.7e-6 m/s | 5.6e-6 rad |
| 200 Hz | 2.5e-5 m | 2.5e-6 m/s | 1.5e-6 rad |
| 400 Hz | 6.4e-6 m | 6.5e-7 m/s | 3.7e-7 rad |

With Euler's step the level position's was 8.1, 4.1 and 2.1 mm. Down is off by the barometer's
straight line, 1.5 mm in this flight, at any rate. With every sensor noisy, the mean NEES of sixteen
runs at 5, 10, 20 and 30 s into that flight is 11.1 to 13.9 at 100 Hz, 9.2 to 12.6 at 200 Hz and
12.5 to 14.1 at 400 Hz, and at rest 12.6 to 15.0. A consistent filter's mean of sixteen is between
8.37 and 16.44 but one time in a thousand at any one time. With Euler's step it was 25 to 47 at
100 Hz and 17 to 22 at 200 Hz. The trials' settings are the defaults with no process noise, since
the truth has none, and with the starting deviations what a still start finds.

The covariance is carried by the linearised motion's transition to second order,
Ad = I + A·dt + A²·dt²/2, with A at the state the step starts from, and gains (Q + G·N·Gᵀ)·dt, for Q
the states' densities and N the IMU's.

### Settings

Anything left out keeps its default, and a name that is no setting is refused. New settings take
effect from the next reading; a new origin starts the estimator again. Every noise is a standard
deviation in the unit of what it is the noise of, but for the IMU's and the process's, which are
densities. The defaults are ROScopter's `params/estimator.yaml`, converted where its units are not
these. ROScopter predicts by its timer, 390 Hz in `estimator.yaml`, and adds its process noise
scaled by dt²; each is converted to a density that gives the same covariance step at 400 Hz.

| Setting | Default | From |
| --- | --- | --- |
| `origin` | 40.2463724°, −111.6474138°, 1387 m | `earth::Origin`'s: the GNSS sensor's must be the same |
| `date` | 2025.0 | WMM2025's epoch, the magnetometer's default; checked even with a `declination` |
| `declination` | `null`: the field's at the origin on `date` | ROScopter's `declination: -1000000.` (use the model) |
| `pressure_readings` | 100 | `baro_calibration_count` |
| `gate` | 10 standard deviations | chosen; see below |
| `longest_gap` | 1 s | chosen: what a held reading misses of a steady vehicle is little in a second, and past it a fix would have come and gone |
| `lost_after` | 5 s | PX4's 5 s to 7 s |
| `accelerometer_noise` | 0.0122625 m/s² per √Hz | `accel_process_noise` 0.24525 m/s² a reading at 400 Hz, × √(1/400 s) |
| `gyroscope_noise` | 1.1345e-4 rad/s per √Hz | `gyro_process_noise` 0.13 °/s a reading, in rad/s, × √(1/400 s) |
| `process_noise` | 4.743e-5, 4.743e-5, 1.581e-3 m/√s; 1.581e-3 m/s/√s ×3; 5e-4 rad/√s ×3; 5e-8 rad/s/√s ×3 | `pos` twice, `alt`, `vel_horizontal` twice, `vel_vertical`, `roll`, `pitch`, `yaw` and `bias_process_noise` three times, each √(variance × 1/400 s) |
| `gnss_position_noise` | 0.01 m | `sigma_n_gps`, `sigma_e_gps` |
| `gnss_altitude_noise` | 0.03 m | `sigma_h_gps`; only the start uses it |
| `gnss_velocity_noise` | 0.007, 0.007, 0.01 m/s | `sigma_vn_gps`, `sigma_ve_gps`, `sigma_vd_gps` |
| `barometer_noise` | 10 Pa | `sigma_static_press` |
| `magnetometer_noise` | 2.025e-7 T on each axis | `sigma_mag` 0.004, a fraction of the field: the C++ divides the reading by its length first (`ecd.cpp:170`, `:345`), and the field at the default origin on the default date is 50.624 µT |
| `heading_noise` | 0.0035 rad | `sigma_tilt_mag`: the heading's noise besides the field's |
| `tilt_deviation` | 0.02 rad | chosen: what a second's means lean from a vehicle whose acceleration changes by 2 m/s² |
| `heading_deviation` | 1 rad | `psi_initial_cov` 1, square-rooted |
| `bias_deviation` | 0.01 rad/s | `bias_x_initial_cov` 1e-4, square-rooted |

Every number must be finite: the starting deviations, the receiver's noises, the gate and the times
more than 0; the other noises 0 or more; `pressure_readings` 1 or more; a declination from −π to π;
and `date` within the field model's years, even with a declination given. Settings that are not
are refused by name.

The noise of a reading of the IMU at f hertz is its density times √f; the process noise adds its
square times the seconds the step takes. So what a second adds to the covariance is the same at any
IMU rate, where ROScopter's, scaled by dt², halves when the rate doubles.

**The gate.** A filter whose covariance is right refuses a good reading at 10 standard deviations
with a chance of 1.5e-23 for one number and 5.3e-20 for a fix's five. At 5, as PX4 gates its fixes,
those are 5.7e-7 and 1.4e-4; but a filter whose noise settings are half what the sensors' are sees
every innovation twice as large, and at 5 refuses 28% of good fixes, at 10 one in 7 000. So 10
refuses what no noise explains, a fix 500 m away, a barometer that jumps a hundred metres, and
leaves the rest to the filter. ROScopter accepts every finite reading, and clamps how far one
pressure may move the height (`baro_measurement_gate`, 1.35 m a reading).

## Limits

- **Euler angles.** The state keeps roll, pitch and yaw, as ROScopter's does, and their rates grow
  as 1/cos(pitch). The filter works to 80° of pitch, where they are 5.8 times the body's rates. A
  prediction or correction that would take the pitch past 80° is not made: a correction is refused;
  a prediction cannot be, and the estimator starts again and says why. Standing pitched past 80°,
  it cannot find itself, and says why. A filter that keeps a quaternion would have no such place.
- **Down's anchor is a floor, not a state.** See Down and the barometer: from a start whose fixes'
  altitudes are good to 3 cm, the anchor's own 0.09 m stays in down for good, and the filter's
  variance for down never falls below the anchor's, but neither does it know that the error is the
  same from one pressure to the next.
- **The barometer's model is a straight line**, the standard air's slope where it was calibrated: it
  is off by 0.0099% of the slope a metre, 0.5 m at 100 m above or below and 4.5 m at 300 m. The
  weather is besides: 5 hPa off the standard makes every change of height 0.49% too large.
- **The gate can lock out for `lost_after`.** A filter more than `gate` standard deviations wrong by
  its own covariance refuses the readings that would put it right, until the way back takes them;
  until then `rejected_*` climbs at the sensor's rate. Pressures have no way back.
- **The heading does not correct the tilt.** It is a consider state for the compass (see The
  heading's gain): without fixes the tilt is held by the IMU and the start alone, and its variance
  grows as its error does. The outage is consistent: a mean NEES of 13.9, 12.5 and 12.3 five,
  twenty and thirty seconds on.
- **The step needs a reading that is its interval's mean.** An IMU that reads the instant at its
  end, or the mean of a shorter time, as an IMU read more slowly than the world steps does, gives a
  first-order error again, of the order of what the motion changes over half an interval. In the
  flight above, read at the instant, the exact flight's velocity is off by 1.3e-3, 6.7e-4 and
  3.4e-4 m/s at 100, 200 and 400 Hz, and the mean NEES is 14 to 37, 11 to 17 and 13 to 14: such an
  IMU is consistent at 400 Hz and not below. With readings that are their intervals' means it is
  consistent at 100, 200 and 400 Hz, and has not been tried below 100 Hz.
- **A late receiver is refused.** A fix whose time is before the last IMU reading stepped to is
  refused, so a receiver whose fixes come one IMU interval after their time has them all refused.
- **The default noise is cautious in a world with nothing but sensor noise.** The process noise
  stands for motion the model does not have; in a simulation without it, with the defaults, the
  mean NEES at rest falls from 11.3 at 5 s to 7.5 at 60 s and 8.1 at 120 s, of 12. The consistency
  tests set it to zero.
- **No accelerometer bias.** Twelve states have none; a constant one is taken for tilt.
- **The IMU is at the body's origin, along its axes**, and the receiver's antenna there too. The
  estimate is of whatever the IMU rides.

## Files

```
src/lib.rs               offer(), the kind's name
src/model.rs             the state, how it moves with an IMU reading, its Jacobians
src/measurements.rs      what a fix, a barometer and a compass should read, their Jacobians
src/filter.rs            the prediction and the correction: Filter, ProcessNoise, Refusal
src/corrections.rs       each sensor's correction, from its message, and taking a fix or a heading for the truth
src/readings.rs          the readings held, and the counts of those refused
src/starting.rs          what a start gathers, and the filter and barometer's anchor it starts from
src/roscopter.rs         Roscopter and RoscopterSettings: time and order
src/roscopter/node.rs    the node: ports, and reading the inputs in order
src/bin/                 the program that offers the kind
tests/model.rs           the motion against rigid-body kinematics, and its Jacobians against finite differences
tests/measurements.rs    each sensor's expectation against its geometry, and its Jacobian against finite differences
tests/filter.rs          a correction and a prediction by hand, refusals, and the covariance at 200 and 400 Hz
tests/corrections.rs     a heading's and a fix's correction by hand
tests/roscopter/         the estimator flown by a source of readings: starting, estimating, timing, refusing
tests/offer.rs           the node over triq: a status from the first reading, a backlog, refusals
```

## What was checked and changed

The sources are flightstack's `crates/estimation/src/{model,filter,measurements,fusion,pressure}.rs`
(below by those names) and ROScopter's
`roscopter/src/ekf/{estimator_continuous_discrete,estimator_ekf,estimator_ros}.cpp` (below
`ecd.cpp`, `ekf.cpp`, `ros.cpp`). Each change below has a test that fails without it; what is
left out of the references is listed at the end.

**The motion** (`model.rs:67-83`, `ecd.cpp:225-249`). Derived here: ṗ = R·v; the velocity is along
axes that turn with the body, so the world sees R·(v̇ + ω × v) = g + R·f, and v̇ = Rᵀg + f + v × ω;
Θ̇ = S(Θ)·ω with S the inverse of the map from angle rates to body rates; the bias is constant. Both
references agree. The C++ fills nine of the twelve derivatives (`ecd.cpp:246`), as flightstack
found; here the bias's are zero. A test checks that the rates S gives turn R as Ṙ = R·[ω]×.

**The Jacobians** (`model.rs:85-133`, `ecd.cpp:251-302`, `:544-613`) are written as the tables in
`model.rs`, with ∂R/∂Θ as each elementary turn differentiated in its own angle, and checked against
central differences at 500 random states. The C++'s `skew_matrix` (`ecd.cpp:24`) has `vec(1)` where
the last row needs `vec(0)`; here nalgebra's cross matrix. The C++'s input Jacobian is the negative
of the derivative (`ecd.cpp:296-299`); here it is the derivative. G·N·Gᵀ is the same either way.

**The step** (`ekf.cpp:72-74`). Both references take an Euler step, and the step's Jacobian at the
state after it. Here the state takes Heun's step (see The step), and the transition's A is taken at
the state the step starts from, as the transition of a step from there is; a test of one step
turning, where the two differ by the turn's 0.05 rad, tells them apart. A second test checks the
transition's A²·dt²/2: a pitch error moves north by g·θ·dt²/2 in one step, and nothing else does.

**The process noise** (`ekf.cpp:83`) is (Q + G·Qu·Gᵀ)·dt², so the filter is a different filter at
every IMU rate. Here each state's noise is a density, which integrated over a step adds Q·dt, and
the IMU's is a density N, whose reading held over a step has the variance N/dt and adds G·N·Gᵀ·dt.
The defaults convert ROScopter's so that one step at 400 Hz is ROScopter's step, which a test
checks; another checks that the covariance a second on is the same at 200 and 400 Hz, and another
that the estimator's, half a minute on, is. The C++'s vertical velocity noise reads the horizontal
setting (`ecd.cpp:783`); here every state has its own, as a test of twelve different noises checks.
With `estimator.yaml` the two are equal, so the defaults are the same either way.

**The correction** (`ekf.cpp:18-40`) agrees: with e the state's error and v the reading's, the
error after K·(z − h) is (I − K·H)·e − K·v, whose covariance is Joseph's
(I − K·H)·P·(I − K·H)ᵀ + K·R·Kᵀ for any gain. It is a sum of positive semidefinite terms, so
rounding cannot make it negative, where (I − K·H)·P takes a small variance as the difference of two
large ones; a test of a reading 10¹⁸ times more precise than the state shows it. The gain solves
S·Kᵀ = H·P with S's Cholesky factor, as flightstack does; the C++ inverts S.

**The magnetometer** (`measurements.rs:83-201`, `ecd.cpp:154-187`, `:307-400`). The heading is the
compass's, levelled with the state's own roll and pitch, so its error depends on theirs. The C++
puts that dependence into the noise, G_tilt·P·G_tiltᵀ − 2·G_tilt·P·Cᵀ, and uses C, one in yaw, for
the gain; flightstack found that this noise can be negative. Here, as flightstack corrected it, the
heading less the yaw is linearised as J·e + G_b·n, J one in yaw and minus the compass's slope in
roll and pitch, and the noise is the field's alone: for the same noise σ on each axis, σ/B_level,
whatever the tilt, since levelling is a turn, and the heading's own besides. Its Jacobian is checked
against central differences of yaw − compass(field, roll, pitch). The gain is kept to the yaw and
the bias about down (see The heading's gain). The C++ also normalises and levels the reading before
its helpers, which take the raw field (`ecd.cpp:163-177`). The innovation is taken the short way
round, as the C++'s `wrap_within_180` takes it.

**The barometer** (`fusion.rs:168-195`, `pressure.rs`, `ecd.cpp:404-430`, `ros.cpp:223-240,
288-311`). Both take pressure as height from where it was calibrated. flightstack's slope is
−1.225·g, the sea-level standard density, which at the default origin's 1387 m, where the standard
air's is 1.070 kg/m³, is 14.5% too steep. The C++ works the density out at the first fix's altitude,
1.225·(p/p₀)^0.8097, the standard air's (ρ/ρ₀ = (p/p₀)^(1 − 1/5.2559)), but a `rho` setting
overrides it (`ros.cpp:236-239`), and `estimator.yaml` sets `rho: 1.225`: with its own parameters
the C++ is as steep as flightstack. Here the slope is the standard air's own, `Air::pressure_slope`,
at the anchor's height: a test of a 40 m climb from 300 m above the origin, with the weather 5 hPa
off and a 300 Pa bias, fails with the origin's. Down is anchored from the origin's altitude, not at
zero for the first fix.

**A fix's place** (`ros.cpp:254-256`, `fusion.rs:203-205`). Both put north and east on a sphere from
the first fix: the C++'s of 6 378 145 m (`estimator_ros.hpp:29`), flightstack's of 6 378 137 m. At
the default origin the WGS84 meridian's radius is 0.23% shorter and the parallel's 0.16% longer:
2.3 m and 1.6 m a kilometre. Here a fix's north and east are `Origin::position`'s, the map the GNSS
sensor makes its fixes with, so the two agree exactly. The C++ checks only a fix's latitude for a
number (`ros.cpp:219`); here every number of every reading is checked.

**Starting** (`ecd.cpp:63-72`, `ros.cpp:223-240`): the C++ starts level, still, at zero bias, at the
first fix, with the heading of the untilted field. Here, as above, the attitude is TRIAD's from the
specific force and the field, the velocity and position are the fixes', and the covariance is what
those errors make of the start.

**What it sends.** The C++ low-passes the gyroscope at 20 Hz for its rates (`ecd.cpp:78-80`); here
the rates are the reading less the bias. The C++ resets a state that is not a number to the last
fix and clamps north and east to ±10 km (`ecd.cpp:672-740`); here a step that would make one is not
taken. The C++ predicts by its timer's period whatever the readings' times; here by their times. It
wraps pitch as it wraps roll and yaw (`ecd.cpp:149-151`); here pitch is held short of 80° instead.
The C++ declares `max_estimated_theta` (`ecd.cpp:898`, 80° in `estimator.yaml`) and never reads it;
here 80° is the limit.

**Outliers.** Neither reference refuses a finite reading for being improbable; here the gate does,
as above.

### Noted and left as the reference has them

- The state's velocity is along the body, and its angles are Euler's: ROScopter's.
- A fix's altitude is used only while it starts; ROScopter's five-number fix has no height.
- The magnetometer, barometer and fix of one time go in that order, as a test of a twin put in with
  `corrections` checks.

### Left out

- The C++'s check of its barometer's calibration: if any of its pressures is more than twice the
  interquartile range beyond a quartile, it calibrates again (`ros.cpp:328-349`, with the quartiles
  at fixed places that assume 100 pressures). Here a calibration's outliers are averaged in.
- Its clamp on how far one pressure may move the height (`baro_measurement_gate`); the gate does
  that work here.
