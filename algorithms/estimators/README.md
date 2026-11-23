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
status:       Output<EstimatorStatus> with each estimate
```

The estimate is a `Motion`, the message a body sends as its truth, so a controller hears either:
position from the world's origin, velocity along the world's axes, attitude as an x, y, z, w
quaternion of roll, pitch and yaw, rates the gyroscope's less the bias it has found, specific force
the accelerometer's reading, time the IMU reading's. The status has the gyroscope's bias, the
origin, the variance of each of the twelve states and how many readings of each sensor it has
refused.

It runs on the IMU. When an IMU reading has come, it takes every IMU reading waiting, then every
reading of the other sensors, and steps through the IMU readings in order. A reading of another
sensor is held until the IMU reading that reaches its time, and then put in at its own time: the
filter predicts to it with that IMU reading, corrects, and goes on to the IMU reading's time. At
one time the magnetometer goes first, then the barometer, then the fix, as ROScopter has them. An
IMU reading is held over the interval before it, which is how a physics engine that steps by
semi-implicit Euler moves a body between two of its readings.

`dt` is the difference of two IMU readings' times. The first IMU reading, one more than 0.1 s after
the last (readings were lost), and one before the last (the world started again), start the
estimator again: it forgets what it knew and finds itself again from the readings of that time on.
A reading of the same time as the last of its kind is passed over. A fix whose `fix` is not
`fixes::FULL` is passed over, as ROScopter passes it over.

It refuses, and counts in the status:

- a reading that is not a number, and a pressure of 0 Pa or less;
- a reading older than the time the filter has reached. This estimator cannot put it in where it
  belongs, and does not put it in late: a receiver with a latency is for `estimator_ekf`, which
  keeps a history;
- a reading held more than 0.1 s ahead of the IMU reading it waits behind. The sensors read a body
  at the same times and send at once, so one that far ahead is left over from a world that started
  again. A program that sends readings of 0.1 s of time in one burst, the IMU's last, can have this
  refuse readings whose IMU readings were still on their way;
- a fix that is no place from the origin, or above the standard air while it starts; a field with
  nothing level, which gives no heading;
- a reading further from what the filter expects than `gate` standard deviations of its
  innovation, √(νᵀS⁻¹ν);
- a correction that would leave the state not a number, its pitch past 80°, or its covariance not
  positive definite.

A refused reading changes nothing: the filter is predicted to its time on a copy, which is kept
only with the correction. An IMU reading that is not a number is refused and reported as the
node's error, since `EstimatorStatus` has no count of them.

### Finding itself

It sends nothing, estimate or status, until it has found itself: an IMU reading, a full fix, a
magnetometer reading and `pressure_readings` pressures since it started. Until then it averages
every reading it takes, and assumes the vehicle is still:

- roll and pitch are those that turn gravity into the mean specific force, so a vehicle standing on
  a slope starts with the slope's tilt. ROScopter starts level;
- the gyroscope's bias is its mean reading. ROScopter starts it at zero;
- the yaw is the compass's from the mean field, levelled with that roll and pitch, less the
  declination. ROScopter does not level it;
- the velocity is zero; north and east are the newest fix's, from the origin;
- down is the origin's altitude less the fixes' mean altitude, and the barometer's mean pressure is
  anchored there.

Its first covariance is `starting_deviation`, squared, on the diagonal.

A vehicle that moves while it starts starts wrong: its tilt off by the angle of its acceleration
to gravity, its bias by its mean turning, its velocity by its own. The fixes' velocity and the
magnetometer correct those as their deviations allow, and the gate refuses what is too far out
for them (see Limits). This matters when a gap or a pitch past 80° starts it again in flight.

### Settings

Anything left out keeps its default, and a name that is no setting is refused. New settings take
effect from the next reading; a new origin starts the estimator again. Every noise is a standard
deviation in the unit of what it is the noise of. The defaults are ROScopter's
`params/estimator.yaml`, which predicts at 400 Hz and adds its process noise scaled by dt²: each is
converted to a density that gives the same covariance step at 400 Hz.

| Setting | Default | From |
| --- | --- | --- |
| `origin` | 40.2463724°, −111.6474138°, 1387 m | `earth::Origin`'s: the GNSS sensor's must be the same |
| `date` | 2027.5 | the middle of WMM2025's five years; the magnetometer's should be the same |
| `declination` | `null`: the field's at the origin on `date` | ROScopter's `declination: -1000000.` (use the model) |
| `pressure_readings` | 100 | `baro_calibration_count` |
| `gate` | 10 standard deviations | chosen; see below |
| `accelerometer_noise` | 0.0122625 m/s² per √Hz | `accel_process_noise` 0.24525 m/s² a reading at 400 Hz, × √(1/400 s) |
| `gyroscope_noise` | 1.1345e-4 rad/s per √Hz | `gyro_process_noise` 0.13 °/s a reading, in rad/s, × √(1/400 s) |
| `process_noise` | 4.743e-5, 4.743e-5, 1.581e-3 m/√s; 1.581e-3 m/s/√s ×3; 5e-4 rad/√s ×3; 5e-8 rad/s/√s ×3 | `pos`, `alt`, `vel_horizontal`, `vel_vertical`, `roll`, `pitch`, `yaw` and `bias_process_noise`, each √(variance × 1/400 s) |
| `gnss_position_noise` | 0.01 m | `sigma_n_gps`, `sigma_e_gps` |
| `gnss_velocity_noise` | 0.007, 0.007, 0.01 m/s | `sigma_vn_gps`, `sigma_ve_gps`, `sigma_vd_gps` |
| `barometer_noise` | 10 Pa | `sigma_static_press` |
| `magnetometer_noise` | 4e-7 T on each axis | `sigma_mag`, 0.004 in gauss, the unit `convert_to_gauss` turns readings into |
| `heading_noise` | 0.0035 rad | `sigma_tilt_mag`: the heading's noise besides the field's |
| `starting_deviation` | 0.01 m ×3, 0.01 m/s ×3, 0.0707 rad ×2, 1 rad, 0.01 rad/s ×3 | the square roots of the `*_initial_cov` |

The noise of a reading of the IMU at f hertz is its density times √f; the process noise adds its
square times the seconds the step takes. So what a second adds to the covariance is the same at any
IMU rate, where ROScopter's, scaled by dt², halves when the rate doubles.

**The gate.** A filter whose covariance is right refuses a good reading at 10 standard deviations
with a chance of 1.5e-23 for one number and 5.3e-20 for a fix's five. At 5, as PX4 gates its fixes,
those are 5.7e-7 and 1.4e-4; but a filter whose noise settings are half what the sensors' are sees
every innovation twice as large, and at 5 refuses 28% of good fixes, at 10 one in 7 000. So 10
refuses what no noise explains, a fix 500 m away, a barometer that jumps a hundred metres, and
leaves the rest to the filter. ROScopter accepts every finite reading, and clamps how far one
pressure may move the height (`baro_measurement_gate`, 1.35 m a reading); that clamp is not kept.

## Limits

- **Euler angles.** The state keeps roll, pitch and yaw, as ROScopter's does, and their rates grow
  as 1/cos(pitch). The filter works to 80° of pitch, ROScopter's `max_estimated_theta`, where they
  are 5.8 times the body's rates. A prediction or correction that would take the pitch past 80° is
  not made: a correction is refused; a prediction cannot be, and the estimator starts again and says
  why, as the node's error. A filter that keeps a quaternion would have no such place; it would be
  another kind.
- **The barometer's calibration is not in the covariance.** The pressure it anchors is the mean of
  `pressure_readings` readings, off by their noise over their number: 10 Pa/√100 = 1 Pa, 0.095 m of
  height with the defaults. That offset stays in down for good, and the filter, which has no state
  for it, grows sure of down to about 2 cm as the readings come. In runs made while writing this
  (sixteen seeds, the sensors' noise as the settings say; not a test here), the mean normalised error
  of down alone rose from 0.9 at 5 s to 4.5 at 20 s and 11 at 30 s: a flight's absolute height is right to the calibration's 0.1 m and the fixes'
  mean altitude, not to what the variance says. More readings shrink it as their square root. A
  state for the barometer's offset is flightstack's correlated-noise model, which is not here.
- **The barometer's model is a straight line**, the standard air's slope where it was calibrated: it
  is off by 0.0099% of the slope a metre, 0.5 m at 100 m above or below and 4.5 m at 300 m. The
  weather is besides: 5 hPa off the standard makes every change of height 0.49% too large.
- **The gate can lock out.** A filter more than `gate` standard deviations wrong by its own
  covariance refuses the readings that would put it right, and `rejected_*` climbs at the sensor's
  rate. With the default `starting_deviation` of 1 cm for north and east, a start from fixes that
  are off by metres is such a filter: set the deviation to what the fixes may be off by. No test
  here leaves a filter that far wrong.
- **The integration is Euler's**, one step per IMU reading, as ROScopter's. In a flight turning at
  up to 0.3 rad/s that turns faster at up to 0.27 rad/s², the steps' own error at 200 Hz made the
  estimate overconfident early in the turns (mean NEES 15.8 of 12); at 400 Hz it did not.
- **The default noise is cautious in a world with nothing but sensor noise.** The process noise
  stands for motion the model does not have; in a simulation without it, the filter's NEES fell
  over a minute at rest to about 8 of 12. The consistency tests set it to zero.
- **No accelerometer bias.** Twelve states have none; a constant one is taken for tilt.
- **The IMU is at the body's origin, along its axes**, and the receiver's antenna there too. The
  estimate is of whatever the IMU rides.

## Files

```
src/lib.rs               offer(), the kind's name
src/model.rs             the state, how it moves with an IMU reading, its Jacobians
src/measurements.rs      what a fix, a barometer and a compass should read, their Jacobians
src/filter.rs            the prediction and the correction: Filter, ProcessNoise, Refusal
src/roscopter.rs         Roscopter and RoscopterSettings: the estimator as a plain struct
src/roscopter/node.rs    the node: ports, and reading the inputs in order
src/bin/                 the program that offers the kind
tests/model.rs           the motion against rigid-body kinematics, and its Jacobians against finite differences
tests/measurements.rs    each sensor's expectation against its geometry, and its Jacobian against finite differences
tests/filter.rs          a correction by hand, refusals, and the covariance at 200 and 400 Hz
tests/roscopter/         the estimator flown by a source of readings: starting, estimating, timing, refusing
tests/offer.rs           the node over triq
```

## What was checked and changed

The sources are flightstack's `crates/estimation/src/{model,filter,measurements,fusion,pressure}.rs`
(below by those names) and ROScopter's `roscopter/src/ekf/{estimator_continuous_discrete,estimator_ekf,estimator_ros}.cpp`
(below `ecd.cpp`, `ekf.cpp`, `ros.cpp`). Each change has a test that fails without it, but for
where the step's Jacobian is taken, which changes the covariance by the order of dt and which no
test here tells apart.

**The motion** (`model.rs:67-83`, `ecd.cpp:225-249`). Derived here: ṗ = R·v; the velocity is along
axes that turn with the body, so the world sees R·(v̇ + ω × v) = g + R·f, and v̇ = Rᵀg + f + v × ω;
Θ̇ = S(Θ)·ω with S the inverse of the map from angle rates to body rates; the bias is constant. Both
references agree. The C++ fills nine of the twelve derivatives (`ecd.cpp:246`), as flightstack found;
here the bias's are zero. A test checks that the rates S gives turn R as Ṙ = R·[ω]×.

**The Jacobians** (`model.rs:85-133`, `ecd.cpp:251-302`, `:544-613`) are written as the tables in
`model.rs`, with ∂R/∂Θ as each elementary turn differentiated in its own angle, and checked against
central differences at 500 random states. The C++'s `skew_matrix` (`ecd.cpp:24`) has `vec(1)` where
the last row needs `vec(0)`; here nalgebra's cross matrix. The C++'s input Jacobian is the negative of
the derivative (`ecd.cpp:296-299`); here it is the derivative. G·N·Gᵀ is the same either way.

**The step's Jacobian** (`filter.rs:147-148`, `ekf.cpp:72-74`) is taken in both references at the
state after the Euler step. The Euler step x + f(x)·dt has the Jacobian I + A(x)·dt at the state it
starts from, and that is where it is taken here; the difference is of the order of dt.

**The process noise** (`filter.rs:149-155`, `ekf.cpp:83`) is (Q + G·Qu·Gᵀ)·dt², so the filter is a
different filter at every IMU rate. Here each state's noise is a density, which integrated over a
step adds Q·dt, and the IMU's is a density N, whose reading held over a step has the variance N/dt and
adds G·N·Gᵀ·dt. The defaults convert ROScopter's so that one step at 400 Hz is ROScopter's step,
which a test checks; another checks that the covariance a second on is the same at 200 and 400 Hz,
and another that the estimator's, half a minute on, is. The C++'s vertical velocity noise reads the
horizontal setting (`ecd.cpp:783`); here every state has its own. With `estimator.yaml` the two are
equal, so the defaults are the same either way.

**The correction** (`filter.rs:374-391`, `ekf.cpp:18-40`) agrees: with e the state's error and v the
reading's, the error after K·(z − h) is (I − K·H)·e − K·v, whose covariance is Joseph's
(I − K·H)·P·(I − K·H)ᵀ + K·R·Kᵀ for any gain. It is a sum of positive semidefinite terms, so rounding
cannot make it negative, where (I − K·H)·P takes a small variance as the difference of two large
ones; a test of a reading 10¹⁸ times more precise than the state shows it. The gain solves S·Kᵀ = H·P
with S's Cholesky factor, as flightstack does; the C++ inverts S.

**The magnetometer** (`measurements.rs:83-201`, `ecd.cpp:154-187`, `:307-400`). The heading is the
compass's, levelled with the state's own roll and pitch, so its error depends on theirs. The C++
puts that dependence into the noise, G_tilt·P·G_tiltᵀ − 2·G_tilt·P·Cᵀ, and uses C, one in yaw, for the
gain; flightstack found that this noise can be negative. Here, as flightstack corrected it, the
heading less the yaw is linearised as H·e + G_b·n with H one in yaw and minus the compass's slope in
roll and pitch, and the noise is the field's alone: for the same noise σ on each axis, σ/H_level,
whatever the tilt, since levelling is a turn. Its Jacobian is checked against central differences of
yaw − compass(field, roll, pitch). The C++ also normalises and levels the reading before its helpers,
which take the raw field (`ecd.cpp:163-177`). The innovation is taken the short way round, as the
C++'s `wrap_within_180` takes it.

**The barometer** (`fusion.rs:168-195`, `pressure.rs`, `ecd.cpp:404-430`, `ros.cpp:223-240, 288-311`). Both
take pressure as height from where it was calibrated. flightstack's slope is −1.225·g, the sea-level
standard density, which at the default origin's 1387 m, where the standard air's is 1.070 kg/m³, is
14.5% too steep; a test of a 40 m climb with the weather 5 hPa off and a 300 Pa bias fails with it.
The C++ works the density out at the first fix's altitude, 1.225·(p/p₀)^0.8097, which is the standard
air's (ρ/ρ₀ = (p/p₀)^((n−1)/n), n = 5.2559). Here the slope is the standard air's own,
`Air::pressure_slope`, at the fixes' mean altitude, and down is anchored there, from the origin's
altitude, not at zero for the first fix.

**A fix's place** (`ros.cpp:254-256`, `fusion.rs:203-205`). Both put north and east on a sphere of
6 378 137 m from the first fix. At the default origin the WGS84 meridian's radius is 0.23% shorter
and the parallel's 0.16% longer: 2.3 m and 1.6 m a kilometre. Here a fix's north and east are
`Origin::position`'s, the map the GNSS sensor makes its fixes with, so the two agree exactly.

**Starting** (`ecd.cpp:63-72`, `ros.cpp:223-240`): the C++ starts level, still, at zero bias, at the
first fix, with the heading of the untilted field. Here, as above, tilt, bias and heading are taken
from the readings of a still vehicle, and the position from the origin.

**What it sends.** The C++ low-passes the gyroscope at 20 Hz for its rates (`ecd.cpp:78-80`); here
the rates are the reading less the bias. The C++ resets a state that is not a number to the last
fix and clamps north and east to ±10 km (`ecd.cpp:672-740`); here a step that would make one is not
taken. The C++ predicts by its timer's period (390 Hz in `estimator.yaml`) whatever the readings'
times; here by their times. It wraps pitch as it wraps roll and yaw (`ecd.cpp:149-151`); here pitch
is held short of 80° instead.

**Outliers.** Neither reference refuses a finite reading for being improbable; here the gate does,
as above.

### Noted and left as the reference has them

- The state's velocity is along the body, and its angles are Euler's: ROScopter's.
- A fix's altitude is used only while it starts; ROScopter's five-number fix has no height.
- The magnetometer, barometer and fix of one time go in that order.
