# triq-algorithm-sensors

The sensors of a vehicle, as [triq](https://github.com/Derekbenj/triq) nodes: an IMU, a satellite
receiver, a barometer and a magnetometer. Each rides one of a body's mounts and sends what a real
sensor there would read: the truth, with that sensor's errors. Their errors are ROSflight's
standalone simulator's, as flightstack ported them, defined again in continuous time so that a
sensor is the same sensor at any rate.

```sh
cargo run --release -p triq-algorithm-sensors    # runtime "sensors": offers the four kinds
cargo test -p triq-algorithm-sensors
```

## Kinds

Each hears a body's `mounts: Input<Mounts>` and sends `reading`:

| Kind | Sends | What it reads |
| --- | --- | --- |
| `imu` | `Imu` | the mean of the mount's specific force and rates since its reading before, along its axes |
| `gnss` | `Gnss` | latitude, longitude and altitude of the mount, its velocity north, east and down, fix `FULL` |
| `barometer` | `Barometer` | the standard air's pressure and temperature at the mount's altitude |
| `magnetometer` | `Magnetometer` | the earth's field along the mount's axes, in tesla |

A mount's `Motion` already says where it is, how it moves, which way it faces, its rates about its
own axes and the specific force there: a sensor adds only its own errors. The place, velocity and
attitude are of the moment of the mounts; the rates and specific force are means over the world's
step that ended then. The earth (where the world's origin is on the globe, the standard air, the
magnetic field) is `triq_models::earth`. A sensor that needs the origin is given the same `origin`
setting an estimator is.

## How a sensor reads

- **At its rate, in the mounts' time.** A sensor reads `hz` times a second of the mounts' `time`,
  never by the wall clock, and a reading has the time of the mounts it was read from. Its readings
  are on a grid of its period from its first: it reads the first mounts at or after each time of
  the grid. So when 1/hz is not a whole number of the world's steps the readings come as near the
  grid as the steps allow and do not drift. The gaps between them are not all 1/hz: 150 Hz on a
  world of 400 Hz reads steps 0, 3, 6, 8, 11, 14, 16, …, 7.5 ms or 5 ms apart, 1501 readings in
  10 s. A rule of "at least 1/hz since the last reading" would read every third step,
  7.5 ms apart, and drift to 133 Hz. A rate above the world's reads every step. A microsecond of
  slack absorbs the rounding in times that are steps × dt.
- **A gap in the mounts.** The first mounts after a gap is read, late, for the last time of the
  grid in the gap; the others in the gap have no reading, and the grid goes on from where it was.
  At 10 Hz, mounts at 0, 0.1, 0.55, 0.6, 0.65 and 0.7 s are read at 0, 0.1, 0.55, 0.6 and 0.7 s.
- **What an IMU reads is a mean.** Each mounts says what its mount felt and how it turned over its
  world's step, as a mean. An IMU's reading is the mean of those since its reading before, each
  mounts held for the time since the mounts heard before it: at 100 Hz on a world of 400 Hz, of
  four steps; at 150 Hz of three or two, so that a second of readings, each held for the time since
  the one before, sums to what the second of mounts did; at the world's rate, of one. The mean of
  the means of equal steps is the mean over all of them, exactly. After a gap the first mounts
  stands for all of it, as it is all that is known of it, and mounts of the same moment as the last
  stand for no time. The first reading, and the first after the world starts again, is what the
  first mounts heard says. The receiver, the barometer and the magnetometer read a place, a
  velocity, a pressure and a field at the moment of the mounts they read.
- **Every mounts waiting is read, in order**, so the clock sees each time. Mounts of the same
  moment as the last are passed over.
- **An IMU's readings wait for whoever is late**: 256 of them for each input, where an output's
  usual is 32. Whoever integrates them needs every one, and a node the machine kept from running
  for half a second is 200 behind an IMU of 400 Hz (`tests/offer.rs`). The other sensors keep the
  usual 32, a third of a second of pressures at 100 Hz and longer of fields and fixes: one of
  theirs lost is a correction not made, not a time to be crossed without a reading.
- **Time that goes back** (the world started again) starts the sensor again, errors and all, as a
  new sensor of the same settings: what a receiver held back is dropped. So do new settings.
- **What is refused**, reported as the node's error with nothing sent: a body without the mount
  (`mount` is the index), a mount any of whose numbers is not finite, and, for the magnetometer, an
  attitude whose length is not a finite number more than 0 (one of 1e200 overflows). These change
  nothing, not even the clock. A mount the earth cannot answer for (a barometer above the
  troposphere, a receiver past a pole) is refused when a reading is due; its errors go on
  meanwhile, as they would.
- **A receiver's latency.** With `latency` > 0, up to 1 s, a reading is held for that long in the
  mounts' time and then sent, in order, with the time it was taken at: at the first mounts at or
  after it. Readings that fall due together, after a gap, are all sent, oldest first.
- **The same seed, the same errors.** `seed` alone decides the random numbers. Each error process
  draws from its own stream of ChaCha8, chosen by the seed and the process, so sensors of different
  kinds given one seed have unrelated errors. The same seed and the same mounts give the same
  readings on every run on one platform. The random bits are the same on every machine, but the
  normals go through `ln` and `cos`, and the errors' steps through `exp`, which are the platform's
  and may differ in their last bits between operating systems, as the earth's field and air may.
  With every error at zero a reading is exactly the truth: for an IMU, the mean of it since its
  reading before.
- **Two sensors of one kind with the same seed have the same errors**, and every default seed is
  0. Give each sensor its own seed.

## The errors

Every error is one of four processes, defined in continuous time and stepped exactly over the time
between readings. Their statistics in seconds do not depend on the rate.

**White noise**, of density N in the reading's units per √Hz: a new, unrelated error each reading.
A reading is taken to be the mean of the noise over its period 1/hz, as a sensor whose filter
passes only what changes slower than its rate; the mean of white noise of density N over a time T
has variance N²/T, so a reading's σ is N·√hz. N is the density of a sensor sampled at hz, and the
Allan deviation at 1 s of its white noise. A density taken as one-sided over a band of hz/2, as a
datasheet may give it, makes a σ √2 less than the same number does here. A sensor that sampled a
wider band of noise than its rate would be noisier than this.

**A random walk**, of density q in units per √s: a Wiener process, q·W(t), from 0. Over Δt it
moves by a normal number of variance q²Δt, unrelated to its other moves, so it is stepped as
b ← b + q·√Δt·n, exactly for any Δt.

**A first-order Gauss–Markov error**, of steady σ and time constant τ: dx = −x/τ dt + σ√(2/τ) dW.
Over Δt the pull back leaves e^(−Δt/τ) of x, and the noise gathered meanwhile is normal with
variance (2σ²/τ)∫₀^Δt e^(−2s/τ) ds = σ²(1 − e^(−2Δt/τ)). So, exactly for any Δt,

```text
x ← e^(−Δt/τ)·x + σ·√(1 − e^(−2Δt/τ))·n
```

which keeps a variance of σ², with readings Δt apart e^(−Δt/τ) alike. It starts steady: its first
value is drawn from the normal of variance σ².

**A constant bias**, of range r: on each axis a number drawn once, uniformly from −r to r.

The normal numbers are Box and Muller's, √(−2 ln u₁)·cos 2πu₂, from 53 random bits each.

| Sensor | Errors |
| --- | --- |
| IMU | each of the accelerometer and the gyroscope: a constant bias, a walking bias, white noise |
| GNSS | position: a Gauss–Markov error on each of north, east and down; velocity: white noise along north, east and down |
| barometer | pressure: a constant bias, a walking bias, white noise. Temperature: none |
| magnetometer | a Gauss–Markov error on each of the mount's axes |

## Settings

Every kind has `mount` (which of the body's mounts, 0 to 7), `hz` (readings a second of the
mounts' time) and `seed` (any whole number). Anything left out keeps its default, and a name that
is no setting is refused. `triq change` changes the settings it names and leaves the rest, and
`triq set` replaces them all; either way the sensor starts again with them. Bad ones are refused
by name and leave the old.

| Kind | Setting | Default | Unit |
| --- | --- | --- | --- |
| `imu` | `hz` | 400 | |
| | `accelerometer_bias_range` | 0.05, calibrated | m/s² |
| | `accelerometer_bias_walk` | 2e-4 | m/s² per √s |
| | `accelerometer_noise_density` | 0.01 | m/s² per √Hz |
| | `gyroscope_bias_range` | 0.005, calibrated | rad/s |
| | `gyroscope_bias_walk` | 2e-5, this crate's | rad/s per √s |
| | `gyroscope_noise_density` | 0.00113 | rad/s per √Hz |
| `gnss` | `hz` | 10 | |
| | `origin` | ROSflight's, at BYU | `earth::Origin`: latitude, longitude, altitude |
| | `horizontal_sigma`, `vertical_sigma` | 1.5575, 2.9666 | m, steady σ, of north and east each, and of down |
| | `error_time_constant` | 1100 | s |
| | `velocity_noise_density` | 0.0031623 | m/s per √Hz |
| | `latency` | 0, at most 1 | s |
| `barometer` | `hz` | 100 | |
| | `origin` | as `gnss` | only its altitude is used |
| | `bias_range` | 500 | Pa |
| | `bias_walk` | 1 | Pa per √s |
| | `noise_density` | 0.4 | Pa per √Hz |
| `magnetometer` | `hz` | 50 | |
| | `origin` | as `gnss` | the field is the one there, everywhere in the world |
| | `date` | 2025.0 | decimal years, from 2025 to before 2030 |
| | `error_sigma` | 1.2141e-7 | T, steady σ |
| | `error_time_constant` | 1/7 | s |

A `…_bias_range` r draws a constant bias from −r to r; a `…_bias_walk` is a walk's density q, a
`…_noise_density` white noise's density N, and a `…_sigma` a Gauss–Markov error's steady σ.

**The IMU's biases are a calibrated sensor's.** ROSflight draws its turn-on biases from ±0.6 m/s²
and ±0.25 rad/s (14°/s), and its firmware calibrates them out before any estimator sees them. There
is no firmware here, so the defaults are what is left after a calibration at rest, ±0.05 m/s² and
±0.005 rad/s. For an uncalibrated sensor, set `accelerometer_bias_range` to 0.6 and
`gyroscope_bias_range` to 0.25. The barometer's ±500 Pa, some 48 m of altitude at the origin,
stays: an estimator anchors its pressure where it starts.

**The gyroscope's bias walk is this crate's.** The reference's gyroscope bias does not wander (see
below). 2e-5 rad/s per √s is near the ADIS16448's 1.94e-5 in the EuRoC data set, and between it and
the 3.9e-5 of PX4's simulator: about 0.0012 rad/s after an hour.

`date` defaults to WMM2025's own epoch, where the model's coefficients are as measured rather than
carried forward by their rates of change; and a fixed date, not today's, reads the same field
whenever it runs. At the default origin it gives 50 624 nT, dipping 65.23° and pointing 10.67° east
of north. ROSflight's fixed field (`standalone_sensors.cpp:75-77`) is 50 716 nT, 65.28° and
10.65°. The magnetometer reads the field at the origin wherever its mount is: the earth's changes
there by 25 nT a kilometre up, 8 a kilometre north and 3 a kilometre east, far less, near the
origin, than its 121 nT of error.

### The reference's numbers, at its rates

The white noises, the accelerometer's and barometer's bias walks and the wandering errors give
ROSflight's numbers (`standalone_sim_params.yaml`, which overrides the declarations in
`standalone_sensors.cpp`) at its rates (`sensor_interface.cpp:119-122`): IMU 400 Hz, magnetometer
50, barometer 100, GNSS 10. Its error steps are per reading:

| Reference | Per reading, at f | Here |
| --- | --- | --- |
| `acc_stdev` 0.2 m/s² | white, σ fixed | N = σ/√f = 0.2/√400 = 0.01 m/s²/√Hz |
| `gyro_stdev` 0.0226 rad/s | white, σ fixed | 0.0226/√400 = 0.00113 rad/s/√Hz |
| `baro_stdev` 4 Pa | white, σ fixed | 4/√100 = 0.4 Pa/√Hz |
| `gnss_velocity_stdev` 0.01 m/s | white, σ fixed | 0.01/√10 = 0.0031623 m/s/√Hz |
| `acc_bias_walk_stdev` 1e-5 m/s² | walk, step s fixed | q = s·√f = 1e-5·√400 = 2e-4 m/s²/√s |
| `baro_bias_walk_stdev` 0.1 Pa | walk, step s fixed | 0.1·√100 = 1 Pa/√s |
| `gyro_bias_walk_stdev` 1e-5, `k_gyro` 20 /s | x ← e^(−kT)x + T·s·n: it does not wander | 2e-5 rad/s/√s, this crate's |
| `mag_stdev` 3e-6, `k_mag` 7 /s | x ← e^(−kT)x + T·s·n | τ = 1/k, σ = T·s/√(1 − e^(−2kT)) = 121.41 nT |
| `horizontal_gnss_stdev` 0.21, `k_gnss` 1/1100 /s | the same | τ = 1100 s, σ = 0.1·0.21/0.0134834 = 1.5575 m |
| `vertical_gnss_stdev` 0.4 | the same | σ = 0.1·0.4/0.0134834 = 2.9666 m |
| `baro_bias_range` 500 | r·U(−1, 1) | the same, Pa |
| `acc_bias_range` 0.6, `gyro_bias_range` 0.25 | r·U(−1, 1), then calibrated out | 0.05 m/s² and 0.005 rad/s, what is left |

A step of x ← e^(−kT)x + T·s·n is, at that T, exactly the Gauss–Markov step above with τ = 1/k
and σ√(1 − e^(−2T/τ)) = T·s, which is where σ comes from. The tests check the defaults against
these conversions.

## Files

```
src/lib.rs                 offer(), the kinds' names
src/noise.rs               the seeded streams and the four error processes
src/riding.rs              what every sensor does alike: the mount it rides, its clock, its settings' checks
src/imu.rs                 Imu and ImuSettings, as a plain struct
src/imu/node.rs            the node: ports, and the sensor stepped by every mounts heard
src/gnss.rs, gnss/node.rs  the same for the receiver, with its latency
src/barometer.rs, barometer/node.rs
src/magnetometer.rs, magnetometer/node.rs
src/bin/                   the program that offers the kinds
tests/noise.rs             each process's statistics at two rates, the streams
tests/imu.rs, gnss.rs, barometer.rs, magnetometer.rs
                           each sensor exact with no errors, its errors' statistics, its clock, what it refuses, its defaults
tests/seeds.rs             the errors of every kind of one seed are unrelated
tests/offer.rs             the nodes over triq
```

## What was checked and changed

The sources are flightstack's `crates/sim/src/noise.rs` and `gnss_delay.rs` (below, `noise.rs`
and `gnss_delay.rs`) and `crates/apps/src/sensors.rs`, and ROSflight's
`rosflight_sim/simulators/standalone_sim/src/standalone_sensors.cpp` (`cpp`). Each change has a
test that fails without it.

**Errors that depended on the rate** (`noise.rs:241-349`, `cpp:221-240, 265-404`).

- *Bias walks* (`noise.rs:258, 300`, `cpp:227-229, 317`) add s·n each reading, with no time in
  them, so after a time t a walk's variance is s²·f·t: halve the rate and it wanders √2 less. The
  C++ says so in its TODOs (`cpp:226, 316`). Here a walk has a density and moves by q√Δt.
- *White noise* (`noise.rs:266-267`, `cpp:178, 197, 312`, and the GNSS velocity's) has a fixed σ
  each reading. That is a density of σ/√f, which is a sensor noise figure only at that rate. Here
  the density is the setting and σ = N√hz.
- *The Gauss–Markov errors* (`noise.rs:286-292, 339-345, 359-367`, `cpp:237, 287, 351`) step as
  x ← e^(−kT)x + T·s·n. Their time constant 1/k is right at any rate, but the noise scaled by T
  makes their steady σ = T·s/√(1 − e^(−2kT)), about s·√(T/2k): it shrinks as the rate grows. Here
  σ is the setting, stepped exactly.

**The gyroscope's "walk"** (`noise.rs:260-261`, `cpp:231-237`) is not a walk: it is a
Gauss–Markov error of time constant 1/`k_gyro` = 0.05 s, whose steady σ at 400 Hz is 8.1e-8 rad/s
with the yaml's 1e-5 (2.7e-4 rad/s with the C++'s declared 0.033): coloured noise far below the
white noise, which never wanders. The reference's gyroscope bias does not wander at all. Here it
walks, at a density of this crate's choosing, 2e-5 rad/s per √s, near an ADIS16448's (above).
Read as a walk of 1e-5 a reading, like the accelerometer's, the reference's number would be
2e-4 rad/s per √s, 0.012 rad/s after an hour: five to twenty times a consumer MEMS gyroscope's.

**The gyroscope's "instability"** (`noise.rs:259`, `cpp:123-125, 213-219`) is not random: it
starts at (0.003, −0.002, 0.001) rad/s on every run and decays by T/(T + τ) a reading, with
τ = 400 s: a discretised e^(−t/τ), as it fades. It is none of the processes above, and is left out:
a turn-on bias is the constant bias's part, drawn from the seed, and this one is 1.2% of its range.

**Units of the defaults.** `gyro_bias_range` 0.25 is rad/s: it is added to a rate in rad/s
(`cpp:119, 239`). That is 14.3°/s, a raw gyroscope's, which ROSflight's firmware calibrates away
before its estimator sees it. `acc_bias_range` 0.6 is m/s², calibrated away in the same way, and
`baro_bias_range` 500 Pa, some 48 m of altitude at the origin. With no firmware here, the IMU's
default ranges are what a calibration at rest leaves (above). `mag_stdev` and the two GNSS σ are
not the σ of anything: they are multiplied by T before they are added (the table above).

**The magnetometer and the receiver send their error before stepping it** (`noise.rs:275, 284`,
`cpp:275, 342`), and start it at 0, so their first reading is exact. Here the error at a
reading's time is stepped from the last reading by the time between them, which is known only then,
and added; it starts steady, so the first reading has its error too.

**The barometer's air** (`cpp:306`) is 101 325·(1 − 2.25694e-5·h)^5.2553, cast to a float. Its
2.25694e-5 is 0.0065/288, a sea level of 288 K for the standard's 288.15, and its exponent is
rounded from the standard's g₀M/(RL) = 5.255 88. At 1387 m it reads 6.0 Pa low (0.57 m of
altitude), and 11 Pa low at 3000 m. Here the pressure is `earth::air`'s, the standard's own. Its
temperature was 27 °C everywhere (`cpp:325`); here it is the standard air's at the altitude,
279.13 K at the origin.

**The receiver's velocity noise** is added along the body's axes and turned to north, east and
down with the velocity (`noise.rs:320-333`, `sensors.rs:372`, `cpp:367-379`; the body's velocity
there is along its own axes). A receiver measures its velocity over the earth from the satellites'
Doppler shifts and knows nothing of which way its mount faces, so here the noise is along north,
east and down. With the same σ on each axis the two have the same distribution; what differs is
that the mount's attitude does not enter, which a test pins.

**The receiver's earth** (`cpp:357-360`, a sphere of radius 6 378 145 m; `sensors.rs:375-379`,
6 378 137 m) puts a metre north at the same angle at every latitude, 0.25% off WGS84's meridian at
40°: 2.5 m of latitude a kilometre. Here the place is `earth::Origin::place`, the flat map on
WGS84's radii at the origin that an estimator uses too.

**The IMU** read gravity alone below 0.05 m/s (`cpp:160-164`) and added white noise only when armed
(`noise.rs:265`, `cpp:171-179, 196-198`). Neither is here: at rest the body's own specific force is
right (a mount still at the start of a climb at one g feels two g, and reads them), and a
sensor's noise does not know whether the motors are armed.

**An IMU read slower than the world passed on only the last step's mean** (`src/imu.rs`, `read`):
the mount's specific force and rates of the mounts it was read at. At 100 Hz on a world of 400 Hz
that is the last quarter of the time it is read over, whose middle is 1.5 steps, 3.75 ms, after
the reading's: what changes at a rate ẋ was read 3.75 ms of ẋ off (0.0375 rad/s on a body spinning
up at 10 rad/s²), and what changes faster than the IMU reads was sampled rather than averaged.
An estimator that takes a reading to hold over the time since the one before then integrates the
wrong mean, and is first order in the IMU's period. A reading is the mean of the mounts heard since
the one before, each held for its time. Its errors are added to that mean as they were: the white
noise of a reading over 1/hz, of variance N²·hz, is already that of a mean over 1/hz, and the noise
tests pass unchanged.

**Seeds.** The C++'s biases come from a generator seeded with 0 (`cpp:46`), the same on every run,
and its noise from one seeded by the clock (`cpp:47`), different on every run. Here `seed` decides
both, through a stream for each process.

**The latency** is `gnss_delay.rs`'s fixed delay: readings held in order and sent when due, with
their acquisition time. Its repeating patterns, uniform delays and checkpoints are left out. Its
bound of a second (`gnss_delay.rs:7`) is kept, as this crate's own: a receiver's latency is some
tens to a few hundred milliseconds, a second is more than any, and so a receiver holds no more than
a second of its readings. More is refused.

### Noted, without a test

- The magnetometer's period was a float (`noise.rs:285`, `cpp:284`); here every time is an f64 of
  the mounts'.

### Doubts

- `ln`, `cos` and `exp` are the platform's: the random bits are the same on every machine, and the
  readings on every run of one platform, but their last bits may differ between operating systems.
  So may the earth's field and air, and a physics world's motion, for the same reason.
- A reading of white noise is taken to be the mean over its period. A sensor with a wider band,
  sampled at a lower rate, would be noisier; the density would then have to be set for that.
