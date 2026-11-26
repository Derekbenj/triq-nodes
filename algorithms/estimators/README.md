# triq-algorithm-estimators

Estimators of how a vehicle moves, as [triq](https://github.com/Derekbenj/triq) nodes. There are
two kinds, with the same ports and the same settings, so that either stands where the other does:

- `estimator_roscopter`: ROScopter's continuous-discrete extended Kalman filter for a multirotor,
  as flightstack ported it, with what this port found besides put right. Its height is the
  barometer's, from where it started.
- `estimator_gps_height`: the same filter with its height from the barometer and the GPS's altitude
  both. Everything said of the first below is so of the second, but for what its own section says.

```sh
cargo run --release -p triq-algorithm-estimators    # runtime "estimators": offers both kinds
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
origin, the variance of each of the twelve states against the truth (see What its covariance is
of), how many readings of each sensor it has refused, and whether it has found itself: until it
has, `located` is false, the bias zero and every variance infinite.

What whoever runs it should hear of is the node's error, every note of a run joined in order: an
IMU reading refused, a start again and why, a fix or a heading taken for the truth or the barometer
anchored again, readings of a sensor that all come too late, why it cannot find itself yet and what
it waits for, and how many IMU readings were lost before the node could take them (triq's
`Input::lost`), which it crosses as a gap.

### Time and order

It runs on the IMU. When an IMU reading has come, it hears every IMU reading waiting, then takes
every reading of the other sensors, and steps through the IMU readings in order. A reading of
another sensor is held until the IMU reading that reaches its time, and then put in at its own time:
the filter predicts to it, corrects, and goes on to the IMU reading's time. At one time the
magnetometer goes first, then the barometer, then the fix, as ROScopter has them.

An IMU reading is, as `Imu` says, the mean of what the IMU felt and of how fast it turned over the
time since the reading before, along the axes it had through that time; a body's `Motion` says the
same of its specific force and rates over the world's step. The estimator is fed means, and takes
each reading for the mean over the whole time since the one before, whatever that is, unless
readings were lost in it. Each step of the state
is Heun's, second order in the step for a reading that is its interval's mean; see The step,
below. triq's rapier world gives a body's specific force so, the step's change of velocity along
the axes it had half way through the step (`physics/rapier/src/world.rs`), and the IMU sensor reads
the mean of its mounts since its reading before (`algorithms/sensors/src/imu.rs`).

- **The usual interval** is the middle one of the IMU's last nine intervals, or of fewer while it
  has had fewer (`gap::Usual`). One odd interval does not move it: a reading lost, or one that comes
  a microsecond after the last, which taken for the usual interval would make every interval after
  it a gap crossed in steps of a microsecond. An IMU whose rate does not divide the world's reads as
  near its period as the world's steps let it (`algorithms/sensors/src/riding.rs`), so its intervals
  are uneven: 400 Hz on a world of 1000 Hz reads 2 ms and 3 ms apart, and 300 Hz on one of 400 Hz
  2.5 ms and 5 ms apart. Each reading is the mean over its own interval, and is taken for that.
- **A gap**, more than twice the usual interval since the last IMU reading, is readings that were
  never sent: the IMU's readings are each the mean of what it felt since the one before, so the
  reading after a gap is the mean of its own interval alone. Twice, because an IMU whose rate does
  not divide the world's reads up to twice its shortest interval apart. The gap is crossed with the
  last reading held over it, in steps no longer than the usual interval, and the reading after it
  covers the usual interval at the gap's end (`gap.rs`). Readings of the other sensors that came
  within it are put in at their times on the way. See The gap, below, for its covariance.
- **One reading lost** among intervals that are all the usual one leaves twice the usual interval,
  which is not a gap: the reading after it, the mean over its own interval, stands for both. What
  that misses is what the specific force changes by over an interval, of the order of the jerk times
  the interval squared, 6 m/s³ × (2.5 ms)² = 3.8e-5 m/s of velocity, and the reading's white noise
  is counted for one interval where it moves the state for two. A node that falls behind does not
  lose readings one at a time: the IMU sensor keeps 256 for each input, 0.64 s at 400 Hz, and a node
  held up longer loses hundreds at once, a gap past the longest.
- **A gap longer than `longest_gap`**, 0.2 s, starts the estimator again, and says so. What it
  refused stays counted, and what it holds stays held: a reading from before the start again is
  older than the time it has reached, and refused. Two times that are each a number of a world's
  steps differ by a gap but for rounding, which is no gap: from 3 s to 3.2 s is
  0.20000000000000018 in floating point, the longest and not more.
- **Time that goes back** is another world: the estimator starts again as a new one, with nothing
  counted and nothing held.
- **A reading of the same time as the last of its kind** is passed over. A fix whose `fix` is not
  `fixes::FULL` is passed over, as ROScopter passes it over.
- **A reading that comes late**, after the IMU reading after its time has been stepped to, is older
  than the time the estimator has reached, and is refused. A fix 2.5 ms late at 400 Hz comes with
  the IMU reading after its time, before that is stepped to, and is put in at its own time; one
  3 ms late, as the sensors crate's receiver gives it with a `latency` of 3 ms, is refused. When
  every reading of a kind has come so for `lost_after`, it says so once, and what would mend it,
  and again if they come in time and then late again (`waiting.rs`). It gathers nothing late to
  start from: started on late fixes, it would refuse every one after.
- **While it cannot find itself** it names, once, a sensor none of whose readings has come for
  `lost_after`: without its magnetometer it never finds itself, and says why.

### The gap

The held reading's error is one error for the whole gap, not a new one at each step, as white
noise would be: read at f, of a density N, its variance is N²·f, and over a gap of Δ it moves the
velocity by e·Δ, where a new error each step would move it by e·√(Δ/f). And holding it misses
what the vehicle does in the gap. So across a gap the covariance is stepped with the transition
and the states' own process noise, but not the IMU's white noise, and the filter carries how its
state depends on the held reading's error, Γ, and on the specific force and the rates changing at a
steady rate, Γ_m: at each step Γ ← Φ·Γ + G·dt and Γ_m ← Φ·Γ_m + G·τ·dt, τ from the middle of the
held reading's interval to the middle of the step. Γ begins at G·T, for the reading's error had moved
the state over its own interval T already, as white noise of the same variance, 2.5% of the term
at 0.2 s; Γ_m at nothing, since over the reading's own interval the change is as much before its
middle as after. To first order these are G·(T + Δ) and G·Δ²/2. The
covariance gains, at each step, what the error and the change add and their covariance with the
state, so that with nothing put in during the gap it is, at its end, the covariance stepped without
the IMU's noise and Γ·R·Γᵀ + Γ_m·M·Γ_mᵀ besides, R the reading's variance and M the squares of
`jerk` and `angular_acceleration`. A correction within the gap, of a fix, a pressure or a field,
takes what it reads out of Γ and Γ_m as it does out of the state's error, (I − K·H)·Γ: the error and
the change are consider parameters, counted and not estimated. Adding Γ·R·Γᵀ once at the end would
leave the corrections within the gap blind to it, and starting Γ again at each of them would cut
one error into as many as there are pressures, a hundred a second (`filter.rs`, `Hold`, two
things considered as `Considered` says, as the accelerometer's bias is a third). Tests work
it by hand: a gap of 0.2 s held level and still, one read exactly half way, and one whose velocity
is taken for the truth half way.

`jerk` and `angular_acceleration` are deviations, not the most a vehicle may do: what the hold
misses is the change the vehicle happens to make in the gap, and the filter counts it as a draw of
that deviation. Measured along the body, as the IMU feels them, by differences a millisecond apart
over a minute, the flights these tests fly change them by, in the mean square on their largest axis:

| Flight | jerk, m/s³ | angular acceleration, rad/s² |
| --- | --- | --- |
| hovering, cruising, turning steadily, climbing at a steady acceleration | 0 | 0 |
| swaying | 1.7 | 0.17 |
| manoeuvring | 2.0 | 0.19 |
| tossing, at up to 1.4 rad/s | 5.9, at any moment at most 12.3 | 1.28, at most 1.8 |

The defaults are tossing's, 6 m/s³ and 1.3 rad/s²: no flight here changes more, as a deviation, on
any axis. Taken as deviations, the reference legs' most, a jerk of 20 m/s³ and their snap over g,
10 rad/s², claimed a hover's attitude after 0.2 s at 0.2 rad where it was a few milliradians off.

On white sensors as the settings say, sixteen runs, the IMU's readings lost after the one of 5 s
and 0.4125 s more for each run, so that the gaps fall at sixteen moments of the flight, while the
others read on: the mean NEES at the reading after the gap (a consistent filter's is under 16.44
but one time in a thousand), and the least of the twelve states' mean shares, each state's error
squared over its variance:

| Flight | 0.05 s | 0.1975 s | 0.2 s, the longest | 0.2025 s |
| --- | --- | --- | --- | --- |
| hovering | 8.5, 0.34 | 5.2, 0.020 | 5.2, 0.020 | starts again |
| cruising at 5 m/s | 8.5, 0.35 | 5.4, 0.023 | 5.4, 0.022 | starts again |
| turning at 1 rad/s, banked 27° | 8.6, 0.40 | 6.1, 0.035 | 6.2, 0.034 | starts again |
| tossing, at up to 1.4 rad/s and 1.8 rad/s² | 9.0, 0.41 | 9.0, 0.48 | 8.9, 0.54 | starts again |

Tossing, whose change the defaults are the deviation of, is consistent in each state after the
longest gap, from 0.54 of the pitch to 1.0 of down. The flights that change nothing are
claimed less sure than they are, most in the attitude, 0.020 to 0.063 a state after 0.2 s, about
four to seven times its error: they are counted as able to change as tossing does. The tests hold
every state's share above 0.01, and tossing's above 0.25. No reading is refused in the gap or
after it, and none is taken for the truth. In a steady turn, where holding misses nothing, read
exactly, the estimate after a gap of 0.2 s is as good as without it.

**The longest gap**, 0.2 s, is what the IMU's readings may stop for, a node held up by a busy
machine or a world that steps unevenly, and the estimator still go on rather than start again and
find itself anew, a second later at the least. What the hold misses grows as the gap squared and
the change it does not know: with `longest_gap` raised, tossing after 0.3 s is still consistent,
9.8, and after 0.5 s it is not, 27, while the flights that change nothing stay at 5.2 to 6.3. So
0.2 s is two fixes' time and room besides.

### What it refuses

It refuses, and counts in the status:

- a reading that is not a number, and a pressure of 0 Pa or less;
- a reading older than the time the filter has reached, which it cannot put in where it belongs.
  One that comes after the IMU reading of its time is still put in at its time, with the next; one
  that comes after the IMU reading after that is refused, so a receiver whose fixes come more than
  an IMU interval late has them all refused. That is for an estimator with a history;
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

**The way back** (`lockout.rs`). When every reading of a kind has been refused for `lost_after`,
5 s (PX4 takes a fix for its position after 5 s to 7 s), the filter, or for pressures the weather,
is the one that has changed, not the sensor. The note says which, and how far it moved the
estimate; the lock-out's clock starts again with what it takes, and starting again clears it.

- **A fix** is taken for where it is and how it moves (`take_fix`). North and east become the
  fix's, off by its own noise alone. The body's velocity becomes the fix's turned into its axes,
  Rᵀ·v, off by the fix's velocity noise turned, Rᵀ·δv, and by what the attitude's error makes of
  turning it, D·e_Θ, D = ∂(Rᵀv)/∂Θ, whose columns are (∂R/∂Θᵢ)ᵀ·v: its covariance is
  Rᵀ·Σ·R + D·P_ΘΘ·Dᵀ, and with each state it does not replace D·P_Θs, the attitude's D·P_ΘΘ and the
  bias's D·P_Θb among them, where before they were let go.
- **A field's heading** is taken for the yaw (`take_heading`). The compass is levelled with the
  filter's roll and pitch, so the heading is off by G·e_tilt, G the compass's slope in them, 2.2 at
  the default origin's dip, and by one heading's own noise: the yaw's covariance is G·P_tilt·Gᵀ and
  that noise, and with the rest G·P_tilt,s.
- **The barometer is anchored again** (`anchor_again`) at the mean of the newest
  `pressure_readings` pressures refused, and at the down the filter has, carried back to their mean
  time by its velocity down. A step of the weather of 3 hPa puts every pressure 28.6 m of down from
  the anchor and has it refused for ever without this; with it, from 5 s on the pressures are taken
  again. The new account of down is off from the truth by what the filter's down was, as it reported
  it then, and by the new mean pressure's noise; the filter's down is off from that account by the
  noise and the walk since, and its covariances with the rest are let go.

At rest, a receiver that steps 10 m has its fixes refused from 3 s to 7.9 s, fifty of them, and the
fix of 8 s taken, 10.00 m away; from then on the fixes agree with it. A declination changed by
0.3 rad has every field refused for 5 s and then the compass's heading taken.

### Finding itself

It sends a status for every IMU reading from the first, and an estimate once it has found itself.
The vehicle may be moving, turning or climbing. Every mean it starts from is over one window of
time: the window begins with the first fix once every kind of reading has been heard, from which
the IMU's readings come without a gap, and has the pressure and the field of that fix's time; it
ends with the first fix after it has `pressure_readings` pressures, and the estimator starts at the
IMU reading that follows that fix. The IMU's readings in it are those after its first fix, each
the mean of its own interval. Were the windows apart, a sensor that came late would make the means
tell of different motions: in a 27° turn read exactly, with the pressures from 3 s and the IMU's
mean from the first fix, this estimator started 0.16 rad off in pitch and 0.34 in yaw, claiming
0.02; with the fields from 2 s, 0.145 rad off in yaw.

- **The attitude** turns two pairs of vectors, each known in the body's axes and in the world's:
  the specific force, the accelerometer's mean over the window in the body and the fixes' change of
  velocity over it, less gravity, in the world; and the magnetic field, the magnetometer's mean and
  the earth's at the origin on `date`, turned to the declination. TRIAD (Black, 1964) matches the
  specific force exactly and takes the turn about it from the field. Before they are averaged, each
  body reading is turned into the body's axes at the start, by what the gyroscope says the body
  turned from the reading's time to then: an IMU reading from the middle of its interval, along
  whose axes it is, and a field from its time. The world's mean specific force is the mean of the
  body's turned into the world by its attitude at each moment, which is the start's attitude times
  the mean of the body's readings so turned, exactly; and a field so turned is the start's own. So
  TRIAD gives the attitude at the start, and for a vehicle that turns, as for one that is still.
  Means not turned so, of vectors that turn with the body, lean from it by (rT)²/24 across the turn
  and more, 7 mrad at 0.5 rad/s over a second and 43 mrad at 1 rad/s: so did this estimator's start
  before, which took its attitude at the window's middle and carried it on by the mean rate.
- **North and east** are the newest fix's, carried to the start's time by its velocity; **the
  velocity** is the fix's, turned into the body's axes.
- **Down.** The fixes give down at their times, the origin's altitude less theirs, and its rate,
  their velocity down. A line fitted to their velocities, c + a·(t − t̄), carries their mean down to
  any time t by c·(t − t̄) + a·((t − t̄)² − v)/2, v the variance of their times. The barometer's mean
  pressure is anchored at the fixes' mean down carried to the pressures' times, with the standard
  air's slope there, and the start's down is it carried to the start's time. Carried by the mean
  climb alone, as before, a vehicle climbing at a steady acceleration a started 0.075·a·T² low,
  0.15 m at 2 m/s² for a window of a second; carried by the line it starts within a millimetre.
- **The gyroscope's bias** is zero: its mean reading is its bias only if the vehicle is not turning.

It does not start, and says why, from a window that ran more than twice as long as its pressures
and its first two fixes needed (a sensor stalled in it), from a fall, where the mean specific force
is under half a g by either account and so says nothing of the tilt, from a field along the specific
force, or at a pitch within 5° of the filter's limit, more than 75°: one at the limit would be taken
past it by the rounding of its first step, start again and do it again. The window then begins again
from its last fix. A gap
in the IMU's readings ends a window, and the next begins at a fix after the gap.

**Its covariance** is that of the start's errors against the receiver's and the barometer's
accounts (see What its covariance is of), worked out from the noise of every reading it starts from
and not typed: J·E·Jᵀ, with E the variances of 21 errors, each independent of the rest, and J how
the start follows each (`starting.rs`, `Errors`). They are the newest fix's white noise on north and
east; down's (below); the velocity noise of the newest fix and of the first; the mean specific
force's, of the accelerometer's density over the window, N²/T; the mean field's, a reading's over
the number of them; the gyroscope's bias; and what the gyroscope's white noise turned the readings
by, N_g²·T/3 on each axis, the mean of a walk over T. TRIAD's attitude follows them as a turn of the
body's axes δθ (R̂ = R·exp([δθ]×)): square to the specific force f it turns by f̂ × Δ/|f|, for Δ the
world's specific force's error, turned into the body's axes, less the body's; about f by
−((m·f̂)·(t·Δ)/|f| + t·ε_m)/|m⊥|, for t the unit vector along f × m, m⊥ the field square to f and ε_m
the field's error, the first part the tilt's, which the field's dip magnifies, and the second the
field's own. A test checks these slopes against finite differences of TRIAD at 200 attitudes. The
bias turns the readings by b times their age, b·T/2 on the whole. The angles follow δθ as S·δθ and
the body's velocity Rᵀ·v as Rᵀ·δv + [v]×·δθ: the velocity goes with the tilt through the newest
fix's velocity, which both are made of, and through the attitude.

At the defaults, still, over a window of a second, the tilt's deviation is
√(N²/T + 2σ_v²/T²)/g = √(1e-4 + 2e-4)/9.81 = 1.77 mrad, and the heading's own
σ_m/(√n·|m⊥|) = 4.59e-7/(√51·21.2e-6) = 3.0 mrad; with what the tilt makes of the compass,
tan 65.2° = 2.2 times it, the yaw's is near 5 mrad. Down's, against the barometer's account, is the
mean pressure's noise, the bias's walk since the anchor and the line's errors carrying the fixes'
mean down from the pressures' mean time to the start's, of the fixes' velocity noise: σ²/n in c and
σ²/Σ(t − t̄)² in a. The fixes' altitude is not among them: what it is off by is the barometer's
account's own, which the anchor carries.

A thousand starts each on sensors as the settings say, the accelerometer's bias drawn and counted,
the start's own NEES against the accounts at the reading it starts at has a mean of 12.02 at rest,
12.02 cruising at 5 m/s, 12.03 rising at 1 m/s and accelerating up at 2 m/s², and 12.02 turning at
0.5 rad/s at 10 m/s, banked 27°: a right
covariance's mean of a thousand is between 11.50 and 12.52 but one time in a thousand. Read
exactly, the 27° turn starts within 7e-8 rad of the truth, and at 1 rad/s within 4e-7.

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
are read with moves with it, and the tilt and its covariance run away. At rest on white sensors,
fixes stopping at 10 s, the mean NEES of sixteen runs 2, 5, 10, 15 and 20 s on was 11.9, 12.2, 28,
128 and 591 with the whole gain; with the gain kept to yaw and the bias about down it was 11.7,
10.5, 11.4, 10.3 and 11.6, in the band a consistent filter's is in (see The step). (Those were
measured before the accelerometer's bias was counted; counted, 5, 10 and 20 s on it is 10.0, 10.9
and 10.5.)

Why the bias about down is among s: near level the yaw turns with the gyroscope about down, so its
bias is what drifts the yaw between headings, and only the headings can find it. The biases about
front and right turn roll and pitch; correcting them from the heading would ask the compass for the
tilt again. Kept to the yaw alone, the bias it starts with and one that comes later are not found;
given all three biases, the outage and the noisy flights are no longer consistent.

**Its slopes are the filter's.** The heading is the field read, levelled; J and |G_b| are worked out
at the field the filter expects the body to read, the earth's turned into the body by its estimated
attitude (`measurements::heading`). Worked out at the field read, as they were before, they moved
with the reading's noise, and so did the gain: the gain's change times the noise is a push of a
steady mean, every reading, of the gain's share in the tilt times the noise's square over the
field's. With the tilt as sure as fixes make it, the share is small and nothing showed. With the
tilt unsure by a few milliradians, as the accelerometer's bias leaves it when it is counted, in the
manoeuvring flight on white sensors at 100 Hz, the magnetometer's noise alone gave the bias about
down a mean NEES of 6.1 at 45 s, 3.4 at 30 s, and 1.8 in a flight that only yaws; with the slopes at
the field expected, 0.05 in each. A test checks that a heading leaves the same covariance whatever
its noise.

### What its covariance is of

A receiver's error is not white. This workspace's wanders, as a first-order Gauss–Markov error of
steady deviation 1.56 m on north and on east and 2.97 m down and time constant 1100 s: a fix is a
few centimetres from the one before it and a metre or two from the truth. A barometer's bias walks,
by 1 Pa/√s. Twelve states have no state for either, and no tuning of white noises makes a filter of
them say honestly how far it is from the truth.

So the filter estimates the vehicle's motion as its receiver and its barometer see it. Its
covariance is of its error against their own accounts of where the vehicle is: the receiver's, the
truth and its slow error; and the barometer's, the down at which its model, anchored where it
started, expects the pressure it reads but for its white noise. Its noises are what makes one
reading differ from the next: a fix's white noise, `gnss_position_noise`; as process noise on north
and east, how fast the receiver's error wanders, σ·√(2/τ) per √s for a Gauss–Markov error of steady
σ and time constant τ, 0.066 m/√s at the defaults; and on down, how fast the barometer's bias walks
over the air's slope, 1/10.5 = 0.095 m/√s at the default origin. The gate, the gains and the way
back use that covariance. Down follows pressures as their noise and the walk let it: its own
variance after a pressure settles at 3.6e-3 m², 6 cm, which a test checks against the variance of
a walk seen so.

What it reports, the status's `variance` and `Roscopter::covariance`, adds what those accounts are
themselves off by (`report.rs`):

- on north and east, the receiver's steady variance, σ_h²;
- on down, the anchor's: the receiver's steady vertical variance where the barometer was anchored,
  not divided by the number of fixes averaged, since one slow error is in all of them; the mean
  pressure's noise, σ_b²/N over the slope squared, (0.038 m)² at the defaults; and the walk of the
  bias since, (walk/slope)²·(t − t_anchor). The mean of a walk read evenly over a span is as far
  from its value at the last reading as it walks in a third of the span, so t_anchor is the last
  pressure's time less a third of their span.

These do not depend on the filter's error against the accounts, so the variances add. At the start
the filter's down and the barometer's account share the mean pressure's noise and the walk to then,
which cancel in the estimate's error against the truth: the sum counts them twice, 0.01 m² against
the account's 8.8, until the pressures that follow have taken them out of the filter's.

A consistent filter's mean NEES of sixteen runs is between 8.37 and 16.44, one time in a thousand
outside, for twelve states, and between 0.22 and 2.58 for one. On this workspace's sensors at their
defaults, every error on, each made as the sensors crate makes it and the IMU read at 200 Hz, flying
ten minutes with the default settings, read half way between fixes, reported against the truth and
the filter's own against the accounts:

| Flight | 10 s | 1 min | 5 min | 10 min | without the bias counted |
| --- | --- | --- | --- | --- | --- |
| hovering | 12.8, 11.1 | 11.1, 9.0 | 13.1, 10.7 | 11.3, 9.3 | 34, 28, 32, 29 |
| cruising at 5 m/s | 12.7, 11.0 | 11.2, 9.1 | 13.0, 10.6 | 11.1, 9.1 | 32, 28, 31, 29 |
| swaying | 12.8, 11.1 | 11.0, 8.9 | 13.0, 10.6 | 11.4, 9.4 | 29, 26, 30, 28 |
| turning at 1 rad/s at 5 m/s, banked 27° | 15.1, 13.4 | 12.3, 10.2 | 14.4, 11.9 | 12.9, 10.8 | 40, 161, 262, 258 |
| turning at 2 rad/s at 5 m/s, banked 45° | 13.7, 11.9 | 13.1, 11.0 | 14.1, 11.6 | 12.1, 10.1 | 49, 228, 559, 688 |

Every minute between is in the band too, 11.1 to 15.8 and 8.9 to 13.9. Down's reported, against
the truth, is 2.02 at 10 s and 1.99, 2.18, 1.96, 1.94, 1.69, then 1.49 to 1.64 at each minute.
Down's is high because the runs' draws of the receiver's vertical error where it was anchored are:
those sixteen draws are 1.99 times their variance, a sample one in a hundred would beat, and the
walk, which adds 0.009 m² a second, brings it down. Read as a fix is taken, the filter's own is
lower: this receiver has no white noise, so a fix is exactly its account, and the filter, which
allows each fix its centimetre, is then fifty times surer of north and east than it says.

### The accelerometer's bias

The accelerometer reads the specific force and its bias, the same in every reading: this
workspace's is drawn evenly from ±0.05 m/s², a deviation of 0.029 m/s². Twelve states have none for
it, and fixes cannot tell it from a tilt: held still, a bias b reads as a tilt of b/g, 2.9 mrad,
and through the field's dip as 2.2 times that of yaw, and it moves the velocity besides. Taken for
nothing, it left the filter claiming a tilt and a yaw two to four times surer than they were, and in
a steady turn worse: a tilt that is off by b/g, held against the turn at ω, reads as a rate error
δθ×ω, which the filter takes for its gyroscope's bias (the table above, without it).

So the filter considers it, as it considers a held reading's error across a gap (`filter.rs`,
`Considered`): it carries Γ, how its state's error follows the bias, and has what the bias does,
Γ·V·Γᵀ, in its covariance, without estimating it. A start's Γ is its slope in the mean specific force
it started from (`starting.rs`); each step adds G_f·dt to it, G_f the columns of the step's slope
for the specific force, and the covariance gains G_f·V·G_fᵀ·dt² and the covariance of that with
what the bias had already done; a correction or a take carries Γ as it carries the state's error.
`accelerometer_bias_deviation` is the sensors crate's, 0.05/√3 m/s². What it claims, and what it is
off by, on this workspace's sensors at 400 Hz, rms over sixteen runs from 10 s to ten minutes, every
0.1 s, the bias counted and not:

| Flight | roll, mrad | pitch, mrad | yaw, mrad | velocity front, right and down, mm/s |
| --- | --- | --- | --- | --- |
| hovering, counted | 3.0 of 3.2 | 2.5 of 3.2 | 6.3 of 6.7 | 7.1 of 7.1, 7.2 of 7.1, 8.6 of 9.1 |
| hovering, not | 3.0 of 1.3 | 2.5 of 1.3 | 6.3 of 2.2 | 7.1 of 7.1, 7.2 of 7.1, 11.2 of 6.1 |
| swaying, counted | 2.9 of 3.1 | 2.4 of 3.0 | 4.8 of 5.1 | 11.8 of 12.4, 12.9 of 13.7, 12.3 of 13.1 |
| swaying, not | 3.0 of 1.3 | 2.5 of 1.3 | 5.8 of 2.2 | 13.0 of 8.1, 14.8 of 8.3, 14.5 of 7.3 |
| turning at 1 rad/s, counted | 1.9 of 2.0 | 1.9 of 2.0 | 3.0 of 3.1 | 8.1 of 8.5, 17.5 of 18.0, 14.1 of 14.2 |
| turning at 1 rad/s, not | 2.8 of 1.3 | 2.2 of 1.3 | 2.8 of 1.8 | 7.7 of 7.3, 15.5 of 12.4, 17.0 of 8.5 |
| turning at 2 rad/s, counted | 1.5 of 1.5 | 1.5 of 1.5 | 2.3 of 2.6 | 8.2 of 8.4, 13.8 of 15.2, 13.1 of 13.5 |
| turning at 2 rad/s, not | 2.4 of 1.3 | 4.9 of 1.2 | 4.6 of 1.4 | 8.2 of 7.5, 31.8 of 10.2, 13.7 of 7.8 |

In the turns, counted, the errors themselves are less: the filter no longer takes the bias's tilt
for its gyroscope's bias. It costs a sensor that has none: the filter then claims a tilt and a yaw
less sure than they are, as the bias would leave them. Hovering, swaying and turning at 1 rad/s on
this workspace's sensors without the accelerometer's bias, the mean NEES is still 10.7 to 13.3, and
no state's mean share is under 0.06, of the yaw hovering: a deviation four times its error. A test
holds it to 0.03.

When the receiver is silent, nothing holds the bias's tilt, and the velocity runs off by it.
Hovering on this workspace's sensors, silent from a minute in, the mean NEES of 32 runs is 12.1,
11.8, 11.3 and 11.0 five, ten, fifteen and twenty seconds on, the vertical velocity off by 0.080 m/s
rms where it claims 0.080, and when the fixes return not one is refused. Uncounted, the review
measured the vertical velocity off by 0.29 m/s where 0.033 was claimed, and every fix refused for
5 s after in 27% of hovers.

### The step

The state takes a step of Heun's method, x + (f(x, u) + f(x + f(x, u)·dt, u))·dt/2, where Euler's
x + f(x, u)·dt is ROScopter's. For a reading that is its interval's mean, Heun's is right to the
second order: halving dt quarters what a step leaves out, where Euler's halves it. Read exactly in a
flight that accelerates every way and turns about every axis at up to 0.3 rad/s, from 5 s on:

| IMU | level position | down | velocity | attitude |
| --- | --- | --- | --- | --- |
| 100 Hz | 1.1e-5 m | 4.0e-6 m | 6.6e-6 m/s | 5.6e-6 rad |
| 200 Hz | 2.9e-6 m | 1.0e-6 m | 1.7e-6 m/s | 1.4e-6 rad |
| 400 Hz | 7.5e-7 m | 2.6e-7 m | 4.2e-7 m/s | 3.5e-7 rad |

With Euler's step the level position's was 0.56 and 0.29 mm at 200 and 400 Hz; down's, along the
barometer's straight line, 1.8 mm at any rate. On white sensors as noisy as the
settings say, the accelerometer's bias among them, the mean NEES of sixteen runs at 5, 10, 20 and
30 s into that flight is 11.5 to 13.1 at 100 Hz, 11.3 to 12.1 at 200 Hz and 10.3 to 11.0 at 400 Hz,
and at rest 9.7 to 11.0. With Euler's step it was 13.9 to 17.0 at 100 Hz, before the bias was
counted. Those trials' settings are the defaults with no slow error of the receiver and no walks,
since their sensors have none. An IMU whose rate does not divide the world's is as consistent: 400 Hz
on a world of 1000 Hz, and 300, 250 and 150 Hz on one of 400 Hz, give 10.6 to 13.2 at those times.

The covariance is carried by the Jacobian of Heun's step itself, Φ = I + dt·(A + Ã)/2 + dt²·Ã·A/2,
with A the motion's at the state the step starts from and Ã at the end of an Euler step from there,
so that what it had is carried as far as the state is. What a step adds to it is first order: it
gains (Q + G·N·Gᵀ)·dt, for Q the states' densities, N the IMU's, and G at the state the step starts
from, the step's slope in its reading to the first order, where Heun's own is
G·dt + (Ã·G + G̃)·dt²/2. At 400 Hz the difference is 3.6e-5 of what a step adds.

### Settings

Anything left out keeps its default, and a name that is no setting is refused. `triq change
<runtime>/<node> '<json>'` changes the settings it names and leaves the rest; `triq set` gives
all of them, and what it leaves out is its default again. New settings take
effect from the next reading, but for `accelerometer_bias_deviation`, which the filter takes when it
starts and keeps until it starts again; a new origin starts the estimator again. Every white noise is a
deviation a reading in the unit of what it is the noise of, but for the IMU's, which are densities;
a walk is a density per √s. The defaults are this workspace's sensors' at theirs
(`algorithms/sensors`, at their rates: the IMU at 400 Hz, the receiver at 10, the barometer at 100
and the magnetometer at 50), so that with nothing set the estimator is as sure as it should be of a
vehicle that has them. ROScopter's `params/estimator.yaml` is beside them, converted to these
units: ROScopter predicts by its timer, 390 Hz there, and adds its process noise scaled by dt², each
converted here to the density that gives the same covariance step at 400 Hz.

| Setting | Default | From this workspace's sensors | ROScopter's |
| --- | --- | --- | --- |
| `origin` | 40.2463724°, −111.6474138°, 1387 m | `earth::Origin`'s: the GNSS sensor's must be the same | |
| `date` | 2025.0 | the magnetometer's: WMM2025's epoch; checked even with a `declination` | |
| `declination` | `null`: the field's at the origin on `date` | | `declination: -1000000.` (use the model) |
| `pressure_readings` | 100 | | `baro_calibration_count` 100 |
| `gate` | 10 standard deviations | chosen; see below | none |
| `longest_gap` | 0.2 s | chosen: two fixes' time; what a held reading misses grows as the square of the gap, and past this the estimator starts again sooner than it would put right what the hold missed | |
| `jerk` | 6 m/s³ | a deviation: the root mean square of the most changeable flight these tests fly, tossing, on its largest axis, 5.9 m/s³ (see The gap) | |
| `angular_acceleration` | 1.3 rad/s² | the same of tossing's rates, 1.28 rad/s² | |
| `lost_after` | 5 s | PX4's 5 s to 7 s | |
| `accelerometer_noise` | 0.01 m/s² per √Hz | `accelerometer_noise_density` | `accel_process_noise` 0.24525 m/s² a reading: 0.0123 per √Hz |
| `gyroscope_noise` | 0.00113 rad/s per √Hz | `gyroscope_noise_density` | `gyro_process_noise` 0.13 °/s a reading: 1.13e-4 per √Hz |
| `gyroscope_bias_walk` | 2e-5 rad/s per √s | `gyroscope_bias_walk` | `bias_process_noise` 1e-12 a step: 5e-8 per √s |
| `gnss_horizontal_sigma`, `gnss_vertical_sigma` | 1.5575 m, 2.9666 m | `horizontal_sigma`, `vertical_sigma` | none: its fixes are white; `pos_process_noise` 9e-7 and `alt_process_noise` 1e-3 a step, 4.7e-5 and 1.6e-3 m/√s, on north and east and on down |
| `gnss_error_time_constant` | 1100 s | `error_time_constant` | |
| `gnss_position_noise` | 0.01 m | chosen: the receiver has none, and a fix is not taken for exact | `sigma_n_gps`, `sigma_e_gps` 0.01 m |
| `gnss_velocity_noise` | 0.01, 0.01, 0.01 m/s | `velocity_noise_density` 0.0031623 m/s per √Hz, at 10 Hz | `sigma_vn_gps`, `sigma_ve_gps`, `sigma_vd_gps` 0.007, 0.007, 0.01 m/s |
| `barometer_noise` | 4 Pa | `noise_density` 0.4 Pa per √Hz, at 100 Hz | `sigma_static_press` 10 Pa |
| `barometer_bias_walk` | 1 Pa per √s | `bias_walk` | none |
| `magnetometer_noise` | 4.589e-7 T on each axis | `error_sigma` 1.2141e-7 T of time constant `error_time_constant` 1/7 s, as the white noise it amounts to at 50 Hz: σ·√(2τ·f) | `sigma_mag` 0.004, a fraction of the field: 2.025e-7 T, for the C++ divides the reading by its length first (`ecd.cpp:170`, `:345`), and the field at the default origin on the default date is 50.624 µT |
| `heading_noise` | 0 rad | nothing besides the field moves the heading | `sigma_tilt_mag` 0.0035 rad |
| `bias_deviation` | 2.887e-3 rad/s | `gyroscope_bias_range` 0.005 rad/s, drawn evenly: over √3 | `bias_x_initial_cov` 1e-4: 0.01 rad/s |
| `accelerometer_bias_deviation` | 2.887e-2 m/s² | `accelerometer_bias_range` 0.05 m/s², drawn evenly: over √3 | none: its velocity and attitude process noises stand in for it |

Velocity and attitude have no process noise: they move as the IMU says, and the IMU's noise is
`accelerometer_noise` and `gyroscope_noise`. ROScopter's `vel_horizontal_process_noise` and
`vel_vertical_process_noise`, 1e-3 a step, and `roll`, `pitch` and `yaw_process_noise`, 1e-4, stand
for what its model misses; this one counts the accelerometer's bias instead (see The
accelerometer's bias).

A Gauss–Markov error of steady σ and time constant τ read at f is alike from one reading to the next
by e^(−1/(τ·f)), 0.87 for the magnetometer. Its spectrum at the slow end is 2σ²τ, which white noise
of a deviation r a reading at f has when r²/f is that: r = σ·√(2τ·f). A filter's heading follows its
fields over seconds, far longer than the magnetometer's error takes to wander, so that is the noise
it sees.

Every number must be finite: the starting deviations, a fix's noises, the gate, the receiver's time
constant and the times more than 0; the other noises, the receiver's deviations and the walks 0 or
more; `pressure_readings` 1 or more; a declination from −π to π; and `date` within the field
model's years, even with a declination given. Settings that are not are refused by name.

The noise of a reading of the IMU at f hertz is its density times √f; a walk adds its square times
the seconds the step takes. So what a second adds to the covariance is the same at any IMU rate,
where ROScopter's, scaled by dt², halves when the rate doubles.

**The gate.** A filter whose covariance is right refuses a good reading at 10 standard deviations
with a chance of 1.5e-23 for one number and 5.3e-20 for a fix's five. At 5, as PX4 gates its fixes,
those are 5.7e-7 and 1.4e-4; but a filter whose noise settings are half what the sensors' are sees
every innovation twice as large, and at 5 refuses 28% of good fixes, at 10 one in 7 000. So 10
refuses what no noise explains, a fix 500 m away, a barometer that jumps a hundred metres, and
leaves the rest to the filter. ROScopter accepts every finite reading, and clamps how far one
pressure may move the height (`baro_measurement_gate`, 1.35 m a reading).

## `estimator_gps_height`

The same estimator with one thing changed: what says where down is. Its ports, its settings and
its status are `estimator_roscopter`'s, so it is made, wired and set the same way:

```sh
triq spawn <runtime> estimator_gps_height <name> --params '<what the other was given>'
```

ROScopter's own reads the GPS's altitude once, to anchor its barometer as it starts, and from then
has its height from pressures alone. So its height is off by what the altitude was off by then, and
stays so; the barometer's bias walks on top of that, without end; and a GPS good to centimetres
does nothing for it. Moved by hand to another height, it takes the change in pressure for a change
in the weather.

This one reads the altitude of every fix. Neither sensor is taken for the truth. Each has a slow
error, and each error is a state of the filter, after the vehicle's twelve (`model.rs`):

| State | What | How it moves |
| --- | --- | --- |
| 12 | how far the barometer's account of down, the down at which its anchor's curve has the pressure it reads, is from down | it walks as the barometer's bias does: `barometer_bias_walk` over the air's slope, 0.095 m/√s at the defaults |
| 13 | how far the GPS's altitude, as a down, is from down | a Gauss–Markov error of `gnss_vertical_sigma` and `gnss_error_time_constant`: it moves as σ·√(2/τ), 0.126 m/√s at the defaults, and keeps e^(−dt/τ) of itself each step, so that it stays about nothing |

Down is then the truth, and nothing moves it but the vehicle. A pressure is read at down and the
barometer's error together, and a fix's altitude at down and the GPS's error together, with a fix's
`gnss_position_noise`. The filter weighs the two: over seconds it believes whichever wanders less,
and over the GPS's time constant it leans on the GPS, whose error comes back to nothing where the
barometer's walks away. `estimator_roscopter` carries the same two states and does not use them:
each stays at nothing, and no reading of it touches them.

What it does differently, each in `tests/roscopter/gps_height.rs` or by hand in
`tests/corrections.rs`:

- **It starts** with down from its fixes, and as unsure of it as the GPS is of its altitude, 2.97 m;
  the estimate of each slow error starts at nothing and is as unsure. What it does know is how the
  sensors differ: down and the GPS's error together to 3 mm, the mean of the fixes' own noise, and
  down and the barometer's error together to 7 cm, the mean pressure's.
- **It reports** the filter's own variance for down. North and east are still the receiver's
  account, with the receiver's steady variance added; down has no account to add.
- **A fix is one reading.** Where its altitude is refused, its north, east and velocity are not put
  in either, so the lock-out counts it as refused.
- **A fix taken for the truth** is taken for how high the vehicle is too: down is the altitude less
  the GPS's error as the filter has it. The barometer's account of down is not the fix's to move,
  so the barometer's error takes up the difference.
- **Pressures refused for `lost_after`** do not anchor the barometer again. The anchor stays where
  it was for good, and what the barometer is off by is taken from the newest pressures: the down
  its curve has them at, less the filter's down.
- **A vehicle moved 20 m up at once**, as one moved by hand in a physics world is, has every fix
  and pressure refused for `lost_after`; then the two ways back are taken, in either order, and its
  height is as right as it was before. ROScopter's own stays 20 m under.

How far the height is from the truth, hovering on this workspace's sensors at their defaults, as
the root mean square of 32 runs, with what each reports as its deviation after it:

| | 2 min | 10 min | 30 min | 1 hour |
| --- | --- | --- | --- | --- |
| `estimator_gps_height` | 3.29 m, 2.88 | 3.02 m, 2.63 | 2.43 m, 2.20 | 2.09 m, 1.83 |
| `estimator_roscopter` | 4.00 m, 3.16 | 4.49 m, 3.79 | 6.25 m, 5.02 | 6.36 m, 6.45 |

How far that error moved from where it was ten seconds in, which is what a height measured from
where a vehicle stood would be off by: 0.87, 1.24, 2.09 and 2.48 m at those times, where
ROScopter's own moved 1.11, 2.42, 4.87 and 5.35 m.

**How long it remembers what it was off by.** Whoever measures heights from where a vehicle
stood takes what the height was off by there for what it is off by later. That is less and less
so: the receiver's slow error comes back to nothing over its 1100 s. But the barometer does not
know of that, and holds the estimate to where it was for as long as its own bias has not walked
as far: of a change the receiver sees, the filter takes the share λ = q²/(q² + 2σ²/τ), with q
the barometer's walk, 0.0953 m/√s, and σ·√(2/τ) the receiver's. So the estimate lets go of what
it was off by at λ/τ a second, and its memory is τ/λ = τ + 2σ²/q² = 3038 s (`height_memory` of
its settings): t seconds on, e^(−t/3038) of what the height was off by is still in it. Over 256
runs, hovering, the share left was 0.97, 0.80 and 0.59 after one, ten and thirty minutes, where
that says 0.98, 0.82 and 0.55.

How far the height then is from what such a memory expects of it, `height_error_after` works
out, with the two sensors weighed as they are for how far the height has moved, and it is never
more than the receiver's own 2.97 m, however long. Held to for good, what was learned leaves
the height as far off in the end as the receiver's error at two times differ, 4.2 m; and let go
of over the receiver's own 1100 s, which is too soon, no nearer than held for good for the
first half hour.

| After | Held for good: worked out, flown | Let go of over 3038 s: worked out, flown | Let go of over 1100 s, flown |
| --- | --- | --- | --- |
| 1 min | 0.59 m, 0.52 | 0.58 m, 0.51 | 0.51 |
| 10 min | 1.77 m, 1.34 | 1.69 m, 1.20 | 1.37 |
| 30 min | 2.76 m, 1.96 | 2.44 m, 1.51 | 1.92 |
| 1 hour | 3.34 m, 2.30 | 2.77 m, 1.51 | 1.87 |
| 2 hours | 3.72 m, 2.61 | 2.92 m, 1.44 | 1.57 |
| however long | 4.20 m | 2.97 m | |

Flown it is nearer than worked out, more so the longer the flight: the filter knows besides that
the receiver's error is about nothing, and its height against the truth, 3.03 m off where it
starts, is 2.70 m off after ten minutes and 1.57 m after two hours.

Those 32 runs' draws of the GPS's vertical error are large, 3.66 m where 256 runs' are 3.03 m: over
the 256, down's error squared over its reported variance is 1.05 at 10 s and 1.04 two minutes on,
and ROScopter's own 1.05 and 1.09. Neither kind refused one fix or one pressure in the hour. With
this GPS the height is still metres off, and what the second kind gains is that its error stops
growing. With a GPS good to 2 cm level and 4 cm in height, and every other error as the settings
say, sixteen runs two minutes after they start are 0.05 m off in height where ROScopter's own are
1.23 m off.

The mean NEES of sixteen runs on this workspace's sensors, as What its covariance is of has them
for the first kind: what it reports against the truth, in its band for twelve states, 8.37 to
16.44; and the filter's own fourteen against what its covariance is of, north and east against the
receiver's account, down against the truth, and each slow error against what its sensor's account
of down is truly off by, in its band for fourteen, 10.05 to 18.77:

| Flight | 10 s | 1 min | 5 min | 10 min |
| --- | --- | --- | --- | --- |
| hovering | 12.8, 14.3 | 11.1, 11.6 | 13.2, 13.4 | 11.4, 12.2 |
| cruising at 5 m/s | 12.7, 14.2 | 11.2, 11.7 | 12.9, 13.1 | 11.4, 12.2 |
| swaying | 12.8, 14.4 | 11.0, 11.5 | 14.0, 14.2 | 11.4, 12.2 |
| turning at 1 rad/s at 5 m/s, banked 27° | 15.1, 16.6 | 12.2, 12.8 | 14.9, 15.1 | 13.6, 14.4 |
| turning at 2 rad/s at 5 m/s, banked 45° | 13.7, 15.2 | 13.1, 13.6 | 13.9, 14.1 | 11.9, 12.6 |

What it does not do: north and east are the receiver's account still, as in the first kind; a
state for each of their slow errors would be honest and would move nothing, since nothing else says
where north and east are. And a fix whose altitude alone is bad costs its north and east too, for
as long as it is refused.

## Limits

- **Euler angles.** The state keeps roll, pitch and yaw, as ROScopter's does, and their rates grow
  as 1/cos(pitch). The filter works to 80° of pitch, where they are 5.8 times the body's rates. A
  prediction or correction that would take the pitch past 80° is not made: a correction is refused;
  a prediction cannot be, and the estimator starts again and says why. It starts only at a pitch of
  75° or less: pitched more, it waits, and says why once a second. A filter that keeps a quaternion
  would have no such place.
- **North, east and down are the receiver's and the barometer's.** The filter knows where the
  vehicle is no better than they do, and says so in what it reports (see What its covariance is
  of). The receiver's error is taken to walk at σ·√(2/τ) per √s: its pull back, which moves it
  x/τ, 1.4 mm/s at a deviation of 1.56 m, is left out. A state for each error is the full answer:
  `estimator_gps_height` has one for the barometer's and one for the receiver's altitude, and its
  down is the truth as well as the two know it.
- **The barometer's model is the standard air's**, scaled so that its pressure where it was anchored
  is what it read (`measurements::pressure`): weather that scales the air's pressure at every height
  alike is read right, and 300 m up down is the truth to a centimetre, where along the slope at the
  anchor it was 4.5 m off. What it scales and is the barometer's own bias it scales too: a bias of
  b is off by b·(P(h)/P(h₀) − 1) over the slope, 1.8 m for 500 Pa at 300 m up. Its noise and the walk
  of its bias are turned into metres by the slope where it was anchored, which changes by 1% a
  hundred metres.
- **The gate can lock out for `lost_after`.** A filter more than `gate` standard deviations wrong by
  its own covariance refuses the readings that would put it right, until the way back takes them;
  until then `rejected_*` climbs at the sensor's rate.
- **The heading does not correct the tilt.** It is a consider state for the compass (see The
  heading's gain): without fixes the tilt is held by the IMU and the start alone, and its variance
  grows as its error does. At rest on white sensors, the accelerometer's bias drawn and counted,
  the outage is consistent for thirty seconds: a mean NEES of 10.0, 10.9, 10.5, 11.6 and 13.6 five,
  ten, twenty, twenty-five and thirty seconds on.
- **A long outage outgrows the linearisation.** Thirty-five, forty and fifty seconds without fixes,
  at rest on white sensors, the mean NEES is 19.0, 21.0 and 85. Before the accelerometer's bias was
  counted it was so from twenty-five seconds, 19.5, and then down and the vertical velocity were
  consistent alone, 1.2 and 2.1 of 2, and so was the rest, 8.1 and 7.7 of 10: what was wrong was the
  covariance between them. This workspace's gyroscope walks the tilt by 1.1 mrad/√s, and half a
  minute of it leaves the horizontal velocity a metre a second off, so the Jacobians, taken at the
  estimate, tie down's rate to the tilt by a velocity the vehicle does not have, and down is known
  to centimetres where north and east are known to metres. With ROScopter's gyroscope noise, a
  tenth of this, the same outage was 10.1 to 12.7 to thirty seconds.
- **The step needs a reading that is its interval's mean.** An IMU that reads the instant at its
  end, or the mean of a shorter time, as an IMU read more slowly than the world steps does, gives a
  first-order error again, of the order of what the motion changes over half an interval.
- **The IMU's readings must all arrive.** A reading the node never hears is lost. triq's queue
  is the sending output's, `#[port(queue = N)]`; an input may ask for less with `depth`, not more.
  The IMU sensor's `reading` output keeps 256 for each input (`algorithms/sensors/src/imu/node.rs`),
  0.64 s at 400 Hz, so a node held up longer than that by a busy machine loses IMU readings, and
  crosses them as a gap, or starts again past the longest.
- **Every other IMU reading lost is not seen as a gap.** The intervals are then exactly twice the
  usual one, each reading is taken for the mean over twice its own time, and the estimator says
  nothing (the node's count of lost readings does). The fourth review measured, over 32 runs, a
  mean NEES of 16.7 and 15.5 at 10 and 60 s of an aggressive flight where it is 12.9 and 11.1 with
  every reading, and 14.7 against 12.5 hovering. triq's queue does not lose readings so: it loses
  the oldest together.
- **A receiver whose lateness wanders about one IMU interval** has the late ones of its fixes
  refused, half of them if every other one is 3 ms late at 400 Hz, and nothing is said: each fix
  in time starts the count of late ones again. The covariance stays honest.
- **The heading's noise is worked out at the field expected, with its slopes.** A magnetometer in
  a field weaker or stronger than the model's, by 0.7 or 1.3, has its heading's noise taken half
  or 1.7 times what it is (the fourth review's measure). Taking the noise from the level part of
  the field read, and the slopes from the field expected, would mend it; this workspace's
  magnetometer reads the model's field.
- **A late receiver cannot be used.** A reading is put in only if it comes before the IMU reading
  after its time is stepped to: a receiver whose fixes come more than one IMU interval after their
  time, as one with a `latency` of 3 ms does at 400 Hz, has every fix refused, and the estimator
  says so after `lost_after`. Putting late readings in where they belong needs a history of the
  states to go back to, which another estimator is to have.
- **The magnetometer's error is taken for white noise**, of the deviation it amounts to at 50 Hz
  (see Settings): at another rate, `magnetometer_noise` is σ·√(2τ·f) at that one.
- **The accelerometer's bias is counted, not estimated** (see The accelerometer's bias): the tilt
  is known no better than b/g, and the yaw no better than the dip makes of that, however long it
  flies. Its walk is not counted: 2e-4 m/s² per √s is 4.9e-3 m/s² in ten minutes, a sixth of the
  bias's deviation, and the consistency tests run with it.
- **The IMU is at the body's origin, along its axes**, and the receiver's antenna there too. The
  estimate is of whatever the IMU rides.
- **A magnetometer with an offset, or a wrong declination.** The magnetometer is taken to read the
  earth's field alone. This workspace's has no offset; every real one has, and the third review
  measured what one does: a hard-iron offset of 5 µT starts it 0.1 rad off in yaw while it claims 2
  to 5 mrad, and it stays so, a mean NEES of 1,185 to 2,835; in an aggressive flight the fixes are
  then refused, and the fix's way back is taken 4.2 times a minute, with jumps of 2 to 4 m and
  1 m/s. A declination 0.3 rad wrong: jumps of 5 to 12 m every 5 s.
- **Settings that disagree with the sensors.** Nothing checks the settings against what the sensors
  do. The review measured, in a hover: a receiver ten times worse than its settings, a mean NEES of
  500 to 700, a way back every 8 to 10 s, the roll 59 mrad and the yaw 0.14 rad off; its velocity's
  noise alone ten times worse, the attitude 4° off; a barometer that walks ten times faster, down's
  NEES 4.7 rising to 9.3.
- **A start in a sharp turn** is at the edge of what its linearisation holds: turning at 2 rad/s
  banked 45°, the review measured the mean NEES of a thousand starts at 13.04, just outside its band;
  here, with the accelerometer's bias counted and the heading's slopes at the field expected, it is
  12.24, inside the band of 11.50 to 12.52, and at 1 rad/s banked 45° 12.10.
- **A take is a jump nobody is told of but by the node's error.** `Motion` has no count of them: a
  controller following the estimate sees it move by the take, metres and metres a second, at once.
- **What the estimate is off by**, on this workspace's sensors at their defaults with every error
  on: the review measured, over 200 seeds and ten minutes, north 1.55 m rms (5.1 at worst), east
  1.65 (5.8) and down 3.35 (11.3), the receiver's and the barometer's own, and the velocity 6.5 mm/s
  hovering. The tilt and the yaw, measured here for this round over sixteen runs from 10 s to ten
  minutes with the bias counted: hovering, roll 3.0 mrad rms, pitch 2.5 and yaw 6.3; swaying 2.9,
  2.4 and 4.8; turning at 1 rad/s 1.9, 1.9 and 3.0; at 2 rad/s 1.5, 1.5 and 2.3 (see The
  accelerometer's bias). Over 200 seeds the fourth review measured hovering 3.09, 3.19 and 6.66 mrad
  rms (9.8, 10.3 and 21.4 at worst), turning at 1 rad/s 1.93, 1.99 and 3.02, and at 2 rad/s 1.47,
  1.52 and 2.42: sixteen runs understate the hover's pitch by a fifth.

## Files

```
src/lib.rs               offer(), the kinds' names
src/model.rs             the state, how it moves with an IMU reading, its Jacobians; what says where down is
src/measurements.rs      what a fix, a barometer and a compass should read, their Jacobians
src/filter.rs            the prediction, the correction, and what it considers: a held reading, the accelerometer's bias
src/gap.rs               the time between IMU readings, and a filter predicted across it
src/corrections.rs       each sensor's correction, from its message, and taking a fix or a heading for the truth
src/readings.rs          the readings held in time order until the IMU reaches them, and those refused
src/lockout.rs           the lock-out, and the way back from it
src/waiting.rs           what it waits for, said: readings that come late, and sensors that have not come
src/report.rs            the estimate as a Motion, the status, and the covariance against the truth
src/starting.rs          what a start gathers, and the filter and barometer's anchor it starts from
src/settings.rs          the settings every estimator of this filter shares, checked; how far its height moves, and how long it remembers
src/roscopter.rs         Roscopter: time and order, for either kind
src/roscopter/node.rs    the two nodes: ports, and reading the inputs in order
src/bin/                 the program that offers the kinds
tests/model.rs           the motion against rigid-body kinematics, and its Jacobians against finite differences
tests/measurements.rs    each sensor's expectation against its geometry, and its Jacobian against finite differences
tests/filter.rs          a correction, a prediction and a gap held by hand, refusals, the covariance at two rates
tests/corrections.rs     each correction, and each way back, by hand
tests/readings.rs        the readings held, in order, and those refused
tests/lockout.rs         the lock-out's clocks, and the pressures it anchors again at
tests/gap.rs             the IMU's usual interval, and what is a gap
tests/triad.rs           the start's attitude from two vectors, and its slopes against finite differences
tests/roscopter/         the estimator flown by a source of readings made as this workspace's
                         sensors make theirs: starting, estimating, consistency, timing, refusing,
                         waiting; and gps_height, what the second kind does that the first does not
tests/offer.rs           the node over triq: a status from the first reading, a backlog, refusals, notes, readings lost;
                         and the second kind in the first's place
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
state after it. Here the state takes Heun's step (see The step), and the covariance its Jacobian,
I + dt·(A + Ã)/2 + dt²·Ã·A/2: a test of one step turning has north move with the yaw by the mean
of its slopes where the step starts and where an Euler step ends, −0.25·sin 0.05 m a radian, where A
at the start alone, as this crate took it before, has none, and A at the end, as the references
take it, twice that. A second test checks the second-order term: a pitch error moves north by
g·θ·dt²/2 in one step, and nothing else does.

**The process noise** (`ekf.cpp:83`) is (Q + G·Qu·Gᵀ)·dt², so the filter is a different filter at
every IMU rate. Here each state's noise is a density, which integrated over a step adds Q·dt, and
the IMU's is a density N, whose reading held over a step has the variance N/dt and adds G·N·Gᵀ·dt.
ROScopter's numbers converted so (the Settings table) make one step at 400 Hz ROScopter's step,
which a test checks; another checks that the covariance a second on is the same at 200 and 400 Hz,
and another that the estimator's, half a minute on, is. The defaults are this workspace's sensors',
not ROScopter's, and Q is not ROScopter's: it is what the receiver's error, the barometer's bias and
the gyroscope's bias wander by. The C++'s vertical velocity noise reads the horizontal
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
first fix, with the heading of the untilted field, and its starting covariance is settings. Here, as
above, every mean is over one window, the attitude is TRIAD's from the specific force and the field,
each body reading turned into the body's axes at the start, the velocity and position are the
fixes', down is carried by a line fitted to their climb, and the covariance is worked out from what
those readings' noises make of the start, which a Monte Carlo of a thousand starts in each of four
flights checks.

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
