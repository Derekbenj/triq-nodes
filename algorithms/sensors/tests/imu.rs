//! The inertial measurement unit: what it reads of a mount with no errors and with each of them,
//! when it reads, and what it refuses. The mounts are made as a body makes them, by
//! `triq_models::mount`, and stepped in an ordinary loop at a world's rate.
use glam::DVec3;
use serde_json::json;
use std::f64::consts::FRAC_PI_2;
use std::ops::RangeInclusive;
use triq_algorithm_sensors::{Imu, ImuSettings};
use triq_message_types as wire;
use triq_models::Motion;
use triq_models::mount::{self, Mount};

const G: f64 = 9.81;

/// Settings with no errors at all.
fn perfect() -> ImuSettings {
    ImuSettings {
        accelerometer_bias_range: 0.0,
        accelerometer_bias_walk: 0.0,
        accelerometer_noise_density: 0.0,
        gyroscope_bias_range: 0.0,
        gyroscope_bias_walk: 0.0,
        gyroscope_noise_density: 0.0,
        ..ImuSettings::default()
    }
}

/// A body at rest on level ground: its accelerometer feels one g, upward.
fn at_rest() -> Motion {
    Motion { specific_force: DVec3::new(0.0, 0.0, -G), ..Motion::default() }
}

/// How `motion` moves at `time`, on the wire.
fn wired(time: f64, motion: Motion) -> wire::Motion {
    wire::Motion {
        time,
        position: motion.position.to_array(),
        velocity: motion.velocity.to_array(),
        attitude: motion.attitude.to_array(),
        rates: motion.rates.to_array(),
        specific_force: motion.specific_force.to_array(),
    }
}

/// The mounts of a body with one mount, which moves as `motion` at `time`.
fn mounts(time: f64, motion: Motion) -> wire::Mounts {
    wire::Mounts::new(&[wired(time, motion)])
}

/// The time of step `n` of a world of `hz` steps a second, as a world counts it.
fn step(n: u32, hz: f64) -> f64 {
    f64::from(n) * (1.0 / hz)
}

/// What `imu` reads of a mount at rest, over `seconds` of a world of `world` steps a second.
fn run(imu: &mut Imu, world: f64, seconds: f64) -> Result<Vec<wire::Imu>, String> {
    let steps = (seconds * world).round() as u32;
    let mut readings = Vec::new();
    for n in 0..=steps {
        readings.extend(imu.read(&mounts(step(n, world), at_rest()))?);
    }
    Ok(readings)
}

/// The accelerometer's and the gyroscope's errors, one axis at a time, of readings at rest.
fn errors(readings: &[wire::Imu]) -> ([Vec<f64>; 3], [Vec<f64>; 3]) {
    let at_rest = at_rest().specific_force.to_array();
    let accelerometer =
        std::array::from_fn(|axis| readings.iter().map(|r| r.acceleration[axis] - at_rest[axis]).collect());
    let gyroscope = std::array::from_fn(|axis| readings.iter().map(|r| r.angular_rate[axis]).collect());
    (accelerometer, gyroscope)
}

/// `estimate` is within five standard errors of `expected`.
fn near(what: &str, estimate: f64, expected: f64, standard_error: f64) {
    let allowed = 5.0 * standard_error;
    assert!((estimate - expected).abs() <= allowed, "{what} is {estimate}, not {expected} ± {allowed}");
}

fn mean_square(values: &[f64]) -> f64 {
    values.iter().map(|value| value * value).sum::<f64>() / values.len() as f64
}

fn close(a: [f64; 3], b: [f64; 3]) -> bool {
    (DVec3::from_array(a) - DVec3::from_array(b)).length() < 1e-12
}

/// What a mount feels over step `n` of a world, as its mounts says: a mean over that step,
/// different at every step and not along a line, so that a mean of some steps is none of them.
fn felt_at(n: u32) -> DVec3 {
    let k = f64::from(n) / 100.0;
    DVec3::new(k, k * k, -G)
}

/// How fast a mount turns over step `n` of a world, as a mean over that step.
fn turning_at(n: u32) -> DVec3 {
    let k = f64::from(n) / 100.0;
    DVec3::new(-k * k, 0.5 * k, k)
}

/// The mounts of a body with one mount, at step `n` of a world of `world` steps a second.
fn stepped(n: u32, world: f64) -> wire::Mounts {
    mounts(step(n, world), Motion { specific_force: felt_at(n), rates: turning_at(n), ..Motion::default() })
}

/// Whether `reading` is, with no errors, the mean over `steps` of what the mount felt and how it
/// turned, the steps all as long.
fn mean_of(reading: &wire::Imu, steps: RangeInclusive<u32>) -> bool {
    let count = f64::from(steps.end() - steps.start() + 1);
    let felt = steps.clone().map(felt_at).sum::<DVec3>() / count;
    let turned = steps.map(turning_at).sum::<DVec3>() / count;
    close(reading.acceleration, felt.to_array()) && close(reading.angular_rate, turned.to_array())
}

#[test]
fn with_no_errors_a_mount_at_rest_reads_one_g_up_and_no_turning_at_the_mounts_time() -> Result<(), String> {
    let reading = Imu::new(perfect())?.read(&mounts(2.5, at_rest()))?;
    assert_eq!(reading, Some(wire::Imu { time: 2.5, acceleration: [0.0, 0.0, -G], angular_rate: [0.0; 3] }));
    Ok(())
}

#[test]
fn with_no_errors_a_mount_turned_a_quarter_turn_feels_gravity_along_another_of_its_axes() -> Result<(), String> {
    // Pitched up, the mount's front is up, and it feels the one g along its front. Rolled to the
    // right, its right is down and up is to its left.
    let pitched = Mount { pitch: FRAC_PI_2, ..Mount::default() };
    let rolled = Mount { roll: FRAC_PI_2, ..Mount::default() };
    for (mount, felt) in [(pitched, [G, 0.0, 0.0]), (rolled, [0.0, -G, 0.0])] {
        let motion = mount::at(&mount, &at_rest(), DVec3::ZERO);
        let reading = Imu::new(perfect())?.read(&mounts(0.0, motion))?.ok_or("no reading")?;
        assert!(close(reading.acceleration, felt), "{mount:?} reads {:?}", reading.acceleration);
        assert_eq!(reading.angular_rate, [0.0; 3]);
    }
    Ok(())
}

#[test]
fn with_no_errors_a_mount_at_rest_reads_the_specific_force_it_has_not_gravitys() -> Result<(), String> {
    // ROSflight's read gravity alone below 0.05 m/s. A body that starts upward at one g from rest
    // is still for that moment, and its mount feels two g: it reads two g.
    let starting_up = Motion { specific_force: DVec3::new(0.0, 0.0, -2.0 * G), ..Motion::default() };
    let reading = Imu::new(perfect())?.read(&mounts(0.0, starting_up))?.ok_or("no reading")?;
    assert_eq!(reading.acceleration, [0.0, 0.0, -2.0 * G]);
    Ok(())
}

#[test]
fn with_no_errors_a_mount_on_a_turning_body_reads_its_rates_and_the_pull_to_the_middle() -> Result<(), String> {
    // A turntable at 3 rad/s about down, and a mount on it a metre in front of the middle: it is
    // pulled toward the middle at ω²r = 9 m/s², besides the one g up.
    let turning = Motion { rates: DVec3::new(0.0, 0.0, 3.0), ..at_rest() };
    let motion = mount::at(&Mount { position: [1.0, 0.0, 0.0], ..Mount::default() }, &turning, DVec3::ZERO);
    let reading = Imu::new(perfect())?.read(&mounts(0.0, motion))?.ok_or("no reading")?;
    assert!(close(reading.acceleration, [-9.0, 0.0, -G]), "{:?}", reading.acceleration);
    assert_eq!(reading.angular_rate, [0.0, 0.0, 3.0]);
    Ok(())
}

#[test]
fn read_slower_than_the_world_steps_an_imu_reads_the_mean_of_the_steps_since_its_reading_before() -> Result<(), String>
{
    // Each mounts says what its mount felt and how it turned over its world's step, as a mean.
    // At 100 Hz on a world of 400 Hz a reading is of four steps: with every error at zero it is
    // the mean of the four since the reading before, not the last of them. At 400 Hz it is each
    // step's own. Its first is what the first mounts it hears says.
    for (hz, every) in [(100.0, 4), (400.0, 1)] {
        let mut imu = Imu::new(ImuSettings { hz, ..perfect() })?;
        let mut read = Vec::new();
        for n in 0..=40 {
            read.extend(imu.read(&stepped(n, 400.0))?.map(|reading| (n, reading)));
        }
        let at: Vec<u32> = read.iter().map(|(n, _)| *n).collect();
        assert_eq!(at, (0..=40).step_by(every as usize).collect::<Vec<u32>>());
        for (n, reading) in &read {
            let steps = if *n == 0 { 0..=0 } else { n + 1 - every..=*n };
            assert!(mean_of(reading, steps), "{reading:?} at step {n}, {hz} Hz");
        }
    }
    Ok(())
}

#[test]
fn read_at_a_rate_of_no_whole_number_of_steps_an_imu_reads_the_mean_of_the_steps_since_its_reading_before()
-> Result<(), String> {
    // At 150 Hz on a world of 400 Hz it reads at steps 0, 3, 6, 8, 11, …: three steps and then
    // two. Each reading is the mean of the steps since the one before, so a second of readings,
    // each taken to hold for the time since the one before, sums to what the second of mounts
    // summed to, each mounts holding for its step.
    let mut imu = Imu::new(ImuSettings { hz: 150.0, ..perfect() })?;
    let (mut last, mut readings) = (0, 1);
    let (mut felt, mut turned) = (DVec3::ZERO, DVec3::ZERO);
    imu.read(&stepped(0, 400.0))?.ok_or("no first reading")?;
    for n in 1..=400 {
        let Some(reading) = imu.read(&stepped(n, 400.0))? else { continue };
        assert!(mean_of(&reading, last + 1..=n), "{reading:?} at step {n}");
        let held = reading.time - step(last, 400.0);
        felt += DVec3::from_array(reading.acceleration) * held;
        turned += DVec3::from_array(reading.angular_rate) * held;
        (last, readings) = (n, readings + 1);
    }
    assert_eq!(readings, 151);
    let dt = 1.0 / 400.0;
    assert!((felt - (1..=400).map(felt_at).sum::<DVec3>() * dt).length() < 1e-12, "{felt}");
    assert!((turned - (1..=400).map(turning_at).sum::<DVec3>() * dt).length() < 1e-12, "{turned}");
    Ok(())
}

#[test]
fn after_a_gap_in_the_mounts_the_first_after_it_stands_for_all_of_it() -> Result<(), String> {
    // A mounts says what happened over its own step, and of the steps lost before it nothing is
    // known: it is taken to hold for all the time since the mounts heard before it. At 100 Hz on a
    // world of 400 Hz, with steps 5 and 6 lost, the reading at step 8 is of step 7 held for three
    // steps and step 8 for one. Mounts of the same moment as the last, step 7 heard twice, hold
    // for no time at all.
    let mut imu = Imu::new(ImuSettings { hz: 100.0, ..perfect() })?;
    let mut read = Vec::new();
    for n in [0, 1, 2, 3, 4, 7, 7, 8] {
        read.extend(imu.read(&stepped(n, 400.0))?);
    }
    assert_eq!(read.len(), 3);
    let felt = (felt_at(7) * 3.0 + felt_at(8)) / 4.0;
    let turned = (turning_at(7) * 3.0 + turning_at(8)) / 4.0;
    assert!(close(read[2].acceleration, felt.to_array()) && close(read[2].angular_rate, turned.to_array()));
    // With steps 9 to 12 lost, the reading due at step 12 is read late, at step 13, of step 13
    // alone.
    let late = imu.read(&stepped(13, 400.0))?.ok_or("no reading after the gap")?;
    assert!(mean_of(&late, 13..=13), "{late:?}");
    Ok(())
}

#[test]
fn an_imu_first_heard_late_or_after_its_world_started_again_reads_only_what_it_heard_since() -> Result<(), String> {
    // Its first reading has no reading before it: it is what the first mounts it hears says.
    // First heard at step 9, it reads step 9's own, and then the mean of the four steps after.
    let mut imu = Imu::new(ImuSettings { hz: 100.0, ..perfect() })?;
    let mut read = Vec::new();
    for n in 9..=15 {
        read.extend(imu.read(&stepped(n, 400.0))?);
    }
    assert_eq!(read.iter().map(|reading| reading.time).collect::<Vec<f64>>(), [step(9, 400.0), step(13, 400.0)]);
    assert!(mean_of(&read[0], 9..=9) && mean_of(&read[1], 10..=13), "{read:?}");
    // The world starts again. Steps 14 and 15, heard since the last reading, were of the world
    // before: the new world's first reading is its step 0 alone, and the next the mean of 1 to 4.
    for n in 0..=4 {
        read.extend(imu.read(&stepped(n, 400.0))?);
    }
    assert_eq!(read.len(), 4);
    assert!(mean_of(&read[2], 0..=0) && mean_of(&read[3], 1..=4), "{read:?}");
    Ok(())
}

#[test]
fn a_constant_bias_is_the_same_in_every_reading_and_at_every_rate() -> Result<(), String> {
    let settings = ImuSettings { accelerometer_bias_range: 0.6, gyroscope_bias_range: 0.25, ..perfect() };
    let fast = run(&mut Imu::new(ImuSettings { hz: 400.0, ..settings })?, 400.0, 1.0)?;
    let slow = run(&mut Imu::new(ImuSettings { hz: 10.0, ..settings })?, 400.0, 1.0)?;
    let first = (fast[0].acceleration, fast[0].angular_rate);
    for reading in fast.iter().chain(&slow) {
        assert_eq!((reading.acceleration, reading.angular_rate), first);
    }
    let (accelerometer, gyroscope) = errors(&fast[..1]);
    assert!(accelerometer.iter().chain(&gyroscope).all(|bias| bias[0] != 0.0), "{first:?}");
    Ok(())
}

#[test]
fn each_instrument_draws_its_bias_from_its_own_range_and_its_own_stream() -> Result<(), String> {
    // Of 20 seeds, 60 biases of each instrument, one an axis.
    let (mut accelerometer, mut gyroscope) = (Vec::new(), Vec::new());
    for seed in 0..20 {
        let settings = ImuSettings { seed, accelerometer_bias_range: 0.6, gyroscope_bias_range: 0.25, ..perfect() };
        let reading = Imu::new(settings)?.read(&mounts(0.0, at_rest()))?.ok_or("no reading")?;
        let (a, g) = errors(&[reading]);
        accelerometer.extend(a.into_iter().flatten());
        gyroscope.extend(g.into_iter().flatten());
    }
    // Each is within its own range, and the accelerometer's fill more of it than the gyroscope's
    // range: that none of 60 is beyond 0.25 of 0.6 has a chance of (0.25/0.6)^60, about 1e-23.
    assert!(accelerometer.iter().all(|bias| bias.abs() <= 0.6), "{accelerometer:?}");
    assert!(accelerometer.iter().any(|bias| bias.abs() > 0.25), "{accelerometer:?}");
    assert!(gyroscope.iter().all(|bias| bias.abs() <= 0.25), "{gyroscope:?}");
    // Drawn from one stream, each pair would have the same sign. Drawn from two, that all 60 have
    // has a chance of 2^-60.
    assert!(accelerometer.iter().zip(&gyroscope).any(|(a, g)| a.signum() != g.signum()));
    Ok(())
}

#[test]
fn white_noise_has_the_variance_its_density_gives_at_the_imus_rate() -> Result<(), String> {
    // Densities of 0.01 m/s² and 0.002 rad/s per √Hz give a variance of N²·hz per reading:
    // 0.04 and 0.0016 at 400 Hz, 0.01 and 0.0004 at 100 Hz. Of n readings, the mean square of
    // each axis has a standard error of σ²·√(2/n).
    let settings = ImuSettings { accelerometer_noise_density: 0.01, gyroscope_noise_density: 0.002, ..perfect() };
    let count = 8000.0;
    for hz in [400.0, 100.0] {
        let readings = run(&mut Imu::new(ImuSettings { hz, ..settings })?, 400.0, count / hz)?;
        let (accelerometer, gyroscope) = errors(&readings);
        for (name, density, axes) in [("accelerometer", 0.01, accelerometer), ("gyroscope", 0.002, gyroscope)] {
            let variance = density * density * hz;
            for values in axes {
                let what = format!("the {name}'s variance at {hz} Hz");
                near(&what, mean_square(&values), variance, variance * (2.0 / values.len() as f64).sqrt());
            }
        }
    }
    Ok(())
}

#[test]
fn a_walking_bias_wanders_as_far_in_a_second_at_any_rate() -> Result<(), String> {
    // Densities of 0.5 m/s² and 0.2 rad/s per √s: in each second the bias moves by a normal
    // number of variance q², 0.25 and 0.04, whether it is stepped 400 times a second or 20. Over
    // 600 seconds and three axes, the mean square of those moves has a standard error of
    // q²·√(2/1800).
    let settings = ImuSettings { accelerometer_bias_walk: 0.5, gyroscope_bias_walk: 0.2, ..perfect() };
    let seconds = 600;
    for hz in [400.0, 20.0] {
        let readings = run(&mut Imu::new(ImuSettings { hz, ..settings })?, 400.0, f64::from(seconds))?;
        let each_second: Vec<wire::Imu> = readings.into_iter().step_by(hz as usize).collect();
        assert_eq!(each_second.len(), seconds as usize + 1);
        assert!((each_second[seconds as usize].time - f64::from(seconds)).abs() < 1e-9);
        let (accelerometer, gyroscope) = errors(&each_second);
        for (name, density, axes) in [("accelerometer", 0.5, accelerometer), ("gyroscope", 0.2, gyroscope)] {
            let moves: Vec<f64> =
                axes.iter().flat_map(|values| values.windows(2).map(|pair| pair[1] - pair[0])).collect();
            let variance = density * density;
            let what = format!("the variance of the {name}'s move in a second at {hz} Hz");
            near(&what, mean_square(&moves), variance, variance * (2.0 / moves.len() as f64).sqrt());
        }
    }
    Ok(())
}

#[test]
fn the_same_seed_reads_the_same_and_another_seed_does_not() -> Result<(), String> {
    let read = |seed| run(&mut Imu::new(ImuSettings { seed, ..ImuSettings::default() })?, 400.0, 0.5);
    assert_eq!(read(1)?, read(1)?);
    assert_ne!(read(1)?, read(2)?);
    Ok(())
}

/// The times of what an IMU reading `hz` times a second reads over `seconds` of a world of
/// `world` steps a second.
fn read_at(hz: f64, world: f64, seconds: f64) -> Result<Vec<f64>, String> {
    let readings = run(&mut Imu::new(ImuSettings { hz, ..perfect() })?, world, seconds)?;
    Ok(readings.iter().map(|reading| reading.time).collect())
}

#[test]
fn an_imu_reads_once_a_period_of_the_mounts_time_whatever_the_worlds_rate() -> Result<(), String> {
    // At 10 Hz, on worlds of 400, 1000 and 30 steps a second: every 40th, 100th and 3rd step.
    for (world, every) in [(400.0, 40), (1000.0, 100), (30.0, 3)] {
        let expected: Vec<f64> = (0..=10).map(|n| step(n * every, world)).collect();
        assert_eq!(read_at(10.0, world, 1.0)?, expected, "on a world of {world} Hz");
    }
    Ok(())
}

#[test]
fn a_period_that_is_not_a_whole_number_of_steps_is_read_as_near_as_the_steps_allow_without_drifting()
-> Result<(), String> {
    // At 150 Hz on a world of 400 Hz the period is 2⅔ steps. Each reading is at the first step at
    // or after a multiple of 1/150 s: steps 0, 3 (7.5 ms, for 6.67), 6 (15, for 13.33), 8 (20,
    // for 20), 11, 14, 16 and so on. Over 10 s that is 1501 readings, each less than a step after
    // its multiple: none is lost to rounding and none comes early.
    let times = read_at(150.0, 400.0, 10.0)?;
    let first: Vec<f64> = [0, 3, 6, 8, 11, 14, 16].into_iter().map(|n| step(n, 400.0)).collect();
    assert_eq!(times[..7], first);
    assert_eq!(times.len(), 1501);
    for (k, time) in times.iter().enumerate() {
        let due = k as f64 / 150.0;
        assert!(*time > due - 1e-9 && *time < due + 1.0 / 400.0, "reading {k} is at {time} s, for {due} s");
    }
    Ok(())
}

#[test]
fn after_a_gap_in_the_mounts_the_first_is_read_late_for_the_last_time_missed_and_the_grid_goes_on() -> Result<(), String>
{
    // At 10 Hz, mounts at 0 and 0.1 s and then none until 0.55 s: of the grid's 0.2 to 0.5 s, only
    // the last is read, late, at 0.55 s. Then the grid goes on from where it was, not from 0.55 s:
    // 0.6 s is read, 0.65 s is not, and 0.7 s is.
    let mut imu = Imu::new(ImuSettings { hz: 10.0, ..perfect() })?;
    let mut times = Vec::new();
    for time in [0.0, 0.1, 0.55, 0.6, 0.65, 0.7] {
        times.extend(imu.read(&mounts(time, at_rest()))?.map(|reading| reading.time));
    }
    assert_eq!(times, [0.0, 0.1, 0.55, 0.6, 0.7]);
    Ok(())
}

#[test]
fn a_rate_above_the_worlds_reads_every_step() -> Result<(), String> {
    let expected: Vec<f64> = (0..=400).map(|n| step(n, 400.0)).collect();
    assert_eq!(read_at(1000.0, 400.0, 1.0)?, expected);
    Ok(())
}

#[test]
fn mounts_of_the_same_moment_as_the_last_are_passed_over() -> Result<(), String> {
    let mut imu = Imu::new(ImuSettings { hz: 1000.0, ..ImuSettings::default() })?;
    assert!(imu.read(&mounts(1.0, at_rest()))?.is_some());
    assert_eq!(imu.read(&mounts(1.0, at_rest()))?, None);
    assert!(imu.read(&mounts(1.0025, at_rest()))?.is_some());
    Ok(())
}

#[test]
fn time_that_goes_back_starts_the_imu_again_errors_and_all() -> Result<(), String> {
    // With every error: the world starts again, and its mounts read as they did the first time,
    // as a new IMU of the same seed reads them.
    let mut imu = Imu::new(ImuSettings::default())?;
    let first = run(&mut imu, 400.0, 1.0)?;
    let again = run(&mut imu, 400.0, 1.0)?;
    assert_eq!(first, again);
    assert_eq!(first, run(&mut Imu::new(ImuSettings::default())?, 400.0, 1.0)?);
    Ok(())
}

#[test]
fn a_mount_the_body_does_not_have_is_reported_and_not_read() -> Result<(), String> {
    let mut imu = Imu::new(ImuSettings { mount: 2, ..perfect() })?;
    let two = wire::Mounts::new(&[wired(0.0, at_rest()); 2]);
    let problem = imu.read(&two).err().ok_or("a body without mount 2 was read")?;
    assert!(problem.contains("mount 2"), "{problem}");
    // A body that has it is read, and mount 2 is the one read: the one pitched up.
    let pitched = mount::at(&Mount { pitch: FRAC_PI_2, ..Mount::default() }, &at_rest(), DVec3::ZERO);
    let three = wire::Mounts::new(&[wired(0.0, at_rest()), wired(0.0, at_rest()), wired(0.0, pitched)]);
    let reading = imu.read(&three)?.ok_or("no reading")?;
    assert!(close(reading.acceleration, [G, 0.0, 0.0]), "{:?}", reading.acceleration);
    Ok(())
}

#[test]
fn a_mount_whose_numbers_are_not_finite_is_reported_and_changes_nothing() -> Result<(), String> {
    // At 100 Hz on a world of 400 Hz, with every error. Step 4, when a reading is due, is broken
    // in one of its numbers: what is read is what an IMU reads that never heard step 4.
    let broken: [fn(&mut wire::Motion); 4] = [
        |motion| motion.time = f64::NAN,
        |motion| motion.position[1] = f64::INFINITY,
        |motion| motion.attitude[3] = f64::NAN,
        |motion| motion.specific_force[2] = f64::NEG_INFINITY,
    ];
    let settings = ImuSettings { hz: 100.0, ..ImuSettings::default() };
    for breaking in broken {
        let (mut imu, mut twin) = (Imu::new(settings)?, Imu::new(settings)?);
        let (mut read, mut read_by_twin) = (Vec::new(), Vec::new());
        for n in 0..=12 {
            let mut motion = wired(step(n, 400.0), at_rest());
            if n == 4 {
                breaking(&mut motion);
                let problem = imu.read(&wire::Mounts::new(&[motion])).err().ok_or("a broken mount was read")?;
                assert!(problem.contains("finite"), "{problem}");
                continue;
            }
            read.extend(imu.read(&wire::Mounts::new(&[motion]))?);
            read_by_twin.extend(twin.read(&wire::Mounts::new(&[motion]))?);
        }
        assert_eq!(read, read_by_twin);
        assert_eq!(read.len(), 4);
    }
    Ok(())
}

#[test]
fn the_defaults_are_the_references_noise_at_its_rate_and_the_biases_of_a_calibrated_imu() {
    // ROSflight's standalone_sim_params.yaml, for its IMU at 400 Hz: per reading, white noise of
    // σ 0.2 m/s² and 0.0226 rad/s, which is N·√400, and an accelerometer bias walk of 1e-5 m/s²,
    // which is q·√(1/400).
    let defaults = ImuSettings::default();
    let per_reading = (400.0_f64).sqrt();
    assert_eq!((defaults.mount, defaults.hz, defaults.seed), (0, 400.0, 0));
    assert!((defaults.accelerometer_noise_density * per_reading - 0.2).abs() < 1e-12);
    assert!((defaults.gyroscope_noise_density * per_reading - 0.0226).abs() < 1e-12);
    assert!((defaults.accelerometer_bias_walk / per_reading - 1e-5).abs() < 1e-17);
    // The reference's gyroscope bias does not wander. This one walks as an ADIS16448's does, whose
    // 1.94e-5 rad/s per √s the EuRoC set gives.
    assert_eq!(defaults.gyroscope_bias_walk, 2e-5);
    // What is left of a bias once a calibration at rest has taken it out, not the reference's raw
    // 0.6 m/s² and 0.25 rad/s, which its firmware calibrates away.
    assert_eq!((defaults.accelerometer_bias_range, defaults.gyroscope_bias_range), (0.05, 0.005));
}

#[test]
fn settings_left_out_keep_their_defaults_and_a_setting_that_is_none_is_refused() {
    let given: ImuSettings = serde_json::from_value(json!({ "hz": 200.0, "seed": 3 })).expect("these are settings");
    assert_eq!(given, ImuSettings { hz: 200.0, seed: 3, ..ImuSettings::default() });
    let misspelt = serde_json::from_value::<ImuSettings>(json!({ "accelerometer_nosie": 0.1 }));
    assert!(misspelt.is_err());
}

#[test]
fn settings_that_make_no_imu_are_refused_by_name() {
    let refused = [
        ("hz", ImuSettings { hz: 0.0, ..ImuSettings::default() }),
        ("hz", ImuSettings { hz: f64::INFINITY, ..ImuSettings::default() }),
        ("mount", ImuSettings { mount: 8, ..ImuSettings::default() }),
        ("accelerometer_bias_range", ImuSettings { accelerometer_bias_range: -0.1, ..ImuSettings::default() }),
        ("accelerometer_bias_walk", ImuSettings { accelerometer_bias_walk: f64::NAN, ..ImuSettings::default() }),
        ("accelerometer_noise_density", ImuSettings { accelerometer_noise_density: -1.0, ..ImuSettings::default() }),
        ("gyroscope_bias_range", ImuSettings { gyroscope_bias_range: -0.1, ..ImuSettings::default() }),
        ("gyroscope_bias_walk", ImuSettings { gyroscope_bias_walk: -0.1, ..ImuSettings::default() }),
        ("gyroscope_noise_density", ImuSettings { gyroscope_noise_density: f64::INFINITY, ..ImuSettings::default() }),
    ];
    for (name, settings) in refused {
        match Imu::new(settings) {
            Ok(_) => panic!("{settings:?} made an IMU"),
            Err(problem) => assert!(problem.contains(name), "{problem} does not name {name}"),
        }
    }
}
