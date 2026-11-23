//! Sensors of every kind given one seed: their errors are unrelated, as if each had a seed of
//! its own.
use glam::DVec3;
use triq_algorithm_sensors::{
    Barometer, BarometerSettings, Gnss, GnssSettings, Imu, ImuSettings, Magnetometer, MagnetometerSettings,
};
use triq_message_types as wire;
use triq_models::earth::{self, Origin, Place};

const SEED: u64 = 5;
const READINGS: u32 = 3000;

/// The mounts of a body with one mount, at rest at the origin, at reading `n` of 10 a second.
fn mounts(n: u32) -> wire::Mounts {
    let at_rest = wire::Motion { time: f64::from(n) * 0.1, specific_force: [0.0, 0.0, -9.81], ..wire::Motion::ORIGIN };
    wire::Mounts::new(&[at_rest])
}

/// Each reading's error, axis after axis, in the order the numbers are drawn.
fn errors<R>(
    mut read: impl FnMut(&wire::Mounts) -> Result<Option<R>, String>,
    error: impl Fn(R) -> Vec<f64>,
) -> Result<Vec<f64>, String> {
    let mut errors = Vec::new();
    for n in 0..READINGS {
        errors.extend(read(&mounts(n))?.map(&error).ok_or("no reading")?);
    }
    Ok(errors)
}

/// How far each of `errors` moved from the one before: what a walk draws.
fn moves(errors: Vec<f64>, axes: usize) -> Vec<f64> {
    errors.iter().zip(&errors[axes..]).map(|(before, after)| after - before).collect()
}

/// How alike two runs of numbers with mean 0 are, from -1 to 1, over their first `count`.
fn correlation(a: &[f64], b: &[f64], count: usize) -> f64 {
    let (a, b) = (&a[..count], &b[..count]);
    let products: f64 = a.iter().zip(b).map(|(a, b)| a * b).sum();
    let squares = |values: &[f64]| values.iter().map(|value| value * value).sum::<f64>();
    products / (squares(a) * squares(b)).sqrt()
}

#[test]
fn the_errors_of_every_kind_of_sensor_of_one_seed_are_unrelated() -> Result<(), String> {
    // Only errors made of a new draw each reading: white noise, a walk's moves, and Gauss–Markov
    // errors whose time constant is far below the tenth of a second between readings.
    let imu = ImuSettings {
        seed: SEED,
        hz: 10.0,
        accelerometer_bias_range: 0.0,
        accelerometer_bias_walk: 0.0,
        accelerometer_noise_density: 0.0,
        gyroscope_bias_range: 0.0,
        gyroscope_bias_walk: 0.0,
        gyroscope_noise_density: 0.0,
        ..ImuSettings::default()
    };
    let accelerometer =
        |reading: wire::Imu| vec![reading.acceleration[0], reading.acceleration[1], reading.acceleration[2] + 9.81];
    let gyroscope = |reading: wire::Imu| reading.angular_rate.to_vec();
    let barometer = BarometerSettings {
        seed: SEED,
        hz: 10.0,
        bias_range: 0.0,
        bias_walk: 0.0,
        noise_density: 0.0,
        ..BarometerSettings::default()
    };
    let pressure = earth::air(Origin::default().altitude)?.pressure;
    let gnss = GnssSettings {
        seed: SEED,
        hz: 10.0,
        horizontal_sigma: 0.0,
        vertical_sigma: 0.0,
        error_time_constant: 1e-6,
        velocity_noise_density: 0.0,
        ..GnssSettings::default()
    };
    let place = |reading: &wire::Gnss| Place {
        latitude: reading.latitude,
        longitude: reading.longitude,
        altitude: reading.altitude,
    };
    let magnetometer =
        MagnetometerSettings { seed: SEED, hz: 10.0, error_time_constant: 1e-6, ..MagnetometerSettings::default() };
    let field = earth::magnetic_field(Place::from(Origin::default()), 2025.0)?;

    let mut streams: Vec<(&str, Vec<f64>)> = Vec::new();
    let mut sensor = Imu::new(ImuSettings { accelerometer_noise_density: 0.01, ..imu })?;
    streams.push(("the accelerometer's noise", errors(|m| sensor.read(m), accelerometer)?));
    let mut sensor = Imu::new(ImuSettings { accelerometer_bias_walk: 0.01, ..imu })?;
    streams.push(("the accelerometer's walk", moves(errors(|m| sensor.read(m), accelerometer)?, 3)));
    let mut sensor = Imu::new(ImuSettings { gyroscope_noise_density: 0.01, ..imu })?;
    streams.push(("the gyroscope's noise", errors(|m| sensor.read(m), gyroscope)?));
    let mut sensor = Imu::new(ImuSettings { gyroscope_bias_walk: 0.01, ..imu })?;
    streams.push(("the gyroscope's walk", moves(errors(|m| sensor.read(m), gyroscope)?, 3)));
    let mut sensor = Barometer::new(BarometerSettings { noise_density: 1.0, ..barometer })?;
    streams
        .push(("the barometer's noise", errors(|m| sensor.read(m), |r: wire::Barometer| vec![r.pressure - pressure])?));
    let mut sensor = Barometer::new(BarometerSettings { bias_walk: 1.0, ..barometer })?;
    let walked = errors(|m| sensor.read(m), |r: wire::Barometer| vec![r.pressure - pressure])?;
    streams.push(("the barometer's walk", moves(walked, 1)));
    let mut sensor = Magnetometer::new(magnetometer)?;
    let error = |r: wire::Magnetometer| (DVec3::from_array(r.field) - field).to_array().to_vec();
    streams.push(("the magnetometer's error", errors(|m| sensor.read(m), error)?));
    let mut sensor = Gnss::new(GnssSettings { velocity_noise_density: 0.1, ..gnss })?;
    let read = |m: &wire::Mounts| sensor.read(m).map(|sent| sent.into_iter().next());
    streams.push(("the receiver's velocity noise", errors(read, |r: wire::Gnss| r.velocity.to_vec())?));
    let mut sensor = Gnss::new(GnssSettings { horizontal_sigma: 1.0, vertical_sigma: 1.0, ..gnss })?;
    let read = |m: &wire::Mounts| sensor.read(m).map(|sent| sent.into_iter().next());
    let position =
        |r: wire::Gnss| Origin::default().position(place(&r)).expect("a reading is a place").to_array().to_vec();
    streams.push(("the receiver's position error", errors(read, position)?));

    // Were two of them drawn from one stream, their numbers would be the same, but for scale and
    // for where each starts: a process that starts steady, or steps by 0 at its first reading,
    // draws a reading's worth before its first new one. So each pair is compared at offsets of
    // up to 8 numbers either way. Two unrelated runs of n numbers have a correlation of 0 with a
    // standard error of 1/√n; it is allowed five.
    let count = 2800;
    let allowed = 5.0 / (count as f64).sqrt();
    for (i, (name, a)) in streams.iter().enumerate() {
        for (other, b) in streams.iter().skip(i + 1) {
            for offset in 0..=8 {
                for (first, second) in [(&a[offset..], &b[..]), (&a[..], &b[offset..])] {
                    let r = correlation(first, second, count);
                    assert!(r.abs() <= allowed, "{name} and {other} are {r} alike, {offset} numbers apart");
                }
            }
        }
    }
    Ok(())
}

#[test]
fn the_constant_biases_of_every_kind_of_one_seed_are_unrelated_over_many_seeds() -> Result<(), String> {
    // A constant bias is drawn once, so a seed gives one of each. Over 2000 seeds, the first axis
    // of each, drawn from a range of 1, is unrelated to every other's: were two drawn from one
    // stream they would be the same number for every seed. Two unrelated runs of n have a
    // correlation of 0 with a standard error of 1/√n; it is allowed five.
    let seeds = 2000;
    let imu = ImuSettings {
        hz: 10.0,
        accelerometer_bias_range: 0.0,
        accelerometer_bias_walk: 0.0,
        accelerometer_noise_density: 0.0,
        gyroscope_bias_range: 0.0,
        gyroscope_bias_walk: 0.0,
        gyroscope_noise_density: 0.0,
        ..ImuSettings::default()
    };
    let barometer =
        BarometerSettings { bias_range: 1.0, bias_walk: 0.0, noise_density: 0.0, ..BarometerSettings::default() };
    let pressure = earth::air(Origin::default().altitude)?.pressure;
    let (mut accelerometer, mut gyroscope, mut barometers) = (Vec::new(), Vec::new(), Vec::new());
    for seed in 0..seeds {
        let reading = |settings: ImuSettings| -> Result<wire::Imu, String> {
            Ok(Imu::new(ImuSettings { seed, ..settings })?.read(&mounts(0))?.ok_or("no reading")?)
        };
        accelerometer.push(reading(ImuSettings { accelerometer_bias_range: 1.0, ..imu })?.acceleration[0]);
        gyroscope.push(reading(ImuSettings { gyroscope_bias_range: 1.0, ..imu })?.angular_rate[0]);
        let read = Barometer::new(BarometerSettings { seed, ..barometer })?.read(&mounts(0))?.ok_or("no reading")?;
        barometers.push(read.pressure - pressure);
    }
    let allowed = 5.0 / (seeds as f64).sqrt();
    let biases =
        [("the accelerometer's", &accelerometer), ("the gyroscope's", &gyroscope), ("the barometer's", &barometers)];
    for (i, (name, a)) in biases.iter().enumerate() {
        for (other, b) in biases.iter().skip(i + 1) {
            let r = correlation(a, b, seeds as usize);
            assert!(r.abs() <= allowed, "{name} and {other} biases are {r} alike");
        }
    }
    Ok(())
}
