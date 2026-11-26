//! The settings an estimator of this filter takes, checked when they arrive, and what the filter,
//! the corrections, the start and the report take from them.
use crate::corrections::SensorNoise;
use crate::filter::ProcessNoise;
use crate::measurements::PressureAnchor;
use crate::model::{BAROMETER_ERROR, Down, POSITION, RECEIVER_ERROR, State};
use crate::report::Accounts;
use crate::starting::StartSettings;
use nalgebra::{Rotation3, Vector3};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use triq_models::earth::{self, Origin, Place};

/// An estimator's settings: where it is on the earth, how its sensors err, how it starts, and
/// when it lets go of what it holds. Every estimator of this filter takes them: one with settings
/// of its own has these as a field of its settings, nested, since serde's `flatten` does not go
/// with `deny_unknown_fields`.
///
/// The defaults are this workspace's sensors at theirs (`algorithms/sensors`), so that the
/// estimator is as sure as it should be of a vehicle whose sensors are those, with nothing set.
/// Every white noise is a deviation a reading, in the unit of what it is the noise of, but for
/// the IMU's, which are densities; a walk is a density per √s.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings {
    /// Where on the earth the world's origin is: the satellite receiver's own setting, so that
    /// a fix and the estimate are measured from the same place.
    pub origin: Origin,
    /// The decimal year whose magnetic field at the origin gives the declination.
    pub date: f64,
    /// The magnetic declination in radians, positive east of north. Left out, or `null`, it is
    /// the field's at the origin on `date`.
    pub declination: Option<f64>,
    /// How many barometer readings it averages, at least, to calibrate the barometer as it starts.
    pub pressure_readings: u32,
    /// How far a reading may be from what the filter expects, in standard deviations of its
    /// innovation, √(νᵀS⁻¹ν). One further is refused.
    pub gate: f64,
    /// Seconds without an IMU reading it predicts across. A longer gap starts it again.
    pub longest_gap: f64,
    /// How fast the specific force may change, on each axis, in m/s³, as a deviation: what a
    /// reading held across a gap misses of the vehicle's acceleration and of its turning.
    pub jerk: f64,
    /// How fast the rates may change, about each axis, in rad/s², as a deviation.
    pub angular_acceleration: f64,
    /// Seconds for which every fix, or every field, may be refused before the estimator takes the
    /// newest for where it is and how it moves, or for its heading: the filter, not the sensor, is
    /// then the one that is wrong.
    pub lost_after: f64,
    /// The accelerometer's white noise: m/s² per √Hz.
    pub accelerometer_noise: f64,
    /// The deviation of the accelerometer's bias on each axis, m/s²: what a calibration leaves of
    /// it, the same in every reading. The filter has no state for it, and counts what it does to
    /// the state (see `filter::Considered`); its walk is not counted.
    pub accelerometer_bias_deviation: f64,
    /// The gyroscope's white noise: rad/s per √Hz.
    pub gyroscope_noise: f64,
    /// How fast the gyroscope's bias walks: rad/s per √s.
    pub gyroscope_bias_walk: f64,
    /// The steady deviation of the receiver's slow error on north and on east, in metres: a
    /// first-order Gauss–Markov error on each, which wanders over `gnss_error_time_constant`.
    pub gnss_horizontal_sigma: f64,
    /// The same, down.
    pub gnss_vertical_sigma: f64,
    /// Seconds.
    pub gnss_error_time_constant: f64,
    /// A fix's north and east besides the receiver's slow error, in metres: its white noise.
    pub gnss_position_noise: f64,
    /// A fix's velocity north, east and down, in m/s.
    pub gnss_velocity_noise: [f64; 3],
    /// Pascals.
    pub barometer_noise: f64,
    /// How fast the barometer's bias walks: Pa per √s.
    pub barometer_bias_walk: f64,
    /// Tesla, along each of the magnetometer's axes.
    pub magnetometer_noise: f64,
    /// Radians: the heading's noise besides what the field's makes of it.
    pub heading_noise: f64,
    /// Rad/s: how far the gyroscope's bias may be from zero, about each axis, when it starts.
    pub bias_deviation: f64,
}

impl Default for Settings {
    /// Each sensor's numbers are the sensors crate's at its defaults, and its rates: the IMU at
    /// 400 Hz, the receiver at 10, the barometer at 100 and the magnetometer at 50. The README
    /// sets them beside ROScopter's.
    fn default() -> Self {
        Self {
            origin: Origin::default(),
            // The magnetometer's own default: WMM2025's epoch.
            date: 2025.0,
            declination: None,
            // `baro_calibration_count`.
            pressure_readings: 100,
            gate: 10.0,
            // Two fixes' time. What a held reading misses grows as the square of the gap, and past
            // this it starts again sooner than it would put right what the hold had missed.
            longest_gap: 0.2,
            // Deviations, not the most: the root mean square of how fast the specific force and the
            // rates change along the body in the most changeable flight the tests fly, tossing, on
            // its largest axis, 5.9 m/s³ and 1.28 rad/s² (its most at any moment, 12.3 and 1.8). A
            // flight that changes less, as a hover, which changes nothing, is claimed less sure after
            // a gap than it is. The reference legs' most, 20 m/s³ and their snap over g, 10 rad/s²,
            // taken for deviations, claimed a hover's attitude after 0.2 s at 0.2 rad where it was a
            // few milliradians off.
            jerk: 6.0,
            angular_acceleration: 1.3,
            // PX4 takes a fix for its position after 5 s to 7 s of refusing them.
            lost_after: 5.0,
            accelerometer_noise: 0.01,
            // The accelerometer's bias is drawn evenly from ±0.05 m/s²: its deviation is that over
            // √3.
            accelerometer_bias_deviation: 0.05 / 3f64.sqrt(),
            gyroscope_noise: 0.00113,
            gyroscope_bias_walk: 2e-5,
            gnss_horizontal_sigma: 1.5575,
            gnss_vertical_sigma: 2.9666,
            gnss_error_time_constant: 1100.0,
            // The receiver has none; a centimetre, so that a fix is not taken for exact.
            gnss_position_noise: 0.01,
            // 0.0031623 m/s per √Hz, read at 10 Hz.
            gnss_velocity_noise: [0.01; 3],
            // 0.4 Pa per √Hz, read at 100 Hz.
            barometer_noise: 4.0,
            barometer_bias_walk: 1.0,
            // An error of steady deviation 1.2141e-7 T on each axis and time constant 1/7 s, read at
            // 50 Hz, as the white noise it amounts to: 1.2141e-7·√(2·50/7). A filter's heading
            // follows its fields over seconds, far longer than the error takes to wander.
            magnetometer_noise: 1.2141e-7 * (2.0 * 50.0 / 7.0f64).sqrt(),
            heading_noise: 0.0,
            // The gyroscope's bias is drawn evenly from ±0.005 rad/s: its deviation is that over √3.
            bias_deviation: 0.005 / 3f64.sqrt(),
        }
    }
}

impl Settings {
    /// Why these settings make no estimator, if they do not.
    pub fn check(&self) -> Result<(), String> {
        self.origin.check()?;
        if self.pressure_readings == 0 {
            return Err("pressure_readings is 0: it must be 1 or more".into());
        }
        let mut positive = vec![
            ("gate".to_string(), self.gate),
            ("longest_gap".to_string(), self.longest_gap),
            ("lost_after".to_string(), self.lost_after),
            ("gnss_error_time_constant".to_string(), self.gnss_error_time_constant),
            ("gnss_position_noise".to_string(), self.gnss_position_noise),
            ("bias_deviation".to_string(), self.bias_deviation),
        ];
        let indexed = |name: &str, values: &[f64]| -> Vec<(String, f64)> {
            values.iter().enumerate().map(|(index, value)| (format!("{name}[{index}]"), *value)).collect()
        };
        positive.extend(indexed("gnss_velocity_noise", &self.gnss_velocity_noise));
        for (name, value) in positive {
            if !(value.is_finite() && value > 0.0) {
                return Err(format!("{name} is {value}: it must be more than 0"));
            }
        }
        let noises = [
            ("accelerometer_noise", self.accelerometer_noise),
            ("accelerometer_bias_deviation", self.accelerometer_bias_deviation),
            ("gyroscope_noise", self.gyroscope_noise),
            ("gyroscope_bias_walk", self.gyroscope_bias_walk),
            ("jerk", self.jerk),
            ("angular_acceleration", self.angular_acceleration),
            ("gnss_horizontal_sigma", self.gnss_horizontal_sigma),
            ("gnss_vertical_sigma", self.gnss_vertical_sigma),
            ("barometer_noise", self.barometer_noise),
            ("barometer_bias_walk", self.barometer_bias_walk),
            ("magnetometer_noise", self.magnetometer_noise),
            ("heading_noise", self.heading_noise),
        ];
        for (name, value) in noises {
            if !(value.is_finite() && value >= 0.0) {
                return Err(format!("{name} is {value}: it must be 0 or more"));
            }
        }
        if let Some(declination) = self.declination
            && (declination.is_nan() || declination.abs() > PI)
        {
            return Err(format!("declination is {declination} rad: it must be from -π to π"));
        }
        earth::magnetic_field(Place::from(self.origin), self.date)
            .map(|_| ())
            .map_err(|problem| format!("date is {}: {problem}", self.date))
    }

    /// The process noise as the filter takes it, variances per second, where the barometer's
    /// pressure changes by `slope` pascals for each metre up.
    ///
    /// The filter's north and east are the receiver's account of where the vehicle is, which
    /// wanders from the truth as the receiver's slow error does: for a Gauss–Markov error of steady
    /// σ and time constant τ, σ·√(2/τ) per √s. Its down is the barometer's account, which wanders
    /// as the barometer's bias walks, over the slope. The gyroscope's bias walks at its own rate.
    /// Velocity and attitude move as the IMU says, and nothing else moves them.
    pub fn process(&self, slope: f64) -> ProcessNoise {
        let receivers = 2.0 * self.gnss_horizontal_sigma.powi(2) / self.gnss_error_time_constant;
        let barometers = (self.barometer_bias_walk / slope).powi(2);
        let bias = self.gyroscope_bias_walk.powi(2);
        let states = [receivers, receivers, barometers].into_iter().chain([0.0; 6]).chain([bias; 3]).chain([0.0; 2]);
        ProcessNoise {
            states: State::from_iterator(states),
            accelerometer: self.accelerometer_noise * self.accelerometer_noise,
            gyroscope: self.gyroscope_noise * self.gyroscope_noise,
            jerk: self.jerk * self.jerk,
            angular_acceleration: self.angular_acceleration * self.angular_acceleration,
            receiver_time_constant: f64::INFINITY,
        }
    }

    /// The same for an estimator that has its down from `down`. Where that is the barometer and
    /// the receiver's altitude both, down is the truth, and nothing moves it but the vehicle: the
    /// barometer's account of down wanders from it as its bias walks, over the slope; and the
    /// receiver's as its slow error does, σ·√(2/τ) per √s, forgetting itself over τ.
    pub fn process_as(&self, down: Down, slope: f64) -> ProcessNoise {
        let mut noise = self.process(slope);
        if down == Down::Both {
            let (barometers, time_constant) = (noise.states[POSITION + 2], self.gnss_error_time_constant);
            noise.states[POSITION + 2] = 0.0;
            noise.states[BAROMETER_ERROR] = barometers;
            noise.states[RECEIVER_ERROR] = 2.0 * self.gnss_vertical_sigma.powi(2) / time_constant;
            noise.receiver_time_constant = time_constant;
        }
        noise
    }

    /// The noise of the sensors besides the IMU, and the gate, as the corrections take them.
    pub fn sensors(&self) -> SensorNoise {
        SensorNoise {
            gnss_position: self.gnss_position_noise,
            gnss_velocity: self.gnss_velocity_noise,
            barometer: self.barometer_noise,
            barometer_walk: self.barometer_bias_walk,
            magnetometer: self.magnetometer_noise,
            heading: self.heading_noise,
            gate: self.gate,
        }
    }

    /// What the receiver's and the barometer's own accounts of where the vehicle is are off by,
    /// with the barometer anchored at `anchor`.
    pub fn accounts<'a>(&self, anchor: &'a PressureAnchor) -> Accounts<'a> {
        let horizontal = self.gnss_horizontal_sigma.powi(2);
        Accounts { horizontal, barometers: Some((anchor, self.barometer_bias_walk)) }
    }

    /// How far the height of an estimator that reads the receiver's altitude all the way
    /// ([`Down::Both`]) moves from where it was, `seconds` on, as a deviation in metres: what
    /// whoever measures heights from where a vehicle started must allow for.
    ///
    /// The barometer alone would move it as its bias walks, over the air's slope at the origin,
    /// a = (walk/slope)·√t; the receiver's altitude alone as far as a Gauss–Markov error of
    /// deviation σ and time constant τ moves in that time, b = σ·√(2·(1 − e^(−t/τ))). Two accounts
    /// of one change, each as sure as that and independent, weighed together are as sure as
    /// 1/√(1/a² + 1/b²). The filter has more to go on than that, and flown it moves two thirds to
    /// nine tenths as far.
    pub fn height_drift(&self, seconds: f64) -> Result<f64, String> {
        let slope = earth::air(self.origin.altitude)?.pressure_slope;
        let barometers = (self.barometer_bias_walk / slope).powi(2) * seconds;
        let forgotten = 1.0 - (-seconds / self.gnss_error_time_constant).exp();
        let receivers = 2.0 * self.gnss_vertical_sigma.powi(2) * forgotten;
        if barometers == 0.0 || receivers == 0.0 {
            return Ok(0.0);
        }
        Ok((1.0 / (1.0 / barometers + 1.0 / receivers)).sqrt())
    }

    /// How long what the height of an estimator that reads the receiver's altitude all the way
    /// ([`Down::Both`]) is off by at one time is still in what it is off by later, in seconds:
    /// e^(−t/memory) of it is, t seconds on. What whoever has learned the height's error at one
    /// time lets go of it over. Infinite, where the barometer's bias does not walk.
    ///
    /// The receiver's slow error comes back to nothing over its time constant τ. The barometer
    /// does not know of that, and holds the estimate to where it was for as long as its own bias
    /// has not walked as far: of a change the receiver sees, the filter takes the share
    /// λ = q²/(q² + 2σ²/τ), q the barometer's walk a √s in metres and σ·√(2/τ) the receiver's.
    /// So the estimate lets go of its error at λ/τ a second, and the memory is τ/λ = τ + 2σ²/q².
    pub fn height_memory(&self) -> Result<f64, String> {
        let walk = (self.barometer_bias_walk / earth::air(self.origin.altitude)?.pressure_slope).powi(2);
        if walk == 0.0 {
            return Ok(f64::INFINITY);
        }
        Ok(self.gnss_error_time_constant + 2.0 * self.gnss_vertical_sigma.powi(2) / walk)
    }

    /// How far the height of such an estimator is, `seconds` after what it was off by was learned,
    /// from what is then expected of it by one who lets go of what was learned over
    /// [`Settings::height_memory`]: as a deviation in metres, never more than the receiver's own,
    /// which it is however long.
    ///
    /// With e₀ what it was off by, the barometer's bias having walked w since, of variance a, and
    /// the receiver's error being ρ·e₀ + η now, ρ = e^(−t/τ) and η of variance σ²·(1 − ρ²), the
    /// filter, which weighs the two for how far the height has moved by λ = a/(a + g),
    /// g = 2σ²·(1 − ρ), is off by e₀ + λ·((ρ − 1)·e₀ + η) + (1 − λ)·w. Less the e^(−t/memory)·e₀
    /// expected, that has the variance (1 − e^(−t/memory) − λ·(1 − ρ))²·σ² + λ²·σ²·(1 − ρ²) +
    /// (1 − λ)²·a. The filter knows besides that the receiver's error is about nothing, and flown
    /// it is half to nine tenths as far off.
    pub fn height_error_after(&self, seconds: f64) -> Result<f64, String> {
        let sigma = self.gnss_vertical_sigma.powi(2);
        if seconds == f64::INFINITY {
            return Ok(sigma.sqrt());
        }
        let walk = (self.barometer_bias_walk / earth::air(self.origin.altitude)?.pressure_slope).powi(2);
        let (walked, kept) = (walk * seconds, (-seconds / self.gnss_error_time_constant).exp());
        let wandered = 2.0 * sigma * (1.0 - kept);
        if walked == 0.0 || wandered == 0.0 {
            return Ok(0.0);
        }
        let share = walked / (walked + wandered);
        let expected = (-seconds / self.height_memory()?).exp();
        let of_the_start = (1.0 - expected - share * (1.0 - kept)).powi(2) * sigma;
        let of_the_receiver = share.powi(2) * sigma * (1.0 - kept * kept);
        let of_the_barometer = (1.0 - share).powi(2) * walked;
        Ok((of_the_start + of_the_receiver + of_the_barometer).sqrt())
    }

    /// The same for an estimator that has its down from `down`. Where that is the barometer and
    /// the receiver's altitude both, north and east are still the receiver's account, and down is
    /// no sensor's: it is the truth.
    pub fn accounts_as<'a>(&self, down: Down, anchor: &'a PressureAnchor) -> Accounts<'a> {
        match down {
            Down::Barometer => self.accounts(anchor),
            Down::Both => Accounts { barometers: None, ..self.accounts(anchor) },
        }
    }

    /// The declination: the setting's, or the field's at the origin on `date`. For settings that
    /// have been checked.
    pub fn declination(&self) -> Result<f64, String> {
        match self.declination {
            Some(declination) => Ok(declination),
            None => earth::magnetic_field(Place::from(self.origin), self.date).map(earth::declination),
        }
    }

    /// The earth's field at the origin on `date`, north, east and down in tesla, turned about
    /// down to the declination when the settings give one. For settings that have been checked.
    pub fn field(&self) -> Result<Vector3<f64>, String> {
        let field = earth::magnetic_field(Place::from(self.origin), self.date)?;
        let turn = self.declination()? - earth::declination(field);
        Ok(Rotation3::from_axis_angle(&Vector3::z_axis(), turn) * Vector3::new(field.x, field.y, field.z))
    }

    /// What a start needs, with the declination and the field worked out, for an estimator whose
    /// down is the barometer's account.
    pub fn start(&self, declination: f64, field: Vector3<f64>) -> StartSettings<'_> {
        self.start_as(Down::Barometer, declination, field)
    }

    /// What a start needs, for an estimator that has its down from `down`.
    pub fn start_as(&self, down: Down, declination: f64, field: Vector3<f64>) -> StartSettings<'_> {
        StartSettings {
            down,
            origin: &self.origin,
            pressure_readings: self.pressure_readings,
            declination,
            field,
            gnss_position: self.gnss_position_noise,
            gnss_vertical: self.gnss_vertical_sigma,
            gnss_velocity: self.gnss_velocity_noise,
            barometer: self.barometer_noise,
            barometer_walk: self.barometer_bias_walk,
            accelerometer: self.accelerometer_noise,
            accelerometer_bias: self.accelerometer_bias_deviation,
            gyroscope: self.gyroscope_noise,
            magnetometer: self.magnetometer_noise,
            bias: self.bias_deviation,
        }
    }
}
