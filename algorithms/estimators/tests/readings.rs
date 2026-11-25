//! How an estimator holds the readings of its other sensors until the IMU reading that reaches
//! their time: in time order, and at one time the magnetometer's, the barometer's and the fix in
//! turn, as ROScopter takes them; twins passed over; and what cannot be a reading, or comes from
//! too far ahead, refused and counted.
use triq_algorithm_estimators::readings::{Held, Kind, Reading};
use triq_message_types::{Barometer, Gnss, Magnetometer};

fn pressure(time: f64) -> Reading {
    Reading::Barometer(Barometer { time, pressure: 85_000.0, temperature: 280.0 })
}

fn fix(time: f64) -> Reading {
    Reading::Gnss(Gnss { time, ..Gnss::default() })
}

fn field(time: f64) -> Reading {
    Reading::Magnetometer(Magnetometer { time, field: [2e-5, 0.0, 4e-5] })
}

#[test]
fn readings_come_out_in_time_order_and_at_one_time_the_field_the_pressure_and_the_fix() {
    let mut held = Held::default();
    for reading in [fix(0.2), pressure(0.1), fix(0.1), field(0.1), pressure(0.3)] {
        held.hold(reading);
    }
    let order: Vec<(f64, Kind)> = held.reached(0.2).iter().map(|reading| (reading.time(), reading.kind())).collect();
    assert_eq!(order, [(0.1, Kind::Magnetometer), (0.1, Kind::Barometer), (0.1, Kind::Gnss), (0.2, Kind::Gnss)]);
    // The pressure of 0.3 s waits for the IMU reading that reaches it.
    assert_eq!(held.reached(0.25), []);
    assert_eq!(held.reached(0.3), [pressure(0.3)]);
}

#[test]
fn a_twin_is_passed_over_and_a_reading_that_cannot_be_one_is_refused() {
    let mut held = Held::default();
    held.hold(pressure(0.1));
    held.hold(pressure(0.1));
    held.hold(Reading::Barometer(Barometer { time: 0.2, pressure: f64::NAN, temperature: 280.0 }));
    assert_eq!(held.reached(0.2), [pressure(0.1)]);
    assert_eq!((held.refused.barometer, held.refused.gnss), (1, 0));
}

#[test]
fn a_reading_further_ahead_of_every_imu_reading_heard_than_a_tenth_of_a_second_is_refused() {
    // Heard to 1 s, the IMU reading of 0.5 s reaches nothing; a pressure of 1.05 s waits for its
    // own, and one of 1.15 s is from a world that started again.
    let mut held = Held::default();
    held.heard(1.0);
    held.hold(pressure(1.05));
    held.hold(pressure(1.15));
    assert_eq!(held.reached(0.5), []);
    assert_eq!(held.refused.barometer, 1);
    assert_eq!(held.reached(1.05), [pressure(1.05)]);
}
