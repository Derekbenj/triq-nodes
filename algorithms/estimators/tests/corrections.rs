//! Each sensor's correction, from its message to the filter corrected, worked by hand where the
//! states it moves are independent of the rest.
use nalgebra::Vector3;
use triq_algorithm_estimators::corrections::{self, Frame, SensorNoise};
use triq_algorithm_estimators::filter::Filter;
use triq_algorithm_estimators::measurements::{self, PressureAnchor};
use triq_algorithm_estimators::model::{
    BAROMETER_ERROR, Covariance, Down, GYRO_BIAS, PITCH, RECEIVER_ERROR, ROLL, State, VELOCITY, YAW, rotation,
};
use triq_algorithm_estimators::readings::Reading;
use triq_message_types::{Barometer, Gnss, Magnetometer, fixes};
use triq_models::earth::{self, Origin};

fn noise() -> SensorNoise {
    SensorNoise {
        gnss_position: 0.5,
        gnss_velocity: [0.1, 0.2, 0.4],
        barometer: 10.0,
        barometer_walk: 1.0,
        magnetometer: 0.0,
        heading: 0.0035,
        gate: 10.0,
    }
}

/// A filter level, still and facing north, unsure of the yaw by `yaw` rad² and of the rest by
/// next to nothing.
fn facing_north(yaw: f64) -> Filter {
    let mut covariance = Covariance::identity() * 1e-12;
    covariance[(YAW, YAW)] = yaw;
    Filter::new(State::zeros(), covariance).unwrap()
}

/// The field a level body facing `heading` reads, with a level part of 20 µT and 45 µT down.
fn field_facing(heading: f64) -> Magnetometer {
    Magnetometer { time: 0.0, field: [20e-6 * heading.cos(), -20e-6 * heading.sin(), 45e-6] }
}

/// The earth's field those are of, north, east and down: 20 µT north and 45 µT down.
fn earths() -> Vector3<f64> {
    Vector3::new(20e-6, 0.0, 45e-6)
}

#[test]
fn a_heading_corrects_the_yaw_by_its_own_noise_and_the_fields() {
    // Facing 0.05 rad east of where the filter has it, unsure of its yaw by P = 0.01 rad². The
    // heading's variance R is the field's across its level part, (σ_b / 20 µT)², and the
    // heading's own, σ_h², besides. The yaw moves P / (P + R) of the way, and its variance is
    // P·R / (P + R): with the field exact, R is σ_h² alone; with 0.2 µT of noise in it, 1e-4 more.
    let (yaw, heading) = (0.01, 0.0035f64);
    for (magnetometer, variance) in [(0.0, heading * heading), (0.2e-6, 1e-4 + heading * heading)] {
        let mut filter = facing_north(yaw);
        let noise = SensorNoise { magnetometer, ..noise() };
        corrections::heading(&mut filter, &field_facing(0.05), &earths(), 0.0, &noise).unwrap();
        let gain = yaw / (yaw + variance);
        let (state, covariance) = (filter.state(), filter.covariance());
        assert!((state[YAW] - 0.05 * gain).abs() < 1e-9, "{magnetometer}: {}", state[YAW]);
        assert!((covariance[(YAW, YAW)] / (yaw * variance / (yaw + variance)) - 1.0).abs() < 1e-6, "{covariance}");
        assert_eq!(state[GYRO_BIAS + 2], 0.0);
    }
}

#[test]
fn a_headings_correction_leaves_the_same_covariance_whatever_its_noise() {
    // Rolled 0.2 rad and unsure of its roll and pitch by 0.01 rad² each, as a filter that counts
    // the accelerometer's bias may be, a heading's covariance after is the same for the field read
    // exactly and for one 1 µT off on each axis: how sure a reading makes the filter depends on
    // the filter and on the reading's noise, not on what this one read. Its slope in the tilt
    // taken where a noisy reading puts the field would move the gain with the noise, and push the
    // yaw and the bias about down by the gain's change times the noise, a little every reading.
    let mut covariance = Covariance::identity() * 1e-12;
    (covariance[(ROLL, ROLL)], covariance[(PITCH, PITCH)], covariance[(YAW, YAW)]) = (0.01, 0.01, 0.01);
    let mut state = State::zeros();
    state[ROLL] = 0.2;
    let tilted = Filter::new(state, covariance).unwrap();
    let body = rotation(&Vector3::new(0.2, 0.0, 0.0)).transpose() * earths();
    let noise = SensorNoise { magnetometer: 1e-6, ..noise() };
    let after = |field: Vector3<f64>| {
        let mut filter = tilted.clone();
        let reading = Magnetometer { time: 0.0, field: field.into() };
        corrections::heading(&mut filter, &reading, &earths(), 0.0, &noise).unwrap();
        *filter.covariance()
    };
    let (exact, noisy) = (after(body), after(body + Vector3::new(1e-6, 1e-6, 1e-6)));
    assert!((exact - noisy).amax() < 1e-15, "{}", (exact - noisy).amax());
}

#[test]
fn a_fix_corrects_each_velocity_by_its_own_noise() {
    // Level, still and facing north, so the body's axes are north, east and down, and every
    // state unsure by 1. A fix at the origin moving (0.3, −0.2, 0.1) m/s, with deviations of 0.1,
    // 0.2 and 0.4 m/s: each velocity moves 1 / (1 + σ²) of the way to the fix's, and its variance
    // is σ² / (1 + σ²). North and east of where it is have the fix's 0.5 m.
    let mut filter = Filter::new(State::zeros(), Covariance::identity()).unwrap();
    let origin = Origin::default();
    let fix = Gnss {
        time: 0.0,
        latitude: origin.latitude,
        longitude: origin.longitude,
        altitude: origin.altitude,
        velocity: [0.3, -0.2, 0.1],
        fix: fixes::FULL,
    };
    corrections::gnss(&mut filter, &fix, &origin, &noise()).unwrap();
    let (state, covariance) = (filter.state(), filter.covariance());
    for (axis, (velocity, deviation)) in fix.velocity.into_iter().zip(noise().gnss_velocity).enumerate() {
        let variance = deviation * deviation;
        assert!((state[VELOCITY + axis] - velocity / (1.0 + variance)).abs() < 1e-12, "{axis}: {state}");
        let after = covariance[(VELOCITY + axis, VELOCITY + axis)];
        assert!((after - variance / (1.0 + variance)).abs() < 1e-12, "{axis}: {covariance}");
    }
    for axis in [0, 1] {
        assert!((covariance[(axis, axis)] - 0.25 / 1.25).abs() < 1e-12, "{covariance}");
    }
}

#[test]
fn a_fix_taken_for_the_truth_has_its_noise_and_goes_with_the_attitude_as_turning_it_says() {
    // Facing north, unsure of the yaw by 0.01 rad², and of the yaw and the bias about down
    // together by 0.001, a fix of 5 m/s north is taken for where it is and how it moves. The
    // body's velocity is the fix's turned into its axes: 5 m/s forward. A yaw off by ε puts
    // −5·ε m/s along the body's right, so the right velocity's variance is the fix's 0.2² and
    // 25·0.01; its covariance with the yaw is −5·0.01, and with the bias about down −5·0.001.
    // North is the fix's, unsure by its 0.5 m alone.
    let mut filter = facing_north(0.01);
    let mut covariance = *filter.covariance();
    (covariance[(YAW, GYRO_BIAS + 2)], covariance[(GYRO_BIAS + 2, YAW)]) = (0.001, 0.001);
    covariance[(GYRO_BIAS + 2, GYRO_BIAS + 2)] = 0.001;
    filter = Filter::new(*filter.state(), covariance).unwrap();
    let origin = Origin::default();
    let fix = Gnss {
        time: 0.0,
        latitude: origin.latitude,
        longitude: origin.longitude,
        altitude: origin.altitude,
        velocity: [5.0, 0.0, 0.0],
        fix: fixes::FULL,
    };
    corrections::take_fix(&mut filter, &fix, &origin, &noise()).unwrap();
    let (state, covariance) = (filter.state(), filter.covariance());
    assert!((state[VELOCITY] - 5.0).abs() < 1e-12 && state[VELOCITY + 1].abs() < 1e-12, "{state}");
    let expected = [0.1f64 * 0.1, 0.2 * 0.2 + 25.0 * 0.01, 0.4 * 0.4];
    for (axis, variance) in expected.into_iter().enumerate() {
        let got = covariance[(VELOCITY + axis, VELOCITY + axis)];
        assert!((got - variance).abs() < 1e-9, "{axis}: {got} against {variance}");
    }
    assert!((covariance[(VELOCITY + 1, YAW)] + 5.0 * 0.01).abs() < 1e-12, "{covariance}");
    assert!((covariance[(VELOCITY + 1, GYRO_BIAS + 2)] + 5.0 * 0.001).abs() < 1e-12, "{covariance}");
    assert!((covariance[(0, 0)] - 0.25).abs() < 1e-12 && covariance[(0, YAW)] == 0.0, "{covariance}");
}

#[test]
fn a_heading_taken_for_the_truth_has_one_headings_noise_and_goes_with_the_tilt_as_the_compass_does() {
    // Level and facing north, unsure of the roll and the pitch by 0.01 rad² each and of the yaw
    // by 0.5, it takes the heading of a field of 20 µT level and 45 µT down, read to 0.2 µT on each
    // axis, for its yaw. Levelled with a roll off by φ, that field leans 45·φ µT across, and the
    // heading turns by 45/20 = 2.25 times φ; a pitch moves only its level part along. So the
    // yaw's variance is one heading's, (0.2/20)² + 0.0035², and 2.25²·0.01; its covariance with
    // the roll is 2.25·0.01, and with the pitch nothing.
    let mut covariance = Covariance::identity() * 1e-12;
    (covariance[(ROLL, ROLL)], covariance[(PITCH, PITCH)], covariance[(YAW, YAW)]) = (0.01, 0.01, 0.5);
    let mut filter = Filter::new(State::zeros(), covariance).unwrap();
    let noise = SensorNoise { magnetometer: 0.2e-6, ..noise() };
    corrections::take_heading(&mut filter, &field_facing(0.0), &earths(), 0.0, &noise).unwrap();
    let covariance = filter.covariance();
    let own = 0.01f64.powi(2) + 0.0035f64.powi(2);
    let yaw = covariance[(YAW, YAW)];
    assert!((yaw - (own + 2.25f64.powi(2) * 0.01)).abs() < 1e-12, "{yaw}");
    assert!((covariance[(YAW, ROLL)] - 2.25 * 0.01).abs() < 1e-12, "{covariance}");
    assert!(covariance[(YAW, PITCH)].abs() < 1e-12, "{covariance}");
}

#[test]
fn the_barometer_anchored_again_is_off_by_what_down_was_and_the_new_mean_pressures_noise() {
    // The filter has down at 3 m, sinking at 0.5 m/s, unsure of down by 0.02 m², under an anchor
    // whose account of down was off by 8.8 m² at 1 s, and whose bias walks at 1 Pa/√s over a slope
    // of −10 Pa/m. At 6 s it is anchored again at the mean of a hundred pressures from 5 s to
    // 5.99 s: at the down it had at their mean time, 5.495 s, 3 − 0.5·0.505 m, with the standard
    // air's slope there, s. The new account is off by what down was then, 0.02 + 8.8 + 0.01·5,
    // and by the mean pressure's noise, (10/(10·s))²; the filter's down is off from it by that
    // noise and the walk since 5.99 − 0.99/3 s, and by nothing it held before.
    let mut covariance = Covariance::identity() * 1e-6;
    (covariance[(2, 2)], covariance[(2, 5)], covariance[(5, 2)]) = (0.02, 1e-4, 1e-4);
    let mut state = State::zeros();
    (state[2], state[5]) = (3.0, 0.5);
    let mut filter = Filter::new(state, covariance).unwrap();
    let anchor = PressureAnchor { pressure: 85_000.0, down: 0.0, slope: -10.0, time: 1.0, variance: 8.8 };
    let pressures: Vec<(f64, f64)> =
        (0..100).map(|tick| (5.0 + f64::from(tick) / 100.0, 85_330.0 + f64::from(tick % 3) - 1.0)).collect();
    let origin = Origin::default();
    let anchored = corrections::anchor_again(&mut filter, &anchor, &pressures, 6.0, origin.altitude, &noise()).unwrap();
    let down = 3.0 - 0.5 * (6.0 - 5.495);
    let slope = earth::air(origin.altitude - down).unwrap().pressure_slope;
    let mean = pressures.iter().map(|(_, pressure)| pressure).sum::<f64>() / 100.0;
    assert!((anchored.pressure - mean).abs() < 1e-9 && (anchored.down - down).abs() < 1e-12, "{anchored:?}");
    assert!((anchored.slope - slope).abs() < 1e-12, "{anchored:?}");
    assert!((anchored.time - (5.99 - 0.99 / 3.0)).abs() < 1e-12, "{}", anchored.time);
    let noisy = (10.0 / (10.0 * slope)).powi(2);
    assert!((anchored.variance - (0.02 + 8.8 + 0.01 * 5.0 + noisy)).abs() < 1e-12, "{}", anchored.variance);
    let own = noisy + (1.0 / slope).powi(2) * (6.0 - anchored.time);
    let covariance = filter.covariance();
    assert!((covariance[(2, 2)] - own).abs() < 1e-12 && covariance[(2, 5)] == 0.0, "{covariance}");
    assert_eq!(filter.state()[2], 3.0);
}

/// A fix at the origin's latitude and longitude, `up` metres above it, still.
fn fix_above(origin: &Origin, up: f64) -> Gnss {
    Gnss {
        time: 0.0,
        latitude: origin.latitude,
        longitude: origin.longitude,
        altitude: origin.altitude + up,
        velocity: [0.0; 3],
        fix: fixes::FULL,
    }
}

/// A filter at the origin, still and level, unsure of down by `down` m², of the barometer's error
/// by `barometers` and of the receiver's by `receivers`, and of the rest by next to nothing.
fn unsure_of_down(down: f64, barometers: f64, receivers: f64) -> Filter {
    let mut covariance = Covariance::identity() * 1e-12;
    (covariance[(2, 2)], covariance[(BAROMETER_ERROR, BAROMETER_ERROR)]) = (down, barometers);
    covariance[(RECEIVER_ERROR, RECEIVER_ERROR)] = receivers;
    Filter::new(State::zeros(), covariance).unwrap()
}

/// An anchor at the origin, where the standard air has 85 000 Pa.
fn anchor() -> PressureAnchor {
    PressureAnchor { pressure: 85_000.0, down: 0.0, slope: -10.0, time: 0.0, variance: 0.0 }
}

#[test]
fn a_fixs_altitude_is_read_where_down_is_from_both_and_corrects_down_and_the_receivers_error_together() {
    // Unsure of down by 4 m² and of the receiver's slow error by 9, a fix 2.65 m above the origin
    // reads a down of −2.65 where 0 was expected, with a fix's 0.25 m² of noise: the innovation's
    // variance is 4 + 9 + 0.25. Down takes 4/13.25 of it and the receiver's error 9/13.25, and
    // the two then go together by −4·9/13.25. The barometer's error, which a fix says nothing of,
    // stays. Where down is the barometer's, the altitude is not read, and nothing moves.
    let (origin, earths) = (Origin::default(), earths());
    let anchor = anchor();
    let frame = |down| Frame { origin: &origin, anchor: &anchor, declination: 0.0, field: &earths, down };
    let fix = Reading::Gnss(fix_above(&origin, 2.65));
    let mut filter = unsure_of_down(4.0, 2.0, 9.0);
    corrections::put_in(&mut filter, &fix, &frame(Down::Both), &noise()).unwrap();
    let (state, covariance) = (filter.state(), filter.covariance());
    assert!((state[2] + 2.65 * 4.0 / 13.25).abs() < 1e-9, "{state}");
    assert!((state[RECEIVER_ERROR] + 2.65 * 9.0 / 13.25).abs() < 1e-9, "{state}");
    assert!((covariance[(2, 2)] - (4.0 - 16.0 / 13.25)).abs() < 1e-9, "{covariance}");
    assert!((covariance[(RECEIVER_ERROR, RECEIVER_ERROR)] - (9.0 - 81.0 / 13.25)).abs() < 1e-9, "{covariance}");
    assert!((covariance[(2, RECEIVER_ERROR)] + 36.0 / 13.25).abs() < 1e-9, "{covariance}");
    assert_eq!((state[BAROMETER_ERROR], covariance[(BAROMETER_ERROR, BAROMETER_ERROR)]), (0.0, 2.0));
    let mut barometers = unsure_of_down(4.0, 2.0, 9.0);
    corrections::put_in(&mut barometers, &fix, &frame(Down::Barometer), &noise()).unwrap();
    assert_eq!((barometers.state()[2], barometers.state()[RECEIVER_ERROR]), (0.0, 0.0));
    assert!((barometers.covariance()[(2, 2)] - 4.0).abs() < 1e-12, "{}", barometers.covariance());
}

#[test]
fn a_fix_whose_altitude_is_refused_is_refused_whole() {
    // Unsure of north by 4 m² and of down and the receiver's error by next to nothing, a fix a
    // metre north and 50 m up: its north is half a deviation off, and its altitude a hundred.
    // Where the altitude is read the fix is refused, and its north is not put in either: the
    // filter is as it was. Where it is not read, north moves 4/4.25 of the way.
    let (origin, earths) = (Origin::default(), earths());
    let anchor = anchor();
    let frame = |down| Frame { origin: &origin, anchor: &anchor, declination: 0.0, field: &earths, down };
    let mut covariance = Covariance::identity() * 1e-12;
    covariance[(0, 0)] = 4.0;
    let before = Filter::new(State::zeros(), covariance).unwrap();
    let place = origin.place(glam::DVec3::new(1.0, 0.0, -50.0)).unwrap();
    let fix = Gnss { latitude: place.latitude, longitude: place.longitude, ..fix_above(&origin, 50.0) };
    let mut filter = before.clone();
    let refused = corrections::put_in(&mut filter, &Reading::Gnss(fix), &frame(Down::Both), &noise());
    assert!(refused.is_err(), "{refused:?}");
    assert_eq!((filter.state(), filter.covariance()), (before.state(), before.covariance()));
    corrections::put_in(&mut filter, &Reading::Gnss(fix), &frame(Down::Barometer), &noise()).unwrap();
    assert!((filter.state()[0] - 4.0 / 4.25).abs() < 1e-6, "{}", filter.state());
}

#[test]
fn with_its_error_a_state_a_pressure_corrects_down_and_the_barometers_error_as_sure_as_each_was() {
    // Unsure of down by 4 m² and of the barometer's error by 12, a pressure 30 Pa over what the
    // anchor expects at the origin, read to 10 Pa. A metre of either changes the pressure by the
    // same s, so the innovation's variance is 16·s² + 100: down takes 4·s of every 16·s² + 100 of
    // the 30 Pa, and the barometer's error three times that. The receiver's error stays.
    let (origin, earths) = (Origin::default(), earths());
    let anchor = anchor();
    let frame = Frame { origin: &origin, anchor: &anchor, declination: 0.0, field: &earths, down: Down::Both };
    let mut filter = unsure_of_down(4.0, 12.0, 9.0);
    let expected = measurements::pressure_with_error(filter.state(), &anchor, origin.altitude).unwrap();
    let slope = expected.jacobian[(0, 2)];
    let pressure = Barometer { time: 0.0, pressure: expected.reading[0] + 30.0, temperature: 288.0 };
    corrections::put_in(&mut filter, &Reading::Barometer(pressure), &frame, &noise()).unwrap();
    let innovations = 16.0 * slope * slope + 100.0;
    let (state, covariance) = (filter.state(), filter.covariance());
    assert!((state[2] - 30.0 * 4.0 * slope / innovations).abs() < 1e-9, "{state}");
    assert!((state[BAROMETER_ERROR] - 3.0 * state[2]).abs() < 1e-9 && state[RECEIVER_ERROR] == 0.0, "{state}");
    assert!((covariance[(2, 2)] - (4.0 - 16.0 * slope * slope / innovations)).abs() < 1e-9, "{covariance}");
    assert!((covariance[(2, BAROMETER_ERROR)] + 48.0 * slope * slope / innovations).abs() < 1e-9, "{covariance}");
    assert_eq!(covariance[(RECEIVER_ERROR, RECEIVER_ERROR)], 9.0);
}

#[test]
fn a_fix_taken_for_how_high_it_is_leaves_the_barometers_account_of_down_where_it_was() {
    // The filter has down at 3 m, the barometer's account half a metre further down and the
    // receiver's a metre higher; it is unsure of them by 4, 2 and 9 m². A fix 17 m above the
    // origin is taken: down is its −17 less the receiver's −1, −16 m, off by a fix's 0.25 m² and
    // by all of the receiver's error's 9, the other way. The barometer's account of down, 3.5 m,
    // is not the fix's to move: the barometer's error is the 19.5 m that leaves it there, and
    // down and it together are as unsure as they were, by 4 + 2.
    let origin = Origin::default();
    let mut filter = unsure_of_down(4.0, 2.0, 9.0);
    let mut state = *filter.state();
    (state[2], state[BAROMETER_ERROR], state[RECEIVER_ERROR]) = (3.0, 0.5, -1.0);
    filter = Filter::new(state, *filter.covariance()).unwrap();
    corrections::take_fix_with_altitude(&mut filter, &fix_above(&origin, 17.0), &origin, &noise()).unwrap();
    let (state, covariance) = (filter.state(), filter.covariance());
    assert!((state[2] + 16.0).abs() < 1e-9 && (state[BAROMETER_ERROR] - 19.5).abs() < 1e-9, "{state}");
    assert_eq!(state[RECEIVER_ERROR], -1.0);
    assert!((covariance[(2, 2)] - 9.25).abs() < 1e-9, "{covariance}");
    assert!((covariance[(2, RECEIVER_ERROR)] + 9.0).abs() < 1e-9, "{covariance}");
    assert!((covariance[(BAROMETER_ERROR, BAROMETER_ERROR)] - 15.25).abs() < 1e-9, "{covariance}");
    let together =
        covariance[(2, 2)] + 2.0 * covariance[(2, BAROMETER_ERROR)] + covariance[(BAROMETER_ERROR, BAROMETER_ERROR)];
    assert!((together - 6.0).abs() < 1e-9, "{together}");
    // North, east and the velocity are the fix's, as when a fix is taken without its altitude.
    assert!((covariance[(0, 0)] - 0.25).abs() < 1e-12, "{covariance}");
}

#[test]
fn the_barometers_error_taken_from_its_pressures_is_what_they_say_less_the_filters_down() {
    // The filter has down at 3 m, sinking at 0.5 m/s, unsure of down by 0.02 m², and the
    // barometer's error at 0.2 m, unsure by 5. At 6 s that error is taken from the mean of a
    // hundred pressures from 5 s to 5.99 s, which the anchor's curve has 30 m and more below the
    // origin: it is that down less the filter's at their mean time, 5.495 s, 3 − 0.5·0.505 m.
    // It is off by the mean pressure's noise, 10 Pa/√100 over the slope there, and the walk since
    // 5.99 − 0.99/3 s, and by all the filter's down is, the other way: down itself stays.
    let mut covariance = Covariance::identity() * 1e-6;
    (covariance[(2, 2)], covariance[(BAROMETER_ERROR, BAROMETER_ERROR)]) = (0.02, 5.0);
    let mut state = State::zeros();
    (state[2], state[5], state[BAROMETER_ERROR]) = (3.0, 0.5, 0.2);
    let mut filter = Filter::new(state, covariance).unwrap();
    let pressures: Vec<(f64, f64)> =
        (0..100).map(|tick| (5.0 + f64::from(tick) / 100.0, 85_330.0 + f64::from(tick % 3) - 1.0)).collect();
    let origin = Origin::default();
    corrections::take_pressures(&mut filter, &anchor(), &pressures, 6.0, origin.altitude, &noise()).unwrap();
    let mean = pressures.iter().map(|(_, pressure)| pressure).sum::<f64>() / 100.0;
    let scale = 85_000.0 / earth::air(origin.altitude).unwrap().pressure;
    let account = origin.altitude - earth::pressure_altitude(mean / scale).unwrap();
    assert!(account > 30.0 && account < 35.0, "{account}");
    let down = 3.0 - 0.5 * (6.0 - 5.495);
    let (state, covariance) = (filter.state(), filter.covariance());
    assert!((state[BAROMETER_ERROR] - (account - down)).abs() < 1e-9 && state[2] == 3.0, "{state}");
    let slope = earth::air(origin.altitude - account).unwrap().pressure_slope;
    let own = (10.0 / (10.0 * slope)).powi(2) + (1.0 / slope).powi(2) * (6.0 - (5.99 - 0.99 / 3.0));
    assert!((covariance[(BAROMETER_ERROR, BAROMETER_ERROR)] - (0.02 + own)).abs() < 1e-12, "{covariance}");
    assert!((covariance[(2, BAROMETER_ERROR)] + 0.02).abs() < 1e-15, "{covariance}");
    assert!((covariance[(2, 2)] - 0.02).abs() < 1e-15, "{covariance}");
}
