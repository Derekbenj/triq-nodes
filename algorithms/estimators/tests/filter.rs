//! The filter's two steps: a prediction with an IMU reading, and a correction with a reading of
//! another sensor. Numbers are worked by hand where the step is small enough to.
use nalgebra::{SMatrix, SVector, Vector3};
use std::f64::consts::PI;
use triq_algorithm_estimators::filter::{Considered, Filter, ProcessNoise, Refusal};
use triq_algorithm_estimators::model::{
    BAROMETER_ERROR, Covariance, ImuReading, PITCH, PITCH_LIMIT, RECEIVER_ERROR, ROLL, STATES, State, YAW,
};

const G: f64 = 9.81;

fn still() -> ImuReading {
    ImuReading { specific_force: Vector3::new(0.0, 0.0, -G), rates: Vector3::zeros() }
}

/// No noise at all: a prediction moves the covariance by the motion alone.
fn quiet() -> ProcessNoise {
    ProcessNoise {
        states: State::zeros(),
        accelerometer: 0.0,
        gyroscope: 0.0,
        jerk: 0.0,
        angular_acceleration: 0.0,
        receiver_time_constant: f64::INFINITY,
    }
}

/// ROScopter's noise at 400 Hz, as densities: each variance per step divided by 1/400 s.
fn roscopters() -> ProcessNoise {
    let per_step = [9e-7, 9e-7, 1e-3, 1e-3, 1e-3, 1e-3, 1e-4, 1e-4, 1e-4, 1e-12, 1e-12, 1e-12];
    ProcessNoise {
        // Of the vehicle's twelve: the two slow errors after them are given none.
        states: State::from_iterator(per_step.map(|variance| variance / 400.0).into_iter().chain([0.0; 2])),
        accelerometer: 0.24525f64.powi(2) / 400.0,
        gyroscope: 0.13f64.to_radians().powi(2) / 400.0,
        ..quiet()
    }
}

/// Two states that are not independent, north and front velocity, and the rest independent:
/// north's variance 4, front velocity's 3 and theirs together 2.
fn correlated() -> Covariance {
    let mut covariance = Covariance::identity();
    covariance[(0, 0)] = 4.0;
    covariance[(3, 3)] = 3.0;
    covariance[(0, 3)] = 2.0;
    covariance[(3, 0)] = 2.0;
    covariance
}

/// A reading of north alone.
fn north() -> SMatrix<f64, 1, STATES> {
    let mut jacobian = SMatrix::<f64, 1, STATES>::zeros();
    jacobian[(0, 0)] = 1.0;
    jacobian
}

fn one(value: f64) -> SVector<f64, 1> {
    SVector::<f64, 1>::new(value)
}

fn variance(value: f64) -> SMatrix<f64, 1, 1> {
    SMatrix::<f64, 1, 1>::new(value)
}

#[test]
fn a_correction_is_the_kalman_update_worked_by_hand() {
    // North read 5 m further than expected, with a variance of 1. The innovation's variance is
    // S = 4 + 1 = 5, and the gain K = P·Hᵀ/S = (4, 2)/5 for north and front velocity: north moves
    // 0.8 · 5 = 4 m and the velocity 0.4 · 5 = 2 m/s. The covariance loses K·S·Kᵀ:
    // north 4 − 0.64·5 = 0.8, both 2 − 0.32·5 = 0.4, velocity 3 − 0.16·5 = 2.2.
    let mut filter = Filter::new(State::zeros(), correlated()).unwrap();
    filter.correct(&one(5.0), &north(), &variance(1.0), 10.0).unwrap();
    let mut expected_state = State::zeros();
    expected_state[0] = 4.0;
    expected_state[3] = 2.0;
    assert!((filter.state() - expected_state).amax() < 1e-14, "{}", filter.state());
    let mut expected = Covariance::identity();
    expected[(0, 0)] = 0.8;
    expected[(3, 3)] = 2.2;
    expected[(0, 3)] = 0.4;
    expected[(3, 0)] = 0.4;
    assert!((filter.covariance() - expected).amax() < 1e-14, "{}", filter.covariance());
}

#[test]
fn a_correction_kept_to_some_states_moves_only_them_and_its_covariance_is_josephs() {
    // The same reading of north, kept to north. The gain on north is still 4/5, from the whole
    // S, and on the velocity none: north moves 4 m and the velocity not at all. With A = I − K·H,
    // which is the identity but 1 − 0.8 = 0.2 for north, A·P·Aᵀ + K·R·Kᵀ is north's
    // 0.2²·4 + 0.8²·1 = 0.8, both's 0.2·2 = 0.4, and the velocity's 3, as before.
    let mut filter = Filter::new(State::zeros(), correlated()).unwrap();
    let mut only_north = [false; STATES];
    only_north[0] = true;
    filter.correct_only(&one(5.0), &north(), &variance(1.0), 10.0, &only_north).unwrap();
    assert!((filter.state()[0] - 4.0).abs() < 1e-14 && filter.state()[3] == 0.0, "{}", filter.state());
    let after = filter.covariance();
    assert!((after[(0, 0)] - 0.8).abs() < 1e-14 && (after[(0, 3)] - 0.4).abs() < 1e-14, "{after}");
    assert_eq!(after[(3, 3)], 3.0);
}

#[test]
fn a_correction_further_than_the_gate_is_refused_and_changes_nothing() {
    // 5 m off with S = 5 is √5 = 2.24 standard deviations of the innovation.
    let mut filter = Filter::new(State::zeros(), correlated()).unwrap();
    match filter.correct(&one(5.0), &north(), &variance(1.0), 2.2) {
        Err(Refusal::Improbable(distance)) => assert!((distance - 5f64.sqrt()).abs() < 1e-14),
        other => panic!("{other:?}"),
    }
    assert_eq!(filter.state(), &State::zeros());
    assert_eq!(filter.covariance(), &correlated());
    filter.correct(&one(5.0), &north(), &variance(1.0), 2.3).unwrap();
    assert!((filter.state()[0] - 4.0).abs() < 1e-14);
}

#[test]
fn a_reading_far_more_precise_than_the_state_leaves_its_own_variance_and_nothing_negative() {
    // Yaw known to 10⁴ rad, read to 10⁻⁵ rad. The variance after is S·(1 − K)² + R·K² with
    // K = P/(P + R) = 1 − 10⁻¹⁸: within rounding, R. Taken as (I − K·H)·P, it would be the
    // difference of two numbers of 10⁸ that are equal to 16 digits.
    let mut covariance = Covariance::identity() * 1e8;
    covariance[(YAW, 0)] = 9.9e7;
    covariance[(0, YAW)] = 9.9e7;
    let mut filter = Filter::new(State::zeros(), covariance).unwrap();
    let mut yaw = SMatrix::<f64, 1, STATES>::zeros();
    yaw[(0, YAW)] = 1.0;
    filter.correct(&one(0.1), &yaw, &variance(1e-10), 10.0).unwrap();
    let after = filter.covariance();
    assert!((after[(YAW, YAW)] / 1e-10 - 1.0).abs() < 1e-3, "{}", after[(YAW, YAW)]);
    assert_eq!(after, &after.transpose());
    assert!(after.cholesky().is_some(), "{after}");
}

#[test]
fn a_correction_whose_innovation_has_no_variance_is_refused() {
    let mut filter = Filter::new(State::zeros(), correlated()).unwrap();
    let nothing = SMatrix::<f64, 1, STATES>::zeros();
    assert!(matches!(filter.correct(&one(1.0), &nothing, &variance(0.0), 10.0), Err(Refusal::Unusable(_))));
    // A noise less than nothing, more than the state's variance: S = 4 − 5 < 0.
    assert!(matches!(filter.correct(&one(1.0), &north(), &variance(-5.0), 10.0), Err(Refusal::Unusable(_))));
    assert_eq!(filter.state(), &State::zeros());
    assert_eq!(filter.covariance(), &correlated());
}

#[test]
fn a_correction_that_is_not_a_number_is_refused() {
    let mut filter = Filter::new(State::zeros(), correlated()).unwrap();
    assert!(filter.correct(&one(f64::NAN), &north(), &variance(1.0), 10.0).is_err());
    assert!(filter.correct(&one(1.0), &north(), &variance(f64::INFINITY), 10.0).is_err());
    assert_eq!(filter.state(), &State::zeros());
    assert_eq!(filter.covariance(), &correlated());
}

#[test]
fn a_correction_that_would_pitch_the_state_past_its_limit_is_refused() {
    let mut state = State::zeros();
    state[PITCH] = PITCH_LIMIT - 0.05;
    let mut filter = Filter::new(state, Covariance::identity()).unwrap();
    let mut pitch = SMatrix::<f64, 1, STATES>::zeros();
    pitch[(0, PITCH)] = 1.0;
    // Read 0.2 rad further up with a tiny variance: the state would move almost all of it.
    assert!(matches!(filter.correct(&one(0.2), &pitch, &variance(1e-6), 1e6), Err(Refusal::Unusable(_))));
    assert_eq!(filter.state(), &state);
}

#[test]
fn a_correction_wraps_roll_and_yaw_the_short_way() {
    for angle in [ROLL, YAW] {
        let mut state = State::zeros();
        state[angle] = 3.0;
        let mut filter = Filter::new(state, Covariance::identity()).unwrap();
        let mut reading = SMatrix::<f64, 1, STATES>::zeros();
        reading[(0, angle)] = 1.0;
        // Read 0.4 rad further on, exactly: 3.4 is −2π + 3.4.
        filter.correct(&one(0.4), &reading, &variance(1e-12), 10.0).unwrap();
        assert!((filter.state()[angle] - (3.4 - 2.0 * PI)).abs() < 1e-9, "{angle}: {}", filter.state()[angle]);
    }
}

#[test]
fn a_prediction_moves_the_state_at_its_rate_for_dt() {
    // Flying forward at 2 m/s with a yaw of 3.1, and yawing right at 0.2 rad/s, the accelerometer
    // feeling the turn: the velocity along the body holds, and the yaw turns to 3.15, past π. Heun's
    // step moves it 2 m/s for 0.25 s along the mean of the yaw it starts with and the yaw an Euler
    // step would end at, 3.15: 0.25·(cos 3.1 + cos 3.15) north, and as much with sin east.
    let mut state = State::zeros();
    state[3] = 2.0;
    state[YAW] = 3.1;
    let mut filter = Filter::new(state, Covariance::identity()).unwrap();
    let turning = ImuReading { specific_force: Vector3::new(0.0, 0.4, -G), rates: Vector3::new(0.0, 0.0, 0.2) };
    filter.predict(&turning, 0.25, &quiet()).unwrap();
    let after = filter.state();
    let (north, east) = (0.25 * (3.1f64.cos() + 3.15f64.cos()), 0.25 * (3.1f64.sin() + 3.15f64.sin()));
    assert!((after[0] - north).abs() < 1e-15 && (after[1] - east).abs() < 1e-15, "{after}");
    assert!((after[3] - 2.0).abs() < 1e-15, "{after}");
    assert!((after[YAW] - (3.15 - 2.0 * PI)).abs() < 1e-14, "{}", after[YAW]);
}

#[test]
fn a_prediction_wraps_roll_the_short_way() {
    // Rolled 3.1 rad, upside down, and rolling at 1 rad/s for 0.1 s: 3.2 is −2π + 3.2.
    let mut state = State::zeros();
    state[ROLL] = 3.1;
    let mut filter = Filter::new(state, Covariance::identity()).unwrap();
    let rolling = ImuReading { specific_force: Vector3::new(0.0, 0.0, G), rates: Vector3::new(1.0, 0.0, 0.0) };
    filter.predict(&rolling, 0.1, &quiet()).unwrap();
    assert!((filter.state()[ROLL] - (3.2 - 2.0 * PI)).abs() < 1e-14, "{}", filter.state()[ROLL]);
}

/// A covariance of one state alone, with a variance of 1, and of 1e-12 for the rest: as little as
/// leaves it positive definite after a step, as rounding has it.
fn only(state: usize) -> Covariance {
    let mut covariance = Covariance::identity() * 1e-12;
    covariance[(state, state)] = 1.0;
    covariance
}

#[test]
fn a_predictions_covariance_carries_a_tilt_into_where_it_is_to_the_second_order() {
    // Level and still, unsure only of the pitch, by 1 rad². A pitch error θ tilts gravity into
    // the body's front by −g·θ, so after dt the front velocity is off by −g·θ·dt and north by
    // −g·θ·dt²/2: that is A²·dt²/2, for nothing else moves north with the pitch at once. With
    // dt = 0.1 s, north's variance is (g·dt²/2)², the velocity's (g·dt)² and theirs together the
    // product, exactly, for A³ carries nothing more from the pitch.
    let mut filter = Filter::new(State::zeros(), only(PITCH)).unwrap();
    let dt = 0.1;
    filter.predict(&still(), dt, &quiet()).unwrap();
    let (north, front) = (-G * dt * dt / 2.0, -G * dt);
    let covariance = filter.covariance();
    assert!((covariance[(0, 0)] - north * north).abs() < 1e-10, "{covariance}");
    assert!((covariance[(3, 3)] - front * front).abs() < 1e-10, "{covariance}");
    assert!((covariance[(0, 3)] - north * front).abs() < 1e-10, "{covariance}");
    assert!((covariance[(0, PITCH)] - north).abs() < 1e-10, "{covariance}");
}

#[test]
fn a_predictions_covariance_is_carried_by_the_jacobian_of_heuns_step() {
    // Flying north at 2 m/s with a yaw of 0, turning at 0.2 rad/s, unsure only of the yaw. Heun's
    // step moves the position by the mean of the velocity turned into the world where the step
    // starts and where an Euler step would end, at a yaw of 0.05: its slope in the yaw is the mean
    // of theirs, (0, 2) and (−2·sin 0.05, 2·cos 0.05), times 0.25 s. So north moves with the yaw by
    // −0.25·sin 0.05 = −0.0125 m a radian, and east by 0.25·(1 + cos 0.05). The motion where the
    // step starts alone would have north not move with the yaw at all.
    let mut state = State::zeros();
    state[3] = 2.0;
    let mut filter = Filter::new(state, only(YAW)).unwrap();
    let turning = ImuReading { specific_force: Vector3::new(0.0, 0.4, -G), rates: Vector3::new(0.0, 0.0, 0.2) };
    filter.predict(&turning, 0.25, &quiet()).unwrap();
    let covariance = filter.covariance();
    let (north, east) = (-0.25 * 0.05f64.sin(), 0.25 * (1.0 + 0.05f64.cos()));
    assert!((covariance[(0, 0)] - north * north).abs() < 1e-10, "{covariance}");
    assert!((covariance[(0, YAW)] - north).abs() < 1e-10, "{covariance}");
    assert!((covariance[(1, 1)] - east * east).abs() < 1e-10, "{covariance}");
    assert!((covariance[(1, YAW)] - east).abs() < 1e-10, "{covariance}");
    assert!((covariance[(YAW, YAW)] - 1.0).abs() < 1e-10, "{covariance}");
}

#[test]
fn a_prediction_over_no_time_or_past_the_pitch_limit_is_refused() {
    let mut filter = Filter::new(State::zeros(), Covariance::identity()).unwrap();
    for dt in [0.0, -0.01, f64::NAN, f64::INFINITY] {
        assert!(filter.predict(&still(), dt, &quiet()).is_err(), "{dt}");
    }
    let nan = ImuReading { specific_force: Vector3::new(0.0, 0.0, f64::NAN), rates: Vector3::zeros() };
    assert!(filter.predict(&nan, 0.01, &quiet()).is_err());
    let mut state = State::zeros();
    state[PITCH] = PITCH_LIMIT - 0.01;
    let mut filter = Filter::new(state, Covariance::identity()).unwrap();
    // Pitching up at 1 rad/s for 0.02 s: 0.02 rad, past the limit.
    let pitching = ImuReading { rates: Vector3::new(0.0, 1.0, 0.0), ..still() };
    assert!(filter.predict(&pitching, 0.02, &quiet()).is_err());
    assert_eq!(filter.state(), &state);
    assert_eq!(filter.covariance(), &Covariance::identity());
}

#[test]
fn a_filter_is_made_only_of_a_usable_state_and_a_positive_definite_covariance() {
    assert!(Filter::new(State::zeros(), Covariance::identity()).is_ok());
    assert!(Filter::new(State::zeros(), -Covariance::identity()).is_err());
    assert!(Filter::new(State::zeros(), Covariance::zeros()).is_err());
    let mut lopsided = Covariance::identity();
    lopsided[(0, 1)] = 0.5;
    assert!(Filter::new(State::zeros(), lopsided).is_err());
    let mut nan = State::zeros();
    nan[4] = f64::NAN;
    assert!(Filter::new(nan, Covariance::identity()).is_err());
    let mut steep = State::zeros();
    steep[PITCH] = -PITCH_LIMIT - 0.01;
    assert!(Filter::new(steep, Covariance::identity()).is_err());
}

/// No noise but a held reading's: the accelerometer's white noise of 0.01 m/s² per √Hz, whose
/// reading at 400 Hz is off by 0.2 m/s², and a jerk of 20 m/s³.
fn holding() -> ProcessNoise {
    ProcessNoise { accelerometer: 1e-4, jerk: 400.0, ..quiet() }
}

/// Level, still and facing north, sure of everything to 1e-12, predicted with a reading over its
/// interval of 1/400 s, then held for a gap and stepped `steps` times.
fn held_for(steps: usize) -> Filter {
    let mut filter = Filter::new(State::zeros(), Covariance::identity() * 1e-12).unwrap();
    filter.predict(&still(), 1.0 / 400.0, &holding()).unwrap();
    filter.hold(&holding(), 1.0 / 400.0);
    for _ in 0..steps {
        filter.predict(&still(), 1.0 / 400.0, &holding()).unwrap();
    }
    filter
}

#[test]
fn a_reading_held_across_a_gap_brings_its_one_error_and_what_holding_it_misses() {
    // A gap of 0.2 s, 80 steps of dt = 1/400 s, with the reading before it held: it stands for
    // the middle of its interval, dt/2 before the gap. Its error e, the same at every step, had
    // moved the front velocity over its own interval already, by e·dt, and moves it by e·0.2 s
    // more: a variance of 0.2025²·R in all, with R = 0.01²·400 = 0.04 the reading's own. (Begun
    // from nothing at the gap, it would be 0.2²·R, 2.5% less.) A specific force that changes at m
    // from the reading's middle moves it by m times the sum over the steps of the time from there
    // to each step's middle, (j + 1)·dt: dt²·80·81/2 = 0.02025 s², a variance of that squared times
    // 20². North follows the velocity a step behind: e·dt²·(1 + 2 + … + 80) = 0.02025 s² and
    // m·dt³·79·80·81/6 = 1.3331e-3 s³.
    //
    // Held as white noise instead, a new error each step, the velocity's variance would be
    // 0.2 s times the density squared, 2e-5: eighty times less than the error held, and nothing of
    // the change.
    let mut filter = held_for(80);
    filter.release();
    let (dt, r, m) = (1.0f64 / 400.0, 0.04, 400.0);
    let (velocity, velocity_change) = (0.2 + dt, dt * dt * 80.0 * 81.0 / 2.0);
    let (north, north_change) = (dt * dt * 80.0 * 81.0 / 2.0, dt.powi(3) * 79.0 * 80.0 * 81.0 / 6.0);
    let covariance = filter.covariance();
    let expect = |got: f64, want: f64| assert!((got - want).abs() < 1e-10 * (1.0 + want), "{got} against {want}");
    expect(covariance[(3, 3)], velocity * velocity * r + velocity_change * velocity_change * m + 1e-12);
    expect(covariance[(0, 0)], north * north * r + north_change * north_change * m + 1e-12);
    expect(covariance[(0, 3)], north * velocity * r + north_change * velocity_change * m);
    // The accelerometer errs on each axis alike, and the jerk is the same each way.
    expect(covariance[(4, 4)], covariance[(3, 3)]);
    expect(covariance[(5, 5)], covariance[(3, 3)]);
    expect(covariance[(1, 1)], covariance[(0, 0)]);
}

#[test]
fn a_correction_within_a_gap_takes_what_it_reads_out_of_what_the_held_reading_does() {
    // Half way across the same gap the front velocity is read exactly: it is then known, and so
    // is what the held reading's error and change had done to it. The second half moves it by
    // e·0.1 s and m·dt²·(81·80 − 41·40)/2 = m·0.015125 s² more, of the same e and m, which a
    // filter that knew nothing of the first half's would count again: 0.1547 m²/s², not 0.0919.
    let mut filter = held_for(40);
    let mut front = SMatrix::<f64, 1, STATES>::zeros();
    front[(0, 3)] = 1.0;
    filter.correct(&one(0.0), &front, &variance(1e-12), 10.0).unwrap();
    for _ in 0..40 {
        filter.predict(&still(), 1.0 / 400.0, &holding()).unwrap();
    }
    filter.release();
    let (dt, r, m) = (1.0f64 / 400.0, 0.04, 400.0);
    let change = dt * dt * (81.0 * 80.0 - 41.0 * 40.0) / 2.0;
    let velocity = 0.1 * 0.1 * r + change * change * m;
    let got = filter.covariance()[(3, 3)];
    assert!((got - velocity).abs() < 1e-9, "{got} against {velocity}");
}

#[test]
fn a_velocity_taken_for_the_truth_within_a_gap_no_longer_holds_what_the_held_reading_did() {
    // Half way across the same gap the velocity is taken for the truth, with a variance of 0.01
    // each way: it no longer depends on the held reading's error or change, and the second half
    // adds to it what it adds when read exactly, 0.0919 m²/s².
    let mut filter = held_for(40);
    let taken = SMatrix::<f64, 3, 3>::identity() * 0.01;
    filter.replace(3, &Vector3::zeros(), &taken).unwrap();
    for _ in 0..40 {
        filter.predict(&still(), 1.0 / 400.0, &holding()).unwrap();
    }
    filter.release();
    let (dt, r, m) = (1.0f64 / 400.0, 0.04, 400.0);
    let change = dt * dt * (81.0 * 80.0 - 41.0 * 40.0) / 2.0;
    let velocity = 0.01 + 0.1 * 0.1 * r + change * change * m;
    let got = filter.covariance()[(3, 3)];
    assert!((got - velocity).abs() < 1e-9, "{got} against {velocity}");
}

/// Level, still and facing north, sure of everything to 1e-12, considering a bias of the
/// accelerometer of 0.03 m/s² on each axis that has not yet moved the state.
fn biased() -> Filter {
    let bias = Considered::new(SMatrix::<f64, 3, 3>::identity() * 0.03f64.powi(2), SMatrix::zeros());
    Filter::considering(State::zeros(), Covariance::identity() * 1e-12, bias).unwrap()
}

/// `filter` predicted for a second at rest at 400 Hz, with no noise but the bias.
fn a_second_on(filter: &mut Filter) {
    for _ in 0..400 {
        filter.predict(&still(), 1.0 / 400.0, &quiet()).unwrap();
    }
}

#[test]
fn the_accelerometers_bias_is_counted_as_it_moves_the_state() {
    // A bias b on each axis, the same in every reading, moves the front velocity by b·t: after a
    // second, a variance of 0.03²·1². North follows it a step behind, b·dt²·(0 + 1 + … + 399), so
    // b·0.49875 s². What the bias has done is its slope, Γ, and the covariance has Γ·V·Γᵀ in it.
    // Taken for white noise of the same deviation each reading, read at 400 Hz, the velocity's
    // variance would be 400 times less. (The tilt's 1e-12 moves the velocity through gravity by
    // g²·t²·1e-12, 1e-10 in a second.)
    let mut filter = biased();
    a_second_on(&mut filter);
    let (velocity, north) = (1.0, 0.49875);
    let covariance = filter.covariance();
    let expect = |got: f64, want: f64| assert!((got - want).abs() < 1e-9, "{got} against {want}");
    expect(covariance[(3, 3)], 0.03f64.powi(2) * velocity * velocity);
    expect(covariance[(0, 0)], 0.03f64.powi(2) * north * north);
    expect(covariance[(0, 3)], 0.03f64.powi(2) * north * velocity);
    expect(filter.bias().slope()[(3, 0)], velocity);
    expect(filter.bias().slope()[(0, 0)], north);
    assert!(((filter.bias().covariance() - covariance).amax()) < 1e-9);
}

#[test]
fn a_correction_or_a_take_takes_out_of_the_bias_what_it_reads() {
    // After a second the front velocity is read exactly, or taken for the truth with a variance
    // of 0.01: it no longer depends on the bias, and a second more adds 0.03²·1² to it. A filter
    // that kept the slope it had would count the bias's first second again: (2² − 1²)·0.03².
    let mut read = biased();
    a_second_on(&mut read);
    let mut front = SMatrix::<f64, 1, STATES>::zeros();
    front[(0, 3)] = 1.0;
    read.correct(&one(0.0), &front, &variance(1e-12), 10.0).unwrap();
    assert!(read.bias().slope()[(3, 0)].abs() < 1e-6, "{}", read.bias().slope());
    a_second_on(&mut read);
    let got = read.covariance()[(3, 3)];
    assert!((got - 0.03f64.powi(2)).abs() < 1e-9, "{got}");
    let mut taken = biased();
    a_second_on(&mut taken);
    taken.replace(3, &Vector3::zeros(), &(SMatrix::<f64, 3, 3>::identity() * 0.01)).unwrap();
    assert_eq!(taken.bias().slope().fixed_rows::<3>(3).amax(), 0.0);
    a_second_on(&mut taken);
    let got = taken.covariance()[(3, 3)];
    assert!((got - 0.01 - 0.03f64.powi(2)).abs() < 1e-9, "{got}");
}

/// The covariance after a second at rest, from almost nothing, predicted at `hz`.
fn a_second_at(hz: f64, noise: &ProcessNoise) -> Covariance {
    let mut filter = Filter::new(State::zeros(), Covariance::identity() * 1e-30).unwrap();
    for _ in 0..hz as usize {
        filter.predict(&still(), 1.0 / hz, noise).unwrap();
    }
    *filter.covariance()
}

#[test]
fn the_covariance_a_second_on_is_the_same_at_200_and_400_hz() {
    // Noise given per second, and the IMU's per √Hz, grows the covariance by the second, not by
    // the step. What is left between the two rates is the steps' own error, which falls with dt:
    // under 1% here. Scaled by dt² instead, as ROScopter scales it, the noise of a second at 400
    // Hz would be half that at 200 Hz.
    let (slow, fast) = (a_second_at(200.0, &roscopters()), a_second_at(400.0, &roscopters()));
    for index in 0..12 {
        let (slow, fast) = (slow[(index, index)], fast[(index, index)]);
        // The least, the bias's, gains 1e-12 / 400 in a second: all of it from the noise.
        assert!(fast > 1e-15, "state {index} has grown only to {fast}");
        assert!((slow / fast - 1.0).abs() < 0.01, "state {index}: {slow} at 200 Hz, {fast} at 400 Hz");
    }
}

#[test]
fn roscopters_noise_as_densities_is_roscopters_covariance_step_at_400_hz() {
    // ROScopter adds (Q + G·Qu·Gᵀ)·dt² each step. From nothing, level and still, one step of
    // 1/400 s gives each state its Q·dt², and the IMU's noise besides: velocity gets the
    // accelerometer's variance, and the angles the gyroscope's, each times dt².
    let mut filter = Filter::new(State::zeros(), Covariance::identity() * 1e-30).unwrap();
    filter.predict(&still(), 1.0 / 400.0, &roscopters()).unwrap();
    let step = 1.0f64 / 400.0 / 400.0;
    let per_step = [9e-7, 9e-7, 1e-3, 1e-3, 1e-3, 1e-3, 1e-4, 1e-4, 1e-4, 1e-12, 1e-12, 1e-12];
    let imu = [0.0, 0.0, 0.0, 0.24525f64.powi(2), 0.24525f64.powi(2), 0.24525f64.powi(2)]
        .into_iter()
        .chain([0.13f64.to_radians().powi(2); 3])
        .chain([0.0; 3]);
    for (index, (state, imu)) in per_step.into_iter().zip(imu).enumerate() {
        let expected = (state + imu) * step;
        let got = filter.covariance()[(index, index)];
        assert!((got / expected - 1.0).abs() < 1e-6, "state {index}: {got} against {expected}");
    }
}

#[test]
fn the_receivers_slow_error_forgets_itself_over_its_time_constant_and_the_barometers_keeps_all_of_its() {
    // Still and level. The receiver's slow error is 2 m, unsure by 9 m², and goes with the
    // barometer's, 3 m and unsure by 4 m², by 1 m². With a time constant of 100 s, half a second
    // keeps e^(−0.005) of it: of its 2 m, and of what it goes with the barometer's by; and
    // e^(−0.01) of its variance, which gains half of the 0.18 m² a second it is given. The
    // barometer's error keeps all it had. With no time constant, so does the receiver's.
    let mut state = State::zeros();
    (state[BAROMETER_ERROR], state[RECEIVER_ERROR]) = (3.0, 2.0);
    let mut covariance = Covariance::identity() * 1e-6;
    (covariance[(BAROMETER_ERROR, BAROMETER_ERROR)], covariance[(RECEIVER_ERROR, RECEIVER_ERROR)]) = (4.0, 9.0);
    (covariance[(BAROMETER_ERROR, RECEIVER_ERROR)], covariance[(RECEIVER_ERROR, BAROMETER_ERROR)]) = (1.0, 1.0);
    let mut states = State::zeros();
    states[RECEIVER_ERROR] = 0.18;
    let forgetting = ProcessNoise { states, receiver_time_constant: 100.0, ..quiet() };
    let mut filter = Filter::new(state, covariance).unwrap();
    filter.predict(&still(), 0.5, &forgetting).unwrap();
    let (kept, after) = ((-0.005f64).exp(), filter.covariance());
    assert!((filter.state()[RECEIVER_ERROR] - 2.0 * kept).abs() < 1e-14, "{}", filter.state());
    assert_eq!(filter.state()[BAROMETER_ERROR], 3.0);
    assert!((after[(RECEIVER_ERROR, RECEIVER_ERROR)] - (9.0 * kept * kept + 0.09)).abs() < 1e-13, "{after}");
    assert!((after[(BAROMETER_ERROR, RECEIVER_ERROR)] - kept).abs() < 1e-14, "{after}");
    assert!((after[(BAROMETER_ERROR, BAROMETER_ERROR)] - 4.0).abs() < 1e-14, "{after}");
    let mut filter = Filter::new(state, covariance).unwrap();
    filter.predict(&still(), 0.5, &ProcessNoise { states, ..quiet() }).unwrap();
    assert_eq!(filter.state()[RECEIVER_ERROR], 2.0);
    assert!((filter.covariance()[(RECEIVER_ERROR, RECEIVER_ERROR)] - 9.09).abs() < 1e-13, "{}", filter.covariance());
}
