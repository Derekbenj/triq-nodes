//! One PID loop: what each of its terms does, and how it keeps within its limits.
//!
//! Steps are a quarter or half a second where the numbers allow, so that every sum is exact.
use serde_json::json;
use triq_algorithm_controllers::{Pid, PidGains};

/// A loop with the gains a test asks for, a derivative filter of 0.05 s, and no limits.
fn gains(kp: f64, ki: f64, kd: f64) -> PidGains {
    PidGains { kp, ki, kd, tau: 0.05, min: None, max: None }
}

fn limited(kp: f64, ki: f64, kd: f64, min: f64, max: f64) -> PidGains {
    PidGains { min: Some(min), max: Some(max), ..gains(kp, ki, kd) }
}

#[test]
fn the_proportional_term_is_the_gain_times_the_error() {
    let mut pid = Pid::new(gains(2.5, 0.0, 0.0)).unwrap();
    assert_eq!(pid.step(3.0, 1.0, None, 0.25), Ok(5.0));
    assert_eq!(pid.step(-1.0, 1.0, None, 0.25), Ok(-5.0));
}

#[test]
fn the_integral_is_the_trapezoid_rule_over_the_errors_since_the_first_sample() {
    // Errors 1, 2, 3, 4 half a second apart lie on the line e(t) = 1 + 2t, over which the
    // trapezoid rule is exact: its integral from the first sample is t + t², so 0, 0.75, 2 and
    // 3.75, and the loop gives twice that. The first sample has nothing before it to integrate.
    let mut pid = Pid::new(gains(0.0, 2.0, 0.0)).unwrap();
    let outputs: Vec<f64> = [1.0, 2.0, 3.0, 4.0].map(|error| pid.step(error, 0.0, None, 0.5).unwrap()).to_vec();
    assert_eq!(outputs, [0.0, 1.5, 4.0, 7.5]);
    // The error is the target less the measurement.
    let mut pid = Pid::new(gains(0.0, 2.0, 0.0)).unwrap();
    let outputs: Vec<f64> =
        [-1.0, -2.0, -3.0, -4.0].map(|measured| pid.step(0.0, measured, None, 0.5).unwrap()).to_vec();
    assert_eq!(outputs, [0.0, 1.5, 4.0, 7.5]);
}

#[test]
fn the_derivative_is_the_measurements_rate_through_a_lag_worked_out_exactly() {
    // The filter is the lag 1/(τs + 1) on how fast the measurement changes. Over a step of T that
    // rate is the difference quotient u = (x[n] − x[n−1])/T, held, which the lag answers exactly:
    // d[n] = a·d[n−1] + (1 − a)·u with a = e^(−T/τ). A step of 1 in the measurement, after one
    // sample at 0, is answered with (1 − a)/T and then that times a each step after: never of the
    // other sign, whether T is far below τ, near it, or far above it. Tustin's rule would have
    // a = (2τ − T)/(2τ + T), which is −2/3 at T = 10τ, and ring.
    let tau = 0.05;
    for dt in [tau / 20.0, tau, 10.0 * tau] {
        let mut pid = Pid::new(PidGains { tau, ..gains(0.0, 0.0, 1.0) }).unwrap();
        assert_eq!(pid.step(0.0, 0.0, None, dt), Ok(0.0));
        let (a, first) = ((-dt / tau).exp(), (1.0 - (-dt / tau).exp()) / dt);
        let mut area = 0.0;
        for n in 0..2000 {
            let output = pid.step(0.0, 1.0, None, dt).unwrap();
            // The derivative term opposes a rising measurement.
            let expected = -first * a.powi(n);
            assert!((output - expected).abs() <= 1e-12 * first, "T = {dt}, step {n}: {output}, not {expected}");
            area += -output * dt;
        }
        // A filter that passes slow changes unchanged gives, over time, the step itself.
        assert!((area - 1.0).abs() < 1e-9, "T = {dt}: {area}");
    }
}

#[test]
fn the_derivative_of_a_steady_climb_rises_to_its_rate() {
    // x = 3t: the difference quotient is 3 every step, and the lag rises to it as 3·(1 − aⁿ).
    let (tau, dt) = (0.05, 0.01);
    let mut pid = Pid::new(PidGains { tau, ..gains(0.0, 0.0, 1.0) }).unwrap();
    let a = (-dt / tau).exp();
    for n in 0..100 {
        let output = pid.step(0.0, 3.0 * dt * f64::from(n), None, dt).unwrap();
        let expected = -3.0 * (1.0 - a.powi(n));
        assert!((output - expected).abs() < 1e-12, "step {n}: {output}, not {expected}");
    }
}

#[test]
fn a_filter_of_no_time_is_the_difference_quotient() {
    let mut pid = Pid::new(PidGains { tau: 0.0, ..gains(0.0, 0.0, 1.0) }).unwrap();
    assert_eq!(pid.step(0.0, 0.0, None, 0.5), Ok(0.0));
    assert_eq!(pid.step(0.0, 2.0, None, 0.5), Ok(-4.0));
    assert_eq!(pid.step(0.0, 2.0, None, 0.5), Ok(0.0));
}

#[test]
fn a_step_in_the_target_moves_the_proportional_term_alone() {
    let mut pid = Pid::new(gains(1.0, 0.0, 1.0)).unwrap();
    assert_eq!(pid.step(0.0, 0.0, None, 0.25), Ok(0.0));
    assert_eq!(pid.step(5.0, 0.0, None, 0.25), Ok(5.0));
}

#[test]
fn a_measured_rate_takes_the_place_of_the_filtered_derivative() {
    let mut pid = Pid::new(gains(2.0, 0.0, 0.5)).unwrap();
    // From the first sample on: kp times the error, less kd times the rate.
    assert_eq!(pid.step(1.0, 0.0, Some(3.0), 0.25), Ok(2.0 - 1.5));
    // The measurement jumps, and only the rate given counts.
    assert_eq!(pid.step(1.0, 0.5, Some(-1.0), 0.25), Ok(1.0 + 0.5));
}

#[test]
fn the_first_sample_after_a_reset_starts_the_history_without_a_kick() {
    // Far from zero, where a derivative or an integral taken from a zero that was never measured
    // would be large: 8 in 0.01 s through the filter is 8·(1 − e^(−0.2))/0.01, about 145.
    let mut pid = Pid::new(gains(1.0, 1.0, 1.0)).unwrap();
    assert_eq!(pid.step(10.0, 8.0, None, 0.01), Ok(2.0));
    for _ in 0..10 {
        pid.step(10.0, 9.0, None, 0.01).unwrap();
    }
    pid.reset();
    assert_eq!(pid.step(10.0, 8.0, None, 0.01), Ok(2.0));
}

#[test]
fn restarting_forgets_the_history_and_keeps_what_the_integral_learned() {
    let mut pid = Pid::new(gains(0.0, 1.0, 1.0)).unwrap();
    pid.step(1.0, 0.0, None, 0.5).unwrap();
    // 0.25 · (1 + 1) = 0.5 learned.
    assert_eq!(pid.step(1.0, 0.0, None, 0.5), Ok(0.5));
    pid.restart();
    // A measurement far from the last: no derivative, no trapezoid back to the old error.
    assert_eq!(pid.step(1.0, 4.0, None, 0.5), Ok(0.5));
}

#[test]
fn the_output_is_kept_within_its_limits() {
    let mut pid = Pid::new(limited(1.0, 0.0, 0.0, -2.0, 3.0)).unwrap();
    assert_eq!(pid.step(5.0, 0.0, None, 0.25), Ok(3.0));
    assert_eq!(pid.step(-5.0, 0.0, None, 0.25), Ok(-2.0));
    assert_eq!(pid.step(1.0, 0.0, None, 0.25), Ok(1.0));
}

#[test]
fn the_integral_stops_growing_when_the_output_reaches_a_limit() {
    // An integral alone and an error of 1, a quarter of a second apart: 0.25 a step, up to the top
    // limit of 1; and the same the other way, down to the bottom one of −1.
    for sign in [1.0, -1.0] {
        let mut pid = Pid::new(limited(0.0, 1.0, 0.0, -1.0, 1.0)).unwrap();
        let outputs: Vec<f64> = (0..8).map(|_| pid.step(sign, 0.0, None, 0.25).unwrap()).collect();
        assert_eq!(outputs, [0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0].map(|output| sign * output));
        // An error the other way: the trapezoid of 1 and −1 adds nothing, and then each step takes
        // 0.25 off at once. Had the integral kept growing, it would still be past the limit.
        assert_eq!(pid.step(-sign, 0.0, None, 0.25), Ok(sign));
        assert_eq!(pid.step(-sign, 0.0, None, 0.25), Ok(sign * 0.75));
    }
}

#[test]
fn an_error_too_large_for_the_limits_teaches_the_integral_nothing() {
    for sign in [1.0, -1.0] {
        let mut pid = Pid::new(limited(2.0, 1.0, 0.0, -10.0, 10.0)).unwrap();
        for _ in 0..1000 {
            assert_eq!(pid.step(sign * 100.0, 0.0, None, 0.01), Ok(sign * 10.0));
        }
        // A small error the other way gives 2 from the proportional term, against the half
        // trapezoid back from the last large error, 0.005 · (100 − 1). Ten seconds of 100 learned
        // would be 1000.
        let output = pid.step(-sign, 0.0, None, 0.01).unwrap();
        assert!((output - sign * (-2.0 + 0.005 * 99.0)).abs() < 1e-12, "{output}");
    }
}

#[test]
fn an_integral_step_back_from_a_limit_is_taken_while_the_output_is_still_there() {
    // The measurement moves fast toward its target: the derivative term, −kd times the rate,
    // holds the output at a limit, while the error, of the other sign, takes 0.125 a step off
    // the integral. From above to the top limit, and from below to the bottom one.
    for sign in [1.0, -1.0] {
        let mut pid = Pid::new(limited(1.0, 1.0, 1.0, -1.0, 1.0)).unwrap();
        assert_eq!(pid.step(0.0, sign * 0.5, Some(sign * -10.0), 0.25), Ok(sign));
        assert_eq!(pid.step(0.0, sign * 0.5, Some(sign * -10.0), 0.25), Ok(sign));
        // Stopped: 0.5 from the proportional term and 0.25 from the integral, both against.
        assert_eq!(pid.step(0.0, sign * 0.5, Some(0.0), 0.25), Ok(sign * -0.75));
    }
}

#[test]
fn what_the_integral_learned_survives_a_while_at_the_limit() {
    // An error of 0.5 teaches 0.125 a step: after four, the proportional term and the integral
    // together are at the limit of 1.
    let mut pid = Pid::new(limited(1.0, 1.0, 0.0, -1.0, 1.0)).unwrap();
    let outputs: Vec<f64> = (0..5).map(|_| pid.step(0.5, 0.0, None, 0.25).unwrap()).collect();
    assert_eq!(outputs, [0.5, 0.625, 0.75, 0.875, 1.0]);
    // A larger error holds the output at the limit, and is not learned.
    assert_eq!(pid.step(0.75, 0.0, None, 0.25), Ok(1.0));
    // Back on target, the 0.5 learned is still there, with the half trapezoid down from 0.75:
    // 0.125 · 0.75. Cutting the integral to the 0.25 the limit had room for would give 0.34375.
    assert_eq!(pid.step(0.0, 0.0, None, 0.25), Ok(0.59375));
    assert_eq!(pid.step(0.0, 0.0, None, 0.25), Ok(0.59375));
}

#[test]
fn the_integral_counts_even_while_the_proportional_term_alone_is_past_the_limit() {
    // An error of −1 teaches −0.25 a step: −2 after eight.
    let mut pid = Pid::new(limited(1.0, 1.0, 0.0, -10.0, 10.0)).unwrap();
    for _ in 0..9 {
        pid.step(-1.0, 0.0, None, 0.25).unwrap();
    }
    assert_eq!(pid.step(0.0, 0.0, None, 0.25), Ok(-2.125));
    assert_eq!(pid.step(0.0, 0.0, None, 0.25), Ok(-2.125));
    // An error of 11 is past the limit alone; with the −2.125 learned the output is 8.875, and
    // the step of the integral toward the limit, 0.125 · 11, would take it past and is not taken.
    assert_eq!(pid.step(11.0, 0.0, None, 0.25), Ok(8.875));
}

#[test]
fn a_step_more_than_a_second_after_the_last_starts_the_history_again() {
    let mut pid = Pid::new(gains(0.0, 1.0, 1.0)).unwrap();
    assert_eq!(pid.step(1.0, 0.0, None, 0.5), Ok(0.0));
    assert_eq!(pid.step(1.0, 0.0, None, 0.5), Ok(0.5));
    // Two seconds later the measurement is 4: nothing is integrated across the gap, nothing
    // differentiated, and what was learned is kept.
    assert_eq!(pid.step(1.0, 4.0, None, 2.0), Ok(0.5));
    // From there on, as before: 0.25 · (−3 − 3) more, and the measurement holds still.
    assert_eq!(pid.step(1.0, 4.0, None, 0.5), Ok(-1.0));
}

#[test]
fn a_sample_that_cannot_be_used_is_refused_and_changes_nothing() {
    let mut pid = Pid::new(limited(1.0, 1.0, 1.0, -5.0, 5.0)).unwrap();
    pid.step(1.0, 0.0, None, 0.01).unwrap();
    pid.step(1.0, 0.2, None, 0.01).unwrap();
    let before = pid.clone();
    let (nan, infinity) = (f64::NAN, f64::INFINITY);
    let samples = [
        (nan, 0.0, None, 0.01),
        (1.0, nan, None, 0.01),
        (infinity, 0.0, None, 0.01),
        (1.0, -infinity, None, 0.01),
        (1.0, 0.0, Some(nan), 0.01),
        (1.0, 0.0, Some(infinity), 0.01),
        (1.0, 0.0, None, 0.0),
        (1.0, 0.0, None, -0.01),
        (1.0, 0.0, None, nan),
        (1.0, 0.0, None, infinity),
    ];
    for (target, measured, rate, dt) in samples {
        assert!(pid.step(target, measured, rate, dt).is_err(), "{target} {measured} {rate:?} {dt}");
        assert_eq!(pid, before);
    }
    // An output too large to be a number is refused too, rather than passed off as the limit.
    let mut huge = Pid::new(limited(f64::MAX, 0.0, 0.0, -1.0, 1.0)).unwrap();
    let before = huge.clone();
    assert!(huge.step(4.0, 0.0, None, 0.01).is_err());
    assert_eq!(huge, before);
}

#[test]
fn gains_that_make_no_loop_are_refused_with_a_reason() {
    let fine = limited(1.0, 1.0, 1.0, -1.0, 1.0);
    assert!(Pid::new(fine).is_ok());
    let bad = [
        PidGains { kp: -1.0, ..fine },
        PidGains { ki: f64::NAN, ..fine },
        PidGains { kd: f64::INFINITY, ..fine },
        PidGains { tau: -0.05, ..fine },
        PidGains { tau: f64::NAN, ..fine },
        PidGains { min: Some(2.0), ..fine },
        PidGains { max: Some(f64::NAN), ..fine },
    ];
    for gains in bad {
        let reason = Pid::new(gains).expect_err(&format!("{gains:?} should be refused"));
        assert!(!reason.is_empty());
    }
}

#[test]
fn a_loop_in_json_has_no_limit_where_one_is_left_out_or_null() {
    let free: PidGains = serde_json::from_value(json!({ "kp": 1.0, "ki": 0.5, "kd": 0.0, "tau": 0.05 })).unwrap();
    assert_eq!(free, PidGains { kp: 1.0, ki: 0.5, kd: 0.0, tau: 0.05, min: None, max: None });
    let above: PidGains =
        serde_json::from_value(json!({ "kp": 1.0, "ki": 0.5, "kd": 0.0, "tau": 0.05, "min": null, "max": 2.0 }))
            .unwrap();
    assert_eq!((above.min, above.max), (None, Some(2.0)));
    // Without a limit, nothing holds the output.
    let mut pid = Pid::new(free).unwrap();
    assert_eq!(pid.step(1e300, 0.0, None, 0.25), Ok(1e300));
    // The gains and the filter are given whole.
    assert!(serde_json::from_value::<PidGains>(json!({ "kp": 1.0 })).is_err());
}

#[test]
fn a_step_is_held_within_limits_of_its_own_as_well_as_the_loops() {
    // The loop may give from −10 to 10; this step, from −2 to 3.
    let mut pid = Pid::new(limited(1.0, 0.0, 0.0, -10.0, 10.0)).unwrap();
    assert_eq!(pid.step_within(5.0, 0.0, None, 0.25, -2.0, 3.0), Ok(3.0));
    assert_eq!(pid.step_within(-5.0, 0.0, None, 0.25, -2.0, 3.0), Ok(-2.0));
    assert_eq!(pid.step_within(1.0, 0.0, None, 0.25, -2.0, 3.0), Ok(1.0));
    // The loop's own limits still hold where they are the tighter.
    let mut pid = Pid::new(limited(1.0, 0.0, 0.0, -1.0, 1.0)).unwrap();
    assert_eq!(pid.step_within(5.0, 0.0, None, 0.25, -2.0, 3.0), Ok(1.0));
}

#[test]
fn the_integral_does_not_learn_past_a_steps_limit_and_learns_back_from_it() {
    // An integral alone and an error of 1, a quarter of a second apart, 0.25 a step, held this
    // time to 0.5: it stops there. Given room again, it goes on from 0.5, not from where it would
    // have been had it learned on.
    let mut pid = Pid::new(gains(0.0, 1.0, 0.0)).unwrap();
    let outputs: Vec<f64> = (0..6).map(|_| pid.step_within(1.0, 0.0, None, 0.25, -1.0, 0.5).unwrap()).collect();
    assert_eq!(outputs, [0.0, 0.25, 0.5, 0.5, 0.5, 0.5]);
    assert_eq!(pid.step(1.0, 0.0, None, 0.25), Ok(0.75));
    // And back down from a limit below, while the output is still held there.
    let mut pid = Pid::new(gains(0.0, 1.0, 0.0)).unwrap();
    for _ in 0..6 {
        pid.step_within(-1.0, 0.0, None, 0.25, -0.5, 1.0).unwrap();
    }
    assert_eq!(pid.step_within(1.0, 0.0, None, 0.25, -0.25, 1.0), Ok(-0.25));
    assert_eq!(pid.step(1.0, 0.0, None, 0.25), Ok(-0.25));
}

#[test]
fn a_step_with_no_limits_of_its_own_is_a_plain_step() {
    let mut plain = Pid::new(limited(1.0, 0.5, 0.2, -3.0, 3.0)).unwrap();
    let mut within = plain.clone();
    for n in 0..20 {
        let measured = (f64::from(n) * 0.3).sin();
        let free = within.step_within(1.0, measured, None, 0.05, f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(free, plain.step(1.0, measured, None, 0.05));
    }
}

#[test]
fn limits_for_a_step_that_leave_nothing_are_refused_and_change_nothing() {
    let mut pid = Pid::new(limited(1.0, 1.0, 0.0, -1.0, 1.0)).unwrap();
    pid.step(0.5, 0.0, None, 0.25).unwrap();
    let before = pid.clone();
    for (least, most) in [(2.0, 3.0), (0.5, -0.5), (f64::NAN, 1.0), (-1.0, f64::NAN)] {
        assert!(pid.step_within(0.5, 0.0, None, 0.25, least, most).is_err(), "{least} to {most}");
        assert_eq!(pid, before);
    }
}
