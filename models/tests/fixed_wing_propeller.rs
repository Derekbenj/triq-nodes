//! A fixed wing's motor and propeller, against the motor's equations and the propeller's
//! coefficients, with the Anaconda's numbers: ρ = 1.2682 kg/m³, D = 0.381 m, K_Q = 0.01705 N m/A,
//! R = 0.042 Ω, I₀ = 1.5 A and 24 V at full throttle.
use std::f64::consts::PI;
use triq_models::fixed_wing::Settings;
use triq_models::fixed_wing::propeller::{self, Propeller};

const RHO: f64 = 1.2682;
const D: f64 = 0.381;
const KQ: f64 = 0.01705;
const OHMS: f64 = 0.042;
const NO_LOAD: f64 = 1.5;
const VOLTS: f64 = 24.0;
const CT: [f64; 3] = [0.06288743, -0.02704452, -0.31320732];
const CQ: [f64; 3] = [0.00614891, -0.0106795, -0.011779];

/// A propeller at Ω rad/s with the air at V along its shaft, as its coefficients have it: at
/// the advance ratio J = 2π V / (Ω D), thrust ρ (Ω / 2π)² D⁴ C_T(J) and torque ρ (Ω / 2π)² D⁵ C_Q(J).
fn fitted(speed: f64, inflow: f64) -> (f64, f64) {
    let j = 2.0 * PI * inflow / (speed * D);
    let polynomial = |c: [f64; 3]| c[0] + c[1] * j + c[2] * j * j;
    let turns = speed / (2.0 * PI);
    (RHO * turns * turns * D.powi(4) * polynomial(CT), RHO * turns * turns * D.powi(5) * polynomial(CQ))
}

/// The torque of the motor at Ω and `throttle`: at the voltage throttle · 24 V it draws
/// (V − K_Q Ω) / R, its back EMF being K_Q Ω, and turns with K_Q times that less I₀.
fn motor(speed: f64, throttle: f64) -> f64 {
    KQ * ((throttle * VOLTS - KQ * speed) / OHMS - NO_LOAD)
}

#[test]
fn at_full_throttle_standing_still_it_turns_where_the_quadratic_says_and_pushes_53_n() {
    // Standing still J = 0, so the propeller takes ρ D⁵ C_Q0 Ω² / 4π², and with the motor's
    // torque that is a Ω² + b Ω + c = 0 with
    //   a = ρ D⁵ C_Q0 / 4π² = 1.5858 · 10⁻⁶,  b = K_Q² / R = 0.0069214,  c = K_Q I₀ − K_Q V / R = −9.7173,
    // and the speed is the positive root, (−b + √(b² − 4ac)) / 2a = 1117.7 rad/s. There it pushes
    // ρ D⁴ C_T0 Ω² / 4π² = 53.18 N and takes ρ D⁵ C_Q0 Ω² / 4π² = 1.981 N m.
    let four_pi_squared = 4.0 * PI * PI;
    let (a, b, c) = (RHO * D.powi(5) * CQ[0] / four_pi_squared, KQ * KQ / OHMS, KQ * NO_LOAD - KQ * VOLTS / OHMS);
    assert!((a - 1.5858e-6).abs() < 1e-10 && (b - 0.0069214).abs() < 1e-7 && (c + 9.7173).abs() < 1e-4);
    let speed = (-b + (b * b - 4.0 * a * c).sqrt()) / (2.0 * a);
    let thrust = RHO * D.powi(4) * CT[0] * speed * speed / four_pi_squared;
    let torque = RHO * D.powi(5) * CQ[0] * speed * speed / four_pi_squared;
    assert!((speed - 1117.7).abs() < 0.05 && (thrust - 53.18).abs() < 0.005 && (torque - 1.981).abs() < 5e-4);
    let made = propeller::at(&Settings::default(), 1.0, 0.0);
    for (name, got, expected) in
        [("speed", made.speed, speed), ("thrust", made.thrust, thrust), ("torque", made.torque, torque)]
    {
        assert!((got / expected - 1.0).abs() < 1e-12, "{name}: {got} against {expected}");
    }
}

#[test]
fn where_it_settles_the_motors_torque_meets_the_propellers_at_any_throttle_and_airspeed() {
    let settings = Settings::default();
    for throttle in [0.3, 0.6, 0.8, 1.0] {
        for inflow in [0.0, 4.0, 8.0, 12.0, 16.0, 20.0, 24.0] {
            let Propeller { speed, thrust, torque } = propeller::at(&settings, throttle, inflow);
            assert!(speed > 0.0, "throttle {throttle} at {inflow} m/s");
            let (pushed, taken) = fitted(speed, inflow);
            let at = format!("throttle {throttle} at {inflow} m/s: {speed} rad/s");
            assert!((motor(speed, throttle) - taken).abs() < 1e-9, "{at}: {} against {taken}", motor(speed, throttle));
            // Where the fit says the propeller would pull, or be turned by the air, it does neither.
            assert!((thrust - pushed.max(0.0)).abs() < 1e-9, "{at}: {thrust} against {pushed}");
            assert!((torque - taken.max(0.0)).abs() < 1e-9, "{at}: {torque} against {taken}");
        }
    }
}

#[test]
fn the_faster_the_air_comes_the_faster_it_turns_and_past_a_walking_pace_the_less_it_pushes() {
    // As J grows its coefficients fall: it takes less torque, so the motor speeds up. Standing
    // still at full throttle that speeding up wins, for a while. With a = ρ D⁵ C_Q0 / 4π² and b as
    // above, dΩ/dV = −(ρ D⁴ C_Q1 / 2π) Ω / (2 a Ω + b) = 4.85 rad/s per m/s, which adds
    // 2 T Ω' / Ω = 0.46 N per m/s, and the C_T1 term takes ρ D³ C_T1 Ω / 2π = 0.34: thrust grows
    // by 0.12 N per m/s at first, and falls once J² has its say.
    let settings = Settings::default();
    for throttle in [0.7, 1.0] {
        let still = propeller::at(&settings, throttle, 0.0);
        let mut before = still;
        for step in 1..=28 {
            let inflow = step as f64;
            let now = propeller::at(&settings, throttle, inflow);
            if now.thrust == 0.0 {
                break;
            }
            let at = format!("throttle {throttle} at {inflow} m/s: {now:?} after {before:?}");
            assert!(now.speed > before.speed && now.thrust < 1.002 * still.thrust, "{at}");
            assert!(inflow < 2.0 || now.thrust < before.thrust, "{at}");
            before = now;
        }
        assert!(before.thrust < 0.5 * still.thrust, "throttle {throttle}: {before:?}");
    }
}

#[test]
fn with_the_throttle_closed_it_pushes_nothing_at_any_airspeed() {
    // Standing still c = K_Q I₀ > 0 and b > 0, so both roots are negative: it does not turn.
    // Moving, the air turns it against the motor: at 20 m/s it windmills at about 50 rad/s,
    // where the fit would have it pull back with 23 N.
    let settings = Settings::default();
    let still = propeller::at(&settings, 0.0, 0.0);
    assert_eq!(still, Propeller { speed: 0.0, thrust: 0.0, torque: 0.0 });
    let windmilling = propeller::at(&settings, 0.0, 20.0);
    assert!((fitted(windmilling.speed, 20.0).0 + 23.3).abs() < 0.1, "{windmilling:?}");
    for inflow in [0.0, 2.0, 5.0, 20.0, 40.0, -10.0] {
        let made = propeller::at(&settings, 0.0, inflow);
        assert!(made.speed.is_finite(), "{inflow} m/s: {made:?}");
        assert_eq!((made.thrust, made.torque), (0.0, 0.0), "{inflow} m/s");
    }
}

#[test]
fn past_the_advance_ratio_of_no_thrust_it_pushes_nothing_rather_than_pulling() {
    // C_T(J) is 0 at J = 0.407. At full throttle and 40 m/s the fit is past it, and pulls.
    let made = propeller::at(&Settings::default(), 1.0, 40.0);
    assert!(fitted(made.speed, 40.0).0 < -5.0, "{made:?}");
    assert_eq!((made.thrust, made.torque), (0.0, 0.0));
}

#[test]
fn a_speed_that_is_no_root_is_no_speed() {
    // Driven backward, at −1, c = K_Q I₀ + K_Q 24 / R = 9.77 is more than b² / 4a = 7.55:
    // the quadratic has no root, and the motor does not turn.
    let made = propeller::at(&Settings::default(), -1.0, 0.0);
    assert_eq!(made, Propeller { speed: 0.0, thrust: 0.0, torque: 0.0 });
}

#[test]
fn with_the_air_from_behind_the_advance_ratio_is_negative() {
    // Going backward at 10 m/s at full throttle, the air meets the propeller at −10 m/s along its
    // shaft: b = K_Q² / R + ρ D⁴ C_Q1 (−10) / 2π = 0.0073756 and c = ρ D³ C_Q2 100 − K_Q 24 / R + K_Q I₀
    // = −9.7999, so it turns at 1078.6 rad/s and pushes 47.01 N, where with the air from ahead at
    // 10 m/s it would turn at 1176.1 rad/s and push 49.57 N.
    let settings = Settings::default();
    let behind = propeller::at(&settings, 1.0, -10.0);
    assert!((behind.speed - 1078.6).abs() < 0.05 && (behind.thrust - 47.01).abs() < 0.005, "{behind:?}");
    let (pushed, taken) = fitted(behind.speed, -10.0);
    assert!((behind.thrust - pushed).abs() < 1e-9 && (motor(behind.speed, 1.0) - taken).abs() < 1e-9);
    let ahead = propeller::at(&settings, 1.0, 10.0);
    assert!((ahead.speed - 1176.1).abs() < 0.05 && (ahead.thrust - 49.57).abs() < 0.005, "{ahead:?}");
}
