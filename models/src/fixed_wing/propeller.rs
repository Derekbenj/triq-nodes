//! A fixed wing's motor and propeller, as Beard and McLain's supplement to chapter 4 and
//! ROSflight have them: the speed at which the motor's torque meets the propeller's, and the
//! thrust and torque of the propeller there.
use super::Settings;
use std::f64::consts::PI;

/// What a fixed wing's propeller does, settled at one throttle and one airspeed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Propeller {
    /// Radians a second.
    pub speed: f64,
    /// Newtons, along the body's front.
    pub thrust: f64,
    /// Newton metres: what the air holds the propeller back with. The motor that keeps it turning
    /// pushes the aircraft the other way.
    pub torque: f64,
}

/// The propeller turned by its motor at `throttle`, with the air coming at it along its shaft at
/// `inflow`, in metres a second.
///
/// At Ω radians a second, n = Ω / 2π turns a second, a propeller of diameter D meets the air at
/// the advance ratio J = V / (n D), and makes thrust ρ n² D⁴ C_T(J) and takes torque
/// ρ n² D⁵ C_Q(J), each C(J) being C₀ + C₁ J + C₂ J². Its motor, given the voltage throttle · V
/// and turning against its back EMF K_Q Ω, draws (throttle · V − K_Q Ω) / R and turns with K_Q
/// times that less its no-load current I₀. It settles where the two torques meet:
///
/// ```text
/// a Ω² + b Ω + c = 0,   a = ρ D⁵ C_Q0 / 4π²
///                       b = ρ D⁴ C_Q1 V / 2π + K_Q² / R
///                       c = ρ D³ C_Q2 V² − K_Q throttle V / R + K_Q I₀
/// ```
pub fn at(settings: &Settings, throttle: f64, inflow: f64) -> Propeller {
    let (rho, diameter, k, ohms) =
        (settings.air_density, settings.propeller_diameter, settings.motor_constant, settings.motor_resistance);
    let ([ct0, ct1, ct2], [cq0, cq1, cq2]) = (settings.thrust_coefficients, settings.torque_coefficients);
    let a = rho * diameter.powi(5) * cq0 / (4.0 * PI * PI);
    let b = rho * diameter.powi(4) * cq1 * inflow / (2.0 * PI) + k * k / ohms;
    let c = rho * diameter.powi(3) * cq2 * inflow * inflow - k * throttle * settings.battery_voltage / ohms
        + k * settings.no_load_current;
    // The larger root: there a little more speed takes more torque than the motor gives, so it
    // settles there. A root that is negative, or none at all, is a motor that does not turn.
    let root = (-b + (b * b - 4.0 * a * c).sqrt()) / (2.0 * a);
    let speed = if root > 0.0 { root } else { 0.0 };
    // n² D² C(J) multiplied out: n D is how far the propeller would go a second at J = 1, and a
    // stopped propeller is then no division by nothing.
    let swept = speed / (2.0 * PI) * diameter;
    let fitted = |c0: f64, c1: f64, c2: f64| c0 * swept * swept + c1 * inflow * swept + c2 * inflow * inflow;
    // The coefficients are a fit to a propeller that pushes. Past the advance ratio where its
    // thrust is nothing they go on falling, to a pull of 23 N at 20 m/s for the Anaconda's with
    // its throttle closed, which no propeller of that size makes: here it makes nothing.
    Propeller {
        speed,
        thrust: (rho * diameter * diameter * fitted(ct0, ct1, ct2)).max(0.0),
        torque: (rho * diameter.powi(3) * fitted(cq0, cq1, cq2)).max(0.0),
    }
}
