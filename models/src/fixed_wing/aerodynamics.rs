//! What the air does to a fixed wing: Beard and McLain's model ("Small Unmanned Aircraft",
//! chapter 4), with the stall the book blends toward a flat plate.
//!
//! Its axes are the body's: front, right and down. Vₐ is the airspeed, α the angle of attack, β
//! the sideslip, and p, q and r the rates of roll, pitch and yaw.
use super::Settings;
use crate::Wrench;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// How a coefficient of lift or of the pitching moment grows with the angle of attack α, the
/// pitch rate q and the elevator δe, below the stall:
///
/// ```text
/// zero + alpha α + pitch_rate c q / (2 Vₐ) + elevator δe
/// ```
///
/// with c the wing's chord and Vₐ the airspeed. Given whole in settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Longitudinal {
    pub zero: f64,
    /// Per radian.
    pub alpha: f64,
    pub pitch_rate: f64,
    /// Per radian.
    pub elevator: f64,
}

/// How the drag coefficient grows, below the stall:
///
/// ```text
/// parasitic + (C_L0 + C_Lα α)² / (π e AR) + pitch_rate c q / (2 Vₐ) + elevator δe
/// ```
///
/// with e the `oswald_efficiency` and AR = b² / S the wing's aspect ratio. The second term is the
/// drag of making lift. Given whole in settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Drag {
    pub parasitic: f64,
    pub oswald_efficiency: f64,
    pub pitch_rate: f64,
    /// Per radian.
    pub elevator: f64,
}

/// How a coefficient of side force, of roll or of yaw grows with the sideslip β, the roll rate p,
/// the yaw rate r, the aileron δa and the rudder δr:
///
/// ```text
/// zero + sideslip β + roll_rate b p / (2 Vₐ) + yaw_rate b r / (2 Vₐ) + aileron δa + rudder δr
/// ```
///
/// with b the wing's span. Given whole in settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Lateral {
    pub zero: f64,
    /// Per radian.
    pub sideslip: f64,
    pub roll_rate: f64,
    pub yaw_rate: f64,
    /// Per radian.
    pub aileron: f64,
    /// Per radian.
    pub rudder: f64,
}

/// How far each control surface is turned, in radians, signed as a command is: a positive
/// aileron rolls the aircraft right, a positive elevator pitches its nose down, and a positive
/// rudder turns its nose left.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Deflections {
    pub aileron: f64,
    pub elevator: f64,
    pub rudder: f64,
}

/// The air going past a body: how fast, and from which way, along the body's own axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flow {
    /// Metres a second: Vₐ.
    pub airspeed: f64,
    /// Radians: α, positive when the air comes from below the front.
    pub angle_of_attack: f64,
    /// Radians: β, positive when the air comes from the right of the front.
    pub sideslip: f64,
}

impl Flow {
    /// The flow past a body going `air` through the air, (u, v, w) along its own axes.
    ///
    /// α = atan2(w, u) and β = asin(v / Vₐ), which is atan2(v, √(u² + w²)): the same angle, and
    /// standing still both are 0, where v / Vₐ would not be a number.
    pub fn of(air: DVec3) -> Self {
        Self { airspeed: air.length(), angle_of_attack: air.z.atan2(air.x), sideslip: air.y.atan2(air.x.hypot(air.z)) }
    }
}

/// The force and the moment of still air on a fixed wing going `air` through it, (u, v, w) along
/// its own axes, turning at `rates`, (p, q, r) about them, with its surfaces at `surfaces`.
///
/// Lift, drag and the pitching moment are the book's, made by the air in the wing's plane of
/// symmetry: the air along the span slides past its sections and presses on none of them. That air
/// comes at α, at √(u² + w²) = Vₐ cos β, and presses with the book's ½ρVₐ² times cos²β. The side
/// force and the rolling and yawing moments are the book's, made by all of the air.
pub fn wrench(settings: &Settings, air: DVec3, rates: DVec3, surfaces: &Deflections) -> Wrench {
    let Flow { airspeed, angle_of_attack: alpha, sideslip: beta } = Flow::of(air);
    let Deflections { aileron: delta_a, elevator: delta_e, rudder: delta_r } = *surfaces;
    let (rho, area, span, chord) = (settings.air_density, settings.wing_area, settings.wing_span, settings.wing_chord);
    let in_plane = air.x.hypot(air.z);
    // The dynamic pressure times the wing's area: what a coefficient of 1 makes.
    let longitudinal = 0.5 * rho * in_plane * in_plane * area;
    let lateral = 0.5 * rho * airspeed * airspeed * area;
    // The rates made dimensionless by the speed of the air that makes their forces: the book's
    // p̂ = b p / 2Vₐ and r̂ = b r / 2Vₐ, and q̂ = c q / 2V with V the speed in the plane of symmetry.
    let q_hat = dimensionless(chord * rates.y, in_plane);
    let (p_hat, r_hat) = (dimensionless(span * rates.x, airspeed), dimensionless(span * rates.z, airspeed));
    // The book's lift, drag and pitching moment: C(α) + C_q q̂ + C_δe δe of each.
    let (lift, drag, pitch) = (&settings.lift, &settings.drag, &settings.pitch);
    let lift_force =
        longitudinal * (lift_coefficient(settings, alpha) + lift.pitch_rate * q_hat + lift.elevator * delta_e);
    let drag_force =
        longitudinal * (drag_coefficient(settings, alpha) + drag.pitch_rate * q_hat + drag.elevator * delta_e);
    let pitching_moment = longitudinal
        * chord
        * (pitch_coefficient(settings, alpha) + pitch.pitch_rate * q_hat + pitch.elevator * delta_e);
    // The book's side force and rolling and yawing moments: C_0 + C_β β + C_p p̂ + C_r r̂ + C_δa δa
    // + C_δr δr of each.
    let coefficient = |of: &Lateral| {
        of.zero
            + of.sideslip * beta
            + of.roll_rate * p_hat
            + of.yaw_rate * r_hat
            + of.aileron * delta_a
            + of.rudder * delta_r
    };
    let (side_force, rolling_moment, yawing_moment) = (
        lateral * coefficient(&settings.side),
        lateral * span * coefficient(&settings.roll),
        lateral * span * coefficient(&settings.yaw),
    );
    let (sin, cos) = alpha.sin_cos();
    Wrench {
        // Lift is square to the air and drag against it, in the plane of symmetry, where the air
        // comes at α: the book's turning of them into the body's axes.
        force: DVec3::new(lift_force * sin - drag_force * cos, side_force, -lift_force * cos - drag_force * sin),
        torque: DVec3::new(rolling_moment, pitching_moment, yawing_moment),
    }
}

/// A rate times a length, made dimensionless by twice the speed of the air. Where that speed's
/// square is nothing, the dynamic pressure the result is multiplied by is nothing too, and the
/// division would not be a number: it is then 0.
fn dimensionless(rate_times_length: f64, speed: f64) -> f64 {
    if speed * speed > 0.0 { rate_times_length / (2.0 * speed) } else { 0.0 }
}

/// C_L(α), the book's eq. 4.9: the linear lift where the flow over the wing is attached, and a
/// flat plate's past the stall.
///
/// A flat plate is pushed square to itself with 2 sin²α of the dynamic pressure, which is a lift
/// of 2 sin²α cos α, signed with α, and a drag of 2 |sin α|³.
pub fn lift_coefficient(settings: &Settings, alpha: f64) -> f64 {
    let attached = attached(settings, alpha);
    let (sin, cos) = alpha.sin_cos();
    attached * linear_lift(settings, alpha) + (1.0 - attached) * 2.0 * sin * sin.abs() * cos
}

/// C_D(α): the parasitic drag and the drag of making lift. Where the flow is attached that is the
/// book's eq. 4.11, the linear lift squared over π e AR; past the stall it is the drag of the
/// flat plate whose lift the book takes there.
pub fn drag_coefficient(settings: &Settings, alpha: f64) -> f64 {
    let attached = attached(settings, alpha);
    let aspect_ratio = settings.wing_span * settings.wing_span / settings.wing_area;
    let induced = linear_lift(settings, alpha).powi(2) / (PI * settings.drag.oswald_efficiency * aspect_ratio);
    let sin = alpha.sin();
    settings.drag.parasitic + attached * induced + (1.0 - attached) * 2.0 * sin * sin * sin.abs()
}

/// C_m(α): the book's C_m0 + C_mα α where the flow is attached. Past the stall, sin α takes the
/// place of α: the moment is then the same at α = π and at α = −π, which are the same air from
/// behind, it is C_m0 there, and it is at its most when the air comes square to the wing.
pub fn pitch_coefficient(settings: &Settings, alpha: f64) -> f64 {
    let attached = attached(settings, alpha);
    settings.pitch.zero + settings.pitch.alpha * (attached * alpha + (1.0 - attached) * alpha.sin())
}

/// C_L0 + C_Lα α.
fn linear_lift(settings: &Settings, alpha: f64) -> f64 {
    settings.lift.zero + settings.lift.alpha * alpha
}

/// How much of the flow over the wing is attached at the angle of attack α: all of it well
/// between the stall angles α₋ and α₊, none of it well past either.
///
/// It is 1 − σ(α), the book's eq. 4.10 with M the stall sharpness, and with its own angle on each
/// side where the book has α₀ and −α₀:
///
/// ```text
/// σ(α) = (1 + e^(−M(α − α₊)) + e^(M(α − α₋))) / ((1 + e^(−M(α − α₊))) (1 + e^(M(α − α₋))))
/// ```
///
/// With A and B its two exponentials, 1 − σ = A B / ((1 + A)(1 + B)) = s(M(α₊ − α)) s(M(α − α₋)),
/// where s(x) = 1 / (1 + e^(−x)): two steps, down past α₊ and up past α₋, whose exponentials
/// only overflow to infinity, where s is 0.
fn attached(settings: &Settings, alpha: f64) -> f64 {
    let step = |x: f64| 1.0 / (1.0 + (-x).exp());
    let (above, below, sharpness) = (settings.stall_angle, settings.negative_stall_angle, settings.stall_sharpness);
    step(sharpness * (above - alpha)) * step(sharpness * (alpha - below))
}

impl Longitudinal {
    pub(crate) fn parts(&self) -> [f64; 4] {
        let Self { zero, alpha, pitch_rate, elevator } = *self;
        [zero, alpha, pitch_rate, elevator]
    }
}

impl Drag {
    /// All but the Oswald factor, which is a number of its own.
    pub(crate) fn parts(&self) -> [f64; 3] {
        let Self { parasitic, oswald_efficiency: _, pitch_rate, elevator } = *self;
        [parasitic, pitch_rate, elevator]
    }
}

impl Lateral {
    pub(crate) fn parts(&self) -> [f64; 6] {
        let Self { zero, sideslip, roll_rate, yaw_rate, aileron, rudder } = *self;
        [zero, sideslip, roll_rate, yaw_rate, aileron, rudder]
    }
}
