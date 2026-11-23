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

/// The force and the moment of still air on a fixed wing going `air` through it, along its own
/// axes, turning at `rates` about them, with its surfaces at `surfaces`.
pub fn wrench(settings: &Settings, air: DVec3, rates: DVec3, surfaces: &Deflections) -> Wrench {
    let Flow { airspeed, angle_of_attack: alpha, sideslip: beta } = Flow::of(air);
    let Deflections { aileron, elevator, rudder } = *surfaces;
    let (span, chord) = (settings.wing_span, settings.wing_chord);
    // A coefficient of 1 makes ½ ρ Vₐ² S. A rate's coefficient is the rate times half a length
    // over Vₐ: multiplied out, it makes ½ ρ Vₐ S times the rate times half the length, which is
    // nothing standing still.
    let per_rate = 0.5 * settings.air_density * settings.wing_area * airspeed;
    let per_coefficient = per_rate * airspeed;
    let (roll_rate, pitch_rate, yaw_rate) = (rates.x * span / 2.0, rates.y * chord / 2.0, rates.z * span / 2.0);
    let longitudinal = |coefficient: f64, rate: f64, surface: f64| {
        per_coefficient * (coefficient + surface * elevator) + per_rate * rate * pitch_rate
    };
    let lift = longitudinal(lift_coefficient(settings, alpha), settings.lift.pitch_rate, settings.lift.elevator);
    let drag = longitudinal(drag_coefficient(settings, alpha), settings.drag.pitch_rate, settings.drag.elevator);
    let pitch = longitudinal(pitch_coefficient(settings, alpha), settings.pitch.pitch_rate, settings.pitch.elevator);
    let lateral = |of: &Lateral| {
        per_coefficient * (of.zero + of.sideslip * beta + of.aileron * aileron + of.rudder * rudder)
            + per_rate * (of.roll_rate * roll_rate + of.yaw_rate * yaw_rate)
    };
    let (sin, cos) = alpha.sin_cos();
    Wrench {
        // Lift is square to the air and drag against it, both in the plane of the front and down,
        // where the air comes at α.
        force: DVec3::new(lift * sin - drag * cos, lateral(&settings.side), -lift * cos - drag * sin),
        torque: DVec3::new(span * lateral(&settings.roll), chord * pitch, span * lateral(&settings.yaw)),
    }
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
