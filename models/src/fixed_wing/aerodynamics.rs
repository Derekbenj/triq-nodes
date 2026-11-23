//! What the air does to a fixed wing: Beard and McLain's model ("Small Unmanned Aircraft",
//! chapter 4), with the stall the book blends toward a flat plate.
use serde::{Deserialize, Serialize};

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
