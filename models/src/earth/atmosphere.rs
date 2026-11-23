//! The International Standard Atmosphere's troposphere: the air from 5 km below sea level to 11 km up.
//!
//! The standard is the air of an average day at middle latitudes, dry and still. It is not the
//! weather: on a real day the pressure at a place is a few percent above or below it, and near
//! the ground every 100 Pa of that is 8 m of altitude. That is why an estimator does not take
//! its height from pressure alone, but calibrates its barometer where it starts.
//!
//! The standard's altitudes are geopotential: a height measured by the work it takes to climb it
//! against the standard's own gravity g₀. This world's gravity is 9.81, so climbing a metre here
//! takes 0.034% more work than the standard's metre, and a height here is a geopotential
//! altitude 0.034% larger: 0.47 m more at 1 387 m. Heights are taken as the standard's altitudes
//! all the same, and nothing here corrects for that. A barometer and an estimator that both use
//! this air agree on it.

/// The standard's sea level: kelvin and pascals.
const SEA_LEVEL_TEMPERATURE: f64 = 288.15;
const SEA_LEVEL_PRESSURE: f64 = 101_325.0;
/// How fast the troposphere cools with height, in kelvin per metre.
const LAPSE_RATE: f64 = 0.0065;
/// The gravity the standard is defined with, in metres per second squared. It is not this
/// world's [`GRAVITY`](super::GRAVITY): the standard's pressures are what they are with this one.
const STANDARD_GRAVITY: f64 = 9.806_65;
/// The mean molar mass of dry air, in kilograms per mole.
const MOLAR_MASS: f64 = 0.028_964_4;
/// The gas constant, in joules per mole per kelvin, as the standard fixes it (not the newer
/// 8.314 462 618, which would move the pressure at 11 km by 0.58 Pa).
const GAS_CONSTANT: f64 = 8.314_32;
/// Where the troposphere ends, and the lowest altitude the standard's tables give, in metres.
const TROPOPAUSE: f64 = 11_000.0;
const LOWEST: f64 = -5000.0;

/// How pressure follows temperature up the troposphere: p = p₀(T/T₀)^EXPONENT.
///
/// Still air holds up the air above it, dp/dh = -ρg₀, and it is an ideal gas, ρ = pM/(RT).
/// Together, dp/p = -(g₀M/R) dh/T, and with T = T₀ - Lh, so that dh = -dT/L, this is
/// dp/p = (g₀M/(RL)) dT/T. From sea level up that gives the power law, with g₀M/(RL) = 5.2559.
const EXPONENT: f64 = STANDARD_GRAVITY * MOLAR_MASS / (GAS_CONSTANT * LAPSE_RATE);

/// The air at one altitude.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Air {
    /// Kelvin.
    pub temperature: f64,
    /// Pascals.
    pub pressure: f64,
    /// Kilograms per cubic metre.
    pub density: f64,
    /// How pressure changes with height there, in pascals per metre: -ρg₀, negative because it
    /// falls going up. It is the slope of `pressure` with altitude, so that an estimator's model
    /// of a barometer has the slope the barometer's pressures have.
    pub pressure_slope: f64,
}

/// The standard air at `altitude`, in metres above sea level.
pub fn air(altitude: f64) -> Result<Air, String> {
    if !(LOWEST..=TROPOPAUSE).contains(&altitude) {
        return Err(format!(
            "{altitude} m is outside the troposphere of the standard atmosphere, from 5 km below sea level to 11 km up"
        ));
    }
    let temperature = SEA_LEVEL_TEMPERATURE - LAPSE_RATE * altitude;
    let pressure = SEA_LEVEL_PRESSURE * (temperature / SEA_LEVEL_TEMPERATURE).powf(EXPONENT);
    let density = pressure * MOLAR_MASS / (GAS_CONSTANT * temperature);
    Ok(Air { temperature, pressure, density, pressure_slope: -density * STANDARD_GRAVITY })
}

/// The altitude at which the standard air has `pressure`, in pascals: what an altimeter set to
/// the standard's sea level reads. The exact inverse of [`air`]'s pressure.
pub fn pressure_altitude(pressure: f64) -> Result<f64, String> {
    // A pressure that is not one gives an altitude that is not a number or is out of range.
    let altitude = SEA_LEVEL_TEMPERATURE / LAPSE_RATE * (1.0 - (pressure / SEA_LEVEL_PRESSURE).powf(1.0 / EXPONENT));
    if !(LOWEST..=TROPOPAUSE).contains(&altitude) {
        return Err(format!(
            "{pressure} Pa is not the standard atmosphere's pressure anywhere from 5 km below sea level to 11 km up"
        ));
    }
    Ok(altitude)
}
