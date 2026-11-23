//! The earth's magnetic field, from the World Magnetic Model 2025.
//!
//! The model writes the field as the slope of a potential, B = -∇V, with
//!
//! ```text
//! V(r, θ, λ, t) = a Σₙ (a/r)ⁿ⁺¹ Σₘ (gₙᵐ(t) cos mλ + hₙᵐ(t) sin mλ) P̆ₙᵐ(cos θ)
//! ```
//!
//! over degrees n from 1 to 12 and orders m from 0 to n. Here r is the distance from the earth's
//! centre, θ the colatitude seen from the centre (the angle from the north end of the axis), λ
//! the longitude, and a = 6 371.2 km the radius the coefficients are given at. Degree 1 is the
//! earth as one bar magnet; each degree after it is a finer pattern over the globe that fades
//! faster with height.
//!
//! - P̆ₙᵐ are the associated Legendre functions in Schmidt's semi-normalisation, the one
//!   geomagnetism uses. They come from recurrences in n, and so does their slope in θ.
//! - The coefficients are tabulated at the start of 2025 with how fast each changes, the secular
//!   variation, and are carried to the date in a straight line: g(t) = g + ġ·(t - 2025).
//! - The slope of V gives the field up, along θ (south) and east, at the place's distance and
//!   colatitude from the centre. A satellite receiver's latitude, and north and down here, are
//!   square to the ellipsoid instead, which tips them by up to 0.19° from the centre's. So the
//!   place is first put in the earth's centred frame to find r and θ, and at the end the field is
//!   turned about east by the difference of the two latitudes.
//!
//! The model is the field of the earth's core, smoothed. A compass also meets the magnetism of
//! the rocks beneath it and the storms the sun sends: NOAA gives the model's error as 137 nT
//! north, 89 nT east and 141 nT down (one standard deviation), and near magnetic rocks a
//! declination can be degrees from the model's.
use super::wmm2025::{COEFFICIENTS, EPOCH};
use super::{Place, SQUARED_ECCENTRICITY, prime_vertical_radius};
use glam::DVec3;

/// The model's highest degree.
const DEGREE: usize = 12;
/// The radius the coefficients are given at, in metres: about the earth's mean radius.
const REFERENCE_RADIUS: f64 = 6_371_200.0;
/// How long after its epoch the model holds, in years.
const YEARS: f64 = 5.0;

/// For every degree and order, a function of the colatitude θ.
type Harmonics = [[f64; DEGREE + 1]; DEGREE + 1];

/// The earth's magnetic field at `place` in `year`, in tesla along north, east and down.
///
/// `year` is a decimal year: 2026.5 is the middle of 2026. The model holds from the start of 2025
/// to the start of 2030, and from 1 km below the ellipsoid to 850 km above it, which is where
/// every [`Place`] is.
///
/// The model measures height above the WGS84 ellipsoid, and a place's altitude is above mean sea
/// level; it is taken as the height above the ellipsoid. The two differ by the geoid's height,
/// from about -106 m to +86 m over the earth. Over 106 m of height the model's field changes by
/// at most 3.7 nT, near 60° S, 131° E, and at the default origin it changes by 0.025 nT a metre:
/// far less than the model's own error.
pub fn magnetic_field(place: Place, year: f64) -> Result<DVec3, String> {
    place.check()?;
    if !(EPOCH..EPOCH + YEARS).contains(&year) {
        return Err(format!("{year} is outside WMM2025's dates, from the start of 2025 to the start of 2030"));
    }

    // Where the place is in the earth's centred frame: how far from the axis, and how far
    // north of the equator's plane, in metres.
    let latitude = place.latitude.to_radians();
    let (sin_latitude, cos_latitude) = latitude.sin_cos();
    let normal = prime_vertical_radius(latitude);
    let from_axis = (normal + place.altitude) * cos_latitude;
    let above_equator = (normal * (1.0 - SQUARED_ECCENTRICITY) + place.altitude) * sin_latitude;
    let radius = from_axis.hypot(above_equator);
    // At a pole the latitude in radians is a hair short of π/2, and so is never quite on the
    // axis: sin θ is about 6e-17, not zero, and the field there is the limit beside it.
    let (sin_colatitude, cos_colatitude) = (from_axis / radius, above_equator / radius);
    let (p, p_slope) = schmidt_legendre(sin_colatitude, cos_colatitude);

    let years = year - EPOCH;
    let longitude = place.longitude.to_radians();
    // The field in nanotesla along the centre's north (towards smaller θ), east and down.
    let mut field = DVec3::ZERO;
    for (n, m, [g, h, g_rate, h_rate]) in COEFFICIENTS {
        let (g, h) = (g + g_rate * years, h + h_rate * years);
        let (sin, cos) = (m as f64 * longitude).sin_cos();
        // (a/r)ⁿ⁺²: the potential's (a/r)ⁿ⁺¹, and one more 1/r from its slope.
        let fade = (REFERENCE_RADIUS / radius).powi(n as i32 + 2);
        // The term's factor in longitude, g cos mλ + h sin mλ, and that factor's slope in λ.
        let longitude_factor = g * cos + h * sin;
        let longitude_factor_slope = m as f64 * (h * cos - g * sin);
        // North is -B_θ = (1/r) ∂V/∂θ; east is B_λ = -(1/(r sin θ)) ∂V/∂λ; down is -B_r = ∂V/∂r.
        field.x += fade * longitude_factor * p_slope[n][m];
        field.y -= fade * longitude_factor_slope * p[n][m] / sin_colatitude;
        field.z -= fade * (n + 1) as f64 * longitude_factor * p[n][m];
    }

    // The ellipsoid's north and down are the centre's, turned about east by how much further
    // from the equator the ellipsoid's latitude is than the centre's.
    let tilt = latitude - above_equator.atan2(from_axis);
    let (sin_tilt, cos_tilt) = tilt.sin_cos();
    let north = cos_tilt * field.x + sin_tilt * field.z;
    let down = cos_tilt * field.z - sin_tilt * field.x;
    Ok(DVec3::new(north, field.y, down) * 1e-9)
}

/// The angle from north to the way a compass points, in radians, positive east.
pub fn declination(field: DVec3) -> f64 {
    field.y.atan2(field.x)
}

/// The angle by which a field dips below level, in radians, positive down.
pub fn inclination(field: DVec3) -> f64 {
    field.z.atan2(field.x.hypot(field.y))
}

/// The Schmidt semi-normalised associated Legendre functions P̆ₙᵐ(cos θ), and their slopes
/// dP̆ₙᵐ/dθ, for every degree and order, from θ's sine and cosine.
///
/// Pₙᵐ here has no Condon–Shortley factor (-1)ᵐ, as geomagnetism writes it: P₁¹ = sin θ. Schmidt's
/// P̆ₙᵐ is Pₙᵐ times √(2 (n-m)!/(n+m)!) when m > 0, and Pₙᵐ itself when m = 0. From P̆₀⁰ = 1:
///
/// ```text
/// P̆ₙⁿ = √((2n-1)/2n) sin θ P̆ₙ₋₁ⁿ⁻¹         for n ≥ 2, and P̆₁¹ = sin θ
/// P̆ₙᵐ = aₙᵐ cos θ P̆ₙ₋₁ᵐ - bₙᵐ P̆ₙ₋₂ᵐ        for m < n, without the second term when n = 1
///     aₙᵐ = (2n-1)/√(n² - m²)
///     bₙᵐ = √(((n-1)² - m²)/(n² - m²))
/// ```
///
/// The first line is Pₙⁿ = (2n-1) sin θ Pₙ₋₁ⁿ⁻¹ rescaled. It does not hold at n = 1, where it
/// would give √(1/2) sin θ, because P̆₀⁰ lacks the √2 in its scale that every P̆ with m > 0 has.
/// The second is the three-term recurrence (n-m) Pₙᵐ = (2n-1) cos θ Pₙ₋₁ᵐ - (n+m-1) Pₙ₋₂ᵐ
/// rescaled; bₙᵐ is zero when m = n - 1, where degree n - 2 has no order m. The slopes follow by
/// differentiating each line in θ.
fn schmidt_legendre(sin: f64, cos: f64) -> (Harmonics, Harmonics) {
    let mut p: Harmonics = [[0.0; DEGREE + 1]; DEGREE + 1];
    let mut p_slope: Harmonics = [[0.0; DEGREE + 1]; DEGREE + 1];
    p[0][0] = 1.0;
    for n in 1..=DEGREE {
        let degree = n as f64;
        let diagonal = if n == 1 { 1.0 } else { ((2.0 * degree - 1.0) / (2.0 * degree)).sqrt() };
        p[n][n] = diagonal * sin * p[n - 1][n - 1];
        p_slope[n][n] = diagonal * (cos * p[n - 1][n - 1] + sin * p_slope[n - 1][n - 1]);
        for m in 0..n {
            let order = m as f64;
            let a = (2.0 * degree - 1.0) / (degree * degree - order * order).sqrt();
            let b = (((degree - 1.0).powi(2) - order * order) / (degree * degree - order * order)).sqrt();
            let (p_two_back, p_slope_two_back) = if n >= 2 { (p[n - 2][m], p_slope[n - 2][m]) } else { (0.0, 0.0) };
            p[n][m] = a * cos * p[n - 1][m] - b * p_two_back;
            p_slope[n][m] = a * (cos * p_slope[n - 1][m] - sin * p[n - 1][m]) - b * p_slope_two_back;
        }
    }
    (p, p_slope)
}
