//! The earth a vehicle moves over. Every number here comes from a standard, a published table or
//! the WGS84 ellipsoid's own two numbers, and says which beside it.
use glam::DVec3;
use serde::Deserialize;
use serde::de::value::{Error as ValueError, MapDeserializer};
use std::f64::consts::{PI, TAU};
use triq_models::earth::{self, Origin, Place};

/// WGS84's semi-major axis, the radius of its equator, in metres (NIMA TR8350.2, table 3.1).
const SEMI_MAJOR_AXIS: f64 = 6_378_137.0;
/// WGS84's flattening (NIMA TR8350.2, table 3.1).
const FLATTENING: f64 = 1.0 / 298.257_223_563;

fn origin(latitude: f64, longitude: f64, altitude: f64) -> Origin {
    Origin { latitude, longitude, altitude }
}

fn place(latitude: f64, longitude: f64, altitude: f64) -> Place {
    Place { latitude, longitude, altitude }
}

/// How many metres north the map puts a small step of latitude from `origin`, per degree.
fn degree_of_latitude(origin: &Origin) -> Result<f64, String> {
    let step = 0.001;
    let north = origin.position(place(origin.latitude + step, origin.longitude, origin.altitude))?;
    Ok(north.x / step)
}

/// How many metres east the map puts a small step of longitude from `origin`, per degree.
fn degree_of_longitude(origin: &Origin) -> Result<f64, String> {
    let step = 0.001;
    let east = origin.position(place(origin.latitude, origin.longitude + step, origin.altitude))?;
    Ok(east.y / step)
}

/// Where a place is in the earth's centred frame, in metres: x towards longitude 0 on the equator,
/// z towards the north pole. The exact ellipsoid (NIMA TR8350.2, equation 4-14), with the place's
/// altitude taken as its height above the ellipsoid.
fn earth_centred(place: Place) -> DVec3 {
    let squared_eccentricity = FLATTENING * (2.0 - FLATTENING);
    let (sin_latitude, cos_latitude) = place.latitude.to_radians().sin_cos();
    let (sin_longitude, cos_longitude) = place.longitude.to_radians().sin_cos();
    let normal = SEMI_MAJOR_AXIS / (1.0 - squared_eccentricity * sin_latitude * sin_latitude).sqrt();
    DVec3::new(
        (normal + place.altitude) * cos_latitude * cos_longitude,
        (normal + place.altitude) * cos_latitude * sin_longitude,
        (normal * (1.0 - squared_eccentricity) + place.altitude) * sin_latitude,
    )
}

/// The straight line from `from` to `to` along `from`'s own north, east and down: where `to`
/// truly is from `from`, with no flat map in between.
fn exact_offset(from: Place, to: Place) -> DVec3 {
    let line = earth_centred(to) - earth_centred(from);
    let (sin_latitude, cos_latitude) = from.latitude.to_radians().sin_cos();
    let (sin_longitude, cos_longitude) = from.longitude.to_radians().sin_cos();
    let north = DVec3::new(-sin_latitude * cos_longitude, -sin_latitude * sin_longitude, cos_latitude);
    let east = DVec3::new(-sin_longitude, cos_longitude, 0.0);
    let down = DVec3::new(-cos_latitude * cos_longitude, -cos_latitude * sin_longitude, -sin_latitude);
    DVec3::new(north.dot(line), east.dot(line), down.dot(line))
}

#[test]
fn the_default_origin_is_where_rosflights_simulator_puts_its_world() {
    // rosflight_sim/simulators/standalone_sim/src/standalone_sensors.cpp:95-98.
    assert_eq!(Origin::default(), origin(40.2463724, -111.6474138, 1387.0));
}

#[test]
fn an_origin_given_only_its_altitude_keeps_the_default_latitude_and_longitude() -> Result<(), String> {
    let given = MapDeserializer::<_, ValueError>::new([("altitude", 10.0)].into_iter());
    let given = Origin::deserialize(given).map_err(|error| error.to_string())?;
    assert_eq!(given, Origin { altitude: 10.0, ..Origin::default() });
    Ok(())
}

#[test]
fn near_the_origin_a_degree_of_latitude_is_as_long_as_on_the_wgs84_ellipsoid() -> Result<(), String> {
    // The length of a degree of latitude on WGS84 (Wikipedia, "Latitude", the table of the
    // distance between latitudes φ - 0.5° and φ + 0.5°), in metres. The table rounds to the
    // metre, and a degree's arc is longer than the local length times one degree by at most
    // 3 cm (the meridian's radius curves by 3·a(1-e²)e²·cos 2φ per radian squared, over 1°³/24).
    // A sphere of the equator's radius would make every one of them 111 319 m.
    for (latitude, metres) in [
        (0.0, 110_574.0),
        (15.0, 110_649.0),
        (30.0, 110_852.0),
        (45.0, 111_132.0),
        (60.0, 111_412.0),
        (75.0, 111_618.0),
    ] {
        let degree = degree_of_latitude(&origin(latitude, 10.0, 0.0))?;
        assert!((degree - metres).abs() <= 0.53, "at {latitude}° a degree of latitude is {degree} m, not {metres} m");
    }
    Ok(())
}

#[test]
fn near_the_origin_a_degree_of_longitude_is_as_long_as_on_the_wgs84_ellipsoid() -> Result<(), String> {
    // The length of a degree of longitude on WGS84 (Wikipedia, "Geographic coordinate system",
    // the table of longitudinal lengths at selected latitudes), rounded to four figures. Worked
    // by hand from a·cos φ / √(1 - e² sin² φ) · π/180 they are 111 319.5, 96 486.3, 78 846.8 and
    // 55 800.0 m. A sphere of the equator's radius would make the one at 45° 78 715 m.
    for (latitude, metres, rounding) in
        [(0.0, 111_300.0, 50.0), (30.0, 96_490.0, 5.0), (45.0, 78_850.0, 5.0), (60.0, 55_800.0, 5.0)]
    {
        let degree = degree_of_longitude(&origin(latitude, 10.0, 0.0))?;
        assert!(
            (degree - metres).abs() <= rounding,
            "at {latitude}° a degree of longitude is {degree} m, not {metres} m"
        );
    }
    Ok(())
}

#[test]
fn at_the_equator_a_degree_of_longitude_is_a_360th_of_a_circle_as_high_as_the_origin() -> Result<(), String> {
    // The equator is a circle of the semi-major axis, and a place above it is on a circle that much larger.
    for altitude in [0.0, 1000.0] {
        let degree = degree_of_longitude(&origin(0.0, 0.0, altitude))?;
        let circle = TAU * (SEMI_MAJOR_AXIS + altitude) / 360.0;
        assert!((degree - circle).abs() < 1e-6, "{degree} m at {altitude} m, not {circle} m");
    }
    Ok(())
}

#[test]
fn at_the_equator_a_degree_of_latitude_is_a_360th_of_the_meridians_circle_raised_to_the_origin() -> Result<(), String> {
    // A meridian is an ellipse of semi-axes a and b, and where it crosses the equator its curve
    // has the radius b²/a = a(1 - e²), e² = f(2 - f). A place above it is on a circle that much larger.
    let squared_eccentricity = FLATTENING * (2.0 - FLATTENING);
    for altitude in [0.0, 1000.0] {
        let degree = degree_of_latitude(&origin(0.0, 0.0, altitude))?;
        let circle = TAU * (SEMI_MAJOR_AXIS * (1.0 - squared_eccentricity) + altitude) / 360.0;
        assert!((degree - circle).abs() < 1e-6, "{degree} m at {altitude} m, not {circle} m");
    }
    Ok(())
}

#[test]
fn a_place_above_the_origin_is_up_by_its_height() -> Result<(), String> {
    let origin = Origin::default();
    let above = place(origin.latitude, origin.longitude, origin.altitude + 100.0);
    assert_eq!(origin.position(above)?, DVec3::new(0.0, 0.0, -100.0));
    assert_eq!(origin.place(DVec3::new(0.0, 0.0, -100.0))?, above);
    Ok(())
}

#[test]
fn an_origin_is_a_place() {
    let origin = Origin::default();
    assert_eq!(Place::from(origin), place(origin.latitude, origin.longitude, origin.altitude));
}

#[test]
fn the_origin_is_at_the_origin() -> Result<(), String> {
    let origin = Origin::default();
    assert_eq!(origin.place(DVec3::ZERO)?, Place::from(origin));
    Ok(())
}

#[test]
fn an_origin_with_a_setting_it_does_not_know_is_refused() {
    let misspelled = MapDeserializer::<_, ValueError>::new([("altitud", 10.0)].into_iter());
    assert!(Origin::deserialize(misspelled).is_err());
}

#[test]
fn a_position_and_its_place_turn_back_into_each_other() -> Result<(), String> {
    for origin in [Origin::default(), origin(-33.9, 151.2, 0.0), origin(0.0, 179.99, 20.0), origin(80.0, -180.0, 0.0)] {
        for position in [
            DVec3::new(10.0, -20.0, -5.0),
            DVec3::new(1500.0, 2500.0, 300.0),
            DVec3::new(-10_000.0, 10_000.0, -1000.0),
            DVec3::new(100_000.0, -100_000.0, 0.0),
        ] {
            let back = origin.position(origin.place(position)?)?;
            // A latitude near 80° is good to a few 1e-14 of a degree, which is a few 1e-9 m.
            assert!((back - position).length() < 1e-8, "{position} from {origin:?} came back as {back}");
        }
    }
    Ok(())
}

#[test]
fn across_the_date_line_a_place_just_east_is_just_east() -> Result<(), String> {
    // 0.2° of longitude at the equator, as a·0.2·π/180.
    let apart = SEMI_MAJOR_AXIS * 0.2 * PI / 180.0;
    let east = origin(0.0, 179.9, 0.0).position(place(0.0, -179.9, 0.0))?;
    assert!((east.y - apart).abs() < 1e-6, "{east}");
    let west = origin(0.0, -179.9, 0.0).position(place(0.0, 179.9, 0.0))?;
    assert!((west.y + apart).abs() < 1e-6, "{west}");
    let over = origin(0.0, 179.9, 0.0).place(DVec3::new(0.0, apart, 0.0))?;
    assert!((over.longitude + 179.9).abs() < 1e-9, "{over:?}");
    Ok(())
}

#[test]
fn an_origin_at_a_pole_is_refused() {
    // East has no direction at a pole.
    for latitude in [90.0, -90.0] {
        let origin = origin(latitude, 0.0, 0.0);
        assert!(origin.check().is_err());
        assert!(origin.place(DVec3::new(1.0, 1.0, 0.0)).is_err());
        assert!(origin.position(place(89.0, 0.0, 0.0)).is_err());
    }
}

#[test]
fn an_origin_that_is_not_on_the_earth_is_refused() {
    for origin in [
        origin(f64::NAN, 0.0, 0.0),
        origin(90.5, 0.0, 0.0),
        origin(0.0, f64::INFINITY, 0.0),
        origin(0.0, 180.5, 0.0),
        origin(0.0, 0.0, f64::NAN),
    ] {
        assert!(origin.check().is_err(), "{origin:?}");
        assert!(origin.place(DVec3::ZERO).is_err(), "{origin:?}");
        assert!(origin.position(place(0.0, 0.0, 0.0)).is_err(), "{origin:?}");
    }
    assert_eq!(Origin::default().check(), Ok(()));
    assert_eq!(origin(-89.0, -180.0, -400.0).check(), Ok(()));
}

#[test]
fn a_position_that_is_not_a_number_is_refused() {
    for position in
        [DVec3::new(f64::NAN, 0.0, 0.0), DVec3::new(0.0, f64::INFINITY, 0.0), DVec3::new(0.0, 0.0, f64::NAN)]
    {
        assert!(Origin::default().place(position).is_err(), "{position}");
    }
}

#[test]
fn a_position_past_a_pole_is_refused() {
    // From 40° north, 6 000 km north is about 94°.
    assert!(Origin::default().place(DVec3::new(6.0e6, 0.0, 0.0)).is_err());
    assert!(Origin::default().place(DVec3::new(-15.0e6, 0.0, 0.0)).is_err());
}

#[test]
fn a_place_that_is_not_on_the_earth_is_refused() {
    for place in [
        place(90.5, 0.0, 0.0),
        place(f64::NAN, 0.0, 0.0),
        place(0.0, -180.5, 0.0),
        place(0.0, f64::NAN, 0.0),
        place(0.0, 0.0, f64::INFINITY),
    ] {
        assert!(Origin::default().position(place).is_err(), "{place:?}");
    }
}

#[test]
fn an_origin_is_from_a_kilometre_below_sea_level_to_11_km_up() {
    // Where both the standard air and the magnetic model hold. At -6 378 137 m the parallel
    // through the origin would have no radius at all.
    for altitude in [-1000.5, 11_000.5, -6_378_137.0, 1e300] {
        let origin = origin(40.0, -111.0, altitude);
        assert!(origin.check().is_err(), "{altitude} m");
        assert!(origin.place(DVec3::new(10.0, 10.0, 0.0)).is_err(), "{altitude} m");
        assert!(origin.position(place(40.0, -111.0, 0.0)).is_err(), "{altitude} m");
    }
    assert_eq!(origin(40.0, -111.0, -1000.0).check(), Ok(()));
    assert_eq!(origin(40.0, -111.0, 11_000.0).check(), Ok(()));
}

#[test]
fn a_place_is_from_a_kilometre_below_sea_level_to_850_km_up() {
    // The heights the magnetic model holds for. A position further down or up has no place.
    let origin = Origin::default();
    for altitude in [-1000.5, 850_000.5] {
        assert!(origin.place(DVec3::new(0.0, 0.0, origin.altitude - altitude)).is_err(), "{altitude} m");
        assert!(origin.position(place(origin.latitude, origin.longitude, altitude)).is_err(), "{altitude} m");
    }
    assert!(origin.place(DVec3::new(0.0, 0.0, -f64::MAX)).is_err());
    for altitude in [-1000.0, 850_000.0] {
        assert!(origin.place(DVec3::new(0.0, 0.0, origin.altitude - altitude)).is_ok(), "{altitude} m");
        assert!(origin.position(place(origin.latitude, origin.longitude, altitude)).is_ok(), "{altitude} m");
    }
}

#[test]
fn a_position_more_than_half_way_round_the_parallel_is_refused() -> Result<(), String> {
    // At 80° the parallel through the origin has a radius of N cos 80° = 1 111 km, and half way
    // round it is 3 491 km. Further than that east is nearer west, and would not come back.
    let origin = origin(80.0, 0.0, 0.0);
    for east in [3.6e6, -3.6e6] {
        assert!(origin.place(DVec3::new(0.0, east, 0.0)).is_err(), "{east} m east");
    }
    let position = DVec3::new(0.0, 3.4e6, 0.0);
    let back = origin.position(origin.place(position)?)?;
    assert!((back - position).length() < 1e-6, "{position} came back as {back}");
    Ok(())
}

#[test]
fn the_flat_map_strays_from_the_exact_ellipsoid_as_its_doc_says() -> Result<(), String> {
    // A flat map cannot follow a round earth. Its error grows as the square of the distance,
    // mostly because meridians meet at the poles and the map draws them parallel: about
    // 1.1·d²·tan(latitude)/2R at worst (R the prime-vertical radius, 6 387 km here). Worked out
    // for the default origin: 7.4 cm at 1 km, 0.67 m at 3 km, 7.43 m at 10 km and 746 m at 100 km,
    // the worst of sixteen bearings each, measured level (along the origin's north and east).
    let origin = Origin::default();
    let at_origin = origin.place(DVec3::ZERO)?;
    for (distance, bound) in [(1e3, 0.08), (3e3, 0.7), (10e3, 7.5), (100e3, 750.0)] {
        for step in 0..16 {
            let bearing = TAU * f64::from(step) / 16.0;
            let flat = DVec3::new(distance * bearing.cos(), distance * bearing.sin(), 0.0);
            let exact = exact_offset(at_origin, origin.place(flat)?);
            let stray = (exact - flat).truncate().length();
            assert!(stray < bound, "{stray} m off at {distance} m and bearing {:.1}°", bearing.to_degrees());
        }
    }
    Ok(())
}

#[test]
fn at_sea_level_the_air_is_the_standards() -> Result<(), String> {
    // The International Standard Atmosphere's sea level, as the U.S. Standard Atmosphere, 1976
    // also defines it: 288.15 K, 101 325 Pa, and a density of 1.2250 kg/m³.
    let air = earth::air(0.0)?;
    assert_eq!(air.temperature, 288.15);
    assert_eq!(air.pressure, 101_325.0);
    assert!((air.density - 1.2250).abs() <= 0.000_05, "{air:?}");
    Ok(())
}

#[test]
fn the_air_cools_six_and_a_half_kelvin_for_every_kilometre_up() -> Result<(), String> {
    // The standard troposphere's lapse rate, 6.5 K/km, from 288.15 K at sea level.
    for (altitude, kelvin) in [(-1000.0, 294.65), (1000.0, 281.65), (5000.0, 255.65), (11_000.0, 216.65)] {
        let air = earth::air(altitude)?;
        assert!((air.temperature - kelvin).abs() < 1e-9, "{air:?} at {altitude} m");
    }
    Ok(())
}

#[test]
fn at_the_top_of_the_troposphere_the_air_is_as_the_standard_tabulates() -> Result<(), String> {
    // The U.S. Standard Atmosphere, 1976, at the base of its second layer, 11 km of geopotential
    // altitude: 216.65 K, 22 632.06 Pa and 0.36392 kg/m³.
    let air = earth::air(11_000.0)?;
    assert!((air.temperature - 216.65).abs() < 1e-9, "{air:?}");
    assert!((air.pressure - 22_632.06).abs() <= 0.01, "{air:?}");
    assert!((air.density - 0.363_92).abs() <= 0.000_005, "{air:?}");
    Ok(())
}

#[test]
fn the_standard_pressure_levels_are_at_the_heights_the_icao_atmosphere_gives() -> Result<(), String> {
    // The heights of the standard pressure levels in the ICAO standard atmosphere, as weather
    // charts use them, rounded to the metre. Worked by hand from (T₀/L)(1 - (p/p₀)^(RL/gM)) they
    // are 110.88, 1457.30, 3012.18, 5574.44 and 9163.96 m.
    for (pressure, metres) in
        [(100_000.0, 111.0), (85_000.0, 1457.0), (70_000.0, 3012.0), (50_000.0, 5574.0), (30_000.0, 9164.0)]
    {
        let altitude = earth::pressure_altitude(pressure)?;
        assert!((altitude - metres).abs() <= 0.5, "{pressure} Pa is at {altitude} m, not {metres} m");
    }
    Ok(())
}

#[test]
fn the_altitude_at_a_pressure_is_where_the_air_has_that_pressure() -> Result<(), String> {
    for step in 0..=64 {
        let altitude = -5000.0 + 250.0 * f64::from(step);
        let back = earth::pressure_altitude(earth::air(altitude)?.pressure)?;
        assert!((back - altitude).abs() < 1e-6, "{altitude} m came back as {back} m");
    }
    Ok(())
}

#[test]
fn the_air_says_how_fast_its_pressure_falls_with_height() -> Result<(), String> {
    // Against a central difference over a metre either way, whose own error is a few 1e-8 Pa/m.
    for step in 0..=16 {
        let altitude = -4000.0 + 900.0 * f64::from(step);
        let slope = earth::air(altitude)?.pressure_slope;
        let difference = (earth::air(altitude + 1.0)?.pressure - earth::air(altitude - 1.0)?.pressure) / 2.0;
        assert!((slope - difference).abs() < 1e-6, "{slope} Pa/m at {altitude} m, not {difference}");
    }
    // At sea level it is the weight of a cubic metre of the standard's air: 1.2250 × 9.806 65 N.
    let sea_level = earth::air(0.0)?.pressure_slope;
    assert!((sea_level + 12.013).abs() < 0.001, "{sea_level} Pa/m");
    Ok(())
}

#[test]
fn air_outside_the_troposphere_is_refused() {
    // The troposphere's formula ends at 11 km, and the standard's tables start 5 km below sea level.
    for altitude in [11_000.1, -5000.1, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(earth::air(altitude).is_err(), "{altitude} m");
    }
    assert!(earth::air(11_000.0).is_ok());
    assert!(earth::air(-5000.0).is_ok());
}

#[test]
fn a_pressure_the_troposphere_does_not_have_is_refused() {
    // 22 000 Pa is above 11 km, and 180 000 Pa is more than 5 km below sea level (177 693 Pa).
    for pressure in [22_000.0, 180_000.0, 0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(earth::pressure_altitude(pressure).is_err(), "{pressure} Pa");
    }
}

/// NOAA/NCEI and BGS, "Test Values for WMM2025" (February 2025),
/// https://www.ncei.noaa.gov/sites/default/files/2025-02/WMM2025testvalues.pdf: date, height above
/// the WGS84 ellipsoid in km, latitude and longitude in degrees (the published 240° is -120°
/// here), the field north, east and down in nT, and its inclination and declination in degrees.
/// The field is published to 0.1 nT and the angles to 0.01°.
#[rustfmt::skip]
const WMM2025_TEST_VALUES: [TestValue; 12] = [
    (2025.0,   0.0,  80.0,    0.0, [ 6521.6,   145.9,  54791.5],  83.21,  1.28),
    (2025.0,   0.0,   0.0,  120.0, [39677.8,  -109.6, -10580.2], -14.93, -0.16),
    (2025.0,   0.0, -80.0, -120.0, [ 6117.5, 15751.9, -52022.5], -72.00, 68.78),
    (2025.0, 100.0,  80.0,    0.0, [ 6216.0,    92.4,  52598.8],  83.26,  0.85),
    (2025.0, 100.0,   0.0,  120.0, [37688.6,   -96.2, -10152.1], -15.08, -0.15),
    (2025.0, 100.0, -80.0, -120.0, [ 5907.6, 14780.3, -49540.7], -72.19, 68.21),
    (2027.5,   0.0,  80.0,    0.0, [ 6500.8,   294.5,  54869.4],  83.24,  2.59),
    (2027.5,   0.0,   0.0,  120.0, [39701.6,  -167.4, -10381.8], -14.65, -0.24),
    (2027.5,   0.0, -80.0, -120.0, [ 6200.7, 15730.3, -51783.7], -71.92, 68.49),
    (2027.5, 100.0,  80.0,    0.0, [ 6196.7,   233.8,  52670.5],  83.29,  2.16),
    (2027.5, 100.0,   0.0,  120.0, [37711.5,  -148.7,  -9969.8], -14.81, -0.23),
    (2027.5, 100.0, -80.0, -120.0, [ 5984.0, 14760.1, -49317.7], -72.10, 67.93),
];

/// One of NOAA's test values: date, height, latitude, longitude, field, inclination, declination.
type TestValue = (f64, f64, f64, f64, [f64; 3], f64, f64);

#[test]
fn the_magnetic_field_is_what_noaa_publishes_for_wmm2025() -> Result<(), String> {
    for (year, height, latitude, longitude, nanotesla, inclination, declination) in WMM2025_TEST_VALUES {
        let field = earth::magnetic_field(place(latitude, longitude, height * 1000.0), year)?;
        let published = DVec3::from_array(nanotesla) * 1e-9;
        let off = (field - published).abs().max_element();
        assert!(off <= 0.05e-9, "{field} T at {latitude}°, {longitude}°, {height} km in {year}: {off} T off");
        let inclination_off = (earth::inclination(field).to_degrees() - inclination).abs();
        let declination_off = (earth::declination(field).to_degrees() - declination).abs();
        assert!(inclination_off <= 0.005, "inclination {inclination_off}° off at {latitude}°, {longitude}°");
        assert!(declination_off <= 0.005, "declination {declination_off}° off at {latitude}°, {longitude}°");
    }
    Ok(())
}

#[test]
fn the_magnetic_field_points_down_in_the_north_and_up_in_the_south() -> Result<(), String> {
    // The dip equator, where the field is level, is never more than about 15° from the equator.
    for latitude in [30.0, 60.0] {
        for step in 0..12 {
            let longitude = -180.0 + 30.0 * f64::from(step);
            let north = earth::magnetic_field(place(latitude, longitude, 0.0), 2026.0)?;
            let south = earth::magnetic_field(place(-latitude, longitude, 0.0), 2026.0)?;
            assert!(north.z > 0.0, "{north} at {latitude}°, {longitude}°");
            assert!(south.z < 0.0, "{south} at -{latitude}°, {longitude}°");
        }
    }
    Ok(())
}

#[test]
fn at_the_default_origin_a_compass_points_about_eleven_degrees_east_of_north_in_2025() -> Result<(), String> {
    let field = earth::magnetic_field(Origin::default().place(DVec3::ZERO)?, 2025.0)?;
    let declination = earth::declination(field).to_degrees();
    assert!((10.0..12.0).contains(&declination), "{declination}°");
    Ok(())
}

#[test]
fn declination_is_east_of_north_and_inclination_below_level() {
    let degrees = |radians: f64| radians.to_degrees();
    assert!((degrees(earth::declination(DVec3::new(1.0, 1.0, 0.0))) - 45.0).abs() < 1e-12);
    assert!((degrees(earth::declination(DVec3::new(1.0, -1.0, 5.0))) + 45.0).abs() < 1e-12);
    assert!((degrees(earth::declination(DVec3::new(-1.0, 0.0, 0.0))) - 180.0).abs() < 1e-12);
    assert!((degrees(earth::inclination(DVec3::new(0.0, 1.0, 1.0))) - 45.0).abs() < 1e-12);
    assert!((degrees(earth::inclination(DVec3::new(1.0, 0.0, -1.0))) + 45.0).abs() < 1e-12);
    assert!((degrees(earth::inclination(DVec3::new(0.0, 0.0, 2.0))) - 90.0).abs() < 1e-12);
}

#[test]
fn outside_wmm2025s_dates_there_is_no_field() {
    // WMM2025 holds from the start of 2025 to the start of 2030.
    let place = place(40.0, -111.0, 1400.0);
    for year in [2024.999, 2030.0, f64::NAN, f64::INFINITY] {
        assert!(earth::magnetic_field(place, year).is_err(), "{year}");
    }
    assert!(earth::magnetic_field(place, 2025.0).is_ok());
    assert!(earth::magnetic_field(place, 2029.999).is_ok());
}

#[test]
fn outside_wmm2025s_heights_there_is_no_field() {
    // NOAA gives WMM's heights as 1 km below the ellipsoid to 850 km above it.
    for altitude in [-1000.5, 850_000.5, f64::NAN] {
        assert!(earth::magnetic_field(place(40.0, -111.0, altitude), 2026.0).is_err(), "{altitude} m");
    }
    assert!(earth::magnetic_field(place(40.0, -111.0, -1000.0), 2026.0).is_ok());
    assert!(earth::magnetic_field(place(40.0, -111.0, 850_000.0), 2026.0).is_ok());
}

#[test]
fn a_place_that_is_not_on_the_earth_has_no_field() {
    for place in [place(90.5, 0.0, 0.0), place(f64::NAN, 0.0, 0.0), place(0.0, 180.5, 0.0), place(0.0, f64::NAN, 0.0)] {
        assert!(earth::magnetic_field(place, 2026.0).is_err(), "{place:?}");
    }
}

#[test]
fn at_the_poles_the_magnetic_field_is_what_it_is_beside_them() -> Result<(), String> {
    // 1e-7° from a pole is 1 cm. The field changes by about its own size over a radian, some
    // 60 µT, and so by 1e-13 T over that centimetre.
    for latitude in [90.0_f64, -90.0] {
        for longitude in [-180.0, -111.0, 0.0, 80.0, 180.0] {
            let at = earth::magnetic_field(place(latitude, longitude, 1400.0), 2026.0)?;
            let beside = earth::magnetic_field(place(latitude.signum() * (90.0 - 1e-7), longitude, 1400.0), 2026.0)?;
            assert!(at.is_finite(), "{at} at {latitude}°, {longitude}°");
            assert!((at - beside).length() < 1e-12, "{at} at {latitude}°, {beside} beside it");
        }
    }
    Ok(())
}
