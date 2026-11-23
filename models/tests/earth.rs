//! The earth a vehicle moves over. Every number here comes from a standard, a published table or
//! the WGS84 ellipsoid's own two numbers, and says which beside it.
use glam::DVec3;
use serde::Deserialize;
use serde::de::value::{Error as ValueError, MapDeserializer};
use std::f64::consts::{PI, TAU};
use triq_models::earth::{Origin, Place};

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
fn the_origin_is_at_the_origin() -> Result<(), String> {
    let origin = Origin::default();
    assert_eq!(origin.place(DVec3::ZERO)?, place(origin.latitude, origin.longitude, origin.altitude));
    Ok(())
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
fn the_flat_map_strays_from_the_exact_ellipsoid_as_its_doc_says() -> Result<(), String> {
    // A flat map cannot follow a round earth. Its error grows as the square of the distance,
    // mostly because meridians meet at the poles and the map draws them parallel: about
    // 1.1·d²·tan(latitude)/2R at worst (R the parallel's normal radius, 6 387 km here). Worked out
    // for the default origin: 7.4 cm at 1 km, 7.43 m at 10 km and 746 m at 100 km, the worst of
    // sixteen bearings each, measured level (along the origin's north and east).
    let origin = Origin::default();
    let at_origin = origin.place(DVec3::ZERO)?;
    for (distance, bound) in [(1e3, 0.08), (10e3, 7.5), (100e3, 750.0)] {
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
