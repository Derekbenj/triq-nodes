//! The limits every leg keeps, as a setting.
use triq_algorithm_path_managers::{Error, Limits};

#[test]
fn by_default_they_are_flightstacks_with_an_acceleration_the_reference_quadcopter_has() {
    // RouteConfig's waypoint speed, and the yaw limits of its flown spline. Its 5 m/s² is more
    // than the cascade's quadcopter can give: (0.85 / 0.65 - 1) g = 3.0 m/s² up at its most
    // throttle, so 2.5 m/s².
    let limits = Limits::default();
    assert_eq!(limits, Limits { max_speed: 3.0, max_acceleration: 2.5, max_yaw_rate: 0.3, max_yaw_acceleration: 0.5 });
    assert_eq!(limits.check(), Ok(()));
}

#[test]
fn they_read_as_json_with_any_of_them_and_refuse_what_they_do_not_know() {
    let limits: Limits = serde_json::from_str(r#"{"max_speed": 2, "max_yaw_rate": 1}"#).unwrap();
    assert_eq!(limits, Limits { max_speed: 2.0, max_yaw_rate: 1.0, ..Limits::default() });
    // A misspelt limit is an error, not a default.
    assert!(serde_json::from_str::<Limits>(r#"{"max_sped": 2}"#).is_err());
    assert!(serde_json::from_str::<Limits>(r#"{"max_jerk": 2}"#).is_err());
}

#[test]
fn each_says_by_its_name_what_is_wrong_with_it() {
    let check = |limits: Limits| limits.check().unwrap_err().to_string();
    assert_eq!(
        check(Limits { max_speed: 0.0, ..Limits::default() }),
        "max_speed is 0: it must be a number more than zero"
    );
    assert_eq!(
        check(Limits { max_acceleration: -1.5, ..Limits::default() }),
        "max_acceleration is -1.5: it must be a number more than zero"
    );
    assert_eq!(
        check(Limits { max_yaw_rate: f64::NAN, ..Limits::default() }),
        "max_yaw_rate is NaN: it must be a number more than zero"
    );
    assert_eq!(
        check(Limits { max_yaw_acceleration: f64::INFINITY, ..Limits::default() }),
        "max_yaw_acceleration is inf: it must be a number more than zero"
    );
    assert_eq!(
        Limits { max_speed: 0.0, ..Limits::default() }.check(),
        Err(Error::Limit { name: "max_speed", value: 0.0 })
    );
}
