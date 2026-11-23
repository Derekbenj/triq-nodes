//! Which kind of leg a mission flies, as a setting, and one type that is any kind of leg.
use serde_json::json;
use triq_algorithm_path_managers::{
    Brake, Error, Leg, Limits, Pose, Profile, QuinticLeg, SplineLeg, SplineLimits, TrapezoidalLeg,
};
use triq_message_types::Trajectory;

fn here() -> Pose {
    Pose { position: [1.0, 2.0, -3.0], yaw: 0.3 }
}

fn there() -> Pose {
    Pose { position: [9.0, -4.0, -5.0], yaw: -0.8 }
}

fn limits() -> Limits {
    Limits { max_speed: 3.0, max_acceleration: 2.0, max_yaw_rate: 0.5, max_yaw_acceleration: 0.4 }
}

#[test]
fn a_profile_reads_as_its_name_and_a_spline_with_any_of_its_limits() {
    let read = |text: &str| serde_json::from_str::<Profile>(text);
    assert_eq!(read(r#""quintic""#).unwrap(), Profile::Quintic);
    assert_eq!(read(r#""trapezoidal""#).unwrap(), Profile::Trapezoidal);
    assert_eq!(read(r#"{"spline": {}}"#).unwrap(), Profile::Spline(SplineLimits::default()));
    let gentle = SplineLimits { max_jerk: 5.0, ..SplineLimits::default() };
    assert_eq!(read(r#"{"spline": {"max_jerk": 5}}"#).unwrap(), Profile::Spline(gentle));
    assert_eq!(Profile::default(), Profile::Quintic);
    let written = serde_json::to_value(Profile::Spline(SplineLimits::default())).unwrap();
    assert_eq!(written, json!({ "spline": { "max_jerk": 20.0, "max_snap": 100.0 } }));
    assert_eq!(serde_json::to_value(Profile::Trapezoidal).unwrap(), json!("trapezoidal"));
}

#[test]
fn a_profile_refuses_what_it_does_not_know() {
    let read = |text: &str| serde_json::from_str::<Profile>(text);
    assert!(read(r#""wiggly""#).is_err());
    // A misspelt limit is an error, not a default.
    assert!(read(r#"{"spline": {"max_jrek": 5}}"#).is_err());
    assert!(read(r#"{"spline": {}, "quintic": null}"#).is_err());
    // Two names at once is said as that, not as a trailing comma.
    let both = read(r#"{"spline": {}, "trapezoidal": null}"#).unwrap_err().to_string();
    assert!(both.contains("a profile is one name, or a spline with its limits"), "{both}");
}

#[test]
fn a_profile_says_what_is_wrong_with_it() {
    assert_eq!(Profile::Quintic.check(), Ok(()));
    assert_eq!(Profile::Spline(SplineLimits::default()).check(), Ok(()));
    let bad = Profile::Spline(SplineLimits { max_snap: 0.0, ..SplineLimits::default() });
    assert_eq!(bad.check().unwrap_err().to_string(), "max_snap is 0: it must be a number more than zero");
}

#[test]
fn a_bare_spline_is_the_spline_with_its_default_limits() {
    let read = |text: &str| serde_json::from_str::<Profile>(text);
    assert_eq!(read(r#""spline""#).unwrap(), Profile::Spline(SplineLimits::default()));
}

#[test]
fn each_profile_flies_its_own_leg_from_rest_to_rest() {
    let quintic = Leg::new(Profile::Quintic, here(), there(), limits()).unwrap();
    assert_eq!(quintic, Leg::Quintic(QuinticLeg::new(here(), there(), limits()).unwrap()));
    let trapezoidal = Leg::new(Profile::Trapezoidal, here(), there(), limits()).unwrap();
    assert_eq!(trapezoidal, Leg::Trapezoidal(TrapezoidalLeg::new(here(), there(), limits()).unwrap()));
    let spline = SplineLimits::default();
    let leg = Leg::new(Profile::Spline(spline), here(), there(), limits()).unwrap();
    assert_eq!(leg, Leg::Spline(SplineLeg::new(here(), there(), limits(), spline).unwrap()));
}

#[test]
fn a_leg_lasts_is_sampled_and_ends_as_the_leg_it_is() {
    for profile in [Profile::Quintic, Profile::Trapezoidal, Profile::Spline(SplineLimits::default())] {
        let leg = Leg::new(profile, here(), there(), limits()).unwrap();
        let (duration, inner) = match &leg {
            Leg::Quintic(inner) => (inner.duration(), inner.sample(0.37 * inner.duration())),
            Leg::Trapezoidal(inner) => (inner.duration(), inner.sample(0.37 * inner.duration())),
            Leg::Spline(inner) => (inner.duration(), inner.sample(0.37 * inner.duration())),
            Leg::Brake(inner) => (inner.duration(), inner.sample(0.37 * inner.duration())),
        };
        assert_eq!(leg.duration(), duration);
        assert_eq!(leg.sample(0.37 * duration), inner);
        let last = leg.sample(duration).unwrap();
        assert_eq!(leg.finish(), Pose { position: last.position, yaw: last.yaw });
        assert_eq!(leg.finish(), there());
        assert_eq!(leg.sample(-1.0).unwrap_err(), Error::OutsideLeg);
    }
}

#[test]
fn a_turn_too_small_to_time_is_no_turn_for_any_profile() {
    // Once, 1e-300 rad gave the spline NoDuration and 1e-310 rad the trapezoid NotFinite.
    for yaw in [1e-300, 1e-310] {
        for profile in [Profile::Quintic, Profile::Trapezoidal, Profile::Spline(SplineLimits::default())] {
            let leg = Leg::new(profile, Pose::default(), Pose { yaw, ..Pose::default() }, limits()).unwrap();
            assert_eq!(leg.duration(), 0.0, "{profile:?} turning {yaw}");
            assert_eq!(leg.finish(), Pose::default());
        }
    }
}

#[test]
fn what_a_leg_cannot_be_made_of_is_refused_as_its_kind_refuses_it() {
    let slow = Limits { max_speed: 0.0, ..limits() };
    assert_eq!(
        Leg::new(Profile::Quintic, here(), there(), slow).unwrap_err(),
        Error::Limit { name: "max_speed", value: 0.0 }
    );
    let bad = Profile::Spline(SplineLimits { max_jerk: -1.0, ..SplineLimits::default() });
    assert_eq!(Leg::new(bad, here(), there(), limits()).unwrap_err(), Error::Limit { name: "max_jerk", value: -1.0 });
    let lost = Pose { yaw: f64::NAN, ..there() };
    assert_eq!(Leg::new(Profile::Trapezoidal, here(), lost, limits()).unwrap_err(), Error::NotFinite);
}

fn moving() -> Trajectory {
    Trajectory {
        position: here().position,
        velocity: [1.0, 0.5, 0.0],
        acceleration: [0.2, 0.0, 0.1],
        jerk: [1.0, 0.0, -2.0],
        snap: [0.0, 5.0, 0.0],
        yaw: here().yaw,
        yaw_rate: 0.2,
        yaw_acceleration: -0.1,
        ..Trajectory::default()
    }
}

#[test]
fn a_moving_start_brakes_as_its_profile_brakes() {
    // A quintic or trapezoidal profile matches it through acceleration, a spline through snap.
    let quintic = Leg::Brake(Brake::quintic(&moving(), limits()).unwrap());
    assert_eq!(Leg::brake(Profile::Quintic, &moving(), limits()).unwrap(), quintic);
    assert_eq!(Leg::brake(Profile::Trapezoidal, &moving(), limits()).unwrap(), quintic);
    let spline = SplineLimits::default();
    let brake = Leg::Brake(Brake::spline(&moving(), limits(), spline).unwrap());
    assert_eq!(Leg::brake(Profile::Spline(spline), &moving(), limits()).unwrap(), brake);
    let last = brake.sample(brake.duration()).unwrap();
    assert_eq!(brake.finish(), Pose { position: last.position, yaw: last.yaw });
}

#[test]
fn the_next_leg_from_where_a_brake_stops_goes_on_without_a_jump() {
    // Both are at rest where they meet, through snap for the spline.
    for profile in [Profile::Quintic, Profile::Spline(SplineLimits::default())] {
        let brake = Leg::brake(profile, &moving(), limits()).unwrap();
        let next = Leg::new(profile, brake.finish(), there(), limits()).unwrap();
        assert_eq!(brake.sample(brake.duration()).unwrap(), next.sample(0.0).unwrap());
    }
}
