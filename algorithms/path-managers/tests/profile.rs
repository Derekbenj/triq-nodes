//! Which kind of leg a mission flies, as a setting, and one type that is any kind of leg.
use serde_json::json;
use triq_algorithm_path_managers::{
    Error, Leg, Pose, Profile, QuinticLeg, QuinticTransition, SplineLeg, SplineLimits, TrapezoidalLeg,
};
use triq_message_types::Trajectory;

fn still() -> Trajectory {
    Trajectory { position: [1.0, 2.0, -3.0], yaw: 0.3, ..Trajectory::default() }
}

fn here() -> Pose {
    Pose { position: [1.0, 2.0, -3.0], yaw: 0.3 }
}

fn there() -> Pose {
    Pose { position: [9.0, -4.0, -5.0], yaw: -0.8 }
}

#[test]
fn a_profile_reads_as_its_name_and_a_spline_with_any_of_its_limits() {
    let read = |text: &str| serde_json::from_str::<Profile>(text);
    assert_eq!(read(r#""quintic""#).unwrap(), Profile::Quintic);
    assert_eq!(read(r#""trapezoidal""#).unwrap(), Profile::Trapezoidal);
    assert_eq!(read(r#"{"spline": {}}"#).unwrap(), Profile::Spline(SplineLimits::default()));
    let gentle = SplineLimits { max_jerk: 5.0, ..SplineLimits::default() };
    assert_eq!(read(r#"{"spline": {"max_jerk": 5}}"#).unwrap(), Profile::Spline(gentle));
    assert!(read(r#""wiggly""#).is_err());
    assert_eq!(Profile::default(), Profile::Quintic);
    let written = serde_json::to_value(Profile::Spline(SplineLimits::default())).unwrap();
    let limits = json!({"max_jerk": 20.0, "max_snap": 100.0, "max_yaw_rate": 0.3, "max_yaw_acceleration": 0.5});
    assert_eq!(written, json!({ "spline": limits }));
    assert_eq!(serde_json::to_value(Profile::Trapezoidal).unwrap(), json!("trapezoidal"));
}

#[test]
fn a_profile_says_what_is_wrong_with_it() {
    assert_eq!(Profile::Quintic.check(), Ok(()));
    assert_eq!(Profile::Spline(SplineLimits::default()).check(), Ok(()));
    let bad = Profile::Spline(SplineLimits { max_snap: 0.0, ..SplineLimits::default() });
    assert_eq!(bad.check().unwrap_err(), "max_snap is 0: it must be more than zero");
}

#[test]
fn from_rest_each_profile_flies_its_own_leg() {
    let quintic = Leg::new(Profile::Quintic, still(), there(), 3.0, 2.0).unwrap();
    assert_eq!(quintic, Leg::Quintic(QuinticLeg::new(here(), there(), 3.0, 2.0).unwrap()));
    let trapezoidal = Leg::new(Profile::Trapezoidal, still(), there(), 3.0, 2.0).unwrap();
    assert_eq!(trapezoidal, Leg::Trapezoidal(TrapezoidalLeg::new(here(), there(), 3.0, 2.0).unwrap()));
    let limits = SplineLimits::default();
    let spline = Leg::new(Profile::Spline(limits), still(), there(), 3.0, 2.0).unwrap();
    assert_eq!(spline, Leg::Spline(SplineLeg::new(still(), there(), 3.0, 2.0, limits).unwrap()));
}

#[test]
fn from_a_moving_start_a_quintic_or_trapezoidal_profile_flies_a_transition() {
    // Neither of their own legs can leave from a moving start without a jump.
    let moving = [
        Trajectory { velocity: [0.5, 0.0, 0.0], ..still() },
        Trajectory { acceleration: [0.0, 0.2, 0.0], ..still() },
        Trajectory { yaw_rate: 0.1, ..still() },
        Trajectory { yaw_acceleration: -0.1, ..still() },
    ];
    for start in moving {
        let transition = Leg::Transition(QuinticTransition::new(start, there(), 3.0, 2.0).unwrap());
        assert_eq!(Leg::new(Profile::Quintic, start, there(), 3.0, 2.0).unwrap(), transition);
        assert_eq!(Leg::new(Profile::Trapezoidal, start, there(), 3.0, 2.0).unwrap(), transition);
        let limits = SplineLimits::default();
        let spline = Leg::Spline(SplineLeg::new(start, there(), 3.0, 2.0, limits).unwrap());
        assert_eq!(Leg::new(Profile::Spline(limits), start, there(), 3.0, 2.0).unwrap(), spline);
    }
}

#[test]
fn a_leg_lasts_and_is_sampled_as_the_leg_it_is() {
    let start = Trajectory { velocity: [0.5, 0.2, 0.0], ..still() };
    let legs = [
        (
            Leg::new(Profile::Quintic, still(), there(), 3.0, 2.0).unwrap(),
            QuinticLeg::new(here(), there(), 3.0, 2.0).unwrap().duration(),
        ),
        (
            Leg::new(Profile::Trapezoidal, still(), there(), 3.0, 2.0).unwrap(),
            TrapezoidalLeg::new(here(), there(), 3.0, 2.0).unwrap().duration(),
        ),
        (
            Leg::new(Profile::Quintic, start, there(), 3.0, 2.0).unwrap(),
            QuinticTransition::new(start, there(), 3.0, 2.0).unwrap().duration(),
        ),
        (
            Leg::new(Profile::Spline(SplineLimits::default()), start, there(), 3.0, 2.0).unwrap(),
            SplineLeg::new(start, there(), 3.0, 2.0, SplineLimits::default()).unwrap().duration(),
        ),
    ];
    for (leg, duration) in legs {
        assert_eq!(leg.duration(), duration);
        for tenth in 0..=12 {
            let time = duration * f64::from(tenth) / 10.0;
            let inner = match &leg {
                Leg::Quintic(inner) => inner.sample(time),
                Leg::Trapezoidal(inner) => inner.sample(time),
                Leg::Transition(inner) => inner.sample(time),
                Leg::Spline(inner) => inner.sample(time),
            };
            assert_eq!(leg.sample(time), inner);
        }
        assert_eq!(leg.sample(-1.0).unwrap_err(), Error::OutsideLeg);
    }
}

#[test]
fn what_a_leg_cannot_be_made_of_is_refused_as_its_kind_refuses_it() {
    assert_eq!(Leg::new(Profile::Quintic, still(), there(), 0.0, 2.0).unwrap_err(), Error::NotPositive);
    let fast = Trajectory { velocity: [4.0, 0.0, 0.0], ..still() };
    assert_eq!(Leg::new(Profile::Trapezoidal, fast, there(), 3.0, 2.0).unwrap_err(), Error::StartBeyondLimits);
    let bad = Profile::Spline(SplineLimits { max_jerk: -1.0, ..SplineLimits::default() });
    assert_eq!(Leg::new(bad, still(), there(), 3.0, 2.0).unwrap_err(), Error::NotPositive);
    let lost = Trajectory { velocity: [f64::NAN, 0.0, 0.0], ..still() };
    assert_eq!(Leg::new(Profile::Quintic, lost, there(), 3.0, 2.0).unwrap_err(), Error::NotFinite);
}
