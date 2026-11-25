//! A planner's mission is its settings: what they may be, what they are refused for, and how its
//! revision counts their changes.
use triq_algorithm_path_planners::{MOST_WAYPOINTS, Plan, PlannerSettings, WaypointSettings};
use triq_message_types::{Mission, Waypoint};

fn at(position: [f64; 3]) -> WaypointSettings {
    WaypointSettings { position, ..WaypointSettings::default() }
}

fn settings(waypoints: Vec<WaypointSettings>) -> PlannerSettings {
    PlannerSettings { waypoints, repeat: false }
}

/// Its waypoints and what is beside them, copied out.
fn mission(plan: &Plan) -> Option<(Vec<Waypoint>, Mission)> {
    plan.mission().map(|(waypoints, mission)| (waypoints.to_vec(), mission))
}

#[test]
fn by_default_it_has_no_waypoints_and_sends_no_mission() {
    assert_eq!(PlannerSettings::default(), PlannerSettings { waypoints: vec![], repeat: false });
    assert_eq!(mission(&Plan::new(&PlannerSettings::default()).unwrap()), None);
}

#[test]
fn a_short_mission_is_typed_as_its_places_alone() {
    // A waypoint's speed is flightstack's 3 m/s unless it says otherwise; it does not hold, and
    // faces north. Its place is over the origin, 2 m up: the ground is no place to fly to, and a
    // path manager refuses a waypoint there.
    assert_eq!(
        WaypointSettings::default(),
        WaypointSettings { position: [0.0, 0.0, -2.0], yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: false }
    );
    let typed: PlannerSettings = serde_json::from_str(
        r#"{"waypoints": [{"position": [1, 2, -3]}, {"position": [4, 5, -6], "yaw": 1.5, "hold_forever": true}],
            "repeat": true}"#,
    )
    .unwrap();
    let plan = Plan::new(&typed).unwrap();
    let expected = vec![
        Waypoint { position: [1.0, 2.0, -3.0], yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: false },
        Waypoint { position: [4.0, 5.0, -6.0], yaw: 1.5, speed: 3.0, hold_seconds: 0.0, hold_forever: true },
    ];
    assert_eq!(mission(&plan), Some((expected, Mission { revision: 0, repeat: true })));
}

#[test]
fn settings_it_does_not_know_are_refused() {
    let read = |text: &str| serde_json::from_str::<PlannerSettings>(text);
    assert!(read(r#"{"waypoint": []}"#).is_err());
    assert!(read(r#"{"waypoints": [{"postion": [1, 2, 3]}]}"#).is_err());
    assert!(read(r#"{"waypoints": [{"hold_for_ever": true}]}"#).is_err());
    assert!(read(r#"{"waypoints": [{"position": [1, 2]}]}"#).is_err());
}

#[test]
fn a_waypoint_that_cannot_be_flown_is_refused_by_its_place_in_the_list() {
    let good = at([1.0, 0.0, -2.0]);
    let cases = [
        (
            WaypointSettings { position: [f64::NAN, 0.0, -2.0], ..good },
            "waypoints[1].position is [NaN, 0.0, -2.0]: each must be a finite number",
        ),
        (WaypointSettings { yaw: f64::INFINITY, ..good }, "waypoints[1].yaw is inf: it must be a finite number"),
        (WaypointSettings { speed: 0.0, ..good }, "waypoints[1].speed is 0: it must be a finite number more than zero"),
        (
            WaypointSettings { speed: -2.0, ..good },
            "waypoints[1].speed is -2: it must be a finite number more than zero",
        ),
        (
            WaypointSettings { speed: f64::INFINITY, ..good },
            "waypoints[1].speed is inf: it must be a finite number more than zero",
        ),
        (
            WaypointSettings { hold_seconds: -1.0, ..good },
            "waypoints[1].hold_seconds is -1: it must be a finite number, 0 or more",
        ),
        (
            WaypointSettings { hold_seconds: f64::NAN, ..good },
            "waypoints[1].hold_seconds is NaN: it must be a finite number, 0 or more",
        ),
    ];
    for (bad, problem) in cases {
        assert_eq!(Plan::new(&settings(vec![good, bad, good])).err().as_deref(), Some(problem));
    }
}

#[test]
fn a_mission_has_room_for_at_most_1024_waypoints() {
    assert_eq!(MOST_WAYPOINTS, 1024);
    let most = Plan::new(&settings(vec![at([1.0, 0.0, -2.0]); 1024])).unwrap();
    assert_eq!(most.mission().unwrap().0.len(), 1024);
    assert_eq!(
        Plan::new(&settings(vec![at([1.0, 0.0, -2.0]); 1025])).err().as_deref(),
        Some("there are 1025 waypoints: a mission has room for at most 1024")
    );
}

#[test]
fn its_revision_counts_the_changes_to_its_settings() {
    let first = settings(vec![at([1.0, 0.0, -2.0]), at([1.0, 1.0, -2.0])]);
    let mut plan = Plan::new(&first).unwrap();
    let revision = |plan: &Plan| plan.mission().map(|(_, mission)| mission.revision);
    assert_eq!(revision(&plan), Some(0));
    // The same settings again are not a change.
    plan.set(&first).unwrap();
    assert_eq!(revision(&plan), Some(0));
    let moved = settings(vec![at([1.0, 0.0, -2.0]), at([1.0, 2.0, -2.0])]);
    plan.set(&moved).unwrap();
    assert_eq!(revision(&plan), Some(1));
    let repeating = PlannerSettings { repeat: true, ..moved };
    plan.set(&repeating).unwrap();
    assert_eq!(mission(&plan).unwrap().1, Mission { revision: 2, repeat: true });
    // Refused, they change nothing.
    let before = mission(&plan);
    let bad = settings(vec![WaypointSettings { speed: 0.0, ..at([0.0; 3]) }]);
    assert!(plan.set(&bad).is_err());
    assert_eq!(mission(&plan), before);
    // With no waypoints there is no mission to send; the change is counted all the same.
    plan.set(&PlannerSettings::default()).unwrap();
    assert_eq!(mission(&plan), None);
    plan.set(&repeating).unwrap();
    assert_eq!(revision(&plan), Some(4));
}
