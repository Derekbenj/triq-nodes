//! Where a camera that follows a body is, and which way it looks: plain arithmetic, a motion at a
//! time. By default it is 4 m from the body, straight behind it and 20° above it, level, looking
//! at it, and it comes to where it should be with a lag of 0.3 s.
use glam::{DQuat, DVec3};
use triq_algorithm_viewpoints::{Chase, ChaseSettings};
use triq_message_types::{Motion, XboxState};

/// A body at `position`, level, facing `yaw` radians to the right of north, at `time`.
fn body(time: f64, position: [f64; 3], yaw: f64) -> Motion {
    Motion { time, position, attitude: DQuat::from_rotation_z(yaw).to_array(), ..Motion::ORIGIN }
}

/// The camera's place, and its front, right and down axes along the world's.
fn seen(camera: &Motion) -> (DVec3, DVec3, DVec3, DVec3) {
    let turn = DQuat::from_array(camera.attitude);
    (DVec3::from_array(camera.position), turn * DVec3::X, turn * DVec3::Y, turn * DVec3::Z)
}

fn near(actual: DVec3, expected: [f64; 3], what: &str) {
    assert!((actual - DVec3::from_array(expected)).length() < 1e-9, "{what}: {actual}, not {expected:?}");
}

/// A camera that is where it should be at once.
fn rigid() -> ChaseSettings {
    ChaseSettings { lag: 0.0, ..ChaseSettings::default() }
}

/// 4 m at 20° up: 3.7588 m along the ground and 1.3681 m up.
const ALONG: f64 = 3.758_770_483_143_634;
const UP: f64 = 1.368_080_573_302_675;

#[test]
fn by_default_it_is_behind_the_body_and_above_it_level_and_looking_at_it() {
    let mut chase = Chase::new(ChaseSettings::default()).unwrap();
    // A body 10 m up, facing north: the camera is south of it and higher, from its first motion.
    let camera = chase.step(&body(1.0, [5.0, 2.0, -10.0], 0.0), None).unwrap();
    let (place, front, right, down) = seen(&camera);
    near(place, [5.0 - ALONG, 2.0, -10.0 - UP], "its place");
    // It looks at the body: north and 20° down. Its right is level, to the east, so the horizon
    // is level in its picture, and its down is what is left.
    let twenty = 20f64.to_radians();
    near(front, [twenty.cos(), 0.0, twenty.sin()], "its front");
    near(right, [0.0, 1.0, 0.0], "its right");
    near(down, [-twenty.sin(), 0.0, twenty.cos()], "its down");
    assert_eq!(camera.time, 1.0);
}

#[test]
fn it_stays_behind_a_body_that_turns_or_at_one_bearing_if_it_is_told_not_to_follow_the_heading() {
    // Facing east, the body has the camera to its west.
    let mut chase = Chase::new(rigid()).unwrap();
    let (place, front, right, _) =
        seen(&chase.step(&body(0.0, [0.0, 0.0, -10.0], std::f64::consts::FRAC_PI_2), None).unwrap());
    near(place, [0.0, -ALONG, -10.0 - UP], "behind a body that faces east");
    assert!(front.y > 0.9 && right.x < -0.99, "it looks east, its right to the south: {front} {right}");
    // Told not to follow the heading, its bearing is from north: π is south of the body, whichever
    // way the body faces, so a body that turns is seen to turn.
    let mut chase = Chase::new(ChaseSettings { follows_heading: false, ..rigid() }).unwrap();
    for yaw in [0.0, 1.0, -2.5] {
        let (place, ..) = seen(&chase.step(&body(yaw, [0.0, 0.0, -10.0], yaw), None).unwrap());
        near(place, [-ALONG, 0.0, -10.0 - UP], "south of the body");
    }
}

#[test]
fn its_distance_bearing_and_elevation_are_settings() {
    // 10 m away, to the body's right, level with it: east of a body that faces north, looking
    // west, its right to the north.
    let settings = ChaseSettings { distance: 10.0, bearing: std::f64::consts::FRAC_PI_2, elevation: 0.0, ..rigid() };
    let mut chase = Chase::new(settings).unwrap();
    let (place, front, right, down) = seen(&chase.step(&body(0.0, [0.0, 0.0, -10.0], 0.0), None).unwrap());
    near(place, [0.0, 10.0, -10.0], "its place");
    near(front, [0.0, -1.0, 0.0], "its front");
    near(right, [1.0, 0.0, 0.0], "its right");
    near(down, [0.0, 0.0, 1.0], "its down");
    // Below the body, looking up at it: an elevation less than nothing.
    let mut chase = Chase::new(ChaseSettings { elevation: -0.5, ..rigid() }).unwrap();
    let (place, front, ..) = seen(&chase.step(&body(0.0, [0.0, 0.0, -10.0], 0.0), None).unwrap());
    assert!(place.z > -10.0 && front.z < 0.0, "{place} {front}");
}

#[test]
fn it_does_not_tilt_with_the_body() {
    // A body rolled 30° and pitched 20°, facing north: the camera is where it is for a level
    // body that faces the same way, and as level, so the body's tilt is seen in the picture.
    let tilted = DQuat::from_rotation_z(0.0) * DQuat::from_rotation_y(0.35) * DQuat::from_rotation_x(0.52);
    let mut chase = Chase::new(rigid()).unwrap();
    let motion = Motion { position: [0.0, 0.0, -10.0], attitude: tilted.to_array(), ..Motion::ORIGIN };
    let (place, _, right, _) = seen(&chase.step(&motion, None).unwrap());
    near(place, [-ALONG, 0.0, -10.0 - UP], "its place");
    near(right, [0.0, 1.0, 0.0], "its right");
}

#[test]
fn it_comes_to_where_it_should_be_with_its_lag_whatever_the_step() {
    // The body is 10 m further north from one motion to the next, and stays there. A lag of 0.5 s
    // closes all but e⁻¹ of that in 0.5 s, and all but e⁻² in a second, at a hundred motions a
    // second and at ten.
    for hz in [100u32, 10] {
        let mut chase = Chase::new(ChaseSettings { lag: 0.5, ..ChaseSettings::default() }).unwrap();
        chase.step(&body(0.0, [0.0, 0.0, -10.0], 0.0), None).unwrap();
        let mut behind = Vec::new();
        for n in 1..=hz {
            let time = f64::from(n) / f64::from(hz);
            let (place, ..) = seen(&chase.step(&body(time, [10.0, 0.0, -10.0], 0.0), None).unwrap());
            behind.push(10.0 - ALONG - place.x);
        }
        let (half, whole) = (behind[(hz / 2 - 1) as usize], behind[(hz - 1) as usize]);
        assert!((half - 10.0 * (-1f64).exp()).abs() < 1e-9, "at {hz} Hz, {half} m behind after 0.5 s");
        assert!((whole - 10.0 * (-2f64).exp()).abs() < 1e-9, "at {hz} Hz, {whole} m behind after 1 s");
    }
}

/// A controller with its right stick at `x` and `y` of its travel, and its triggers pulled so far.
fn stick(x: f64, y: f64, left_trigger: f64, right_trigger: f64) -> XboxState {
    // A stick's travel is -32768 to 32767.
    let raw = |part: f64| (part * if part < 0.0 { 32768.0 } else { 32767.0 }) as i16;
    XboxState {
        right_x: raw(x),
        right_y: raw(y),
        left_trigger: raw(left_trigger),
        right_trigger: raw(right_trigger),
        connected: true,
        ..XboxState::default()
    }
}

#[test]
fn a_controllers_right_stick_takes_it_round_the_body_and_its_triggers_nearer_and_further() {
    // The stick held right for a second at 1 rad/s: a radian round the body, to the right of
    // where it was, clockwise seen from above. Held up: higher, by half a radian in half a second.
    let settings = ChaseSettings { orbit_speed: 1.0, zoom_speed: 2.0, elevation: 0.0, ..rigid() };
    let mut chase = Chase::new(settings).unwrap();
    let here = |time: f64| body(time, [0.0, 0.0, -10.0], 0.0);
    chase.step(&here(0.0), None).unwrap();
    let mut place = DVec3::ZERO;
    for n in 1..=100 {
        (place, ..) = seen(&chase.step(&here(f64::from(n) / 100.0), Some(&stick(1.0, 0.0, 0.0, 0.0))).unwrap());
    }
    // From behind, π, to π + 1: from south of it round toward the west, 4 m away.
    let around = std::f64::consts::PI + 1.0;
    near(place, [4.0 * around.cos(), 4.0 * around.sin(), -10.0], "a radian round");
    for n in 101..=150 {
        (place, ..) = seen(&chase.step(&here(f64::from(n) / 100.0), Some(&stick(0.0, -1.0, 0.0, 0.0))).unwrap());
    }
    assert!((place.z + 10.0 + 4.0 * 0.5f64.sin()).abs() < 1e-9, "half a radian up: {place}");
    // The right trigger brings it nearer, 2 m/s, and the left takes it further; no nearer than
    // half a metre, however long it is held.
    for n in 151..=250 {
        (place, ..) = seen(&chase.step(&here(f64::from(n) / 100.0), Some(&stick(0.0, 0.0, 0.0, 1.0))).unwrap());
    }
    assert!((place.distance(DVec3::new(0.0, 0.0, -10.0)) - 2.0).abs() < 1e-9, "2 m nearer: {place}");
    for n in 251..=450 {
        (place, ..) = seen(&chase.step(&here(f64::from(n) / 100.0), Some(&stick(0.0, 0.0, 0.0, 1.0))).unwrap());
    }
    assert!((place.distance(DVec3::new(0.0, 0.0, -10.0)) - 0.5).abs() < 1e-9, "no nearer than 0.5 m: {place}");
    // A stick within its dead zone, or a controller that is not connected, moves nothing.
    let before = place;
    let idle = XboxState { connected: false, ..stick(1.0, 1.0, 0.0, 1.0) };
    for (n, controller) in [(451, stick(0.05, 0.05, 0.0, 0.0)), (452, idle)] {
        (place, ..) = seen(&chase.step(&here(f64::from(n) / 100.0), Some(&controller)).unwrap());
        near(place, before.to_array(), "it stays");
    }
    // New settings put it back where they say.
    chase.set(ChaseSettings { lag: 0.0, ..ChaseSettings::default() }).unwrap();
    let (place, ..) = seen(&chase.step(&here(5.0), None).unwrap());
    near(place, [-ALONG, 0.0, -10.0 - UP], "as its settings say");
}

#[test]
fn the_stick_takes_it_the_other_way_round_the_body_or_the_other_way_up_if_it_is_told_to() {
    let here = |time: f64| body(time, [0.0, 0.0, -10.0], 0.0);
    // Where it is after the stick was held right for a second and then up for half a second,
    // at 1 rad/s, from straight behind the body and level with it.
    let after = |settings: ChaseSettings| {
        let mut chase = Chase::new(ChaseSettings { orbit_speed: 1.0, elevation: 0.0, ..settings }).unwrap();
        chase.step(&here(0.0), None).unwrap();
        let mut places = [DVec3::ZERO; 2];
        for n in 1..=150 {
            let held = if n <= 100 { stick(1.0, 0.0, 0.0, 0.0) } else { stick(0.0, -1.0, 0.0, 0.0) };
            let (place, ..) = seen(&chase.step(&here(f64::from(n) / 100.0), Some(&held)).unwrap());
            places[usize::from(n > 100)] = place;
        }
        places
    };
    let (behind, level) = (std::f64::consts::PI, -10.0);
    let round = |by: f64| [4.0 * (behind + by).cos(), 4.0 * (behind + by).sin(), level];
    // As it is unless told otherwise: clockwise seen from above, toward the west, and then higher.
    let [turned, lifted] = after(rigid());
    near(turned, round(1.0), "a radian round");
    assert!((lifted.z - (level - 4.0 * 0.5f64.sin())).abs() < 1e-9, "half a radian up: {lifted}");
    // Told to go round the other way, the same stick takes it toward the east. Up is as it was.
    let [turned, lifted] = after(ChaseSettings { reverse_round: true, ..rigid() });
    near(turned, round(-1.0), "a radian round the other way");
    assert!((lifted.z - (level - 4.0 * 0.5f64.sin())).abs() < 1e-9, "half a radian up: {lifted}");
    // Told to go up the other way, the stick held up takes it lower. Round is as it was.
    let [turned, lifted] = after(ChaseSettings { reverse_up: true, ..rigid() });
    near(turned, round(1.0), "a radian round");
    assert!((lifted.z - (level + 4.0 * 0.5f64.sin())).abs() < 1e-9, "half a radian down: {lifted}");
    // They are settings like the others: `triq change` names the one to change.
    let told: ChaseSettings = serde_json::from_str(r#"{"reverse_round": true}"#).expect("settings");
    assert!(told.reverse_round && !told.reverse_up && told.distance == 4.0);
}

#[test]
fn it_goes_no_higher_than_it_can_look_down_from_with_a_level_horizon() {
    // Held up for ten seconds, it stops 85° above the body, and its right is still level.
    let mut chase = Chase::new(ChaseSettings { orbit_speed: 1.0, ..rigid() }).unwrap();
    let here = |time: f64| body(time, [0.0, 0.0, -10.0], 0.0);
    chase.step(&here(0.0), None).unwrap();
    let mut camera = Motion::ORIGIN;
    for n in 1..=1000 {
        camera = chase.step(&here(f64::from(n) / 100.0), Some(&stick(0.0, -1.0, 0.0, 0.0))).unwrap();
    }
    let (place, _, right, _) = seen(&camera);
    assert!((place.z + 10.0 + 4.0 * 85f64.to_radians().sin()).abs() < 1e-9, "{place}");
    near(right, [0.0, 1.0, 0.0], "its right");
}

#[test]
fn a_body_with_no_heading_is_followed_from_where_it_last_had_one_and_time_that_goes_back_starts_it_again() {
    // Pitched straight up, a body faces no way over the ground: the camera stays on the side it
    // was, and does not swing round.
    let mut chase = Chase::new(rigid()).unwrap();
    chase.step(&body(0.0, [0.0, 0.0, -10.0], 1.0), None).unwrap();
    let up = DQuat::from_rotation_y(-std::f64::consts::FRAC_PI_2);
    let nose_up = Motion { time: 0.1, position: [0.0, 0.0, -10.0], attitude: up.to_array(), ..Motion::ORIGIN };
    let (place, ..) = seen(&chase.step(&nose_up, None).unwrap());
    near(place, [-ALONG * 1f64.cos(), -ALONG * 1f64.sin(), -10.0 - UP], "where it was");
    // A motion older than the last is of a world that started again: the camera is where it
    // should be at once, lag or no lag.
    let mut chase = Chase::new(ChaseSettings { lag: 5.0, ..ChaseSettings::default() }).unwrap();
    chase.step(&body(10.0, [0.0, 0.0, -10.0], 0.0), None).unwrap();
    let (place, ..) = seen(&chase.step(&body(0.5, [50.0, 0.0, -10.0], 0.0), None).unwrap());
    near(place, [50.0 - ALONG, 0.0, -10.0 - UP], "started again");
    // A motion that is not all numbers is refused, and changes nothing.
    let broken = Motion { position: [f64::NAN, 0.0, 0.0], ..body(1.0, [0.0; 3], 0.0) };
    assert!(chase.step(&broken, None).is_err());
    let (place, ..) = seen(&chase.step(&body(0.6, [50.0, 0.0, -10.0], 0.0), None).unwrap());
    near(place, [50.0 - ALONG, 0.0, -10.0 - UP], "as before");
}

#[test]
fn settings_that_put_it_nowhere_are_refused_and_say_why() {
    let refused = |settings: ChaseSettings| Chase::new(settings).expect_err("refused");
    assert!(refused(ChaseSettings { distance: 0.0, ..ChaseSettings::default() }).contains("distance"));
    assert!(refused(ChaseSettings { distance: f64::NAN, ..ChaseSettings::default() }).contains("distance"));
    assert!(refused(ChaseSettings { elevation: 1.55, ..ChaseSettings::default() }).contains("elevation"));
    assert!(refused(ChaseSettings { bearing: f64::INFINITY, ..ChaseSettings::default() }).contains("bearing"));
    assert!(refused(ChaseSettings { lag: -1.0, ..ChaseSettings::default() }).contains("lag"));
    assert!(refused(ChaseSettings { orbit_speed: -1.0, ..ChaseSettings::default() }).contains("orbit_speed"));
    assert!(refused(ChaseSettings { zoom_speed: f64::NAN, ..ChaseSettings::default() }).contains("zoom_speed"));
    assert!(refused(ChaseSettings { deadzone: 1.0, ..ChaseSettings::default() }).contains("deadzone"));
    // The defaults, as a person reads them.
    let defaults = ChaseSettings::default();
    assert_eq!((defaults.distance, defaults.bearing, defaults.lag), (4.0, std::f64::consts::PI, 0.3));
    assert!((defaults.elevation - 20f64.to_radians()).abs() < 1e-12 && defaults.follows_heading);
    // Anything left out of its JSON keeps its default, and a name that is no setting is refused.
    let given: ChaseSettings = serde_json::from_value(serde_json::json!({ "distance": 8.0 })).unwrap();
    assert_eq!(given, ChaseSettings { distance: 8.0, ..defaults });
    assert!(serde_json::from_value::<ChaseSettings>(serde_json::json!({ "distanse": 8.0 })).is_err());
}
