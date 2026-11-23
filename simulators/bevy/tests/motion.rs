//! How a controller moves the rig, and what is done to a frame read from the GPU. No engine involved.
use std::f32::consts::FRAC_PI_2;
use std::time::Duration;
use triq_message_types::{MOUNTS, Motion, Mounts, XboxState};
use triq_simulator_bevy::{Heard, RigParams, RigState, unpad};

const SECOND: Duration = Duration::from_secs(1);

fn held(change: impl FnOnce(&mut XboxState)) -> XboxState {
    let mut state = XboxState { connected: true, ..Default::default() };
    change(&mut state);
    state
}

fn close(a: [f32; 3], b: [f32; 3]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-4)
}

fn close4(a: [f32; 4], b: [f32; 4]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-4)
}

fn close64(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-4)
}

fn add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[test]
fn the_left_stick_moves_the_rig_over_the_ground() {
    // Where it starts is north, east and down: here, a metre up.
    let params = RigParams { translation: [0.0, 0.0, -1.0], move_speed: 2.0, ..Default::default() };
    let mut rig = RigState::new(&params);
    // It starts facing north, so its right is east.
    rig.step(Some(&held(|state| state.left_x = 32767)), &params, SECOND);
    assert!(close(rig.pose().translation, [0.0, 2.0, -1.0]), "right: {:?}", rig.pose());
    // Up on the stick is a negative value and means forward, which is north.
    rig.step(Some(&held(|state| state.left_y = -32768)), &params, SECOND);
    assert!(close(rig.pose().translation, [2.0, 2.0, -1.0]), "forward: {:?}", rig.pose());
}

#[test]
fn triggers_raise_and_lower_and_the_right_stick_turns() {
    let params = RigParams { translation: [0.0; 3], move_speed: 1.0, turn_speed: FRAC_PI_2, ..Default::default() };
    let mut rig = RigState::new(&params);
    rig.step(Some(&held(|state| state.right_trigger = 32767)), &params, SECOND);
    rig.step(Some(&held(|state| state.left_trigger = 32767)), &params, Duration::from_millis(250));
    // Three quarters of a metre up is a down of -0.75.
    assert!(close(rig.pose().translation, [0.0, 0.0, -0.75]));

    // A quarter turn to the left: what was forward is now west.
    rig.step(Some(&held(|state| state.right_x = -32768)), &params, SECOND);
    rig.step(Some(&held(|state| state.left_y = -32768)), &params, SECOND);
    assert!(close(rig.pose().translation, [0.0, -1.0, -0.75]), "{:?}", rig.pose());
}

#[test]
fn what_is_to_the_rigs_right_depends_on_which_way_it_faces() {
    let params = RigParams { translation: [0.0; 3], move_speed: 1.0, turn_speed: FRAC_PI_2, ..Default::default() };
    let mut rig = RigState::new(&params);
    // A quarter turn to the right: it faces east, and its right is south.
    rig.step(Some(&held(|state| state.right_x = 32767)), &params, SECOND);
    rig.step(Some(&held(|state| state.left_x = 32767)), &params, SECOND);
    assert!(close(rig.pose().translation, [-1.0, 0.0, 0.0]), "{:?}", rig.pose());
}

#[test]
fn a_rig_that_is_turned_and_tilted_is_turned_first() {
    // Facing east, with its front tilted up by half a radian.
    let params = RigParams { translation: [0.0; 3], yaw: FRAC_PI_2, pitch: 0.5, ..Default::default() };
    let pose = RigState::new(&params).pose();
    let (sin, cos) = 0.5_f32.sin_cos();
    // Its front points east and up; up is the negative of down.
    assert!(close(pose.offset([1.0, 0.0, 0.0]).translation, [0.0, cos, -sin]), "front {pose:?}");
    // Its right is level, and south: tilting does not roll it.
    assert!(close(pose.offset([0.0, 1.0, 0.0]).translation, [-1.0, 0.0, 0.0]), "right {pose:?}");
    assert!(close(pose.offset([0.0, 0.0, 1.0]).translation, [0.0, sin, cos]), "down {pose:?}");
}

#[test]
fn a_rigs_mounts_say_it_is_still() {
    // A rig is moved by hand, and how it speeds up is not known. Its mounts say what a body
    // that is still would: an accelerometer there feels one g upward, along its own axes.
    let level = RigState::new(&RigParams::default()).mounts(&RigParams::default(), 0.0);
    let mount = level.get(0).unwrap();
    assert!(close64(mount.specific_force, [0.0, 0.0, -9.81]), "{mount:?}");
    assert_eq!((mount.velocity, mount.rates), ([0.0; 3], [0.0; 3]));
    // Tilted front up by half a radian, upward is partly along its front.
    let params = RigParams { pitch: 0.5, ..Default::default() };
    let tilted = RigState::new(&params).mounts(&params, 0.0);
    let (sin, cos) = 0.5_f64.sin_cos();
    assert!(close64(tilted.get(0).unwrap().specific_force, [9.81 * sin, 0.0, -9.81 * cos]), "{:?}", tilted.get(0));
}

#[test]
fn the_rig_faces_the_way_the_right_stick_turned_and_tilted_it() {
    let params = RigParams { turn_speed: FRAC_PI_2, ..Default::default() };
    let mut rig = RigState::new(&params);
    // Level and facing north is not turned at all.
    assert_eq!(rig.pose().rotation, [0.0, 0.0, 0.0, 1.0]);
    // A quarter turn to the right is a quarter turn about down: it faces east.
    rig.step(Some(&held(|state| state.right_x = 32767)), &params, SECOND);
    let (sin, cos) = (FRAC_PI_2 / 2.0).sin_cos();
    assert!(close4(rig.pose().rotation, [0.0, 0.0, sin, cos]), "{:?}", rig.pose());
    assert!(close(rig.pose().offset([1.0, 0.0, 0.0]).translation, add(rig.pose().translation, [0.0, 1.0, 0.0])));

    // The stick pushed up tilts the rig's front up, which is a turn about its right.
    let mut rig = RigState::new(&RigParams { turn_speed: 0.5, ..Default::default() });
    rig.step(Some(&held(|state| state.right_y = -32768)), &RigParams { turn_speed: 0.5, ..Default::default() }, SECOND);
    let (sin, cos) = 0.25_f32.sin_cos();
    assert!(close4(rig.pose().rotation, [0.0, sin, 0.0, cos]), "{:?}", rig.pose());
    // Its front now points north and up, and up is the negative of down.
    let front = rig.pose().offset([1.0, 0.0, 0.0]).translation;
    let start = rig.pose().translation;
    assert!(front[0] > start[0] && front[2] < start[2], "{front:?} from {start:?}");
}

#[test]
fn cameras_mount_on_a_row_across_the_rig_that_turns_with_it() {
    let params = RigParams { translation: [10.0, 0.0, -2.0], turn_speed: FRAC_PI_2, ..Default::default() };
    let mut rig = RigState::new(&params);
    let mounts = rig.mounts(&params, 2.5);
    assert_eq!(mounts.count, 2);
    // Facing north, the row runs west to east: mount 0 is the left one.
    assert!(close64(mounts.get(0).unwrap().position, [10.0, -0.12, -2.0]), "{:?}", mounts.get(0));
    assert!(close64(mounts.get(1).unwrap().position, [10.0, 0.12, -2.0]), "{:?}", mounts.get(1));
    assert_eq!(mounts.get(2), None, "there is no third mount");
    // Each mount faces the way the rig does, and says when.
    assert_eq!((mounts.get(0).unwrap().attitude, mounts.get(0).unwrap().time), ([0.0, 0.0, 0.0, 1.0], 2.5));

    // Turned a quarter to the right it faces east, and its right is south.
    rig.step(Some(&held(|state| state.right_x = 32767)), &params, SECOND);
    let three = RigParams { mounts: 3, spacing: 1.0, ..params.clone() };
    let mounts = rig.mounts(&three, 3.5);
    assert!(close64(mounts.get(0).unwrap().position, [11.0, 0.0, -2.0]), "{:?}", mounts.get(0));
    assert!(close64(mounts.get(1).unwrap().position, [10.0, 0.0, -2.0]), "{:?}", mounts.get(1));
    assert!(close64(mounts.get(2).unwrap().position, [9.0, 0.0, -2.0]), "{:?}", mounts.get(2));
    let attitude = mounts.get(2).unwrap().attitude.map(|part| part as f32);
    assert!(close4(attitude, rig.pose().rotation));

    // A rig has room for as many mounts as the message has.
    assert_eq!(rig.mounts(&RigParams { mounts: 20, ..params }, 0.0).count as usize, MOUNTS);
}

/// Mounts that say where they are by the number they were sent with.
fn numbered(number: u64) -> Mounts {
    Mounts::new(&[Motion { position: [number as f64, 0.0, 0.0], ..Motion::ORIGIN }])
}

fn north_of(mounts: Option<&Mounts>) -> Option<f64> {
    mounts.map(|mounts| mounts.mount[0].position[0])
}

#[test]
fn cameras_on_one_rig_are_placed_by_the_same_newest_mounts() {
    const RIG: &str = "sim/rig/mounts";
    let mut heard = Heard::default();
    assert_eq!(north_of(heard.newest(RIG, 0)), None, "nothing has been heard");
    // Each camera hears its rig for itself. When both are placed, one has heard up to number 7
    // and the other, asked a moment sooner, up to 6.
    for number in [5, 6, 7, 6] {
        heard.hear(RIG, number, numbered(number));
    }
    assert_eq!(north_of(heard.newest(RIG, 7)), Some(7.0));
    assert_eq!(north_of(heard.newest(RIG, 6)), Some(7.0), "the one that heard less is placed by the newest too");
    // Another rig's are another matter.
    heard.hear("sim/other/mounts", 50, numbered(50));
    assert_eq!(north_of(heard.newest("sim/other/mounts", 50)), Some(50.0));
    assert_eq!(north_of(heard.newest(RIG, 7)), Some(7.0));
    assert_eq!(north_of(heard.newest("sim/nobody/mounts", 7)), None);
}

#[test]
fn a_camera_that_hears_its_rig_no_more_is_left_where_it_is() {
    const RIG: &str = "sim/rig/mounts";
    let mut heard = Heard::default();
    // One camera was unwired after number 6. Another, still wired, hears on.
    heard.hear(RIG, 9, numbered(9));
    assert_eq!(north_of(heard.newest(RIG, 9)), Some(9.0));
    assert_eq!(north_of(heard.newest(RIG, 6)), None, "it does not follow a rig it hears no more");
    // What was heard is asked afresh at every frame.
    heard.clear();
    assert_eq!(north_of(heard.newest(RIG, 9)), None);
    // A rig of the same name is made anew, and its numbers start again. The camera that was
    // wired to the old one is not wired to this one, and does not follow it by its name.
    heard.hear(RIG, 1, numbered(1));
    assert_eq!(north_of(heard.newest(RIG, 6)), None);
    assert_eq!(north_of(heard.newest(RIG, 1)), Some(1.0), "the camera wired to the new one does");
}

#[test]
fn nothing_moves_without_a_live_controller_or_inside_the_deadzone() {
    let params = RigParams::default();
    let mut rig = RigState::new(&params);
    let start = rig.pose();
    rig.step(None, &params, SECOND);
    rig.step(Some(&XboxState { left_x: 32767, ..Default::default() }), &params, SECOND); // not connected
    rig.step(Some(&held(|state| state.left_x = 3000)), &params, SECOND); // a resting stick is never exactly zero
    assert_eq!(rig.pose(), start);
}

#[test]
fn a_frame_read_from_the_gpu_loses_its_row_padding() {
    // Two rows of three RGBA pixels, each row padded to 16 bytes.
    let padded: Vec<u8> = (0..32).collect();
    let mut frame = padded.clone();
    assert!(unpad(&mut frame, 3, 2));
    assert_eq!(frame.len(), 24);
    assert_eq!(frame[..12], padded[..12]);
    assert_eq!(frame[12..], padded[16..28]);

    // Rows that fill their stride have no padding, and the frame is left as it is.
    let exact: Vec<u8> = (0..32).collect();
    let mut frame = exact.clone();
    assert!(unpad(&mut frame, 4, 2));
    assert_eq!(frame, exact);
}

#[test]
fn a_frame_of_another_size_is_refused() {
    // A camera that was just resized may still be handed a frame of its old size.
    for (what, wrong) in [
        ("rows too short for the width", vec![7u8; 16]),
        ("no data at all", vec![]),
        ("not a whole number of rows", vec![7u8; 33]),
    ] {
        let mut frame = wrong.clone();
        assert!(!unpad(&mut frame, 3, 2), "{what}");
        assert_eq!(frame, wrong, "and it is left alone");
    }
}
