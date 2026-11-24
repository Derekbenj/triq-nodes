//! How far apart two cameras are, from the mounts they ride, and which mounts cannot say. Plain
//! arithmetic, no runtime.
//!
//! The world's axes are north, east and down. A mount's own are front, right and down.
use triq_algorithm_stereo_depth::{StereoParams, Unusable, baseline_m};
use triq_message_types::{Motion, Mounts};

/// Level, and facing north.
const LEVEL: [f64; 4] = [0.0, 0.0, 0.0, 1.0];
const FRONT: [f64; 3] = [1.0, 0.0, 0.0];
const RIGHT: [f64; 3] = [0.0, 1.0, 0.0];
const DOWN: [f64; 3] = [0.0, 0.0, 1.0];

/// A mount at `position`, turned by `attitude`.
fn at(position: [f64; 3], attitude: [f64; 4]) -> Motion {
    Motion { position, attitude, ..Motion::ORIGIN }
}

/// A quaternion, x, y, z and w, that turns by `angle` about `axis`.
fn about(axis: [f64; 3], angle: f64) -> [f64; 4] {
    let (sin, cos) = (angle / 2.0).sin_cos();
    [axis[0] * sin, axis[1] * sin, axis[2] * sin, cos]
}

/// The turn `first`, and then the turn `second` about the axes `first` left the mount with.
fn then(first: [f64; 4], second: [f64; 4]) -> [f64; 4] {
    let ([ax, ay, az, aw], [bx, by, bz, bw]) = (first, second);
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

/// A rig level at 10 m north and 2 m up, facing north, with two mounts `spacing` apart in a row
/// across it: its right is east, so the row runs west to east.
fn level_pair(spacing: f64) -> Mounts {
    Mounts::new(&[at([10.0, -spacing / 2.0, -2.0], LEVEL), at([10.0, spacing / 2.0, -2.0], LEVEL)])
}

/// Mount 0 level at the origin, facing north, and mount 1 at `position`, turned by `attitude`.
fn beside(position: [f64; 3], attitude: [f64; 4]) -> Mounts {
    Mounts::new(&[at([0.0; 3], LEVEL), at(position, attitude)])
}

/// The baseline is an `f32` on the wire, as it is in the settings.
fn close(baseline: f32, metres: f64) -> bool {
    (f64::from(baseline) - metres).abs() < 1e-6
}

fn no_distance(result: Result<f32, Unusable>) -> String {
    match result {
        Err(Unusable::NoDistance(problem)) => problem,
        other => panic!("{other:?} should say there is no distance between the cameras"),
    }
}

fn not_side_by_side(result: Result<f32, Unusable>) -> String {
    match result {
        Err(Unusable::NotSideBySide(problem)) => problem,
        other => panic!("{other:?} should say the cameras are not side by side"),
    }
}

#[test]
fn two_mounts_in_a_row_are_as_far_apart_as_they_are_spaced() {
    for spacing in [0.24, 0.1, 0.5] {
        let baseline = baseline_m(&level_pair(spacing), 0, 1);
        assert!(baseline.as_ref().is_ok_and(|&baseline| close(baseline, spacing)), "{spacing} m apart: {baseline:?}");
    }
    // Of three in a row half a metre apart, the outer two are a metre apart.
    let row = Mounts::new(&[at([0.0, -0.5, 0.0], LEVEL), at([0.0; 3], LEVEL), at([0.0, 0.5, 0.0], LEVEL)]);
    let baseline = baseline_m(&row, 0, 2);
    assert!(baseline.as_ref().is_ok_and(|&baseline| close(baseline, 1.0)), "{baseline:?}");
}

#[test]
fn a_rig_turned_pitched_and_rolled_keeps_its_baseline_for_it_is_a_distance() {
    // Yaw about down, then pitch about the rig's right, then roll about its front.
    let (yaw, pitch, roll): (f64, f64, f64) = (0.7, 0.4, 0.3);
    let turned_and_pitched = then(about(DOWN, yaw), about(RIGHT, pitch));
    for (attitude, roll) in [(turned_and_pitched, 0.0), (then(turned_and_pitched, about(FRONT, roll)), roll)] {
        // The rig's right along the world's axes: the middle column of the rotation matrix
        // Rz(yaw) Ry(pitch) Rx(roll), as any textbook on aircraft attitude has it.
        let ((sy, cy), (sp, cp), (sr, cr)) = (yaw.sin_cos(), pitch.sin_cos(), roll.sin_cos());
        let right = [cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr];
        let middle = [3.0, -2.0, -1.5];
        for spacing in [0.24, 0.5] {
            let place = |side: f64| std::array::from_fn(|axis| middle[axis] + side * spacing / 2.0 * right[axis]);
            let mounts = Mounts::new(&[at(place(-1.0), attitude), at(place(1.0), attitude)]);
            let baseline = baseline_m(&mounts, 0, 1);
            assert!(
                baseline.as_ref().is_ok_and(|&baseline| close(baseline, spacing)),
                "rolled {roll}, {spacing} m apart: {baseline:?}"
            );
        }
    }
    // Turned a quarter to the right it faces east, its right is south, and its row runs north to south.
    let east = about(DOWN, std::f64::consts::FRAC_PI_2);
    let facing_east = Mounts::new(&[at([0.12, 0.0, 0.0], east), at([-0.12, 0.0, 0.0], east)]);
    let baseline = baseline_m(&facing_east, 0, 1);
    assert!(baseline.as_ref().is_ok_and(|&baseline| close(baseline, 0.24)), "{baseline:?}");
}

#[test]
fn mounts_that_do_not_say_how_far_apart_the_cameras_are_say_why() {
    let one = Mounts::new(&[at([0.0; 3], LEVEL)]);
    assert!(no_distance(baseline_m(&one, 0, 1)).contains("mount 1 is not there"));
    assert!(no_distance(baseline_m(&level_pair(0.24), 5, 1)).contains("mount 5 is not there"));

    // Two mounts in one place, or one mount twice: the cameras would see the same picture.
    let together = Mounts::new(&[at([1.0, 2.0, 3.0], LEVEL), at([1.0, 2.0, 3.0], LEVEL)]);
    assert!(no_distance(baseline_m(&together, 0, 1)).contains("in one place"));
    assert!(no_distance(baseline_m(&level_pair(0.24), 1, 1)).contains("in one place"));

    // A number that is not finite, or an attitude that is no turn at all.
    let mut position = level_pair(0.24);
    position.mount[0].position[1] = f64::NAN;
    assert!(no_distance(baseline_m(&position, 0, 1)).contains("mount 0 is not a place and a turn"));
    let mut attitude = level_pair(0.24);
    attitude.mount[1].attitude[2] = f64::INFINITY;
    assert!(no_distance(baseline_m(&attitude, 0, 1)).contains("mount 1 is not a place and a turn"));
    let mut nothing = level_pair(0.24);
    nothing.mount[1].attitude = [0.0; 4];
    assert!(no_distance(baseline_m(&nothing, 0, 1)).contains("mount 1 is not a place and a turn"));

    // Finite places so far apart that the distance between them is not.
    let apart = Mounts::new(&[at([0.0, -1e300, 0.0], LEVEL), at([0.0, 1e300, 0.0], LEVEL)]);
    assert!(no_distance(baseline_m(&apart, 0, 1)).contains("not a distance"));
}

#[test]
fn mounts_not_side_by_side_facing_the_same_way_say_why() {
    // The matching takes the right camera to be beside the left one along the left one's own
    // right, facing the same way. One above the other, one ahead of the other, the two the
    // wrong way round, a row that is level while the mounts on it are rolled, or one turned,
    // and what they see cannot be matched.
    let rolled = about(FRONT, 0.5);
    let wrong = [
        ("above", beside([0.0, 0.0, -0.24], LEVEL)),
        ("ahead", beside([0.24, 0.0, 0.0], LEVEL)),
        ("to the left", beside([0.0, -0.24, 0.0], LEVEL)),
        ("rolled on a level row", Mounts::new(&[at([0.0; 3], rolled), at([0.0, 0.24, 0.0], rolled)])),
    ];
    for (what, mounts) in wrong {
        assert!(not_side_by_side(baseline_m(&mounts, 0, 1)).contains("mount 1 is not beside mount 0"), "{what}");
    }
    for (what, turn) in [("turned", DOWN), ("rolled", FRONT), ("pitched", RIGHT)] {
        let mounts = beside([0.0, 0.24, 0.0], about(turn, 0.1));
        assert!(not_side_by_side(baseline_m(&mounts, 0, 1)).contains("face 0.1000 rad apart"), "{what}");
    }
}

#[test]
fn mounts_a_thousandth_off_side_by_side_are_refused_and_less_is_not() {
    // A thousandth of the distance off the row, or a thousandth of a radian turned apart, is as
    // far from side by side as the matching allows. At 320 x 240 and sixty degrees, the first
    // moves a point at most 0.06 pixels off its row (a thousandth of 63, the largest disparity
    // searched), and the second about 0.2 pixels (a thousandth of the focal length, 208 pixels).
    for (off, fine) in [(0.0005, true), (0.002, false)] {
        let mounts = beside([0.0, 0.24, off * 0.24], LEVEL);
        assert_eq!(baseline_m(&mounts, 0, 1).is_ok(), fine, "{off} of the distance below the row");
        let mounts = beside([off * 0.24, 0.24, 0.0], LEVEL);
        assert_eq!(baseline_m(&mounts, 0, 1).is_ok(), fine, "{off} of the distance ahead of the row");
        let mounts = beside([0.0, 0.24, 0.0], about(DOWN, off));
        assert_eq!(baseline_m(&mounts, 0, 1).is_ok(), fine, "turned {off} rad");
    }
}

#[test]
fn which_mounts_the_cameras_ride_are_two_settings_that_name_two_mounts() {
    // As a simulator's two cameras come: the left one on mount 0, the right one on mount 1.
    let params = StereoParams::default();
    assert_eq!((params.left_mount, params.right_mount), (0, 1));
    assert_eq!(params.check(), Ok(()));
    let params: StereoParams =
        serde_json::from_value(serde_json::json!({ "left_mount": 2, "right_mount": 7 })).unwrap();
    assert_eq!((params.left_mount, params.right_mount), (2, 7));
    assert_eq!(params.check(), Ok(()));

    // Both cameras on one mount, or on one that no body has, can never be matched.
    for (left_mount, right_mount) in [(3, 3), (0, 8), (9, 1)] {
        let params = StereoParams { left_mount, right_mount, ..Default::default() };
        let reason = params.check().expect_err(&format!("{left_mount} and {right_mount} should be refused"));
        assert!(reason.contains("mount"), "{reason}");
    }
    // The matching's own settings are still checked with them.
    let params: StereoParams = serde_json::from_value(serde_json::json!({ "paths": 5 })).unwrap();
    assert!(params.check().is_err());
}
