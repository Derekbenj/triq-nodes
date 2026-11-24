//! How far apart two cameras are, from the mounts they ride, and which mounts cannot say. Plain
//! arithmetic, no runtime.
//!
//! The world's axes are north, east and down. A mount's own are front, right and down.
use triq_algorithm_stereo_depth::{StereoParams, Unusable, baseline_m};
use triq_message_types::{Motion, Mounts, Pose};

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
fn mounts_off_side_by_side_by_what_moves_a_point_half_a_pixel_are_refused_and_less_is_not() {
    // At 320 x 240 and sixty degrees, the focal length is 120 / tan 30° = 207.8 pixels, and the
    // largest disparity searched is 63. A mount off the row by a fraction of the distance moves a
    // point off its row by that fraction of its disparity: half a pixel at 0.5 / 63 = 7.9e-3.
    // Two mounts turned apart move a point by about the focal length times the turn: half a pixel
    // at 0.5 / 207.8 = 2.4e-3 rad, and a roll moves a point at the corner, 200 pixels out, less.
    // The limits are 8e-3 and 2.4e-3, and a tenth less passes where a tenth more does not.
    let (off_row, turned) = (8e-3, 2.4e-3);
    for (share, fine) in [(0.9, true), (1.1, false)] {
        let off = share * off_row * 0.24;
        let mounts = beside([0.0, 0.24, off], LEVEL);
        assert_eq!(baseline_m(&mounts, 0, 1).is_ok(), fine, "{share} of the limit below the row");
        let mounts = beside([off, 0.24, 0.0], LEVEL);
        assert_eq!(baseline_m(&mounts, 0, 1).is_ok(), fine, "{share} of the limit ahead of the row");
        for (what, axis) in [("turned", DOWN), ("pitched", RIGHT), ("rolled", FRONT)] {
            let mounts = beside([0.0, 0.24, 0.0], about(axis, share * turned));
            assert_eq!(baseline_m(&mounts, 0, 1).is_ok(), fine, "{what} {share} of the limit apart");
        }
    }
}

#[test]
fn mounts_a_millimetre_or_a_tenth_of_a_degree_off_side_by_side_give_their_distance() {
    // 0.24 m apart: a millimetre is 4.2e-3 of the distance, which moves a point at most 0.26
    // pixels off its row; a tenth of a degree is 1.7e-3 rad, which moves one 0.36 pixels.
    let tenth_of_a_degree = 0.1_f64.to_radians();
    let off = [
        ("a millimetre below", beside([0.0, 0.24, 0.001], LEVEL)),
        ("a millimetre ahead", beside([0.001, 0.24, 0.0], LEVEL)),
        ("pitched a tenth of a degree", beside([0.0, 0.24, 0.0], about(RIGHT, tenth_of_a_degree))),
        ("rolled a tenth of a degree", beside([0.0, 0.24, 0.0], about(FRONT, tenth_of_a_degree))),
    ];
    for (what, mounts) in off {
        let baseline = baseline_m(&mounts, 0, 1);
        assert!(
            baseline.as_ref().is_ok_and(|&baseline| (f64::from(baseline) - 0.24).abs() < 1e-5),
            "{what}: {baseline:?}"
        );
    }
}

#[test]
fn a_quaternion_its_negative_and_any_multiple_of_it_are_one_turn() {
    // A rig turned, pitched and rolled, as in the test above. Its right and its down along the
    // world's axes are the middle and last columns of Rz(yaw) Ry(pitch) Rx(roll).
    let attitude = then(then(about(DOWN, 0.7), about(RIGHT, 0.4)), about(FRONT, 0.3));
    let ((sy, cy), (sp, cp), (sr, cr)) = (0.7_f64.sin_cos(), 0.4_f64.sin_cos(), 0.3_f64.sin_cos());
    let right = [cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr];
    let down = [cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr];
    // The right mount half the limit, 8e-3 of the distance, below the row: still side by side,
    // as a turn of any length is only that turn. Taken as nine times as far off, or a quarter,
    // it would be refused, or what is a little off would pass for nothing.
    let low = 0.5 * 8e-3 * 0.24;
    let (left_place, right_place) =
        (right.map(|part| -0.12 * part), std::array::from_fn(|axis| 0.12 * right[axis] + low * down[axis]));
    let times = |by: f64, quaternion: [f64; 4]| quaternion.map(|part| by * part);
    // The right mount's attitude written as its negative; then both written three times as long,
    // and half as long. Each is the same turn, and the two mounts face the same way.
    for (what, left, turned) in [
        ("negative", attitude, times(-1.0, attitude)),
        ("three times as long", times(3.0, attitude), times(3.0, attitude)),
        ("half as long", times(0.5, attitude), times(-0.5, attitude)),
    ] {
        let mounts = Mounts::new(&[at(left_place, left), at(right_place, turned)]);
        let baseline = baseline_m(&mounts, 0, 1);
        assert!(
            baseline.as_ref().is_ok_and(|&baseline| (f64::from(baseline) - 0.24).abs() < 1e-5),
            "{what}: {baseline:?}"
        );
    }
}

#[test]
fn a_rig_far_from_the_origin_has_its_mounts_side_by_side_as_far_as_its_numbers_can_tell() {
    // As triq-simulator-bevy's rig places them: in f32, by its pose's own `offset` along its
    // right. An f32 at 80 km takes steps of 8 mm, so mounts there are up to a centimetre off the
    // row, and off their spacing, by what their numbers cannot say.
    for out in [1e4_f32, 1e5] {
        let step = f64::from(f32::EPSILON) * f64::from(out);
        for heading in 0..16 {
            for pitch in [0.0_f32, 0.4] {
                let yaw = heading as f32 * std::f32::consts::TAU / 16.0;
                let ((sin_yaw, cos_yaw), (sin_pitch, cos_pitch)) = ((yaw / 2.0).sin_cos(), (pitch / 2.0).sin_cos());
                let rotation = [-sin_yaw * sin_pitch, cos_yaw * sin_pitch, sin_yaw * cos_pitch, cos_yaw * cos_pitch];
                // As far out as `out`, to the north-west.
                let pose = Pose { translation: [0.6 * out, -0.8 * out, -1.5], rotation };
                for spacing in [0.1_f32, 0.24, 0.5] {
                    let mount = |along: f32| {
                        let at = pose.offset([0.0, along, 0.0]);
                        Motion {
                            position: at.translation.map(f64::from),
                            attitude: at.rotation.map(f64::from),
                            ..Motion::ORIGIN
                        }
                    };
                    let mounts = Mounts::new(&[mount(-spacing / 2.0), mount(spacing / 2.0)]);
                    let baseline = baseline_m(&mounts, 0, 1);
                    // Each place is within half a step of the true one along each axis: so the
                    // distance is within two steps of the spacing.
                    let near = |baseline: &f32| (f64::from(*baseline) - f64::from(spacing)).abs() <= 2.0 * step;
                    assert!(
                        baseline.as_ref().is_ok_and(near),
                        "{out} m out, heading {heading}, pitched {pitch}, {spacing} m apart: {baseline:?}"
                    );
                }
            }
        }
    }
    // What is grossly not side by side is refused there too: one mount 10 cm below the other.
    let far = |down: f64| Motion { position: [6e4, -8e4, down], ..Motion::ORIGIN };
    let mut below = Mounts::new(&[far(-1.5), far(-1.4)]);
    below.mount[1].position[1] += 0.24;
    assert!(not_side_by_side(baseline_m(&below, 0, 1)).contains("mount 1 is not beside mount 0"));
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
