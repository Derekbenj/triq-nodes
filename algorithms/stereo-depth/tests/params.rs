//! A depth node's settings.
use serde_json::json;
use triq_algorithm_stereo_depth::synthetic::Rig;
use triq_algorithm_stereo_depth::{MatchParams, StereoParams};

#[test]
fn the_defaults_fit_the_cameras_of_the_spoofed_rig() {
    // Two cameras 24 cm apart that see 60 degrees from top to bottom: what the rig that the
    // tests render with has, and what triq-simulator-bevy's rig and cameras have as they come.
    let (params, rig) = (StereoParams::default(), Rig::bevy(320, 240));
    assert_eq!((params.fov_degrees, params.baseline_m), (60.0, 0.24));
    assert_eq!((params.fov_degrees, params.baseline_m), (rig.fov_degrees, rig.baseline_m));
    assert_eq!(params.matching.check(), Ok(()));
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let params: StereoParams = serde_json::from_value(json!({ "disparities": 128, "paths": 4 })).unwrap();
    assert_eq!((params.matching.disparities, params.matching.paths), (128, 4));
    assert_eq!(params.baseline_m, 0.24);
    assert_eq!(params.matching.p2, MatchParams::default().p2);
}

#[test]
fn impossible_settings_are_refused_with_a_reason() {
    let fine = MatchParams::default();
    let bad = [
        MatchParams { disparities: 30, ..fine },
        MatchParams { disparities: 0, ..fine },
        MatchParams { disparities: 260, ..fine },
        MatchParams { paths: 6, ..fine },
        MatchParams { p1: 50, p2: 10, ..fine },
        MatchParams { p2: 5000, ..fine },
        MatchParams { uniqueness: 100, ..fine },
        MatchParams { ad_cap: 200, ..fine },
    ];
    for params in bad {
        let reason = params.check().expect_err(&format!("{params:?} should be refused"));
        assert!(!reason.is_empty());
    }
}
