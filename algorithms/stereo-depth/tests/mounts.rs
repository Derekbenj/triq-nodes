//! The depth node takes its baseline from the mounts its cameras ride. The test plays both
//! cameras and the body they ride on, and listens for depth; the matcher is a fake that says
//! every pixel is ten pixels apart, so that what is around the matching is all that is tested.
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_stereo_depth::grey::Grey;
use triq_algorithm_stereo_depth::{MatchParams, Matched, Matcher, SUBPIXEL, Stereo, StereoParams};
use triq_message_types::{Depth, Frame, Motion, Mounts};

/// Every pixel ten pixels apart.
#[derive(Default)]
struct TenPixels;

impl Matcher for TenPixels {
    fn disparities(&mut self, left: &Grey, _: &Grey, _: &MatchParams) -> Matched {
        Ok(vec![10 * SUBPIXEL; left.width * left.height])
    }
}

/// Two cameras, and the mounts of what they ride on.
#[derive(Ports)]
struct Rig {
    left: Output<[u8], Frame>,
    right: Output<[u8], Frame>,
    mounts: Output<Mounts>,
}

#[derive(Ports)]
struct Listener {
    depth: Input<[f32], Depth>,
}

/// A body level at the origin, facing north, with two mounts `spacing` apart in a row across
/// it: west to east, as its right is east.
fn row(spacing: f64) -> Mounts {
    let mount = |east: f64| Motion { position: [0.0, east, 0.0], ..Motion::ORIGIN };
    Mounts::new(&[mount(-spacing / 2.0), mount(spacing / 2.0)])
}

/// A runtime with a depth node wired to the pretend rig's cameras, to its mounts if `mounted`,
/// and to a listener.
fn wired(name: &str, params: StereoParams, mounted: bool) -> triq::Result<(Runtime, Rig, Listener)> {
    let rt = Runtime::builder(&format!("{name}{}", std::process::id())).start()?;
    rt.spawn::<Stereo<TenPixels>>("stereo", Placement::Dedicated, params)?;
    let (rig, listener): (Rig, Listener) = (rt.attach("rig")?, rt.attach("listener")?);
    rt.connect("rig/left", "stereo/left")?;
    rt.connect("rig/right", "stereo/right")?;
    if mounted {
        rt.connect("rig/mounts", "stereo/mounts")?;
    }
    rt.connect("stereo/depth", "listener/depth")?;
    Ok((rt, rig, listener))
}

/// Speckled, so that no part of it is a flat region for the clean-ups to drop.
fn picture() -> Vec<u8> {
    (0..32u32 * 24).flat_map(|i| [(i.wrapping_mul(2_654_435_761) >> 24) as u8; 3].into_iter().chain([255])).collect()
}

/// Both cameras send a picture together, numbered `number`.
fn send_pair(rig: &Rig, number: u64) -> triq::Result {
    rig.left.send_slice_with(&picture(), Frame { width: 32, height: 24, number })?;
    rig.right.send_slice_with(&picture(), Frame { width: 32, height: 24, number })?;
    Ok(())
}

/// How long anything here may take, on a machine that is busy with other things.
const PATIENCE: Duration = Duration::from_secs(5);

/// Both cameras send a picture, and the depth map made of them comes back.
fn pair(rig: &Rig, listener: &Listener, number: u64) -> triq::Result<(Depth, Vec<f32>)> {
    send_pair(rig, number)?;
    let deadline = Instant::now() + PATIENCE;
    loop {
        if let Some(sample) = listener.depth.recv()? {
            return Ok((*sample.header(), sample.to_vec()));
        }
        assert!(Instant::now() < deadline, "no depth map of pair {number}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Wait until the node says `problem`.
fn says(rt: &Runtime, problem: &str) -> String {
    let deadline = Instant::now() + PATIENCE;
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "stereo").expect("the node");
        let said = node.last_error.unwrap_or_default();
        if said.contains(problem) {
            return said;
        }
        assert!(Instant::now() < deadline, "the node says {said:?}, not {problem:?}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// The baseline is an `f32` on the wire, as it is in the settings.
fn close(baseline: f32, metres: f64) -> bool {
    (f64::from(baseline) - metres).abs() < 1e-6
}

#[test]
fn the_depth_sent_says_the_baseline_of_the_mounts_it_hears_and_changes_when_they_change() -> triq::Result {
    let params = StereoParams { baseline_m: 0.37, ..Default::default() };
    let (_rt, rig, listener) = wired("depth-mounted", params, true)?;
    // Until it has heard any mounts, it has only its setting to go by.
    let (depth, _) = pair(&rig, &listener, 1)?;
    assert_eq!(depth.baseline_m, 0.37);
    for (number, spacing) in [(2, 0.5), (3, 0.1), (4, 0.24)] {
        rig.mounts.send(row(spacing))?;
        let (depth, metres) = pair(&rig, &listener, number)?;
        assert!(close(depth.baseline_m, spacing), "mounts {spacing} m apart: {depth:?}");
        // Ten pixels apart is f B / 10 metres away.
        let expected = depth.focal_px * depth.baseline_m / 10.0;
        assert!((metres[0] - expected).abs() < 1e-5, "{} m, not {expected} m", metres[0]);
    }
    Ok(())
}

#[test]
fn with_nothing_wired_to_its_mounts_the_baseline_is_its_setting() -> triq::Result {
    let params = StereoParams { baseline_m: 0.37, ..Default::default() };
    let (_rt, rig, listener) = wired("depth-unmounted", params, false)?;
    // Mounts sent where the node is not listening change nothing.
    rig.mounts.send(row(0.5))?;
    let (depth, metres) = pair(&rig, &listener, 1)?;
    assert_eq!(depth.baseline_m, 0.37);
    assert!((metres[0] - depth.focal_px * 0.37 / 10.0).abs() < 1e-5);
    Ok(())
}

#[test]
fn mounts_it_cannot_use_are_said_on_the_node_and_the_last_good_baseline_stands_in() -> triq::Result {
    let params = StereoParams { baseline_m: 0.37, ..Default::default() };
    let (rt, rig, listener) = wired("depth-unusable", params, true)?;
    // Mounts it cannot use before any it can: the setting stands in.
    rig.mounts.send(Mounts::new(&[Motion::ORIGIN]))?;
    let (depth, _) = pair(&rig, &listener, 1)?;
    assert_eq!(depth.baseline_m, 0.37);
    says(&rt, "mount 1 is not there");

    // After good ones, the good ones' baseline stands in for each kind it cannot use.
    rig.mounts.send(row(0.5))?;
    assert!(close(pair(&rig, &listener, 2)?.0.baseline_m, 0.5));
    let mut nan = row(0.24);
    nan.mount[1].position[0] = f64::NAN;
    let unusable = [
        (Mounts::new(&[Motion::ORIGIN]), "mount 1 is not there"),
        (row(0.0), "in one place"),
        (nan, "mount 1 is not a place and a turn"),
    ];
    for (number, (mounts, problem)) in (3..).zip(unusable) {
        rig.mounts.send(mounts)?;
        let (depth, _) = pair(&rig, &listener, number)?;
        assert!(close(depth.baseline_m, 0.5), "{problem}: {depth:?}");
        says(&rt, problem);
    }
    Ok(())
}

#[test]
fn mounts_that_are_not_side_by_side_make_no_map_and_the_node_says_why() -> triq::Result {
    let (rt, rig, listener) = wired("depth-askew", StereoParams::default(), true)?;
    // The right camera's mount is above the left one's: what the two see cannot be matched.
    let above = Mounts::new(&[Motion::ORIGIN, Motion { position: [0.0, 0.0, -0.24], ..Motion::ORIGIN }]);
    rig.mounts.send(above)?;
    send_pair(&rig, 1)?;
    says(&rt, "mount 1 is not beside mount 0");
    // The node says so once it is done with the pair: a map, had it made one, would be here by now.
    assert!(listener.depth.recv()?.is_none(), "a map of cameras that are not side by side");
    // Side by side again, and the maps come back.
    rig.mounts.send(row(0.24))?;
    assert!(close(pair(&rig, &listener, 2)?.0.baseline_m, 0.24));
    Ok(())
}
