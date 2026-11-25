//! The depth node in a runtime. The test plays both cameras and listens for depth; the matcher is a
//! fake that says every pixel is ten pixels apart, so only what is around the matching is tested.
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_stereo_depth::grey::Grey;
use triq_algorithm_stereo_depth::{INVALID, MatchParams, Matched, Matcher, SUBPIXEL, Stereo, StereoParams, focal_px};
use triq_message_types::{Depth, Frame};

/// Every pixel ten pixels apart, except the top left one, which it cannot tell.
#[derive(Default)]
struct TenPixels;

impl Matcher for TenPixels {
    fn disparities(&mut self, left: &Grey, _: &Grey, _: &MatchParams) -> Matched {
        let mut disparity = vec![10 * SUBPIXEL; left.width * left.height];
        disparity[0] = INVALID;
        Ok(disparity)
    }
}

/// The same, but it takes 40 ms, longer than the cameras take between pictures.
#[derive(Default)]
struct Slow;

impl Matcher for Slow {
    fn disparities(&mut self, left: &Grey, right: &Grey, params: &MatchParams) -> Matched {
        std::thread::sleep(Duration::from_millis(40));
        TenPixels.disparities(left, right, params)
    }
}

#[derive(Ports)]
struct Cameras {
    left: Output<[u8], Frame>,
    right: Output<[u8], Frame>,
}

#[derive(Ports)]
struct Listener {
    depth: Input<[f32], Depth>,
}

/// Speckled, so that no part of it is a flat region for the clean-ups to drop.
fn picture(width: u32, height: u32) -> Vec<u8> {
    (0..width * height)
        .flat_map(|i| [(i.wrapping_mul(2_654_435_761) >> 24) as u8; 3].into_iter().chain([255]))
        .collect()
}

fn send(camera: &Output<[u8], Frame>, width: u32, height: u32, number: u64) -> triq::Result {
    camera.send_slice_with(&picture(width, height), Frame { width, height, number })?;
    Ok(())
}

/// A runtime with a depth node wired between the two pretend cameras and a listener.
fn wired<M: Matcher + Default>(name: &str, params: StereoParams) -> triq::Result<(Runtime, Cameras, Listener)> {
    let rt = Runtime::builder(&format!("{name}{}", std::process::id())).start()?;
    rt.spawn::<Stereo<M>>("stereo", Placement::Dedicated, params)?;
    let (cameras, listener): (Cameras, Listener) = (rt.attach("cameras")?, rt.attach("listener")?);
    rt.connect("cameras/left", "stereo/left")?;
    rt.connect("cameras/right", "stereo/right")?;
    rt.connect("stereo/depth", "listener/depth")?;
    Ok((rt, cameras, listener))
}

/// The next depth map, if one comes within `patience`.
fn next(listener: &Listener, patience: Duration) -> triq::Result<Option<(Depth, Vec<f32>)>> {
    let deadline = Instant::now() + patience;
    while Instant::now() < deadline {
        if let Some(sample) = listener.depth.recv()? {
            return Ok(Some((*sample.header(), sample.to_vec())));
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    Ok(None)
}

fn last_error(rt: &Runtime) -> String {
    let node = rt.inventory().nodes.into_iter().find(|node| node.name == "stereo").expect("the node");
    node.last_error.unwrap_or_default()
}

const SECOND: Duration = Duration::from_secs(1);

#[test]
fn a_pair_sent_together_becomes_a_depth_map_in_metres() -> triq::Result {
    let (_rt, cameras, listener) = wired::<TenPixels>("depth-pair", StereoParams::default())?;
    send(&cameras.left, 32, 24, 7)?;
    send(&cameras.right, 32, 24, 9)?;
    let (depth, metres) = next(&listener, SECOND)?.expect("a depth map");
    assert_eq!((depth.width, depth.height, depth.number, depth.left, depth.right), (32, 24, 1, 7, 9));
    assert!(depth.skew_us < 4000, "sent {} us apart", depth.skew_us);
    assert_eq!((depth.focal_px, depth.baseline_m), (focal_px(24, 60.0), 0.24));
    assert_eq!(metres.len(), 32 * 24);
    assert!((metres[1] - depth.focal_px * 0.24 / 10.0).abs() < 1e-5, "ten pixels apart is {} m", metres[1]);
    assert!(metres[0].is_nan(), "what the matcher could not tell");
    assert_eq!(depth.known_permille, 998);
    Ok(())
}

#[test]
fn the_node_is_offered_by_kind_with_a_cameras_message_on_its_inputs() -> triq::Result {
    let rt = Runtime::builder(&format!("depth-kind{}", std::process::id())).start()?;
    rt.register::<Stereo<TenPixels>>("stereo_depth")?;
    let inventory = rt.inventory();
    let factory = inventory.factories.iter().find(|factory| factory.kind == "stereo_depth").expect("offered");
    let ports: Vec<(String, String)> =
        factory.ports.iter().map(|port| (port.name.clone(), port.message.to_string())).collect();
    let wanted =
        [("left", "u8[] + Frame"), ("right", "u8[] + Frame"), ("mounts", "Mounts"), ("depth", "f32[] + Depth")];
    assert_eq!(ports, wanted.map(|(name, message)| (name.to_owned(), message.to_owned())));
    Ok(())
}

#[test]
fn pictures_sent_a_frame_apart_make_no_map_and_the_node_says_why() -> triq::Result {
    let (rt, cameras, listener) = wired::<TenPixels>("depth-apart", StereoParams::default())?;
    let start = Instant::now();
    let mut number = 0;
    while start.elapsed() < Duration::from_millis(1400) {
        number += 1;
        send(&cameras.left, 32, 24, number)?;
        std::thread::sleep(Duration::from_millis(17));
        send(&cameras.right, 32, 24, number)?;
        std::thread::sleep(Duration::from_millis(17));
    }
    assert!(next(&listener, Duration::from_millis(50))?.is_none(), "no map from pictures that do not pair");
    let error = last_error(&rt);
    assert!(error.contains("apart") && error.contains("ms"), "{error:?}");
    Ok(())
}

#[test]
fn a_picture_that_is_not_its_stated_size_is_refused_and_named() -> triq::Result {
    let (rt, cameras, listener) = wired::<TenPixels>("depth-size", StereoParams::default())?;
    cameras.left.send_slice_with(&[0; 12], Frame { width: 4, height: 4, number: 3 })?;
    std::thread::sleep(Duration::from_millis(100));
    assert!(last_error(&rt).contains("12 bytes is not 4 x 4"), "{:?}", last_error(&rt));
    // Two cameras of different sizes make no pair worth matching.
    send(&cameras.left, 32, 24, 4)?;
    send(&cameras.right, 16, 12, 4)?;
    std::thread::sleep(Duration::from_millis(100));
    assert!(last_error(&rt).contains("same size"), "{:?}", last_error(&rt));
    assert!(next(&listener, Duration::from_millis(50))?.is_none());
    Ok(())
}

#[test]
fn settings_change_while_it_runs_and_impossible_ones_are_refused() -> triq::Result {
    let (rt, cameras, listener) = wired::<TenPixels>("depth-set", StereoParams::default())?;
    rt.set_params("stereo", json!({ "baseline_m": 0.48 }))?;
    assert!(rt.set_params("stereo", json!({ "paths": 5 })).is_err());
    send(&cameras.left, 32, 24, 1)?;
    send(&cameras.right, 32, 24, 1)?;
    let (depth, metres) = next(&listener, SECOND)?.expect("a depth map");
    assert_eq!(depth.baseline_m, 0.48);
    assert!((metres[1] - depth.focal_px * 0.48 / 10.0).abs() < 1e-5);
    // Impossible settings are refused when the node is made, too.
    let impossible =
        StereoParams { matching: MatchParams { disparities: 7, ..Default::default() }, ..Default::default() };
    assert!(rt.spawn::<Stereo<TenPixels>>("other", Placement::Dedicated, impossible).is_err());
    Ok(())
}

#[test]
fn a_matcher_slower_than_the_cameras_works_on_the_newest_pair_and_counts_what_it_skips() -> triq::Result {
    let (_rt, cameras, listener) = wired::<Slow>("depth-slow", StereoParams::default())?;
    // A pair every 10 ms for half a second, against 40 ms a map.
    let started = Instant::now();
    let mut maps = Vec::new();
    for number in 1..=50 {
        send(&cameras.left, 32, 24, number)?;
        send(&cameras.right, 32, 24, number)?;
        std::thread::sleep(Duration::from_millis(10));
        while let Some(sample) = listener.depth.recv()? {
            maps.push((*sample.header(), number));
        }
    }
    while let Some((depth, _)) = next(&listener, Duration::from_millis(150))? {
        maps.push((depth, 50));
    }
    // No more maps than there was time for, however long a busy machine made the half second.
    let took = started.elapsed();
    let most = (took.as_millis() / 40) as usize + 1;
    assert!((8..=most).contains(&maps.len()), "{} maps in {took:?} at 40 ms each", maps.len());
    // Each map is of a pair newer than the last, and none lags far behind the cameras.
    assert!(maps.windows(2).all(|two| two[1].0.left > two[0].0.left));
    assert!(maps.iter().all(|(depth, sent)| sent - depth.left <= 8), "a map lagged: {maps:?}");
    assert!(maps.iter().any(|(depth, _)| depth.dropped > 0), "skipped pictures are counted");
    Ok(())
}
