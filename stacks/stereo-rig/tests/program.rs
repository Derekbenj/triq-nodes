//! The program as a person runs it, without a window: its stereo rig flown by a pretend controller
//! in this test, and the depth it sends looked at here.
//!
//! The program renders, so this needs a GPU, as triq-simulator-bevy's own `tests/pipeline.rs`
//! does: without one, it fails waiting for the program's depth.
//!
//! What the depth is checked against is the blue block of the scene. `build_world` puts its middle
//! at Bevy's (0, 0.5, -0.8), a metre each way: so its face toward a rig that faces north is a flat
//! square metre, square to the rig's view, 0.3 m north of the middle of the scene, from half a
//! metre west to half a metre east, and from the ground to a metre up. A rig starts six metres
//! south of the middle, a metre and a half up, facing north: 6.3 m from the face. The depth of the
//! face along a camera's view is how far north of the camera it is.
use serde_json::json;
use std::io::{BufRead, BufReader};
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{self, Receiver};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq::{NodeInfo, Remote};
use triq_algorithm_stereo_depth::KIND;
use triq_message_types::{Depth, Pose, XboxState};
use triq_simulator_bevy::{CAMERA, RIG};
use triq_stack_stereo_rig::STEREO_RIG;

/// The blue block's face toward the rig: how far north it is, its west and east edges, and its
/// top and its bottom. Metres north, east and down.
const FACE_NORTH: f64 = 0.3;
const FACE_EAST: [f64; 2] = [-0.5, 0.5];
const FACE_DOWN: [f64; 2] = [-1.0, 0.0];

/// Where a rig starts, north and down. Its cameras are as high, and as far north.
const START_NORTH: f64 = -6.0;
const HEIGHT_DOWN: f64 = -1.5;

/// A stereo rig's cameras as they come: 320 x 240, seeing sixty degrees from top to bottom.
const WIDTH: usize = 320;
const HEIGHT: usize = 240;

/// The cameras' focal length in pixels: half the picture's height over the tangent of half the
/// field of view, 120 / tan 30°.
fn focal_px() -> f64 {
    HEIGHT as f64 / 2.0 / 30f64.to_radians().tan()
}

/// How far the depth node's answer for the face may be from its true disparity, in pixels.
///
/// Bevy draws without smoothing: a pixel is the face's when the face covers its middle. So each
/// picture has the face's edges at whole pixels, up to half a pixel from where they truly are, and
/// the two pictures show them a whole number of pixels apart: less than a pixel from the true
/// disparity. The face is one colour, so its edges are all the matching has to go by. On top of
/// that comes the matcher's own error, a quarter of a pixel: what its own tests hold its mean
/// error to on a textured wall (`scenes.rs` in triq-algorithm-stereo-depth).
const OFF_PX: f64 = 1.25;

/// The depths of a disparity `OFF_PX` more and less than that of something `distance` metres
/// away, to cameras `baseline` metres apart: the least and the most its depth may be measured as.
fn bounds(distance: f64, baseline: f64) -> (f64, f64) {
    let focal_baseline = focal_px() * baseline;
    let disparity = focal_baseline / distance;
    (focal_baseline / (disparity + OFF_PX), focal_baseline / (disparity - OFF_PX))
}

/// The depth of the face in a map from a left camera at `north` and `east`, a metre and a half up:
/// the middle of what is known of it, away from its edges.
fn face_depth(map: &[f32], north: f64, east: f64) -> f64 {
    let (f, distance) = (focal_px(), FACE_NORTH - north);
    // Where the face is in the picture: across from its left edge, and down from its top.
    let across = |east_of: f64| WIDTH as f64 / 2.0 + f * (east_of - east) / distance;
    let down = |down_of: f64| HEIGHT as f64 / 2.0 + f * (down_of - HEIGHT_DOWN) / distance;
    // Further in than census reaches across an edge: four pixels across and three down.
    let columns = (across(FACE_EAST[0]) + 5.0) as usize..(across(FACE_EAST[1]) - 5.0) as usize;
    let rows = (down(FACE_DOWN[0]) + 4.0) as usize..(down(FACE_DOWN[1]) - 4.0) as usize;
    let pixels = columns.len() * rows.len();
    let mut known: Vec<f32> = rows
        .flat_map(|row| columns.clone().map(move |column| map[row * WIDTH + column]))
        .filter(|metres| metres.is_finite())
        .collect();
    assert!(known.len() * 2 > pixels, "{} of the face's {pixels} pixels have a depth", known.len());
    known.sort_by(f32::total_cmp);
    f64::from(known[known.len() / 2])
}

/// Whether the face's depth in `map`, from a left camera at `north` and `east` on a rig whose
/// cameras are `baseline` apart, is its true distance within the bounds.
fn sees_the_face_where_it_is(map: &[f32], north: f64, east: f64, baseline: f64) -> (bool, String) {
    let (depth, distance) = (face_depth(map, north, east), FACE_NORTH - north);
    let (least, most) = bounds(distance, baseline);
    let said =
        format!("the face {distance:.3} m away is seen at {depth:.3} m, which is to be within {least:.3} to {most:.3}");
    ((least..=most).contains(&depth), said)
}

/// What this test stands in for: a controller.
#[derive(Ports)]
struct Pad {
    controller: Output<XboxState>,
}

/// What this test hears of a stereo rig: where its rig is, and the depth it sends.
#[derive(Ports)]
struct Watched {
    pose: Input<Pose>,
    depth: Input<[f32], Depth>,
}

/// The program, without a window, on a runtime of its own: killed when the test ends, however it
/// ends. What it prints comes here line by line.
struct Program {
    child: Child,
    said: Receiver<String>,
}

impl Program {
    fn start(name: &str) -> triq::Result<Self> {
        let mut child = Command::new(env!("CARGO_BIN_EXE_triq-stack-stereo-rig"))
            .args([name, "--headless"])
            .stdout(Stdio::piped())
            .spawn()?;
        let printed = child.stdout.take().ok_or_else(|| triq::Error::Other("no output to read".into()))?;
        let (tell, said) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(printed).lines().map_while(|line| line.ok()) {
                let _ = tell.send(line);
            }
        });
        Ok(Self { child, said })
    }

    /// The first line it prints with `text` in it.
    fn says(&self, text: &str) -> String {
        let deadline = Instant::now() + STARTING;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            match self.said.recv_timeout(left) {
                Ok(line) if line.contains(text) => return line,
                Ok(_) => {}
                Err(_) => panic!("the program did not say {text:?}"),
            }
        }
    }
}

impl Drop for Program {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// How long the program may take to start: its renderer is slow to start on a busy machine.
const STARTING: Duration = Duration::from_secs(60);
/// How long anything else may take.
const PATIENCE: Duration = Duration::from_secs(30);

/// Poll until `found` returns something.
fn wait_for<T>(what: &str, patience: Duration, mut found: impl FnMut() -> Option<T>) -> T {
    let deadline = Instant::now() + patience;
    loop {
        if let Some(value) = found() {
            return value;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn latest_pose(watched: &Watched) -> Option<Pose> {
    watched.pose.latest().expect("pose").map(|pose| *pose)
}

/// The depth a stereo rig sends once its cameras stand still: two maps of the scene in a row that
/// are the same, and how far apart it says the cameras are.
fn still(watched: &Watched) -> (Depth, Vec<f32>) {
    let mut last: Option<Vec<f32>> = None;
    wait_for("the depth to stand still", PATIENCE, || {
        let sample = watched.depth.recv().expect("depth")?;
        let (depth, map) = (*sample.header(), sample.to_vec());
        // Before the renderer is ready a camera sees nothing, and nothing has a depth.
        if depth.known_permille < 100 {
            return None;
        }
        let same = |earlier: &Vec<f32>| earlier.iter().zip(&map).all(|(a, b)| a.to_bits() == b.to_bits());
        if last.as_ref().is_some_and(same) {
            return Some((depth, map));
        }
        last = Some(map);
        None
    })
}

/// The nodes of `group` in the program, and what each of their inputs hears.
fn wiring(remote: &Remote, group: &str) -> triq::Result<Vec<(String, String, Vec<(String, Vec<String>)>)>> {
    let nodes: Vec<NodeInfo> = remote.inventory()?.nodes.into_iter().filter(|node| node.group == group).collect();
    let inputs = |node: &NodeInfo| {
        let heard = |sources: &[triq::SourceInfo]| sources.iter().map(|source| source.output.clone()).collect();
        node.inputs.iter().map(|input| (input.port.name.clone(), heard(&input.sources))).collect()
    };
    Ok(nodes.iter().map(|node| (node.name.clone(), node.kind.clone(), inputs(node))).collect())
}

/// Close enough for a baseline worked out in `f32`, as the rig places its mounts.
fn about(baseline: f32, metres: f64) -> bool {
    (f64::from(baseline) - metres).abs() < 1e-5
}

#[test]
fn a_stereo_rig_flown_forward_sees_the_block_ahead_come_as_near_as_it_went_and_follows_its_own_spacing() -> triq::Result
{
    let name = format!("stereo{}", std::process::id());
    let program = Program::start(&name)?;
    // As it starts, it says the one wire a person makes: a controller's state to its rig.
    let wire = program.says("triq connect");
    let controller = format!("{name}/rig1.rig/controller");
    assert_eq!(wire.trim(), format!("triq connect xbox/pad1/state {controller}"));
    let remote = wait_for("the program", STARTING, || {
        let remote = Remote::open(&name).ok()?;
        remote.inventory().ok()?.nodes.iter().any(|node| node.name == "rig1.depth").then_some(remote)
    });
    let kinds: Vec<String> = remote.inventory()?.factories.into_iter().map(|factory| factory.kind).collect();
    assert_eq!(kinds, [CAMERA, RIG, KIND, STEREO_RIG]);

    // It made one stereo rig as it started, by its kind; anyone may make another.
    remote.spawn(STEREO_RIG, "rig2", Placement::Dedicated, json!(null))?;
    for group in ["rig1", "rig2"] {
        // A rig, two cameras on its mounts, and a depth node that hears them and the same mounts.
        let from = |node: &str, port: &str| vec![format!("{name}/{group}.{node}/{port}")];
        let ports =
            |list: &[(&str, Vec<String>)]| list.iter().map(|(port, heard)| (port.to_string(), heard.clone())).collect();
        let wanted: Vec<(String, String, Vec<(String, Vec<String>)>)> = vec![
            (
                format!("{group}.depth"),
                KIND.into(),
                ports(&[
                    ("left", from("left", "image")),
                    ("right", from("right", "image")),
                    ("mounts", from("rig", "mounts")),
                ]),
            ),
            (format!("{group}.left"), CAMERA.into(), ports(&[("mounts", from("rig", "mounts"))])),
            (format!("{group}.right"), CAMERA.into(), ports(&[("mounts", from("rig", "mounts"))])),
            (format!("{group}.rig"), RIG.into(), ports(&[("controller", Vec::new())])),
        ];
        assert_eq!(wiring(&remote, group)?, wanted, "{group}");
    }

    // This test is the controller, on the one wire the program said to make, and hears both rigs.
    let here = Runtime::new(&format!("pilot{}", std::process::id()))?;
    let pad: Pad = here.attach("pad")?;
    let (flown, other): (Watched, Watched) = (here.attach("flown")?, here.attach("other")?);
    triq::connect(&format!("{}/pad/controller", here.name()), &controller)?;
    for (watched, group) in [("flown", "rig1"), ("other", "rig2")] {
        triq::connect(&format!("{name}/{group}.rig/pose"), &format!("{}/{watched}/pose", here.name()))?;
        triq::connect(&format!("{name}/{group}.depth/depth"), &format!("{}/{watched}/depth", here.name()))?;
    }

    // At rest where it starts, the face is 6.3 m ahead. The left camera is on mount 0, half the
    // spacing of 0.24 m west of the middle of the rig.
    let start = wait_for("the rig's first pose", PATIENCE, || latest_pose(&flown));
    assert_eq!(start.translation, [START_NORTH as f32, 0.0, HEIGHT_DOWN as f32]);
    let (depth, before) = still(&flown);
    assert!(about(depth.baseline_m, 0.24), "{depth:?}");
    let (seen, said) = sees_the_face_where_it_is(&before, START_NORTH, -0.12, 0.24);
    assert!(seen, "at the start, {said}");
    let other_start = wait_for("the other rig's first pose", PATIENCE, || latest_pose(&other));

    // The stick held forward until the rig is three metres on, and let go.
    let forward = XboxState { connected: true, left_y: i16::MIN, ..Default::default() };
    wait_for("the rig to go three metres forward", PATIENCE, || {
        pad.controller.send(forward).expect("send");
        latest_pose(&flown).filter(|pose| f64::from(pose.translation[0]) >= START_NORTH + 3.0)
    });
    pad.controller.send(XboxState { connected: true, ..Default::default() })?;
    let (_, after) = still(&flown);
    let moved = latest_pose(&flown).expect("the rig's pose");
    // It went straight ahead, north, as far as the stick sent it.
    assert_eq!((moved.translation[1], moved.translation[2]), (0.0, HEIGHT_DOWN as f32), "{moved:?}");
    let (north, went) = (f64::from(moved.translation[0]), f64::from(moved.translation[0]) - START_NORTH);
    let (seen, said) = sees_the_face_where_it_is(&after, north, -0.12, 0.24);
    assert!(seen, "{went:.3} m on, {said}");
    // So the face came nearer by as far as the rig went, within the two bounds together.
    let (far, near) = (bounds(FACE_NORTH - START_NORTH, 0.24), bounds(FACE_NORTH - north, 0.24));
    let fell = face_depth(&before, START_NORTH, -0.12) - face_depth(&after, north, -0.12);
    assert!(
        (far.0 - near.1..=far.1 - near.0).contains(&fell),
        "the face came {fell:.3} m nearer, the rig went {went:.3} m"
    );

    // One setting moves the cameras apart, and nothing else is touched: the depth says the new
    // baseline, and the face is still where it is. The left camera is now 0.25 m west.
    remote.set_params("rig1.rig", json!({ "spacing": 0.5 }))?;
    let (depth, apart) = wait_for("the depth to say the new baseline", PATIENCE, || {
        Some(still(&flown)).filter(|(depth, _)| about(depth.baseline_m, 0.5))
    });
    let (seen, said) = sees_the_face_where_it_is(&apart, north, -0.25, 0.5);
    assert!(seen, "{depth:?}: 0.5 m apart, {said}");
    assert_eq!(latest_pose(&flown).expect("the rig's pose"), moved, "a new spacing leaves the rig where it is");

    // The other stereo rig heard none of it: its rig is where it started, its cameras are as far
    // apart as they were, and it sees the face where it was.
    assert_eq!(latest_pose(&other).expect("the other rig's pose"), other_start);
    let (depth, seen_by_other) = still(&other);
    assert!(about(depth.baseline_m, 0.24), "{depth:?}");
    let (seen, said) = sees_the_face_where_it_is(&seen_by_other, START_NORTH, -0.12, 0.24);
    assert!(seen, "the other rig: {said}");

    // Asked to shut down, the program ends by itself.
    remote.shutdown()?;
    let mut program = program;
    let ended = wait_for("the program to end", PATIENCE, || program.child.try_wait().expect("wait"));
    assert!(ended.success());
    Ok(())
}
