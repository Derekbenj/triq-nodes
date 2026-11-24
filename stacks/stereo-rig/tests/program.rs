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
//!
//! Each check is of what the matcher should say of the face from the pictures themselves. Bevy
//! draws without smoothing: a pixel is the face's when the face covers its middle, so the face's
//! edges in each picture are at whole pixels, worked out here, and the two pictures show each
//! edge a whole number of pixels apart. The face is nearly one colour, so its edges are what the
//! matching goes by; it places its answer between whole pixels by a parabola through the costs
//! of the best whole disparity and its two neighbours, which moves it at most half a pixel. So
//! the face's disparity must be that of its edges, give or take half a pixel.
//!
//! Half a pixel is worth little where the disparity is large. So the cameras of the rig flown are
//! made 640 x 480 and half a metre apart before anything is measured, and the face is measured
//! where it is 33 pixels or more apart: none of the checks allows more than 5% of its distance.
use serde_json::{Value, json};
use std::io::{BufRead, BufReader};
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{self, Receiver};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq::{NodeInfo, Remote};
use triq_algorithm_stereo_depth::KIND;
use triq_message_types::{Depth, Frame, Pose, XboxState};
use triq_simulator_bevy::{CAMERA, RIG};
use triq_stack_stereo_rig::{FIRST, STEREO_RIG};

/// The blue block's face toward the rig: how far north it is, its west and east edges, and its
/// top and its bottom. Metres north, east and down.
const FACE_NORTH: f64 = 0.3;
const FACE_EAST: [f64; 2] = [-0.5, 0.5];
const FACE_DOWN: [f64; 2] = [-1.0, 0.0];

/// Where a rig starts, north and down. Its cameras are as high, and as far north.
const START_NORTH: f64 = -6.0;
const HEIGHT_DOWN: f64 = -1.5;

/// The cameras of the rig flown, as this test makes them: 640 x 480, seeing sixty degrees from top
/// to bottom, as they come.
const WIDTH: u32 = 640;
const HEIGHT: u32 = 480;

/// The cameras' focal length in pixels: half the picture's height over the tangent of half the
/// field of view, 240 / tan 30°.
fn focal_px() -> f64 {
    f64::from(HEIGHT) / 2.0 / 30f64.to_radians().tan()
}

/// How far the matcher's answer may be from the disparity the pictures show: see the top.
const PARABOLA_PX: f64 = 0.5;

/// The most a check may allow, as a share of the true distance.
const AT_MOST: f64 = 0.05;

/// Where the face is across a picture, in pixels from its left edge, for a camera `east` metres
/// east, `distance` metres south of the face: its west and its east edge.
fn edges(east: f64, distance: f64) -> [f64; 2] {
    FACE_EAST.map(|edge| f64::from(WIDTH) / 2.0 + focal_px() * (edge - east) / distance)
}

/// The disparities the two pictures show the face's west and east edges at, for a left camera
/// `east` metres east and `distance` from the face, and a right one `baseline` east of it. The
/// face's first pixel is the first whose middle is east of its west edge, and its last the last
/// whose middle is west of its east edge.
fn drawn(east: f64, distance: f64, baseline: f64) -> [f64; 2] {
    let first = |east: f64| (edges(east, distance)[0] - 0.5).ceil();
    let last = |east: f64| (edges(east, distance)[1] - 0.5).floor();
    [first(east) - first(east + baseline), last(east) - last(east + baseline)]
}

/// The depth of the face in a map from a left camera at `north` and `east`, a metre and a half up:
/// the middle of what is known of it, away from its edges. Bevy lights the face with a sheen that
/// each camera sees a little differently, and much of the face's middle is left unknown: at least
/// a quarter of it must be known, so that the middle of what is known is the face's.
fn face_depth(map: &[f32], north: f64, east: f64) -> f64 {
    let distance = FACE_NORTH - north;
    let [west_edge, east_edge] = edges(east, distance);
    let down = |down_of: f64| f64::from(HEIGHT) / 2.0 + focal_px() * (down_of - HEIGHT_DOWN) / distance;
    // Further in than census reaches across an edge: four pixels across and three down.
    let columns = (west_edge + 5.0) as usize..(east_edge - 5.0) as usize;
    let rows = (down(FACE_DOWN[0]) + 4.0) as usize..(down(FACE_DOWN[1]) - 4.0) as usize;
    let pixels = columns.len() * rows.len();
    let mut known: Vec<f32> = rows
        .flat_map(|row| columns.clone().map(move |column| map[row * WIDTH as usize + column]))
        .filter(|metres| metres.is_finite())
        .collect();
    assert!(known.len() * 4 >= pixels, "{} of the face's {pixels} pixels have a depth", known.len());
    known.sort_by(f32::total_cmp);
    f64::from(known[known.len() / 2])
}

/// Whether the face's depth in `map`, from a left camera at `north` and `east` on a rig whose
/// cameras are `baseline` apart, is what the pictures show, give or take half a pixel; and what it
/// was, and was to be.
fn sees_the_face_as_drawn(map: &[f32], north: f64, east: f64, baseline: f64) -> (bool, String) {
    let (distance, focal_baseline) = (FACE_NORTH - north, focal_px() * baseline);
    let [west, east_edge] = drawn(east, distance, baseline);
    let (least, most) = (west.min(east_edge) - PARABOLA_PX, west.max(east_edge) + PARABOLA_PX);
    let (nearest, farthest) = (focal_baseline / most, focal_baseline / least);
    // What the check allows, as shares of the true distance: the pictures may show the face a
    // little nearer or further than it is, and then both lie on one side of it.
    let (low, high) = ((nearest / distance - 1.0) * 100.0, (farthest / distance - 1.0) * 100.0);
    let allows = format!("{low:+.1}% to {high:+.1}% of its distance");
    assert!(
        low >= -AT_MOST * 100.0 && high <= AT_MOST * 100.0,
        "a check of the face {distance:.3} m away would allow {allows}"
    );
    let depth = face_depth(map, north, east);
    let disparity = focal_baseline / depth;
    let said = format!(
        "the face {distance:.3} m away, drawn {west} and {east_edge} pixels apart at its edges, is seen {disparity:.2} \
         pixels apart, at {depth:.3} m, which is to be within {nearest:.3} to {farthest:.3} m: {allows}"
    );
    println!("{baseline} m apart: {said}");
    ((least..=most).contains(&disparity), said)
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

/// A camera's pictures, as this test hears them.
#[derive(Ports)]
struct Pictures {
    image: Input<[u8], Frame>,
}

/// The next picture the camera takes after this is asked.
fn next_picture(pictures: &Pictures) -> (Frame, Vec<u8>) {
    while pictures.image.recv().expect("image").is_some() {}
    wait_for("a picture", PATIENCE, || pictures.image.recv().expect("image").map(|p| (*p.header(), p.to_vec())))
}

/// The number of a picture `WIDTH` across that the camera takes standing still: the later of two
/// in a row that are the same. A renderer hands pictures back a frame or more after it drew them,
/// so pictures of a camera that has stopped can still be of it moving.
fn standing(pictures: &Pictures) -> u64 {
    let mut last = None;
    wait_for("the camera to stand still", PATIENCE, || {
        let (frame, picture) = next_picture(pictures);
        if frame.width != WIDTH {
            return None;
        }
        let same = last.as_ref() == Some(&picture);
        last = Some(picture);
        same.then_some(frame.number)
    })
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

/// The depth a stereo rig sends of pictures its left camera numbered `since` or later, once they
/// stand still: two such maps of the scene in a row that are the same.
fn still(watched: &Watched, since: u64) -> (Depth, Vec<f32>) {
    let deadline = Instant::now() + PATIENCE;
    let (mut last, mut maps): (Option<(Depth, Vec<f32>)>, usize) = (None, 0);
    loop {
        // Before the renderer is ready a camera sees nothing, and nothing has a depth.
        let sample = watched.depth.recv().expect("depth");
        if let Some(sample) =
            sample.filter(|sample| sample.header().left >= since && sample.header().known_permille >= 100)
        {
            let (depth, map) = (*sample.header(), sample.to_vec());
            maps += 1;
            let same =
                |(_, earlier): &(Depth, Vec<f32>)| earlier.iter().zip(&map).all(|(a, b)| a.to_bits() == b.to_bits());
            if last.as_ref().is_some_and(same) {
                return (depth, map);
            }
            last = Some((depth, map));
        }
        let header = last.as_ref().map(|(depth, _)| depth);
        assert!(Instant::now() < deadline, "the depth did not stand still: {maps} maps, the last {header:?}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Where a rig stands once it has stopped: the same pose thirty times in a row, a quarter of a
/// second of its steps.
fn stopped(watched: &Watched) -> Pose {
    let (mut last, mut same) = (None, 0);
    wait_for("the rig to stop", PATIENCE, || {
        while let Some(pose) = watched.pose.recv().expect("pose") {
            same = if last == Some(*pose) { same + 1 } else { 0 };
            last = Some(*pose);
        }
        last.filter(|_| same >= 30)
    })
}

/// A node as it is wired: its name, its kind, and each of its inputs with the outputs it hears.
type Wired = (String, String, Vec<(String, Vec<String>)>);

/// The nodes of `group` in the program, as they are wired.
fn wiring(remote: &Remote, group: &str) -> triq::Result<Vec<Wired>> {
    let nodes: Vec<NodeInfo> = remote.inventory()?.nodes.into_iter().filter(|node| node.group == group).collect();
    let inputs = |node: &NodeInfo| {
        let heard = |sources: &[triq::SourceInfo]| sources.iter().map(|source| source.output.clone()).collect();
        node.inputs.iter().map(|input| (input.port.name.clone(), heard(&input.sources))).collect()
    };
    Ok(nodes.iter().map(|node| (node.name.clone(), node.kind.clone(), inputs(node))).collect())
}

/// Give `node` its settings with `changes` made to them and the rest as they are: triq gives a
/// node its settings whole.
fn change(remote: &Remote, node: &str, changes: Value) -> triq::Result {
    let nodes = remote.inventory()?.nodes;
    let mut settings = nodes.into_iter().find(|info| info.name == node).expect("the node").params;
    for (name, value) in changes.as_object().expect("settings by name") {
        settings[name] = value.clone();
    }
    remote.set_params(node, settings)
}

/// Close enough for a baseline worked out in `f32`, as the rig places its mounts.
fn about(baseline: f32, metres: f64) -> bool {
    (f64::from(baseline) - metres).abs() < 1e-5
}

#[test]
fn a_stereo_rig_flown_forward_sees_the_block_ahead_where_it_is_and_follows_its_own_spacing() -> triq::Result {
    let name = format!("stereo{}", std::process::id());
    let mut program = Program::start(&name)?;
    // As it starts, it says the one wire a person makes: a controller's state to its rig.
    let wire = program.says("triq connect");
    let controller = format!("{name}/{FIRST}.rig/controller");
    assert_eq!(wire.trim(), format!("triq connect xbox/pad1/state {controller}"));
    let remote = wait_for("the program", STARTING, || {
        let remote = Remote::open(&name).ok()?;
        remote.inventory().ok()?.nodes.iter().any(|node| node.name == format!("{FIRST}.depth")).then_some(remote)
    });
    let kinds: Vec<String> = remote.inventory()?.factories.into_iter().map(|factory| factory.kind).collect();
    assert_eq!(kinds, [CAMERA, RIG, KIND, STEREO_RIG]);

    // It made one stereo rig as it started, by its kind; anyone may make another.
    remote.spawn(STEREO_RIG, "rig2", Placement::Dedicated, json!(null))?;
    for group in [FIRST, "rig2"] {
        // A rig, two cameras on its mounts, and a depth node that hears them and the same mounts.
        let from = |node: &str, port: &str| vec![format!("{name}/{group}.{node}/{port}")];
        let ports =
            |list: &[(&str, Vec<String>)]| list.iter().map(|(port, heard)| (port.to_string(), heard.clone())).collect();
        let wanted: Vec<Wired> = vec![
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
            (format!("{group}.rig"), RIG.into(), ports(&[("controller", Vec::new())])),
            (format!("{group}.right"), CAMERA.into(), ports(&[("mounts", from("rig", "mounts"))])),
        ];
        assert_eq!(wiring(&remote, group)?, wanted, "{group}");
    }

    // This test is the controller, on the one wire the program said to make, and hears both rigs,
    // and the pictures of the left camera of the one it flies.
    let here = Runtime::new(&format!("pilot{}", std::process::id()))?;
    let pad: Pad = here.attach("pad")?;
    let (flown, other): (Watched, Watched) = (here.attach("flown")?, here.attach("other")?);
    let left: Pictures = here.attach("left")?;
    triq::connect(&format!("{}/pad/controller", here.name()), &controller)?;
    for (watched, group) in [("flown", FIRST), ("other", "rig2")] {
        triq::connect(&format!("{name}/{group}.rig/pose"), &format!("{}/{watched}/pose", here.name()))?;
        triq::connect(&format!("{name}/{group}.depth/depth"), &format!("{}/{watched}/depth", here.name()))?;
    }
    triq::connect(&format!("{name}/{FIRST}.left/image"), &format!("{}/left/image", here.name()))?;

    // As the group comes, its depth says the cameras are its rig's 0.24 m apart.
    let start = wait_for("the rig's first pose", PATIENCE, || latest_pose(&flown));
    assert_eq!(start.translation, [START_NORTH as f32, 0.0, HEIGHT_DOWN as f32]);
    let (depth, _) = still(&flown, 0);
    assert!(about(depth.baseline_m, 0.24), "{depth:?}");
    let other_start = wait_for("the other rig's first pose", PATIENCE, || latest_pose(&other));

    // The cameras of the rig flown made larger, and its mounts half a metre apart, before the
    // face is measured. At rest where it starts, the face is 6.3 m ahead, and the left camera is
    // half the spacing, 0.25 m, west of the middle of the rig.
    change(&remote, &format!("{FIRST}.rig"), json!({ "spacing": 0.5 }))?;
    for camera in ["left", "right"] {
        change(&remote, &format!("{FIRST}.{camera}"), json!({ "width": WIDTH, "height": HEIGHT }))?;
    }
    let (depth, at_rest) = still(&flown, standing(&left));
    assert!(about(depth.baseline_m, 0.5) && (depth.width, depth.height) == (WIDTH, HEIGHT), "{depth:?}");
    let (seen, said) = sees_the_face_as_drawn(&at_rest, START_NORTH, -0.25, 0.5);
    assert!(seen, "at the start, {said}");

    // The stick held forward until the rig is two metres on, and let go. It goes four metres a
    // second, and runs on for as long as letting go takes to reach it. The depth looked at is of
    // pictures taken once it has stopped.
    let forward = XboxState { connected: true, left_y: i16::MIN, ..Default::default() };
    wait_for("the rig to go two metres forward", PATIENCE, || {
        pad.controller.send(forward).expect("send");
        latest_pose(&flown).filter(|pose| f64::from(pose.translation[0]) >= START_NORTH + 2.0)
    });
    pad.controller.send(XboxState { connected: true, ..Default::default() })?;
    let moved = stopped(&flown);
    let (_, after) = still(&flown, standing(&left));
    // It went straight ahead, north.
    assert_eq!((moved.translation[1], moved.translation[2]), (0.0, HEIGHT_DOWN as f32), "{moved:?}");
    let (north, went) = (f64::from(moved.translation[0]), f64::from(moved.translation[0]) - START_NORTH);
    // Nearer than 3.3 m, the face is more than 63 pixels apart, past the disparities searched.
    // At 3.5 m it is 59.
    assert!(FACE_NORTH - north > 3.5, "the rig ran on {went:.3} m, too near the face to measure");
    let (seen, said) = sees_the_face_as_drawn(&after, north, -0.25, 0.5);
    assert!(seen, "{went:.3} m on, {said}");

    // One setting moves the cameras nearer together, and nothing else is touched: the depth says
    // the new baseline, and the face is still where it is. The left camera is now 0.2 m west. The
    // depth node hears the new mounts before the pictures taken with them, and matches the pairs
    // in flight with the new baseline too: so the depth looked at is of pictures the left camera
    // took once it had moved, which are the first to differ from those it took before.
    let (_, unmoved) = next_picture(&left);
    change(&remote, &format!("{FIRST}.rig"), json!({ "spacing": 0.4 }))?;
    let moved_together = wait_for("the left camera to move", PATIENCE, || {
        Some(next_picture(&left)).filter(|(_, picture)| *picture != unmoved).map(|(frame, _)| frame.number)
    });
    let (depth, nearer) = still(&flown, moved_together);
    assert!(about(depth.baseline_m, 0.4), "{depth:?}");
    let (seen, said) = sees_the_face_as_drawn(&nearer, north, -0.2, 0.4);
    assert!(seen, "{depth:?}: 0.4 m apart, {said}");
    assert_eq!(latest_pose(&flown).expect("the rig's pose"), moved, "a new spacing leaves the rig where it is");

    // The other stereo rig heard none of it: its rig is where it started, and its depth says its
    // cameras are its own rig's 0.24 m apart, as they were.
    assert_eq!(latest_pose(&other).expect("the other rig's pose"), other_start);
    let (depth, _) = still(&other, 0);
    assert!(about(depth.baseline_m, 0.24), "{depth:?}");

    // Asked to shut down, the program ends by itself.
    remote.shutdown()?;
    let ended = wait_for("the program to end", PATIENCE, || program.child.try_wait().expect("wait"));
    assert!(ended.success());
    Ok(())
}
