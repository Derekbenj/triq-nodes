//! The whole chain across two programs: a pretend controller in this one, and
//! the real Bevy program, without a window, as the other.
use serde_json::json;
use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq::{NodeState, Remote};
use triq_message_types::{Body, Frame, Pose, World, XboxState, shapes};
use triq_simulator_bevy::{BODIES, CAMERA, RIG, bodies};

/// What this test holds: a controller to push, and what comes back from the rig and a camera.
#[derive(Ports)]
struct Pilot {
    controller: Output<XboxState>,
    pose: Input<Pose>,
    image: Input<[u8], Frame>,
}

/// A camera this wide has rows that the GPU pads, so the padding must be taken out on the way.
const WIDTH: u32 = 200;
const HEIGHT: u32 = 150;

/// A child process that is killed when the test ends, however it ends.
struct Program(Child);

impl Drop for Program {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// Poll until `found` returns something. Starting a renderer takes a while, so this waits up to 30 seconds.
fn wait_for<T>(what: &str, mut found: impl FnMut() -> Option<T>) -> T {
    let deadline = Instant::now() + Duration::from_secs(30);
    loop {
        if let Some(value) = found() {
            return value;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn latest_pose(pilot: &Pilot) -> Option<Pose> {
    pilot.pose.latest().expect("pose").map(|pose| *pose)
}

/// Where in a picture the pixels of one colour are, on average: across from the left and down from the top.
fn middle_of(pixels: &[u8], width: u32, is: impl Fn(u8, u8, u8) -> bool) -> (f32, f32) {
    let found: Vec<(f32, f32)> = pixels
        .chunks(4)
        .enumerate()
        .filter(|(_, pixel)| is(pixel[0], pixel[1], pixel[2]))
        .map(|(index, _)| ((index as u32 % width) as f32, (index as u32 / width) as f32))
        .collect();
    assert!(found.len() > 20, "only {} pixels of that colour", found.len());
    let count = found.len() as f32;
    (found.iter().map(|at| at.0).sum::<f32>() / count, found.iter().map(|at| at.1).sum::<f32>() / count)
}

/// The next picture from the camera: what it says about itself, and its pixels.
fn next_frame(pilot: &Pilot) -> (Frame, Vec<u8>) {
    wait_for("a camera frame", || pilot.image.recv().expect("image").map(|frame| (*frame.header(), frame.to_vec())))
}

#[test]
fn a_controller_drives_the_rig_and_a_camera_on_it_sends_pictures() -> triq::Result {
    let bevy = format!("bevy{}", std::process::id());
    let here = format!("pilot{}", std::process::id());
    let mut program = Program(
        Command::new(env!("CARGO_BIN_EXE_triq-simulator-bevy"))
            .args([&bevy, "--headless"])
            .stdout(Stdio::null())
            .spawn()?,
    );
    let rt = Runtime::new(&here)?;
    let pilot: Pilot = rt.attach("pad")?;

    // The program offers rigs and cameras, and has none until asked. Its one node of its own,
    // which draws the bodies of physics worlds, is always there.
    let remote = wait_for("the Bevy program", || {
        let remote = Remote::open(&bevy).ok()?;
        (remote.inventory().ok()?.factories.len() == 2).then_some(remote)
    });
    let offered = remote.inventory()?;
    let kinds: Vec<&str> = offered.factories.iter().map(|factory| factory.kind.as_str()).collect();
    assert_eq!(kinds, [CAMERA, RIG]);
    assert!(offered.factories.iter().all(|factory| factory.local));
    assert_eq!(offered.nodes.iter().map(|node| node.name.as_str()).collect::<Vec<_>>(), [BODIES]);

    remote.spawn(RIG, "rig", Placement::Dedicated, json!({}))?;
    remote.spawn(CAMERA, "left", Placement::Dedicated, json!({ "width": WIDTH, "height": HEIGHT, "hz": 60.0 }))?;
    triq::connect(&format!("{here}/pad/controller"), &format!("{bevy}/rig/controller"))?;
    triq::connect(&format!("{bevy}/rig/pose"), &format!("{here}/pad/pose"))?;
    triq::connect(&format!("{bevy}/rig/mounts"), &format!("{bevy}/left/mounts"))?;
    triq::connect(&format!("{bevy}/left/image"), &format!("{here}/pad/image"))?;

    // With nobody at the controller the rig stays where it starts.
    let start = wait_for("the rig's first pose", || latest_pose(&pilot));
    // Six metres south of the middle of the scene, and a metre and a half up: north, east and down.
    assert_eq!(start.translation, [-6.0, 0.0, -1.5]);

    // The camera's pictures arrive with their size beside the pixels. Its very
    // first one is only the background, drawn before the renderer was ready for a new camera.
    let (first, before) = wait_for("a picture of the scene", || {
        Some(next_frame(&pilot)).filter(|(_, pixels)| pixels.chunks(4).any(|pixel| pixel != &pixels[..4]))
    });
    assert_eq!((first.width, first.height), (WIDTH, HEIGHT));
    assert_eq!(before.len(), (WIDTH * HEIGHT * 4) as usize);
    // The rig starts south of the landmarks, facing north. So the red block, which is west of
    // the yellow one, is to its left, and the sky is above them both.
    let red = middle_of(&before, WIDTH, |r, g, b| r > 150 && g < 90 && b < 90);
    let yellow = middle_of(&before, WIDTH, |r, g, b| r > 150 && g > 110 && b < 70);
    let sky = middle_of(&before, WIDTH, |r, g, b| (r, g, b) == (before[0], before[1], before[2]));
    assert!(red.0 + 20.0 < yellow.0, "red at {red:?}, yellow at {yellow:?}");
    assert!(sky.1 + 20.0 < red.1.min(yellow.1), "sky at {sky:?}");

    // Push the left stick forward until the rig is a metre further on.
    let forward = XboxState { connected: true, left_y: i16::MIN, ..Default::default() };
    let moved = wait_for("the rig to move", || {
        pilot.controller.send(forward).expect("send");
        latest_pose(&pilot).filter(|pose| pose.translation[0] > -5.0)
    });
    assert_eq!((moved.translation[1], moved.translation[2]), (0.0, -1.5), "it moved straight ahead, north");

    // The controller goes quiet without letting go of the stick. The rig must not run on.
    std::thread::sleep(Duration::from_millis(400));
    let stopped = latest_pose(&pilot).expect("pose");
    std::thread::sleep(Duration::from_millis(200));
    assert_eq!(latest_pose(&pilot).expect("pose"), stopped, "the rig stops when its controller goes quiet");

    // The camera rode along: later pictures are numbered on, and show something else.
    let (later, after) =
        wait_for("a picture from the new place", || Some(next_frame(&pilot)).filter(|(_, pixels)| *pixels != before));
    assert!(later.number > first.number);
    let picture = Path::new(env!("CARGO_TARGET_TMPDIR")).join("bevy-camera.png");
    image::save_buffer(&picture, &after, later.width, later.height, image::ExtendedColorType::Rgba8)?;

    // Settings change while the nodes run: a new starting pose puts the rig
    // there, and a camera takes a new size. (Settings left out are the defaults.)
    remote.set_params("rig", json!({ "translation": [1.0, 2.0, -3.0] }))?;
    wait_for("the rig to be put elsewhere", || latest_pose(&pilot).filter(|pose| pose.translation == [1.0, 2.0, -3.0]));
    remote.set_params("left", json!({ "width": 120, "height": 90, "hz": 60.0 }))?;
    let (small, pixels) =
        wait_for("a smaller picture", || Some(next_frame(&pilot)).filter(|(frame, _)| frame.width == 120));
    assert_eq!((small.height, pixels.len()), (90, 120 * 90 * 4));
    assert!(small.number > later.number, "the same camera, still counting");

    // A paused camera sends nothing; removed nodes are gone.
    remote.pause("left")?;
    std::thread::sleep(Duration::from_millis(200));
    while pilot.image.recv()?.is_some() {}
    std::thread::sleep(Duration::from_millis(200));
    assert!(pilot.image.recv()?.is_none(), "a paused camera sends nothing");
    assert_eq!(remote.inventory()?.nodes.iter().find(|node| node.name == "left").unwrap().state, NodeState::Paused);
    remote.remove("left")?;
    remote.remove("rig")?;
    assert_eq!(remote.inventory()?.nodes.iter().map(|node| node.name.as_str()).collect::<Vec<_>>(), [BODIES]);

    // Asked to shut down, the program ends by itself.
    remote.shutdown()?;
    let ended = wait_for("the Bevy program to end", || program.0.try_wait().expect("wait"));
    assert!(ended.success());
    Ok(())
}

/// What the test of two cameras holds: a controller to push, and each camera's pictures.
#[derive(Ports)]
struct Pair {
    controller: Output<XboxState>,
    left: Input<[u8], Frame>,
    right: Input<[u8], Frame>,
}

/// The next picture of the scene on `input` that was taken after this was asked.
fn fresh(input: &Input<[u8], Frame>) -> Vec<u8> {
    while input.recv().expect("image").is_some() {}
    wait_for("a picture of the scene", || {
        let pixels = input.recv().expect("image")?.to_vec();
        pixels.chunks(4).any(|pixel| pixel != &pixels[..4]).then_some(pixels)
    })
}

/// The picture a camera sends once it has stopped changing: two in a row that are the same.
fn still(input: &Input<[u8], Frame>) -> Vec<u8> {
    wait_for("a camera to stand still", || Some(fresh(input)).filter(|picture| *picture == fresh(input)))
}

#[test]
fn a_camera_unwired_from_its_rig_stays_where_it_is_while_another_rides_on() -> triq::Result {
    let bevy = format!("unwire{}", std::process::id());
    let here = format!("pair{}", std::process::id());
    let _program = Program(
        Command::new(env!("CARGO_BIN_EXE_triq-simulator-bevy"))
            .args([&bevy, "--headless"])
            .stdout(Stdio::null())
            .spawn()?,
    );
    let rt = Runtime::new(&here)?;
    let pair: Pair = rt.attach("pad")?;
    let remote = wait_for("the Bevy program", || {
        let remote = Remote::open(&bevy).ok()?;
        (remote.inventory().ok()?.factories.len() == 2).then_some(remote)
    });
    remote.spawn(RIG, "rig", Placement::Dedicated, json!({}))?;
    triq::connect(&format!("{here}/pad/controller"), &format!("{bevy}/rig/controller"))?;
    for (mount, name) in ["left", "right"].into_iter().enumerate() {
        let settings = json!({ "width": 64, "height": 48, "hz": 60.0, "mount": mount });
        remote.spawn(CAMERA, name, Placement::Dedicated, settings)?;
        triq::connect(&format!("{bevy}/rig/mounts"), &format!("{bevy}/{name}/mounts"))?;
        triq::connect(&format!("{bevy}/{name}/image"), &format!("{here}/pad/{name}"))?;
    }
    // Both ride the rig, a little apart, so they come to see the scene a little differently.
    wait_for("both cameras on their mounts", || Some(()).filter(|()| still(&pair.left) != still(&pair.right)));

    // The right camera is unwired. The left one still hears the rig.
    triq::disconnect(&format!("{bevy}/rig/mounts"), &format!("{bevy}/right/mounts"))?;
    let (left, right) = (still(&pair.left), still(&pair.right));
    let turn = XboxState { connected: true, right_x: i16::MAX, ..Default::default() };
    wait_for("the left camera to turn with the rig", || {
        pair.controller.send(turn).expect("send");
        Some(fresh(&pair.left)).filter(|now| *now != left)
    });
    // The rig has turned, and the left camera with it. The right one sees what it saw: it is
    // wired to nothing, and does not follow the rig by what another camera hears of it.
    assert!(fresh(&pair.right) == right, "the unwired camera moved");
    Ok(())
}

#[test]
fn without_a_window_the_program_keeps_the_pace_it_is_told() -> triq::Result {
    let bevy = format!("pace{}", std::process::id());
    let here = format!("watch{}", std::process::id());
    // A hundred frames a second: more than the sixty it used to be held to.
    let arguments = [bevy.as_str(), "--headless", "--fps", "100"];
    let _program =
        Program(Command::new(env!("CARGO_BIN_EXE_triq-simulator-bevy")).args(arguments).stdout(Stdio::null()).spawn()?);
    let rt = Runtime::new(&here)?;
    let pilot: Pilot = rt.attach("pad")?;
    let remote = wait_for("the Bevy program", || {
        let remote = Remote::open(&bevy).ok()?;
        (remote.inventory().ok()?.factories.len() == 2).then_some(remote)
    });
    // A camera this wide has rows the GPU does not pad: its frames go out as they come back.
    let (width, height) = (256, 144);
    remote.spawn(CAMERA, "fast", Placement::Dedicated, json!({ "width": width, "height": height, "hz": 100.0 }))?;
    triq::connect(&format!("{bevy}/fast/image"), &format!("{here}/pad/image"))?;
    let (first, pixels) = wait_for("a picture of the scene", || {
        Some(next_frame(&pilot)).filter(|(_, pixels)| pixels.chunks(4).any(|pixel| pixel != &pixels[..4]))
    });
    assert_eq!((first.width, first.height, pixels.len()), (width, height, (width * height * 4) as usize));

    // Two seconds of pictures, each stamped with the time it was sent and numbered by the camera.
    let (mut sent, mut numbers) = (Vec::new(), Vec::new());
    let until = Instant::now() + Duration::from_secs(2);
    while Instant::now() < until {
        while let Some(frame) = pilot.image.recv()? {
            sent.push(frame.stamp().sent_ns);
            numbers.push(frame.header().number);
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    assert!(numbers.windows(2).all(|pair| pair[1] == pair[0] + 1), "every picture, in the order it was taken");
    // More than the sixty a second it used to be held to, and no more than asked for. On a machine
    // with nothing else to do it is a hundred; this test also runs beside other programs.
    let rate = (sent.len() - 1) as f64 / ((sent[sent.len() - 1] - sent[0]) as f64 / 1e9);
    assert!((66.0..=103.0).contains(&rate), "{rate:.1} pictures a second");
    Ok(())
}

/// What the test of a drawn body holds: a pretend world's list of bodies, and a camera's pictures.
#[derive(Ports)]
struct Watch {
    bodies: Output<[Body], World>,
    image: Input<[u8], Frame>,
}

/// How much of a picture shows `colour` in the scene's light. Light makes a colour brighter or
/// darker, and keeps which of red, green and blue it has most of and least of.
fn showing(pixels: &[u8], colour: [f32; 3]) -> f32 {
    let order = |values: [f32; 3]| {
        let mut channels = [0, 1, 2];
        channels.sort_by(|a, b| values[*b].total_cmp(&values[*a]));
        channels
    };
    let wanted = order(colour);
    let shows = |pixel: &[u8]| {
        let value = [0, 1, 2].map(|channel| f32::from(pixel[channel]));
        // Clearly so: each channel at least twenty levels from the next.
        order(value) == wanted
            && value[wanted[0]] > value[wanted[1]] + 20.0
            && value[wanted[1]] > value[wanted[2]] + 20.0
    };
    pixels.chunks(4).filter(|pixel| shows(pixel)).count() as f32 / (pixels.len() / 4) as f32
}

#[test]
fn a_body_that_a_world_lists_is_drawn_and_goes_when_it_is_no_longer_listed() -> triq::Result {
    let bevy = format!("drawn{}", std::process::id());
    let here = format!("world{}", std::process::id());
    let _program = Program(
        Command::new(env!("CARGO_BIN_EXE_triq-simulator-bevy"))
            .args([&bevy, "--headless"])
            .stdout(Stdio::null())
            .spawn()?,
    );
    let rt = Runtime::new(&here)?;
    let watch: Watch = rt.attach("physics")?;
    let remote = wait_for("the Bevy program", || {
        let remote = Remote::open(&bevy).ok()?;
        (remote.inventory().ok()?.factories.len() == 2).then_some(remote)
    });
    // A camera that rides nothing stays where a rig starts: six metres south of the middle of
    // the scene, a metre and a half up, facing north.
    remote.spawn(CAMERA, "eye", Placement::Dedicated, json!({ "width": 64, "height": 48, "hz": 60.0 }))?;
    triq::connect(&format!("{bevy}/eye/image"), &format!("{here}/physics/image"))?;
    triq::connect(&format!("{here}/physics/bodies"), &format!("{bevy}/{BODIES}/bodies"))?;
    let colour = bodies::parts(shapes::BALL).iter().find(|part| part.name == "ball").expect("a ball").colour;
    let before = fresh(&watch.image);
    assert!(showing(&before, colour) < 0.05, "the scene has the ball's colour already");

    // A ball three metres across, two and a half metres ahead of the camera, fills most of what it sees.
    let ball = [Body::new("ball", shapes::BALL, 3.0, [-3.5, 0.0, -1.5], [0.0, 0.0, 0.0, 1.0])];
    let seen = wait_for("the camera to see the ball", || {
        watch.bodies.send_slice_with(&ball, World { time: 0.0 }).expect("send the bodies");
        Some(fresh(&watch.image)).filter(|pixels| showing(pixels, colour) > 0.6)
    });
    let picture = Path::new(env!("CARGO_TARGET_TMPDIR")).join("bevy-ball.png");
    image::save_buffer(&picture, &seen, 64, 48, image::ExtendedColorType::Rgba8)?;

    // The world has no bodies now, and the ball is gone from the picture. It goes because the
    // list says so, well within the second after which a world that says nothing is forgotten.
    let emptied = Instant::now();
    wait_for("the ball to go", || {
        watch.bodies.send_slice_with(&[], World { time: 0.1 }).expect("send the bodies");
        Some(fresh(&watch.image)).filter(|pixels| showing(pixels, colour) < 0.05)
    });
    assert!(
        emptied.elapsed() < Duration::from_millis(700),
        "the ball went {:?} after the empty list",
        emptied.elapsed()
    );
    Ok(())
}
