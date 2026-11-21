//! The depth node on a runtime that the program made, offered as the crate offers it, and fed the
//! spoofed rig's pictures.
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_stereo_depth::KIND;
use triq_algorithm_stereo_depth::synthetic::{Rig, Scene};
use triq_message_types::{Depth, Frame};

#[derive(Ports)]
struct Cameras {
    left: Output<[u8], Frame>,
    right: Output<[u8], Frame>,
}

#[derive(Ports)]
struct Listener {
    depth: Input<[f32], Depth>,
}

/// A kind of node of some other crate, which the same program offers.
struct Other;

impl Node for Other {
    type Ports = Listener;
    type Params = ();
    fn new(_: ()) -> triq::Result<Self> {
        Ok(Self)
    }
    fn run(&mut self, _: &mut Listener) -> triq::Result {
        Ok(())
    }
}

#[test]
fn two_cameras_pictures_of_a_wall_two_metres_away_come_out_as_two_metres() -> triq::Result {
    // The runtime is the program's, and so is what else it offers on it: before or after.
    let rt = Runtime::builder(&format!("cpu-node{}", std::process::id())).start()?;
    rt.register::<Other>("before")?;
    triq_algorithm_stereo_depth::offer(&rt)?;
    rt.register::<Other>("after")?;
    let offered: Vec<String> = rt.inventory().factories.into_iter().map(|factory| factory.kind).collect();
    assert_eq!(offered, ["after", "before", KIND]);
    rt.spawn_kind(KIND, "stereo", Placement::Dedicated, json!({ "disparities": 64 }))?;
    let (cameras, listener): (Cameras, Listener) = (rt.attach("cameras")?, rt.attach("listener")?);
    rt.connect("cameras/left", "stereo/left")?;
    rt.connect("cameras/right", "stereo/right")?;
    rt.connect("stereo/depth", "listener/depth")?;

    let seen = Scene::wall(2.0).textured().render(&Rig::at_origin(320, 240));
    cameras.left.send_slice_with(&seen.left, Frame { width: 320, height: 240, number: 1 })?;
    cameras.right.send_slice_with(&seen.right, Frame { width: 320, height: 240, number: 1 })?;
    let deadline = Instant::now() + Duration::from_secs(5);
    let (depth, metres) = loop {
        if let Some(sample) = listener.depth.recv()? {
            break (*sample.header(), sample.to_vec());
        }
        assert!(Instant::now() < deadline, "no depth map within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    };
    let mut known: Vec<f32> = metres.into_iter().filter(|m| m.is_finite()).collect();
    known.sort_by(f32::total_cmp);
    let middle = known[known.len() / 2];
    assert!((middle - 2.0).abs() < 0.02, "{middle} m");
    assert!(depth.known_permille > 900, "{depth:?}");
    println!("{depth:?}");
    Ok(())
}
