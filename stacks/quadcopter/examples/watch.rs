//! What quadcopters are doing, as a line of text a second each, for a terminal with no window:
//! `cargo run -p triq-stack-quadcopter --example watch [runtime name]`.
//!
//! It is a runtime of its own, `watch` unless it is given another name, with one node, `watch`,
//! which hears whatever is connected to it and prints the newest of each quadcopter:
//!
//! ```sh
//! triq connect quadcopter/alpha.body/state watch/watch/state                 # where it truly is
//! triq connect quadcopter/alpha.manager/navigation watch/watch/navigation   # what its manager is doing
//! triq connect quadcopter/alpha.cascade/wrench watch/watch/wrench           # what is asked of its rotors
//! triq connect quadcopter/alpha.estimator/estimate watch/watch/estimate     # where it takes itself to be
//! ```
//!
//! It reads once a second and prints the newest, so `triq list` counts what came between as lost
//! on its inputs: that is meant.
use std::collections::BTreeMap;
use std::time::Duration;
use triq::prelude::*;
use triq_message_types::{Motion, Navigation, Wrench, phases};

#[derive(Ports)]
struct Watch {
    state: Input<Motion>,
    estimate: Input<Motion>,
    navigation: Input<Navigation>,
    wrench: Input<Wrench>,
}

/// The newest it has heard of one quadcopter.
#[derive(Default)]
struct Seen {
    state: Option<Motion>,
    estimate: Option<Motion>,
    navigation: Option<Navigation>,
    wrench: Option<Wrench>,
}

/// The quadcopter a sample came from: `quadcopter/alpha.body/state` is from `alpha`.
fn quadcopter(source: &str) -> String {
    let node = source.split('/').nth(1).unwrap_or_default();
    node.rsplit_once('.').map_or(node, |(name, _)| name).to_owned()
}

/// A place as north, east and height above the world's origin, in metres.
fn place(motion: &Motion) -> String {
    let [north, east, down] = motion.position;
    format!("north {north:7.2} east {east:7.2} up {:6.2}", -down)
}

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "watch".into());
    let runtime = Runtime::new(&name)?;
    let watch: Watch = runtime.attach("watch")?;
    println!("runtime {name}: connect a quadcopter's outputs to its node watch, as");
    println!("  triq connect quadcopter/alpha.body/state {name}/watch/state");
    println!("  triq connect quadcopter/alpha.manager/navigation {name}/watch/navigation");
    println!("  triq connect quadcopter/alpha.cascade/wrench {name}/watch/wrench");
    println!("  triq connect quadcopter/alpha.estimator/estimate {name}/watch/estimate");
    let mut seen: BTreeMap<String, Seen> = BTreeMap::new();
    while !runtime.stopping() {
        std::thread::sleep(Duration::from_secs(1));
        while let Some(state) = watch.state.recv()? {
            seen.entry(quadcopter(state.source())).or_default().state = Some(*state);
        }
        while let Some(estimate) = watch.estimate.recv()? {
            seen.entry(quadcopter(estimate.source())).or_default().estimate = Some(*estimate);
        }
        while let Some(navigation) = watch.navigation.recv()? {
            seen.entry(quadcopter(navigation.source())).or_default().navigation = Some(*navigation);
        }
        while let Some(wrench) = watch.wrench.recv()? {
            seen.entry(quadcopter(wrench.source())).or_default().wrench = Some(*wrench);
        }
        for (name, seen) in &seen {
            let mut line = format!("{name:>10}");
            if let Some(state) = &seen.state {
                line += &format!("  {:7.1} s  {}", state.time, place(state));
            }
            if let Some(navigation) = &seen.navigation {
                let phase = phases::name(navigation.phase).unwrap_or("?");
                line += &format!("  {phase}, waypoint {}", navigation.waypoint);
            }
            // A body stops its rotors a quarter of a second after the last wrench it heard.
            match (&seen.state, &seen.wrench) {
                (Some(state), Some(wrench)) if state.time - wrench.time > 0.25 => {
                    line += &format!("  no wrench since {:.1} s: rotors stopped", wrench.time);
                }
                (_, Some(wrench)) => line += &format!("  thrust {:5.1} N", -wrench.force[2]),
                _ => {}
            }
            if let Some(estimate) = &seen.estimate {
                line += &format!("  | by its estimate {}", place(estimate));
            }
            println!("{line}");
        }
    }
    Ok(())
}
