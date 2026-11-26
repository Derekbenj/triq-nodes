//! `triq-stack-quadcopter [runtime name]`: a runtime with a physics world and every kind of node
//! of a flight stack, which offers a quadcopter, its body and its stack, as one kind, on its body's
//! state or on its own estimate, and steps the world at 400 Hz on the wall clock until it is asked
//! to stop.
use triq::Error;
use triq_physics_rapier::{WORLD, WorldSettings};
use triq_stack_quadcopter::{QUADCOPTER, QUADCOPTER_TRUTH, Quadcopter, longest_name, offer, runtime};

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "quadcopter".into());
    let runtime = runtime(&name)?;
    let mut world = offer(&runtime, WorldSettings::default())?;
    let quadcopter = Quadcopter::default();
    let (truth, estimated) = (quadcopter.on_truth()?, quadcopter.on_estimate()?);
    let members = |kind: &triq::Group| kind.nodes.iter().map(|member| member.name.clone()).collect::<Vec<_>>();
    let least = quadcopter.manager_on_estimate().map_err(Error::Mismatch)?.min_height;
    let margin = quadcopter.height_margin().map_err(Error::Mismatch)?;
    println!("runtime {name} offers two kinds of quadcopter, each a body and the stack that flies it:");
    println!(
        "  {QUADCOPTER}, on its own estimate: a name of at most {} characters; alpha is the nodes alpha.{}",
        longest_name(&estimated),
        members(&estimated).join(", alpha.")
    );
    println!(
        "    it flies no lower than {least:.2} m above where it stood, as its estimate's height may move {margin:.2} m in a flight, and finds itself a second after it is made"
    );
    println!(
        "  {QUADCOPTER_TRUTH}, on its body's own state: a name of at most {} characters; bravo is the nodes bravo.{}",
        longest_name(&truth),
        members(&truth).join(", bravo.")
    );
    println!("  triq spawn {name} {QUADCOPTER} alpha");
    println!("  triq spawn {name} {QUADCOPTER_TRUTH} bravo");
    println!(
        "  triq change {name}/alpha.planner '{{\"waypoints\": [{{\"position\": [10, 0, -10], \"hold_seconds\": 5}}, {{\"position\": [10, 10, -10]}}]}}'"
    );
    println!(
        "  triq change {name}/bravo.planner '{{\"waypoints\": [{{\"position\": [5, 0, -3], \"hold_seconds\": 5}}, {{\"position\": [5, 5, -3]}}]}}'"
    );
    println!("  triq change {name}/alpha.manager '{{\"action\": \"land\"}}'");
    println!("  triq change {name}/alpha.manager '{{\"action\": \"fly\"}}'");
    println!("  triq change {name}/bravo.manager '{{\"action\": \"land\"}}'");
    println!("  triq connect {name}/{WORLD}/bodies bevy/bodies/bodies");
    println!("  for node in {}; do triq remove {name}/alpha.$node; done", members(&estimated).join(" "));
    println!("  triq shutdown {name}");
    println!("triq change changes the settings it names and leaves the rest; triq set replaces them all.");
    println!(
        "Stop it with triq shutdown: Ctrl-C stops it too, but leaves its files in /tmp/iceoryx2 for the next program to clear."
    );
    world.run()
}
