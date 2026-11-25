//! `triq-stack-quadcopter [runtime name]`: a runtime with a physics world and every kind of node
//! of a flight stack, which offers a quadcopter, its body and its stack, as one kind, and steps
//! the world at 400 Hz on the wall clock until it is asked to stop.
use triq_physics_rapier::{WORLD, WorldSettings};
use triq_stack_quadcopter::{QUADCOPTER_TRUTH, Quadcopter, longest_name, offer, runtime};

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "quadcopter".into());
    let runtime = runtime(&name)?;
    let mut world = offer(&runtime, WorldSettings::default())?;
    let kind = Quadcopter::default().on_truth()?;
    let members: Vec<&str> = kind.nodes.iter().map(|member| member.name.as_str()).collect();
    println!(
        "runtime {name} offers {QUADCOPTER_TRUTH}: a quadcopter, its body and its stack, which flies on its body's state"
    );
    println!(
        "  a quadcopter's name has at most {} characters; one called alpha is the nodes alpha.{}",
        longest_name(&kind),
        members.join(", alpha.")
    );
    println!("  triq spawn {name} {QUADCOPTER_TRUTH} alpha");
    println!(
        "  triq set {name}/alpha.planner '{{\"waypoints\": [{{\"position\": [5, 0, -3], \"hold_seconds\": 5}}, {{\"position\": [5, 5, -3]}}]}}'"
    );
    println!("  triq set {name}/alpha.manager '{{\"action\": \"land\"}}'");
    println!("  triq set {name}/alpha.manager '{{\"action\": \"fly\"}}'");
    println!("  triq connect {name}/{WORLD}/bodies bevy/bodies/bodies");
    println!("  for node in {}; do triq remove {name}/alpha.$node; done", members.join(" "));
    println!("  triq shutdown {name}");
    println!("Settings are replaced whole: what a set leaves out is its default again.");
    println!(
        "Stop it with triq shutdown: Ctrl-C stops it too, but leaves its files in /tmp/iceoryx2 for the next program to clear."
    );
    world.run()
}
