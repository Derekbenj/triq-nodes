//! `triq-stack-quadcopter [runtime name]`: a runtime with a physics world and every kind of node
//! of a flight stack, which offers a quadcopter, its body and its stack, as one kind, and steps
//! the world at 400 Hz on the wall clock until it is asked to stop.
use triq_physics_rapier::{WORLD, WorldSettings};
use triq_stack_quadcopter::{LONGEST_NAME, MEMBERS, QUADCOPTER_TRUTH, offer, runtime};

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "quadcopter".into());
    let runtime = runtime(&name)?;
    let mut world = offer(&runtime, WorldSettings::default())?;
    println!(
        "runtime {name} offers {QUADCOPTER_TRUTH}: a quadcopter, its body and its stack, which flies on its body's state"
    );
    println!(
        "  a quadcopter's name has at most {LONGEST_NAME} characters; its nodes are alpha.{}",
        MEMBERS.join(", alpha.")
    );
    println!("  triq spawn {name} {QUADCOPTER_TRUTH} alpha");
    println!(
        "  triq set {name}/alpha.planner '{{\"waypoints\": [{{\"position\": [5, 0, -3], \"hold_seconds\": 5}}, {{\"position\": [5, 5, -3]}}]}}'"
    );
    println!(
        "  triq set {name}/alpha.manager '{{\"action\": \"land\"}}'      then {{\"action\": \"fly\"}} to take off again"
    );
    println!("  triq connect {name}/{WORLD}/bodies bevy/bodies/bodies     to draw them in the Bevy simulator");
    println!(
        "  triq remove {name}/alpha.body, and alpha.planner, alpha.manager, alpha.follower and alpha.cascade, to remove it"
    );
    println!("Settings are replaced whole: what a set leaves out is its default again.");
    world.run()
}
