//! `triq-stack-quadcopter [--runtime <name>] [--speed <times>] [--lock-step]`: a runtime with a
//! physics world and every kind of node of a flight stack, which offers a quadcopter, its body and
//! its stack, as one kind, on its body's state or on its own estimate, and steps the world at
//! 400 Hz until it is asked to stop: on the wall clock; with `--speed`, at so many times the wall
//! clock's pace; or with `--lock-step`, as fast as every quadcopter answers. Faster than the wall
//! clock, it keeps the wall clock's pace for five seconds after a person changes anything.
use triq::Error;
use triq_physics_rapier::{WORLD, WorldSettings};
use triq_stack_quadcopter::{QUADCOPTER, QUADCOPTER_TRUTH, Quadcopter, longest_name, offer, run, runtime};

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-stack-quadcopter [--runtime <name>] [--speed <times>] [--lock-step]
  a runtime with a physics world and a flight stack, which offers a quadcopter as one kind
  --runtime <name>  what its runtime is called: quadcopter, unless another is given
                    a name alone says the same
  --speed <times>   the world at so many times the wall clock's pace: 1, unless told otherwise
  --lock-step       the world waits for every quadcopter's answer, and goes as fast as they do
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    let (mut name, mut speed, mut in_step) = ("quadcopter".to_owned(), 1.0, false);
    let mut arguments = std::env::args().skip(1);
    while let Some(argument) = arguments.next() {
        match argument.as_str() {
            "--lock-step" => in_step = true,
            "--speed" => {
                let times = arguments.next().and_then(|times| times.parse().ok());
                speed = times.ok_or_else(|| {
                    Error::Mismatch("--speed takes a number: how many times the wall clock's pace".into())
                })?;
            }
            // The word says that the name follows: a name that stands alone is taken as well.
            "--runtime" => {}
            _ => name = argument,
        }
    }
    let runtime = runtime(&name)?;
    let mut world = offer(&runtime, WorldSettings { speed, ..WorldSettings::default() })?;
    let quadcopter = Quadcopter::default();
    let (truth, estimated) = (quadcopter.on_truth()?, quadcopter.on_estimate()?);
    let members = |kind: &triq::Group| kind.nodes.iter().map(|member| member.name.clone()).collect::<Vec<_>>();
    let least = quadcopter.manager_on_estimate().map_err(Error::Mismatch)?.min_height;
    let margin = quadcopter.height_margin().map_err(Error::Mismatch)?;
    let pace = match (in_step, speed) {
        (true, _) => "in step with its quadcopters, as fast as they answer".to_owned(),
        (false, 1.0) => "at the wall clock's pace".to_owned(),
        (false, speed) => format!("at {speed} times the wall clock's pace"),
    };
    println!(
        "runtime {name}, its world {pace}, offers two kinds of quadcopter, each a body and the stack that flies it:"
    );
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
    run(&runtime, &mut world, in_step)
}
