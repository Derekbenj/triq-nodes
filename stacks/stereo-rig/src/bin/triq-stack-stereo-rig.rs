//! `triq-stack-stereo-rig [runtime name] [--headless] [--fps N]`: a rig flown with a game
//! controller, two cameras on it and the depth they see, in one program.
//!
//! It offers what triq-simulator-bevy offers, what triq-algorithm-stereo-depth offers, and
//! `stereo_rig`, the lot as one kind. It makes one stereo rig as it starts, `rig1`, and says the
//! one wire to make: a controller's state to that rig's `controller`.
//!
//! Bevy keeps the main thread, as it must; the depth nodes run on the runtime's own threads.
//! `--headless` and `--fps` are as triq-simulator-bevy's: without a window, and how many frames a
//! second it draws when it keeps time itself. Sixty unless told otherwise.
use serde_json::json;
use triq::{Placement, Runtime};
use triq_stack_stereo_rig::STEREO_RIG;

/// The stereo rig the program makes as it starts.
const FIRST: &str = "rig1";

fn main() -> triq::Result {
    let (mut name, mut headless, mut fps) = ("stereo-rig".to_owned(), false, 60.0);
    let mut arguments = std::env::args().skip(1);
    while let Some(argument) = arguments.next() {
        match argument.as_str() {
            "--headless" => headless = true,
            "--fps" => {
                let given = arguments.next().and_then(|number| number.parse().ok());
                fps = given.ok_or_else(|| triq::Error::Other("--fps needs a number, such as --fps 120".into()))?;
            }
            other => name = other.to_owned(),
        }
    }
    let runtime = Runtime::new(&name)?;
    triq_algorithm_stereo_depth::offer(&runtime)?;
    let mut app = triq_simulator_bevy::app(runtime, headless, fps)?;
    // The scene's kinds are offered as it is built, and a stereo rig is made of them.
    let runtime = triq_simulator_bevy::runtime(&app);
    triq_stack_stereo_rig::offer(runtime)?;
    runtime.spawn_kind(STEREO_RIG, FIRST, Placement::Dedicated, json!(null))?;
    println!("runtime {name} offers {STEREO_RIG}, and has made {FIRST}: a rig, two cameras on it and their depth");
    println!("  triq connect xbox/pad1/state {name}/{FIRST}.rig/controller");
    app.run();
    Ok(())
}
