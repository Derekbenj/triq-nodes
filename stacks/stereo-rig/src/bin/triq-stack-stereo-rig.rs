//! `triq-stack-stereo-rig [--runtime <name>] [--headless] [--fps N]`: a rig flown with a game
//! controller, two cameras on it and the depth they see, in one program.
//!
//! It offers what triq-simulator-bevy offers, what triq-algorithm-stereo-depth offers, and
//! `stereo_rig`, the lot as one kind. It makes one stereo rig as it starts, `rig1`, and says the
//! one wire to make: a controller's state to that rig's `controller`.
//!
//! Bevy keeps the main thread, as it must; the depth nodes run on the runtime's own threads.
//! `--headless` and `--fps` are as triq-simulator-bevy's: without a window, and how many frames a
//! second it draws when it keeps time itself. Sixty unless told otherwise.
use triq::Runtime;
use triq_stack_stereo_rig::{FIRST, STEREO_RIG};

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-stack-stereo-rig [--runtime <name>] [--headless] [--fps <frames>]
  a rig flown with a game controller, two cameras on it and the depth they see, in one program
  --runtime <name>  what its runtime is called: stereo-rig, unless another is given
                    a name alone says the same
  --headless        without a window
  --fps <frames>    frames a second, when it keeps time itself: 60, unless told otherwise
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    let (mut name, mut headless, mut fps) = ("stereo-rig".to_owned(), false, 60.0);
    let mut arguments = std::env::args().skip(1);
    while let Some(argument) = arguments.next() {
        match argument.as_str() {
            "--headless" => headless = true,
            "--fps" => {
                let given = arguments.next().and_then(|number| number.parse().ok());
                fps = given.ok_or_else(|| triq::Error::Other("--fps needs a number, such as --fps 120".into()))?;
            }
            // The word says that the name follows: a name that stands alone is taken as well.
            "--runtime" => {}
            other => name = other.to_owned(),
        }
    }
    let mut app = triq_stack_stereo_rig::program(Runtime::new(&name)?, headless, fps)?;
    println!("runtime {name} offers {STEREO_RIG}, and has made {FIRST}: a rig, two cameras on it and their depth");
    println!("  triq connect xbox/pad1/state {name}/{FIRST}.rig/controller");
    app.run();
    Ok(())
}
