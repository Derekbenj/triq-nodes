//! `triq-simulator-bevy [--runtime <name>] [--headless] [--fps N]`: a Bevy scene that offers `rig` and `camera` nodes.
//!
//! Create a rig and wire a controller's `state` to its `controller` input, and
//! the rig moves. Create cameras and wire the rig's `mounts` to each camera's
//! `mounts` input, and they ride on the rig and send what they see.
//!
//! `--fps` is how many frames a second the program runs when it keeps time
//! itself: without a window, or with its window not in front. Sixty unless
//! told otherwise. No camera sends more pictures than that.
use triq::Runtime;

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-simulator-bevy [--runtime <name>] [--headless] [--fps <frames>]
  a Bevy scene that offers rig and camera nodes, and draws the bodies of a physics world
  --runtime <name>  what its runtime is called: bevy, unless another is given
                    a name alone says the same
  --headless        without a window
  --fps <frames>    frames a second, when it keeps time itself: 60, unless told otherwise
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    let (mut name, mut headless, mut fps) = ("bevy".to_owned(), false, 60.0);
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
    triq_simulator_bevy::app(Runtime::new(&name)?, headless, fps)?.run();
    Ok(())
}
