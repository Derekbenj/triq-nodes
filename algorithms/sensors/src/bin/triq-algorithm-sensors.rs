//! `triq-algorithm-sensors [--runtime <name>]`: a runtime that offers `imu`, `gnss`, `barometer` and
//! `magnetometer` nodes. Each hears a body's `mounts` and sends its `reading`.
use triq::Runtime;
use triq_algorithm_sensors::{BAROMETER, GNSS, IMU, MAGNETOMETER};

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-algorithm-sensors [--runtime <name>]
  a runtime that offers imu, gnss, barometer and magnetometer nodes
  --runtime <name>  what its runtime is called: sensors, unless another is given
                    a name alone says the same
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    // Its runtime is called what follows `--runtime`, or a name that stands alone.
    let name = std::env::args().skip(1).find(|told| told != "--runtime").unwrap_or_else(|| "sensors".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_sensors::offer(&rt)?;
    println!("runtime {name} offers {IMU}, {GNSS}, {BAROMETER} and {MAGNETOMETER}");
    println!("  triq spawn {name} {IMU} imu --params '{{\"mount\": 0, \"seed\": 1}}'");
    println!("  triq connect <world>/<body>/mounts {name}/imu/mounts");
    println!("  triq connect {name}/imu/reading <estimator>/imu");
    rt.wait();
    Ok(())
}
