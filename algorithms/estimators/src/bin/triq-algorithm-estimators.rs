//! `triq-algorithm-estimators [--runtime <name>]`: a runtime that offers `estimator_roscopter` and
//! `estimator_gps_height` nodes. Each hears a vehicle's `imu`, `gnss`, `barometer` and `magnetometer`, and sends its
//! `estimate` of how the vehicle moves, and its `status`.
use triq::Runtime;
use triq_algorithm_estimators::{GPS_HEIGHT, ROSCOPTER};

/// What this program takes: said, and nothing else done, when it is started with `--help`.
const TAKES: &str = "\
usage: triq-algorithm-estimators [--runtime <name>]
  a runtime that offers estimator_gps_height and estimator_roscopter nodes
  --runtime <name>  what its runtime is called: estimators, unless another is given
                    a name alone says the same
  --help            say this, and do nothing else";

fn main() -> triq::Result {
    if std::env::args().any(|told| told == "--help" || told == "-h") {
        println!("{TAKES}");
        return Ok(());
    }
    // Its runtime is called what follows `--runtime`, or a name that stands alone.
    let name = std::env::args().skip(1).find(|told| told != "--runtime").unwrap_or_else(|| "estimators".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_estimators::offer(&rt)?;
    println!("runtime {name} offers {GPS_HEIGHT} and {ROSCOPTER}: either stands where the other does");
    println!("  triq spawn {name} {GPS_HEIGHT} estimator --params '{{\"pressure_readings\": 100}}'");
    println!("  triq connect <sensors>/<imu>/reading {name}/estimator/imu");
    println!("  triq connect <sensors>/<gnss>/reading {name}/estimator/gnss");
    println!("  triq connect <sensors>/<barometer>/reading {name}/estimator/barometer");
    println!("  triq connect <sensors>/<magnetometer>/reading {name}/estimator/magnetometer");
    println!("  triq connect {name}/estimator/estimate <controllers>/<controller>/estimate");
    rt.wait();
    Ok(())
}
