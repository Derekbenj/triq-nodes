//! `triq-algorithm-sensors [runtime name]`: a runtime that offers `imu`, `gnss`, `barometer` and
//! `magnetometer` nodes. Each hears a body's `mounts` and sends its `reading`.
use triq::Runtime;
use triq_algorithm_sensors::{BAROMETER, GNSS, IMU, MAGNETOMETER};

fn main() -> triq::Result {
    let name = std::env::args().nth(1).unwrap_or_else(|| "sensors".into());
    let rt = Runtime::new(&name)?;
    triq_algorithm_sensors::offer(&rt)?;
    println!("runtime {name} offers {IMU}, {GNSS}, {BAROMETER} and {MAGNETOMETER}");
    println!("  triq spawn {name} {IMU} imu --params '{{\"mount\": 0, \"seed\": 1}}'");
    println!("  triq connect <world>/<body>/mounts {name}/imu/mounts");
    println!("  triq connect {name}/imu/reading <estimator>/imu");
    rt.wait();
    Ok(())
}
