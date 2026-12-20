pub mod aircraft;
pub mod cfg;
pub mod input;
pub mod math;
pub mod pilot;
pub mod sim;

use aircraft::Aircraft;
use cfg::Cfg;
use std::path::Path;

/// Load an MSFS aircraft from its SimObjects folder, the one containing
/// flight_model.cfg and engines.cfg. 2024 modular packages merge
/// several cfg sets; pass the merged folder or merge Cfg values first.
pub fn load_aircraft(dir: &Path) -> std::io::Result<Aircraft> {
    let flight_model = Cfg::parse(&std::fs::read_to_string(dir.join("flight_model.cfg"))?);
    let engines = Cfg::parse(&std::fs::read_to_string(dir.join("engines.cfg"))?);
    Ok(Aircraft::from_cfg(&flight_model, &engines))
}
