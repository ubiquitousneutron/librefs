//! Run a WASM gauge against a seeded SimVar store and print what
//! it did: imports, exports, LVars written, key events, comm bus
//! traffic, unwritten reads and stubbed imports.
//!
//! usage: gauge-probe <module.wasm> <gauge-name> [--stub]
//!        [--ticks N] [--set "NAME=value:unit"]...

use anyhow::{bail, Context, Result};
use librefs_systems::store::SimStore;
use librefs_systems::wasm_host::GaugeHost;

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let path = args
        .next()
        .context("usage: gauge-probe <module.wasm> <gauge-name>")?;
    let gauge_name = args
        .next()
        .context("usage: gauge-probe <module.wasm> <gauge-name>")?;
    let mut stub = false;
    let mut ticks = 3usize;
    let mut store = SimStore::new();
    // Parked-to-climb defaults so a systems gauge sees a live sim.
    for (name, value, unit) in [
        ("AIRSPEED INDICATED", 250.0, "knots"),
        ("PLANE ALTITUDE", 10000.0, "feet"),
        ("SIM ON GROUND", 0.0, "bool"),
        ("GEAR POSITION:0", 0.0, "percent"),
        ("ENG N1 RPM:1", 85.0, "percent"),
        ("ENG N1 RPM:2", 85.0, "percent"),
        ("PLANE PITCH DEGREES", 2.5, "degrees"),
        ("PLANE BANK DEGREES", 0.0, "degrees"),
        ("PLANE HEADING DEGREES MAGNETIC", 90.0, "degrees"),
        ("VERTICAL SPEED", 0.0, "feet per minute"),
    ] {
        store.set_simvar(name, 0, value, unit);
    }
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--stub" => stub = true,
            "--ticks" => {
                ticks = args.next().context("--ticks needs N")?.parse()?;
            }
            "--set" => {
                let spec = args.next().context("--set needs NAME=value:unit")?;
                let (name, rest) = spec
                    .split_once('=')
                    .context("bad --set, want NAME=value:unit")?;
                let (value, unit) = rest.rsplit_once(':').unwrap_or((rest, "number"));
                store.set_simvar(name, 0, value.parse()?, unit);
            }
            other => bail!("unknown argument {other}"),
        }
    }

    let bytes = std::fs::read(&path).with_context(|| format!("reading {path}"))?;
    let host = GaugeHost::new()?;
    let mut gauge = host.load(&bytes, &gauge_name, store, stub)?;
    println!(
        "imports ({}): {}",
        gauge.imports.len(),
        gauge.imports.join(", ")
    );
    println!(
        "exports ({}): {}",
        gauge.exports.len(),
        gauge.exports.join(", ")
    );
    gauge.install().context("gauge install")?;
    for _ in 0..ticks {
        gauge.update().context("gauge update")?;
    }
    gauge.kill().context("gauge kill")?;

    let state = gauge.state();
    println!("host calls: {:?}", state.calls);
    if !state.stubbed.is_empty() {
        println!("stubbed imports: {:?}", state.stubbed);
    }
    println!("key events: {:?}", state.store.key_events);
    println!(
        "commbus: {:?}",
        state
            .store
            .commbus
            .iter()
            .map(|m| (m.name.clone(), m.bytes.len()))
            .collect::<Vec<_>>()
    );
    println!("commbus listeners: {:?}", state.store.commbus_listeners);
    println!("lvars written:");
    for (name, value, unit) in state.store.snapshot() {
        if name.starts_with("L:") {
            println!("  {name} = {value} {unit}");
        }
    }
    println!("unwritten reads ({}):", state.store.unwritten_reads.len());
    for name in &state.store.unwritten_reads {
        println!("  {name}");
    }
    Ok(())
}
