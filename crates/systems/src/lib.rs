//! Systems and displays host: the shared SimVar store, calculator
//! code, behavior bindings, WASM gauge host and HTML display path.
//! Host order and rationale live in docs/aircraft.md.

pub mod behavior;
pub mod calc;
pub mod display;
pub mod store;
pub mod units;
pub mod wasm_host;
