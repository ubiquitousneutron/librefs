//! WASM gauge host on wasmtime.
//!
//! MSFS gauges import the gauge ABI from module `env` plus WASI
//! preview1. Every non-WASI import is defined with the exact type
//! the module declares and dispatched by name, so signature drift
//! between SDK versions does not break instantiation. Implemented:
//! `aircraft_varget`/`aircraft_varset`, `get_aircraft_var_enum`,
//! `get_unit_enum`, `register_named_variable`,
//! `check_named_variable`, `get_named_variable_value`,
//! `set_named_variable_value`, `execute_calculator_code`,
//! `trigger_key_event`, `fsCommBusCall`, `fsCommBusRegister`,
//! `fsCommBusUnregister`, plus WASI preview1 basics (fd_write
//! captured, clock, random, no filesystem). Anything else
//! (SimConnect client data,
//! GDI, ...) traps with the import name in the error, unless the
//! host was built with `stub_unimplemented`, in which case it
//! returns zeroes and records the name. Stub mode exists to probe
//! how far a real gauge gets; it is never the default.
//!
//! Exports called: `_initialize` if present, then
//! `<gauge>_gauge_callback(ctx, service_id, data)` with the
//! PANEL_SERVICE ids below, and `<gauge>_mouse_callback` on demand.

use crate::calc;
use crate::store::{CommBusMessage, SimStore};
use anyhow::{bail, Context, Result};
use std::collections::{BTreeMap, BTreeSet};
use wasmtime::{Caller, Engine, ExternType, Linker, Module, Store, Val, ValType};

pub const PANEL_SERVICE_PRE_INSTALL: i32 = 0;
pub const PANEL_SERVICE_POST_INSTALL: i32 = 1;
pub const PANEL_SERVICE_PRE_INITIALIZE: i32 = 2;
pub const PANEL_SERVICE_POST_INITIALIZE: i32 = 3;
pub const PANEL_SERVICE_PRE_UPDATE: i32 = 4;
pub const PANEL_SERVICE_POST_UPDATE: i32 = 5;
pub const PANEL_SERVICE_PRE_DRAW: i32 = 6;
pub const PANEL_SERVICE_POST_DRAW: i32 = 7;
pub const PANEL_SERVICE_PRE_KILL: i32 = 8;
pub const PANEL_SERVICE_POST_KILL: i32 = 9;

pub struct HostState {
    pub store: SimStore,
    /// Captured WASI fd_write output (guest stdout/stderr).
    pub guest_output: Vec<u8>,
    pub stub_unimplemented: bool,
    pub stubbed: BTreeSet<String>,
    pub calls: BTreeMap<String, u64>,
}

pub struct GaugeHost {
    engine: Engine,
}

pub struct Gauge {
    store: Store<HostState>,
    instance: wasmtime::Instance,
    pub gauge_name: String,
    pub exports: Vec<String>,
    pub imports: Vec<String>,
}

fn read_cstr(caller: &mut Caller<'_, HostState>, ptr: i32) -> Result<String> {
    let memory = caller
        .get_export("memory")
        .and_then(|e| e.into_memory())
        .context("gauge exports no memory")?;
    let data = memory.data(&caller);
    let start = ptr as usize;
    if start >= data.len() {
        bail!("string pointer {ptr} outside gauge memory");
    }
    let end = data[start..]
        .iter()
        .position(|b| *b == 0)
        .map(|p| start + p)
        .unwrap_or(data.len());
    Ok(String::from_utf8_lossy(&data[start..end]).into_owned())
}

fn read_bytes(caller: &mut Caller<'_, HostState>, ptr: i32, len: i32) -> Vec<u8> {
    let Some(memory) = caller.get_export("memory").and_then(|e| e.into_memory()) else {
        return Vec::new();
    };
    let data = memory.data(&caller);
    let start = (ptr.max(0) as usize).min(data.len());
    let end = start.saturating_add(len.max(0) as usize).min(data.len());
    data[start..end].to_vec()
}

fn write_bytes(caller: &mut Caller<'_, HostState>, ptr: i32, bytes: &[u8]) {
    if ptr == 0 {
        return;
    }
    if let Some(memory) = caller.get_export("memory").and_then(|e| e.into_memory()) {
        let data = memory.data_mut(caller);
        let start = ptr as usize;
        if start + bytes.len() <= data.len() {
            data[start..start + bytes.len()].copy_from_slice(bytes);
        }
    }
}

fn param_i32(params: &[Val], index: usize) -> i32 {
    match params.get(index) {
        Some(Val::I32(v)) => *v,
        Some(Val::I64(v)) => *v as i32,
        _ => 0,
    }
}

fn param_f64(params: &[Val], index: usize) -> f64 {
    match params.get(index) {
        Some(Val::F64(v)) => f64::from_bits(*v),
        Some(Val::F32(v)) => f32::from_bits(*v) as f64,
        Some(Val::I32(v)) => *v as f64,
        _ => 0.0,
    }
}

/// One numeric result cast to whatever the import declared.
fn results_for(ty: &wasmtime::FuncType, value: f64) -> Vec<Val> {
    ty.results()
        .map(|result| match result {
            ValType::I32 => Val::I32(value as i32),
            ValType::I64 => Val::I64(value as i64),
            ValType::F32 => Val::F32((value as f32).to_bits()),
            ValType::F64 => Val::F64(value.to_bits()),
            _ => Val::I32(0),
        })
        .collect()
}

fn dispatch(
    module: &str,
    name: &str,
    caller: &mut Caller<'_, HostState>,
    params: &[Val],
    ty: &wasmtime::FuncType,
) -> Result<Vec<Val>> {
    *caller.data_mut().calls.entry(name.to_owned()).or_default() += 1;
    if module == "wasi_snapshot_preview1" {
        return wasi_dispatch(name, caller, params, ty);
    }
    let value: f64 = match name {
        "get_aircraft_var_enum" => {
            let var = read_cstr(caller, param_i32(params, 0))?;
            caller.data_mut().store.aircraft_var_enum(&var) as f64
        }
        "get_unit_enum" => {
            let unit = read_cstr(caller, param_i32(params, 0))?;
            caller.data_mut().store.unit_enum(&unit) as f64
        }
        "register_named_variable" => {
            let var = read_cstr(caller, param_i32(params, 0))?;
            caller.data_mut().store.register_named_variable(&var) as f64
        }
        "check_named_variable" => {
            let var = read_cstr(caller, param_i32(params, 0))?;
            caller.data_mut().store.check_named_variable(&var) as f64
        }
        "get_named_variable_value" => caller
            .data_mut()
            .store
            .get_named_variable_value(param_i32(params, 0)),
        "set_named_variable_value" => {
            let id = param_i32(params, 0);
            let v = param_f64(params, 1);
            caller.data_mut().store.set_named_variable_value(id, v);
            0.0
        }
        "aircraft_varget" => {
            let (var_id, unit_id, index) = (
                param_i32(params, 0),
                param_i32(params, 1),
                param_i32(params, 2),
            );
            let state = &mut caller.data_mut().store;
            let var = state.aircraft_var_name(var_id).unwrap_or("").to_owned();
            let unit = state.unit_name(unit_id).unwrap_or("number").to_owned();
            if var.is_empty() {
                state.unwritten_reads.insert(format!("A:enum{var_id}"));
                0.0
            } else {
                state.get_simvar(&var, index, &unit)
            }
        }
        "aircraft_varset" => {
            let (var_id, unit_id, index) = (
                param_i32(params, 0),
                param_i32(params, 1),
                param_i32(params, 2),
            );
            let v = param_f64(params, 3);
            let state = &mut caller.data_mut().store;
            let var = state.aircraft_var_name(var_id).unwrap_or("").to_owned();
            let unit = state.unit_name(unit_id).unwrap_or("number").to_owned();
            if !var.is_empty() {
                state.set_simvar(&var, index, v, &unit);
            }
            0.0
        }
        "execute_calculator_code" => {
            let code = read_cstr(caller, param_i32(params, 0))?;
            let result = calc::execute(&mut caller.data_mut().store, &code);
            match result {
                Ok(v) => {
                    write_bytes(caller, param_i32(params, 1), &v.to_le_bytes());
                    write_bytes(caller, param_i32(params, 2), &(v as i32).to_le_bytes());
                    1.0
                }
                Err(_) => 0.0,
            }
        }
        "trigger_key_event" | "trigger_key_event_EX1" => {
            let id = param_i32(params, 0);
            let data = param_i32(params, 1) as f64;
            caller
                .data_mut()
                .store
                .trigger_key_event(&format!("KEY_EVENT_{id}"), data);
            1.0
        }
        "fsCommBusCall" => {
            let bus = read_cstr(caller, param_i32(params, 0))?;
            let bytes = read_bytes(caller, param_i32(params, 1), param_i32(params, 2));
            caller
                .data_mut()
                .store
                .commbus
                .push(CommBusMessage { name: bus, bytes });
            0.0
        }
        "fsCommBusRegister" | "fsCommBusRegisterToWasm" => {
            let bus = read_cstr(caller, param_i32(params, 0))?;
            caller.data_mut().store.commbus_listeners.push(bus);
            1.0
        }
        "fsCommBusUnregister" => 0.0,
        _ => {
            if caller.data().stub_unimplemented {
                caller.data_mut().stubbed.insert(name.to_owned());
                return Ok(results_for(ty, 0.0));
            }
            bail!("unimplemented MSFS gauge import: {name}");
        }
    };
    Ok(results_for(ty, value))
}

/// WASI preview1 basics: enough for a gauge runtime to start, log
/// and read the clock. No filesystem, no arguments, no environment.
/// Unknown WASI calls return ENOSYS (52) and are recorded stubbed.
fn wasi_dispatch(
    name: &str,
    caller: &mut Caller<'_, HostState>,
    params: &[Val],
    ty: &wasmtime::FuncType,
) -> Result<Vec<Val>> {
    let errno: i32 = match name {
        "fd_write" => {
            // iovs at params[1], count params[2], written ptr params[3]
            let iovs = param_i32(params, 1);
            let count = param_i32(params, 2);
            let mut written = 0i32;
            for i in 0..count.max(0) {
                let header = read_bytes(caller, iovs + i * 8, 8);
                if header.len() == 8 {
                    let ptr = i32::from_le_bytes(header[0..4].try_into().unwrap());
                    let len = i32::from_le_bytes(header[4..8].try_into().unwrap());
                    let bytes = read_bytes(caller, ptr, len);
                    written += bytes.len() as i32;
                    caller.data_mut().guest_output.extend_from_slice(&bytes);
                }
            }
            write_bytes(caller, param_i32(params, 3), &written.to_le_bytes());
            0
        }
        "fd_read" | "fd_pread" => {
            write_bytes(caller, param_i32(params, 3), &0i32.to_le_bytes());
            0
        }
        "args_sizes_get" | "environ_sizes_get" => {
            write_bytes(caller, param_i32(params, 0), &0i32.to_le_bytes());
            write_bytes(caller, param_i32(params, 1), &0i32.to_le_bytes());
            0
        }
        "args_get" | "environ_get" | "fd_close" | "fd_fdstat_get" | "fd_seek" | "fd_sync"
        | "fd_datasync" | "sched_yield" | "proc_raise" => 0,
        "clock_time_get" | "clock_res_get" => {
            let nanos = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos() as u64)
                .unwrap_or(0);
            write_bytes(caller, param_i32(params, 2), &nanos.to_le_bytes());
            0
        }
        "random_get" => {
            let len = param_i32(params, 1).max(0) as usize;
            let seed = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos() as u64)
                .unwrap_or(0x9e3779b97f4a7c15);
            let bytes: Vec<u8> = (0..len)
                .map(|i| (seed >> ((i % 8) * 8)) as u8 ^ (i as u8).wrapping_mul(31))
                .collect();
            write_bytes(caller, param_i32(params, 0), &bytes);
            0
        }
        "proc_exit" => bail!("gauge called proc_exit({})", param_i32(params, 0)),
        _ => {
            caller.data_mut().stubbed.insert(format!("wasi:{name}"));
            52 // ENOSYS
        }
    };
    Ok(results_for(ty, errno as f64))
}

impl GaugeHost {
    pub fn new() -> Result<Self> {
        Ok(Self {
            engine: Engine::default(),
        })
    }

    pub fn load(
        &self,
        bytes: &[u8],
        gauge_name: &str,
        store: SimStore,
        stub_unimplemented: bool,
    ) -> Result<Gauge> {
        let module = Module::new(&self.engine, bytes).context("compiling gauge module")?;
        let imports: Vec<String> = module
            .imports()
            .map(|import| format!("{}.{}", import.module(), import.name()))
            .collect();
        let exports: Vec<String> = module.exports().map(|e| e.name().to_owned()).collect();

        let mut linker = Linker::new(&self.engine);

        for import in module.imports() {
            let ExternType::Func(ty) = import.ty() else {
                bail!(
                    "unsupported gauge import {}.{}: not a function",
                    import.module(),
                    import.name()
                );
            };
            let name = import.name().to_owned();
            let module_name = import.module().to_owned();
            let func_ty = ty.clone();
            linker.func_new(
                import.module(),
                import.name(),
                ty,
                move |mut caller, params, results| {
                    let produced = dispatch(&module_name, &name, &mut caller, params, &func_ty)?;
                    results.copy_from_slice(&produced);
                    Ok(())
                },
            )?;
        }

        let state = HostState {
            store,
            guest_output: Vec::new(),
            stub_unimplemented,
            stubbed: BTreeSet::new(),
            calls: BTreeMap::new(),
        };
        let mut store = Store::new(&self.engine, state);
        let instance = linker
            .instantiate(&mut store, &module)
            .context("instantiating gauge module")?;
        let mut gauge = Gauge {
            store,
            instance,
            gauge_name: gauge_name.to_owned(),
            exports,
            imports,
        };
        if gauge.exports.iter().any(|e| e == "_initialize") {
            gauge.call_export("_initialize", &[])?;
        }
        Ok(gauge)
    }
}

impl Gauge {
    fn call_export(&mut self, name: &str, args: &[i32]) -> Result<Vec<Val>> {
        let func = self
            .instance
            .get_func(&mut self.store, name)
            .with_context(|| format!("gauge exports no {name}"))?;
        let ty = func.ty(&self.store);
        let params: Vec<Val> = ty
            .params()
            .enumerate()
            .map(|(i, param)| match param {
                ValType::I64 => Val::I64(args.get(i).copied().unwrap_or(0) as i64),
                ValType::F64 => Val::F64((args.get(i).copied().unwrap_or(0) as f64).to_bits()),
                ValType::F32 => Val::F32((args.get(i).copied().unwrap_or(0) as f32).to_bits()),
                _ => Val::I32(args.get(i).copied().unwrap_or(0)),
            })
            .collect();
        let mut results = vec![Val::I32(0); ty.results().len()];
        func.call(&mut self.store, &params, &mut results)
            .with_context(|| format!("calling {name}"))?;
        Ok(results)
    }

    pub fn callback(&mut self, service_id: i32) -> Result<()> {
        let name = format!("{}_gauge_callback", self.gauge_name);
        self.call_export(&name, &[0, service_id, 0])?;
        Ok(())
    }

    pub fn install(&mut self) -> Result<()> {
        self.callback(PANEL_SERVICE_PRE_INSTALL)?;
        self.callback(PANEL_SERVICE_POST_INSTALL)?;
        self.callback(PANEL_SERVICE_PRE_INITIALIZE)?;
        self.callback(PANEL_SERVICE_POST_INITIALIZE)
    }

    pub fn update(&mut self) -> Result<()> {
        self.callback(PANEL_SERVICE_PRE_UPDATE)?;
        self.callback(PANEL_SERVICE_POST_UPDATE)
    }

    pub fn kill(&mut self) -> Result<()> {
        self.callback(PANEL_SERVICE_PRE_KILL)?;
        self.callback(PANEL_SERVICE_POST_KILL)
    }

    pub fn mouse(&mut self, x: i32, y: i32, flags: i32) -> Result<()> {
        let name = format!("{}_mouse_callback", self.gauge_name);
        self.call_export(&name, &[0, x, y, flags])?;
        Ok(())
    }

    pub fn state(&self) -> &HostState {
        self.store.data()
    }

    pub fn state_mut(&mut self) -> &mut HostState {
        self.store.data_mut()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GAUGE_WAT: &str = r#"
(module
  (import "env" "register_named_variable" (func $reg (param i32) (result i32)))
  (import "env" "set_named_variable_value" (func $set (param i32 f64)))
  (import "env" "get_aircraft_var_enum" (func $var_enum (param i32) (result i32)))
  (import "env" "get_unit_enum" (func $unit_enum (param i32) (result i32)))
  (import "env" "aircraft_varget" (func $varget (param i32 i32 i32) (result f64)))
  (import "env" "execute_calculator_code" (func $calc (param i32 i32 i32 i32) (result i32)))
  (import "env" "trigger_key_event" (func $key (param i32 i32)))
  (import "env" "fsCommBusCall" (func $bus (param i32 i32 i32 i32)))
  (memory (export "memory") 1)
  (data (i32.const 0) "TEST_LVAR\00")
  (data (i32.const 32) "AIRSPEED INDICATED\00")
  (data (i32.const 64) "knots\00")
  (data (i32.const 96) "(A:AIRSPEED INDICATED, knots) 2 * (>L:CALC_OUT, number)\00")
  (data (i32.const 192) "TEST_BUS\00")
  (func (export "test_gauge_callback") (param i32 i32 i32) (result i32)
    (local $id i32)
    (local.set $id (call $reg (i32.const 0)))
    (call $set (local.get $id) (f64.const 42))
    (call $set (call $reg (i32.const 0))
      (call $varget (call $var_enum (i32.const 32)) (call $unit_enum (i32.const 64)) (i32.const 0)))
    (drop (call $calc (i32.const 96) (i32.const 256) (i32.const 264) (i32.const 272)))
    (call $key (i32.const 7) (i32.const 1))
    (call $bus (i32.const 192) (i32.const 0) (i32.const 4) (i32.const 0))
    (i32.const 1))
  (func (export "test_mouse_callback") (param i32 i32 i32 i32) (result i32) (i32.const 1)))
"#;

    #[test]
    fn synthetic_gauge_runs_against_store() {
        let host = GaugeHost::new().unwrap();
        let mut store = SimStore::new();
        store.set_simvar("AIRSPEED INDICATED", 0, 250.0, "knots");
        let mut gauge = host
            .load(GAUGE_WAT.as_bytes(), "test", store, false)
            .unwrap();
        gauge.install().unwrap();
        gauge.update().unwrap();
        gauge.mouse(10, 20, 1).unwrap();
        let state = gauge.state();
        assert_eq!(state.store.peek_lvar("TEST_LVAR", 0, "number"), Some(250.0));
        assert_eq!(state.store.peek_lvar("CALC_OUT", 0, "number"), Some(500.0));
        assert_eq!(state.store.key_events.len(), 6);
        assert_eq!(state.store.commbus.len(), 6);
        assert_eq!(state.store.commbus[0].name, "TEST_BUS");
    }

    #[test]
    fn unimplemented_import_traps_by_name() {
        let wat = r#"(module
          (import "env" "SimConnect_Open" (func $open (param i32 i32) (result i32)))
          (memory (export "memory") 1)
          (func (export "x_gauge_callback") (param i32 i32 i32) (result i32)
            (call $open (i32.const 0) (i32.const 0))))"#;
        let host = GaugeHost::new().unwrap();
        let mut gauge = host
            .load(wat.as_bytes(), "x", SimStore::new(), false)
            .unwrap();
        let err = gauge.install().unwrap_err();
        assert!(format!("{err:#}").contains("SimConnect_Open"), "{err:#}");

        let mut gauge = host
            .load(wat.as_bytes(), "x", SimStore::new(), true)
            .unwrap();
        gauge.install().unwrap();
        assert!(gauge.state().stubbed.contains("SimConnect_Open"));
    }
}
