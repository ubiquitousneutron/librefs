//! SimVar, LVar and named variable store.
//!
//! One store is shared by every host: behavior XML calculator code,
//! WASM gauges through the MSFS gauge ABI, and HTML instruments
//! through the SimVar JS API. Names are case insensitive and an
//! optional `:index` suffix selects an indexed variable, matching
//! `(A:ENG N1 RPM:1, percent)` and `SimVar.GetSimVarValue`.
//!
//! Reading a variable that was never written returns 0 and records
//! the name in `unwritten_reads`, so a probe run can list exactly
//! which sim state a gauge wanted that nobody provided yet.

use crate::units;
use std::collections::{BTreeMap, BTreeSet, HashMap};

#[derive(Debug, Clone)]
pub struct Var {
    pub value: f64,
    pub unit: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct KeyEvent {
    pub name: String,
    pub data: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CommBusMessage {
    pub name: String,
    pub bytes: Vec<u8>,
}

#[derive(Debug, Default)]
pub struct SimStore {
    simvars: HashMap<String, Var>,
    lvars: HashMap<String, Var>,
    /// register_named_variable ids, stable for the store lifetime.
    named_ids: HashMap<String, i32>,
    named_names: Vec<String>,
    /// get_aircraft_var_enum / get_unit_enum registries for the
    /// WASM host. Ids are ours, assigned in first-seen order; a
    /// gauge that hardcodes SDK enum values instead of asking by
    /// name will read the wrong variable, which the probe log
    /// makes visible.
    aircraft_var_enums: HashMap<String, i32>,
    aircraft_var_names: Vec<String>,
    unit_enums: HashMap<String, i32>,
    unit_names: Vec<String>,
    pub key_events: Vec<KeyEvent>,
    pub commbus: Vec<CommBusMessage>,
    pub commbus_listeners: Vec<String>,
    pub html_events: Vec<String>,
    pub unwritten_reads: BTreeSet<String>,
    pub writes: BTreeMap<String, u64>,
}

pub fn normalize_name(name: &str) -> String {
    name.trim().to_uppercase().replace('_', " ")
}

/// Split `ENG N1 RPM:1` into name and index. A trailing `:digits`
/// is the index; anything else stays part of the name.
pub fn split_index(name: &str) -> (String, i32) {
    let name = normalize_name(name);
    if let Some((base, index)) = name.rsplit_once(':') {
        if let Ok(index) = index.trim().parse::<i32>() {
            return (base.trim().to_owned(), index);
        }
    }
    (name, 0)
}

fn key(name: &str, index: i32) -> String {
    let (base, embedded) = split_index(name);
    let index = if embedded != 0 { embedded } else { index };
    if index == 0 {
        base
    } else {
        format!("{base}:{index}")
    }
}

impl SimStore {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_simvar(&mut self, name: &str, index: i32, value: f64, unit: &str) {
        let key = key(name, index);
        *self.writes.entry(format!("A:{key}")).or_default() += 1;
        self.simvars.insert(
            key,
            Var {
                value,
                unit: unit.to_owned(),
            },
        );
    }

    pub fn get_simvar(&mut self, name: &str, index: i32, unit: &str) -> f64 {
        let key = key(name, index);
        match self.simvars.get(&key) {
            Some(var) => units::convert(var.value, &var.unit, unit),
            None => {
                self.unwritten_reads.insert(format!("A:{key}"));
                0.0
            }
        }
    }

    pub fn peek_simvar(&self, name: &str, index: i32, unit: &str) -> Option<f64> {
        self.simvars
            .get(&key(name, index))
            .map(|var| units::convert(var.value, &var.unit, unit))
    }

    pub fn set_lvar(&mut self, name: &str, index: i32, value: f64, unit: &str) {
        let key = key(name, index);
        *self.writes.entry(format!("L:{key}")).or_default() += 1;
        self.lvars.insert(
            key,
            Var {
                value,
                unit: unit.to_owned(),
            },
        );
    }

    pub fn get_lvar(&mut self, name: &str, index: i32, unit: &str) -> f64 {
        let key = key(name, index);
        match self.lvars.get(&key) {
            Some(var) => units::convert(var.value, &var.unit, unit),
            None => {
                self.unwritten_reads.insert(format!("L:{key}"));
                0.0
            }
        }
    }

    pub fn peek_lvar(&self, name: &str, index: i32, unit: &str) -> Option<f64> {
        self.lvars
            .get(&key(name, index))
            .map(|var| units::convert(var.value, &var.unit, unit))
    }

    /// LVars are the named variables of the gauge ABI: registering
    /// `A32NX_FCU_ALT` and reading `(L:A32NX_FCU_ALT, feet)` hit
    /// the same slot.
    pub fn register_named_variable(&mut self, name: &str) -> i32 {
        let key = key(name, 0);
        if let Some(id) = self.named_ids.get(&key) {
            return *id;
        }
        let id = self.named_names.len() as i32;
        self.named_ids.insert(key.clone(), id);
        self.named_names.push(key);
        id
    }

    pub fn check_named_variable(&self, name: &str) -> i32 {
        self.named_ids.get(&key(name, 0)).copied().unwrap_or(-1)
    }

    pub fn named_variable_name(&self, id: i32) -> Option<&str> {
        self.named_names.get(id as usize).map(String::as_str)
    }

    pub fn get_named_variable_value(&mut self, id: i32) -> f64 {
        match self.named_names.get(id as usize).cloned() {
            Some(name) => self.get_lvar(&name, 0, "number"),
            None => 0.0,
        }
    }

    pub fn set_named_variable_value(&mut self, id: i32, value: f64) {
        if let Some(name) = self.named_names.get(id as usize).cloned() {
            self.set_lvar(&name, 0, value, "number");
        }
    }

    pub fn aircraft_var_enum(&mut self, name: &str) -> i32 {
        let key = key(name, 0);
        if let Some(id) = self.aircraft_var_enums.get(&key) {
            return *id;
        }
        let id = self.aircraft_var_names.len() as i32;
        self.aircraft_var_enums.insert(key.clone(), id);
        self.aircraft_var_names.push(key);
        id
    }

    pub fn aircraft_var_name(&self, id: i32) -> Option<&str> {
        self.aircraft_var_names.get(id as usize).map(String::as_str)
    }

    pub fn unit_enum(&mut self, name: &str) -> i32 {
        let key = units::normalize_unit(name);
        if let Some(id) = self.unit_enums.get(&key) {
            return *id;
        }
        let id = self.unit_names.len() as i32;
        self.unit_enums.insert(key.clone(), id);
        self.unit_names.push(key);
        id
    }

    pub fn unit_name(&self, id: i32) -> Option<&str> {
        self.unit_names.get(id as usize).map(String::as_str)
    }

    pub fn trigger_key_event(&mut self, name: &str, data: f64) {
        self.key_events.push(KeyEvent {
            name: normalize_name(name),
            data,
        });
    }

    pub fn simvar_count(&self) -> usize {
        self.simvars.len()
    }

    pub fn lvar_count(&self) -> usize {
        self.lvars.len()
    }

    /// Sorted snapshot for probe logs and the HTML bridge.
    pub fn snapshot(&self) -> Vec<(String, f64, String)> {
        let mut out: Vec<_> = self
            .simvars
            .iter()
            .map(|(k, v)| (format!("A:{k}"), v.value, v.unit.clone()))
            .chain(
                self.lvars
                    .iter()
                    .map(|(k, v)| (format!("L:{k}"), v.value, v.unit.clone())),
            )
            .collect();
        out.sort_by(|a, b| a.0.cmp(&b.0));
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn indexed_and_unit_converted() {
        let mut store = SimStore::new();
        store.set_simvar("AIRSPEED INDICATED", 0, 250.0, "knots");
        assert!(
            (store.get_simvar("airspeed indicated", 0, "meters per second") - 128.6).abs() < 0.1
        );
        store.set_simvar("ENG N1 RPM:1", 0, 85.0, "percent");
        assert!((store.get_simvar("ENG N1 RPM", 1, "percent over 100") - 0.85).abs() < 1e-9);
        assert_eq!(store.get_simvar("ENG N1 RPM", 2, "percent"), 0.0);
        assert!(store.unwritten_reads.contains("A:ENG N1 RPM:2"));
    }

    #[test]
    fn named_variables_are_lvars() {
        let mut store = SimStore::new();
        let id = store.register_named_variable("A32NX_FCU_ALT");
        assert_eq!(id, store.register_named_variable("a32nx fcu alt"));
        store.set_named_variable_value(id, 10000.0);
        assert_eq!(store.get_lvar("A32NX_FCU_ALT", 0, "number"), 10000.0);
        assert_eq!(store.check_named_variable("NOPE"), -1);
    }
}
