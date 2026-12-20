//! Synthetic MSFS gauge used to prove the WASM host. Build with
//! `cargo build --release --target wasm32-unknown-unknown` in this
//! directory; the host probe loads the resulting module as gauge
//! name `fixture`. Not part of the workspace.

use std::ffi::CString;
use std::os::raw::{c_char, c_int};

#[link(wasm_import_module = "env")]
extern "C" {
    fn register_named_variable(name: *const c_char) -> c_int;
    fn set_named_variable_value(id: c_int, value: f64);
    fn get_named_variable_value(id: c_int) -> f64;
    fn get_aircraft_var_enum(name: *const c_char) -> c_int;
    fn get_unit_enum(name: *const c_char) -> c_int;
    fn aircraft_varget(var: c_int, unit: c_int, index: c_int) -> f64;
    fn execute_calculator_code(
        code: *const c_char,
        result: *mut f64,
        iresult: *mut c_int,
        sresult: *mut *const c_char,
    ) -> c_int;
    fn trigger_key_event(event: c_int, data: u32);
    fn fsCommBusCall(name: *const c_char, buffer: *const u8, size: c_int, flags: c_int);
    fn fsCommBusRegister(name: *const c_char, callback: usize, context: usize) -> c_int;
}

fn cstr(text: &str) -> CString {
    CString::new(text).unwrap()
}

#[no_mangle]
pub extern "C" fn fixture_gauge_callback(_ctx: usize, service_id: c_int, _data: usize) -> bool {
    unsafe {
        let ran = register_named_variable(cstr("FIXTURE_RAN").as_ptr());
        set_named_variable_value(ran, get_named_variable_value(ran) + 1.0);

        // PRE_UPDATE is service 4 in the host.
        if service_id == 4 {
            let airspeed = aircraft_varget(
                get_aircraft_var_enum(cstr("AIRSPEED INDICATED").as_ptr()),
                get_unit_enum(cstr("knots").as_ptr()),
                0,
            );
            let seen = register_named_variable(cstr("FIXTURE_AIRSPEED").as_ptr());
            set_named_variable_value(seen, airspeed);

            let mut result = 0.0f64;
            let mut iresult = 0i32;
            execute_calculator_code(
                cstr("(A:PLANE ALTITUDE, feet) 1000 / (>L:FIXTURE_ALT_K, number)").as_ptr(),
                &mut result,
                &mut iresult,
                std::ptr::null_mut(),
            );
            trigger_key_event(7, 1);
            let payload = b"ping";
            fsCommBusCall(cstr("FIXTURE_BUS").as_ptr(), payload.as_ptr(), 4, 0);
            fsCommBusRegister(cstr("FIXTURE_BUS").as_ptr(), 0, 0);
        }
    }
    true
}

#[no_mangle]
pub extern "C" fn fixture_mouse_callback(_ctx: usize, x: c_int, y: c_int, _flags: c_int) -> bool {
    unsafe {
        let id = register_named_variable(cstr("FIXTURE_MOUSE_X").as_ptr());
        set_named_variable_value(id, (x + y) as f64);
    }
    true
}
