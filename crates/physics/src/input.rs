//! Joystick input. Axis shaping is pure and tested; the Linux reader
//! speaks the kernel joystick API (/dev/input/jsN, 8 byte events) on a
//! thread so the sim loop never blocks on hardware.

use crate::sim::Controls;

#[derive(Clone, Copy, Debug)]
pub struct AxisMap {
    pub axis: usize,
    pub invert: bool,
    pub deadzone: f64,
    pub expo: f64,
}

impl AxisMap {
    pub fn new(axis: usize) -> Self {
        Self {
            axis,
            invert: false,
            deadzone: 0.04,
            expo: 0.25,
        }
    }
    pub fn apply(&self, raw: f64) -> f64 {
        let mut v = raw.clamp(-1.0, 1.0);
        if self.invert {
            v = -v;
        }
        let mag = v.abs();
        if mag <= self.deadzone {
            return 0.0;
        }
        let scaled = (mag - self.deadzone) / (1.0 - self.deadzone);
        let shaped = (1.0 - self.expo) * scaled + self.expo * scaled.powi(3);
        shaped * v.signum()
    }
}

#[derive(Clone, Debug)]
pub struct JoystickMapping {
    pub roll: AxisMap,
    pub pitch: AxisMap,
    pub rudder: AxisMap,
    pub throttle: AxisMap,
    pub brake_button: Option<usize>,
    pub gear_button: Option<usize>,
    pub flap_up_button: Option<usize>,
    pub flap_down_button: Option<usize>,
}

impl Default for JoystickMapping {
    fn default() -> Self {
        // Common stick layout: X roll, Y pitch (pull is +Y on most
        // sticks, which is already pull positive here), twist rudder,
        // slider throttle where -1 is idle.
        Self {
            roll: AxisMap::new(0),
            pitch: AxisMap::new(1),
            rudder: AxisMap::new(2),
            throttle: AxisMap {
                axis: 3,
                invert: false,
                deadzone: 0.0,
                expo: 0.0,
            },
            brake_button: Some(0),
            gear_button: Some(1),
            flap_up_button: Some(2),
            flap_down_button: Some(3),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct JoystickState {
    pub axes: Vec<f64>,
    pub buttons: Vec<bool>,
}

impl JoystickState {
    fn axis(&self, map: &AxisMap) -> f64 {
        map.apply(self.axes.get(map.axis).copied().unwrap_or(0.0))
    }
    fn button(&self, b: Option<usize>) -> bool {
        b.and_then(|i| self.buttons.get(i).copied())
            .unwrap_or(false)
    }

    /// Fold raw hardware state into controls. Gear and flaps are
    /// handled by the caller on button edges; here they only report
    /// through the returned edge flags.
    pub fn controls(&self, map: &JoystickMapping, base: &Controls) -> Controls {
        let mut c = *base;
        c.aileron = self.axis(&map.roll);
        c.elevator = self.axis(&map.pitch);
        c.rudder = self.axis(&map.rudder);
        c.steering = c.rudder;
        let t = self.axes.get(map.throttle.axis).copied().unwrap_or(-1.0);
        c.throttle = ((t + 1.0) * 0.5).clamp(0.0, 1.0);
        c.brakes = if self.button(map.brake_button) {
            1.0
        } else {
            0.0
        };
        c
    }
}

/// One kernel joystick event: u32 time, i16 value, u8 type, u8 number.
/// Type 0x01 button, 0x02 axis, 0x80 init flag ORed in.
pub fn decode_js_event(bytes: &[u8; 8], state: &mut JoystickState) {
    let value = i16::from_le_bytes([bytes[4], bytes[5]]) as f64;
    let kind = bytes[6] & 0x7f;
    let number = bytes[7] as usize;
    match kind {
        0x01 => {
            if state.buttons.len() <= number {
                state.buttons.resize(number + 1, false);
            }
            state.buttons[number] = value != 0.0;
        }
        0x02 => {
            if state.axes.len() <= number {
                state.axes.resize(number + 1, 0.0);
            }
            state.axes[number] = (value / 32767.0).clamp(-1.0, 1.0);
        }
        _ => {}
    }
}

#[cfg(target_os = "linux")]
pub struct JoystickReader {
    rx: std::sync::mpsc::Receiver<JoystickState>,
    latest: JoystickState,
}

#[cfg(target_os = "linux")]
impl JoystickReader {
    pub fn open(path: &str) -> std::io::Result<Self> {
        use std::io::Read;
        let mut file = std::fs::File::open(path)?;
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut state = JoystickState::default();
            let mut buf = [0u8; 8];
            while file.read_exact(&mut buf).is_ok() {
                decode_js_event(&buf, &mut state);
                if tx.send(state.clone()).is_err() {
                    break;
                }
            }
        });
        Ok(Self {
            rx,
            latest: JoystickState::default(),
        })
    }

    pub fn poll(&mut self) -> &JoystickState {
        while let Ok(state) = self.rx.try_recv() {
            self.latest = state;
        }
        &self.latest
    }
}
