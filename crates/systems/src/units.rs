//! MSFS unit names and conversion.
//!
//! A value is stored once, in the unit it was written with, and
//! converted on read when the reader asks for another unit of the
//! same dimension. Unknown units and cross-dimension reads return
//! the stored value unchanged, which is what behavior XML in the
//! wild relies on when it asks for `number` or `enum`.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dimension {
    Scalar,
    Length,
    Speed,
    VerticalSpeed,
    Angle,
    AngularRate,
    Pressure,
    Temperature,
    Mass,
    Volume,
    Flow,
    Force,
    Torque,
    Power,
    Frequency,
    Time,
    Voltage,
    Current,
    Resistance,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Unit {
    pub name: &'static str,
    pub dimension: Dimension,
    /// Multiply a value in this unit by `to_base` (plus `offset`)
    /// to get the dimension base unit.
    pub to_base: f64,
    pub offset: f64,
}

const fn u(name: &'static str, dimension: Dimension, to_base: f64) -> Unit {
    Unit {
        name,
        dimension,
        to_base,
        offset: 0.0,
    }
}

use Dimension::*;

static UNITS: &[Unit] = &[
    u("number", Scalar, 1.0),
    u("bool", Scalar, 1.0),
    u("boolean", Scalar, 1.0),
    u("enum", Scalar, 1.0),
    u("mask", Scalar, 1.0),
    u("percent", Scalar, 0.01),
    u("percent over 100", Scalar, 1.0),
    u("position", Scalar, 1.0),
    u("position 16k", Scalar, 1.0 / 16384.0),
    u("position 32k", Scalar, 1.0 / 32768.0),
    u("position 128", Scalar, 1.0 / 128.0),
    u("position 256", Scalar, 1.0 / 256.0),
    u("position 1k", Scalar, 1.0 / 1024.0),
    u("position 4k", Scalar, 1.0 / 4096.0),
    u("position 8k", Scalar, 1.0 / 8192.0),
    u("position 64k", Scalar, 1.0 / 65536.0),
    u("part", Scalar, 1.0),
    u("ratio", Scalar, 1.0),
    u("factor", Scalar, 1.0),
    u("scalar", Scalar, 1.0),
    u("g force", Scalar, 1.0),
    u("gforce", Scalar, 1.0),
    u("mach", Scalar, 1.0),
    u("feet", Length, 0.3048),
    u("foot", Length, 0.3048),
    u("meters", Length, 1.0),
    u("meter", Length, 1.0),
    u("metres", Length, 1.0),
    u("inches", Length, 0.0254),
    u("inch", Length, 0.0254),
    u("centimeters", Length, 0.01),
    u("millimeters", Length, 0.001),
    u("kilometers", Length, 1000.0),
    u("nautical miles", Length, 1852.0),
    u("nm", Length, 1852.0),
    u("miles", Length, 1609.344),
    u("yards", Length, 0.9144),
    u("knots", Speed, 0.514444),
    u("knot", Speed, 0.514444),
    u("meters per second", Speed, 1.0),
    u("feet per second", Speed, 0.3048),
    u("kilometers per hour", Speed, 1.0 / 3.6),
    u("miles per hour", Speed, 0.44704),
    u("feet per minute", VerticalSpeed, 0.00508),
    u("meters per minute", VerticalSpeed, 1.0 / 60.0),
    u("degrees", Angle, 1.0),
    u("degree", Angle, 1.0),
    u("radians", Angle, 57.29577951308232),
    u("radian", Angle, 57.29577951308232),
    u("grads", Angle, 0.9),
    u("degrees per second", AngularRate, 1.0),
    u("radians per second", AngularRate, 57.29577951308232),
    u("degrees per minute", AngularRate, 1.0 / 60.0),
    u("rpm", AngularRate, 6.0),
    u("percent rpm", Scalar, 1.0),
    u("inHg", Pressure, 33.8639),
    u("inches of mercury", Pressure, 33.8639),
    u("millibars", Pressure, 1.0),
    u("millibar", Pressure, 1.0),
    u("hectopascals", Pressure, 1.0),
    u("hPa", Pressure, 1.0),
    u("psi", Pressure, 68.9476),
    u("pounds per square inch", Pressure, 68.9476),
    u("pascal", Pressure, 0.01),
    u("pascals", Pressure, 0.01),
    u("kilopascal", Pressure, 10.0),
    u("mmHg", Pressure, 1.33322),
    u("celsius", Temperature, 1.0),
    u("fahrenheit", Temperature, 5.0 / 9.0),
    u("kelvin", Temperature, 1.0),
    u("rankine", Temperature, 5.0 / 9.0),
    u("pounds", Mass, 0.453592),
    u("pound", Mass, 0.453592),
    u("kilograms", Mass, 1.0),
    u("kilogram", Mass, 1.0),
    u("grams", Mass, 0.001),
    u("slugs", Mass, 14.5939),
    u("gallons", Volume, 3.78541),
    u("gallon", Volume, 3.78541),
    u("liters", Volume, 1.0),
    u("liter", Volume, 1.0),
    u("litres", Volume, 1.0),
    u("gallons per hour", Flow, 3.78541),
    u("pounds per hour", Flow, 0.453592),
    u("kilograms per hour", Flow, 1.0),
    u("liters per hour", Flow, 1.0),
    u("newtons", Force, 1.0),
    u("pounds force", Force, 4.44822),
    u("foot pounds", Torque, 1.35582),
    u("newton meters", Torque, 1.0),
    u("horsepower", Power, 745.7),
    u("watts", Power, 1.0),
    u("kilowatts", Power, 1000.0),
    u("hertz", Frequency, 1.0),
    u("hz", Frequency, 1.0),
    u("khz", Frequency, 1000.0),
    u("mhz", Frequency, 1_000_000.0),
    u("seconds", Time, 1.0),
    u("second", Time, 1.0),
    u("minutes", Time, 60.0),
    u("hours", Time, 3600.0),
    u("volts", Voltage, 1.0),
    u("volt", Voltage, 1.0),
    u("amperes", Current, 1.0),
    u("amps", Current, 1.0),
    u("ohms", Resistance, 1.0),
];

pub fn normalize_unit(name: &str) -> String {
    name.trim().to_lowercase().replace('_', " ")
}

pub fn lookup(name: &str) -> Option<Unit> {
    let want = normalize_unit(name);
    if want.is_empty() {
        return Some(UNITS[0]);
    }
    UNITS
        .iter()
        .find(|unit| normalize_unit(unit.name) == want)
        .map(|unit| {
            // Temperature offsets cannot live in the const table cleanly
            // for every spelling, so patch them here.
            let offset = match want.as_str() {
                "fahrenheit" => -32.0 * 5.0 / 9.0,
                "kelvin" => -273.15,
                "rankine" => -491.67 * 5.0 / 9.0,
                _ => 0.0,
            };
            Unit { offset, ..*unit }
        })
}

/// Convert `value` written in `from` to `to`. Returns the value
/// unchanged when either unit is unknown or the dimensions differ.
pub fn convert(value: f64, from: &str, to: &str) -> f64 {
    if normalize_unit(from) == normalize_unit(to) {
        return value;
    }
    let (Some(from), Some(to)) = (lookup(from), lookup(to)) else {
        return value;
    };
    if from.dimension != to.dimension {
        return value;
    }
    // Scalar percent family: stored percent reads as fraction in
    // percent over 100 and back, handled by to_base above.
    (value * from.to_base + from.offset - to.offset) / to.to_base
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converts_common_units() {
        assert!((convert(100.0, "knots", "meters per second") - 51.4444).abs() < 1e-3);
        assert!((convert(1.0, "percent over 100", "percent") - 100.0).abs() < 1e-9);
        assert!((convert(100.0, "percent", "percent over 100") - 1.0).abs() < 1e-9);
        assert!((convert(1013.25, "millibars", "inHg") - 29.921).abs() < 1e-2);
        assert!((convert(32.0, "fahrenheit", "celsius")).abs() < 1e-9);
        assert!((convert(212.0, "fahrenheit", "celsius") - 100.0).abs() < 1e-9);
        assert!((convert(std::f64::consts::PI, "radians", "degrees") - 180.0).abs() < 1e-9);
        assert_eq!(convert(5.0, "feet", "knots"), 5.0);
        assert_eq!(convert(5.0, "furlongs", "feet"), 5.0);
    }
}
