use apollo11::{Program, Vec3};

// Regression tolerances for comparisons to yaAGC. See tests/README.md.
pub const ACCELERATION: f64 = 0.002;
pub const DIRECTION: f64 = 0.0005;
pub const WINDOW: f64 = 0.005;
pub const VERTICAL_ACCELERATION: f64 = 0.0001;
pub const VERTICAL_DIRECTION: f64 = 0.0001;

pub fn time_limit(agc_seconds: f64) -> f64 {
    if agc_seconds < 40.0 { 0.06 } else { 0.01 }
}

pub fn row<const N: usize>(line: &str) -> [f64; N] {
    let mut words = line.split_whitespace();
    let result = std::array::from_fn(|_| words.next().unwrap().parse::<f64>().unwrap());
    assert!(words.next().is_none() && result.iter().all(|v| v.is_finite()));
    result
}

pub fn vector(fields: &[f64], i: usize) -> Vec3 {
    Vec3::new(fields[i], fields[i + 1], fields[i + 2])
}

pub fn mode(number: f64) -> Program {
    match number {
        63. => Program::P63,
        64. => Program::P64,
        65. => Program::P65,
        _ => panic!("unexpected AGC program {number}"),
    }
}

// The recorder prints enough decimal places to recover every DP count.
// Restore those counts before normalizing the public directions.
pub fn decoded(value: f64, scale: f64) -> f64 {
    const DP: f64 = (1 << 28) as f64;
    (value * DP / scale).round() * scale / DP
}

pub fn decoded_direction(v: Vec3, scale: f64) -> Vec3 {
    Vec3::new(
        decoded(v.x, scale),
        decoded(v.y, scale),
        decoded(v.z, scale),
    )
    .unit()
    .unwrap()
}
