use super::{compare, live};
use apollo11::{Axis, Deadband, JetLaw};
use std::f64::consts::PI;
use std::fmt::Write;

fn run(line: &str) -> Vec<i64> {
    let data: Vec<i32> = line
        .split_whitespace()
        .skip(1)
        .map(|s| s.parse().unwrap())
        .collect();
    let db = match data[2] {
        109 => Deadband::Narrow,
        364 => Deadband::Powered,
        1820 => Deadband::Wide,
        _ => panic!(),
    };
    let axis = [Axis::P, Axis::U, Axis::V][(data[1] + 1) as usize];
    let model = JetLaw::new(f64::from(data[0]), db).unwrap();
    let factor = PI / 16384.;
    let pulse = model
        .pulse(
            axis,
            f64::from(data[3]) * factor,
            f64::from(data[4]) * factor / 4.,
        )
        .unwrap();
    let a = model.accelerations();
    let (q, r) = model.coefficients();
    let mut words = vec![];
    words.extend(
        [a.x, a.y, a.z, model.lateral_acceleration() / 2.]
            .map(|v| (v * 4. / factor).round() as i64),
    );
    words.extend([
        (q * 16384.) as i64,
        (r * 16384.) as i64,
        i64::from(pulse.switching_error),
        i64::from(pulse.ticks),
    ]);
    words
}

#[test]
fn powered_jet_law() {
    let input = include_str!("../yaagc/jets.in");
    let expected = include_str!("../yaagc/jets.txt");
    compare(input, expected, run);
    if let Some(out) = live(input) {
        assert_eq!(out, expected);
        let mut sweep = String::new();
        for i in 0..6000 {
            let m = 6500 + i * 239 % 9150;
            let axis = i % 3 - 1;
            let db = [109, 364, 1820][(i / 3 % 3) as usize];
            let angle = match i % 4 {
                0 => i * 359 % 25000 - 12500,
                1 => i * 37 % 2048 - 1024,
                _ => i * 31 % 600 - 300,
            };
            let rate = match (i / 4) % 4 {
                0 => i * 93 % 16000 - 8000,
                1 => i * 59 % 4096 - 2048,
                _ => i * 139 % 1800 - 900,
            };
            writeln!(sweep, "J {m} {axis} {db} {angle} {rate}").unwrap();
        }
        compare(&sweep, &live(&sweep).unwrap(), run);
    }
}

fn together(line: &str) -> Vec<i64> {
    let mut fields = line.split_whitespace().skip(1);
    let mass = fields.next().unwrap().parse().unwrap();
    let deadband = match fields.next().unwrap() {
        "109" => Deadband::Narrow,
        "364" => Deadband::Powered,
        "1820" => Deadband::Wide,
        _ => panic!(),
    };
    let mut word = || fields.next().unwrap().parse::<f64>().unwrap() * PI / 16384.;
    let mut triple = || apollo11::Vec3::new(word(), word(), word());
    let law = JetLaw::new(mass, deadband).unwrap();
    law.pulses(triple(), triple() * 0.25)
        .unwrap()
        .into_iter()
        .flat_map(|p| [i64::from(p.switching_error), i64::from(p.ticks)])
        .collect()
}

#[test]
fn three_axis_control() {
    let input = include_str!("../yaagc/couples.in");
    let expected = include_str!("../yaagc/couples.txt");
    compare(input, expected, together);
    if let Some(out) = live(input) {
        assert_eq!(out, expected);
        let mut sweep = String::new();
        let mut seed = 51u32;
        for i in 0..2000 {
            let m = 6500 + i * 239 % 9150;
            let db = [109, 364, 1820][i % 3];
            let limit = [400, 1024, 2049, 16383][i % 4];
            let mut sample = || {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 8) as i32 % (2 * limit + 1) - limit
            };
            writeln!(
                sweep,
                "K {m} {db} {} {} {} {} {} {}",
                sample(),
                sample(),
                sample(),
                sample(),
                sample(),
                sample()
            )
            .unwrap();
        }
        compare(&sweep, &live(&sweep).unwrap(), together);
    }
}
