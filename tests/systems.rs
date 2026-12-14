//! Instrument-to-command comparisons with the assembled Luminary 099.
#[path = "systems/controls.rs"]
mod controls;

use std::io::Write;
use std::process::{Command, Stdio};

// compare saved rows offline and use a fresh process for larger live sweeps.
fn live(inputs: &str) -> Option<String> {
    let recorder = std::env::var_os("AGC_RECORDER")?;
    let mut process = Command::new(recorder)
        .arg(std::env::var_os("AGC_IMAGE").unwrap())
        .arg("--systems")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = process.stdin.take().unwrap();
    let result = std::thread::scope(|scope| {
        scope.spawn(move || stdin.write_all(inputs.as_bytes()).unwrap());
        process.wait_with_output().unwrap()
    });
    assert!(result.status.success());
    Some(String::from_utf8(result.stdout).unwrap())
}

fn compare(inputs: &str, expected: &str, rust: impl FnMut(&str) -> Vec<i64>) {
    let actual: Vec<_> = inputs.lines().map(rust).collect();
    assert_eq!(actual.len(), expected.lines().count());
    let mut errors = 0;
    for (i, ((values, reference), input)) in actual
        .iter()
        .zip(expected.lines())
        .zip(inputs.lines())
        .enumerate()
    {
        let reference: Vec<i64> = reference
            .split_whitespace()
            .map(|s| s.parse().unwrap())
            .collect();
        if *values != reference {
            if errors < 4 {
                eprintln!("Row {} {input}\nRust {values:?}\nAGC  {reference:?}", i + 1);
            }
            errors += 1;
        }
    }
    assert_eq!(errors, 0, "register mismatches in {} passes", actual.len());
}

#[path = "systems/navigation.rs"]
mod navigation;

#[path = "systems/radar.rs"]
mod radar;

fn body(angles: &[f64]) -> apollo11::Frame {
    let raw = apollo11::Vec3::new(angles[0], angles[1], angles[2]);
    apollo11::Frame::from_gimbals(raw * (std::f64::consts::PI / 16384.)).unwrap()
}

#[path = "systems/jets.rs"]
mod jets;

#[path = "systems/dsky.rs"]
mod dsky;

#[path = "systems/executive.rs"]
mod executive;

#[path = "systems/aim.rs"]
mod aim;
