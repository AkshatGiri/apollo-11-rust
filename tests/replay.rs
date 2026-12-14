//! Compare a fixed sequence of navigation samples with Luminary 099.
//! tests/verify.sh adds live runs with transformed inputs and the current demo.
mod common;
use apollo11::simulation;
use common::{decoded, decoded_direction, mode, row, vector};

use apollo11::{Command, Frame, Guidance, Pass, Phase, Pilot, Program, Sample, State, Vec3};
use std::ffi::OsStr;
use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::Write;
use std::process::Command as Process;

const TRACE: &str = include_str!("yaagc/navigation.txt");
const ORIGINAL: &str = include_str!("yaagc/descent.txt");
const PRIOR_SITES: &str = "target/yaagc/prior_sites.txt";

struct Step {
    cs: f64,
    frame: Frame,
    site: Vec3,
    pass: Pass,
    next: Program,
}

fn run_rust(inputs: &str) -> Vec<Step> {
    let mut trace = inputs.lines();
    let init = row::<17>(trace.next().unwrap());
    assert_eq!(init[0], 0.);
    let frame = Frame::from_xz(vector(&init, 8), vector(&init, 14)).unwrap();
    assert!((frame.y() - vector(&init, 11)).norm() < 1e-12);
    let mut g = Guidance::new(
        Phase::Braking,
        init[1],
        vector(&init, 2),
        vector(&init, 5),
        frame,
    )
    .unwrap();

    let mut steps = Vec::new();
    let mut last_cs = 0.;
    for (index, line) in trace.enumerate() {
        let input = row::<17>(line);
        let [cs, mass, ..] = input;
        assert!(if index == 0 { cs == 0. } else { cs > last_cs });
        let x = vector(&input, 11);
        let body = Frame::from_xz(x, x.cross(vector(&input, 14))).unwrap();
        let nav = Sample {
            state: State {
                position: vector(&input, 2),
                velocity: vector(&input, 5),
            },
            gravity: vector(&input, 8),
            mass,
            body,
            thrust_acceleration: 0.0, // Only P66 reads the measured acceleration.
        };
        let pass = g
            .step((cs - last_cs) / 100., nav, Pilot::Auto)
            .unwrap_or_else(|e| panic!("guidance failed at {cs} cs: {e}"));
        last_cs = cs;
        steps.push(Step {
            cs,
            frame: g.frame(),
            site: g.site(),
            pass,
            next: g.program(),
        });
    }
    assert_eq!(steps.len(), 343);
    steps
}

fn run_agc(recorder: &OsStr, inputs: &str, args: &[&str]) -> String {
    let mut process = Process::new(recorder);
    process
        .arg(std::env::var_os("AGC_IMAGE").unwrap())
        .args(args);
    let output = process.stdin(File::open(inputs).unwrap()).output().unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let text = String::from_utf8(output.stdout).unwrap();
    if args[0] != "--replay" {
        let mut burn = text.lines().skip(usize::from(args[0] == "--demo"));
        assert!(
            burn.all(|line| line.contains('\t')),
            "missing live registers"
        );
    }
    text
}

#[derive(Default)]
struct Results {
    different_mode: usize,
    different_next: usize,
    outside_limits: usize,
    max_site: f64,
    first_precision_error: Option<f64>,
}

// Additional live outputs. Rebuild the orthonormal public frame from the
// AGC's stored X and Z rows, just as the library does after CGCALC.
fn check_display_and_frame(name: &str, step: &Step, detail: [f64; 11]) {
    let cs = step.cs;
    if step.pass.program == Program::P64 {
        assert_eq!(
            step.pass.lpd_angle,
            Some(detail[9] as i16),
            "{name} LOOKANGL at {cs} cs"
        );
        assert_eq!(
            f64::from(step.pass.redesignation_seconds),
            detail[0],
            "{name} TREDES at {cs} cs"
        );
    }
    if let Some(time) = step.pass.display_time {
        assert_eq!(time, detail[10] as i32, "{name} TTFDISP at {cs} cs");
    }
    assert_eq!(
        step.pass.slant_range, detail[1],
        "{name} RANGEDSP at {cs} cs"
    );
    assert_eq!(
        step.pass.horizontal_speed,
        decoded(detail[2], 12800.),
        "{name} VHORIZ at {cs} cs"
    );
    let reference = Frame::from_xz(
        decoded_direction(vector(&detail, 3), 2.),
        decoded_direction(vector(&detail, 6), 2.),
    )
    .unwrap();
    assert!(
        (step.frame.x() - reference.x()).norm() < 1e-12,
        "{name} CG X at {cs} cs"
    );
    assert!(
        (step.frame.z() - reference.z()).norm() < 1e-12,
        "{name} CG Z at {cs} cs"
    );
}

fn compare(name: &str, steps: &[Step], recorded: &str, csv: &mut impl Write) -> Results {
    let mut results = Results::default();
    let mut previous = None;
    assert_eq!(recorded.lines().count(), steps.len());
    for (step, line) in steps.iter().zip(recorded.lines()) {
        let values = match line.split_once('\t') {
            Some((values, detail)) => {
                check_display_and_frame(name, step, row::<11>(detail));
                values
            }
            None => line,
        };
        let output = row::<14>(values);
        assert_eq!(step.cs, output[0]);
        let seconds = apollo11::TRIM_TIME + step.cs / 100.0;
        let (rust, original) = (step.pass.program, mode(output[1]));
        let (next, scheduled) = (step.next, mode(output[2]));
        if matches!(name, "independent" | "demo") && previous != Some((rust, original)) {
            println!("{name} at {seconds} s    Rust {rust:?}    AGC {original:?}");
        }
        previous = Some((rust, original));
        let Command::Automatic {
            acceleration,
            direction,
            window,
        } = step.pass.command
        else {
            panic!("unexpected pilot mode at {seconds} s");
        };
        let drift = (step.site - vector(&output, 8)).norm();
        let agc_accel = decoded(output[4], 625.);
        let thrust = (acceleration - agc_accel).abs();
        let axis = (direction - decoded_direction(vector(&output, 5), 625.)).norm();
        let rust_t = step.pass.time_to_go;
        let agc_t = (original != Program::P65).then(|| decoded(output[3], 1310.72));
        let dt = rust_t.zip(agc_t).map(|(a, b)| (a - b).abs());
        let dw = window
            .filter(|_| agc_t.is_some())
            .map(|w| (w - decoded_direction(vector(&output, 11), 2.)).norm());
        assert!(drift.is_finite() && thrust.is_finite() && axis.is_finite());
        assert!(dt.is_none_or(f64::is_finite) && dw.is_none_or(f64::is_finite));
        let outside = if rust != original {
            None
        } else if rust == Program::P65 {
            assert!(rust_t.is_none() && window.is_none());
            Some(thrust > common::VERTICAL_ACCELERATION || axis > common::VERTICAL_DIRECTION)
        } else {
            Some(
                dt.unwrap() > common::time_limit(output[3])
                    || thrust > common::ACCELERATION
                    || axis > common::DIRECTION
                    || dw.unwrap() > common::WINDOW,
            )
        };
        results.different_mode += usize::from(rust != original);
        results.different_next += usize::from(next != scheduled);
        results.outside_limits += usize::from(outside == Some(true));
        results.max_site = results.max_site.max(drift);
        let exact = step.site == vector(&output, 8)
            && acceleration == agc_accel
            && rust_t == agc_t
            && axis < 1e-12
            && window.is_some() == agc_t.is_some()
            && dw.is_none_or(|error| error < 1e-12);
        if !exact {
            results.first_precision_error.get_or_insert(seconds);
        }
        let field = |v: Option<f64>| v.map(|x| format!("{x:.9}")).unwrap_or_default();
        writeln!(
            csv,
            "{name},{seconds},{rust:?},{original:?},{next:?},{scheduled:?},{drift:.9},{:.9},{:.9},\
             {acceleration:.9},{:.9},{thrust:.9},{axis:.9},{},{},{},{},{},{exact}",
            step.site.z,
            output[10],
            agc_accel,
            field(rust_t),
            field(agc_t),
            field(dt),
            field(dw),
            outside.map(|b| b.to_string()).unwrap_or_default(),
        )
        .unwrap();
    }
    if !name.starts_with("variation ") || results.first_precision_error.is_some() {
        println!(
            "{name}    {} of {} active modes match, {} next-mode differences, {} passes outside limits, max site difference {:.3} m",
            steps.len() - results.different_mode,
            steps.len(),
            results.different_next,
            results.outside_limits,
            results.max_site
        );
    }
    results
}

fn assert_matches(name: &str, results: Results) {
    assert_eq!(
        (
            results.different_mode,
            results.different_next,
            results.outside_limits
        ),
        (0, 0, 0),
        "{name} active mode, scheduled mode or numerical output differs"
    );
    assert_eq!(
        results.first_precision_error, None,
        "{name} first register discrepancy at burn second"
    );
}

// Rotate all inertial vectors together. This exercises mixed signs,
// crossrange motion and the frame cutoff with no further saved outputs.
fn rotated_trace([a, b, c]: [f64; 3]) -> String {
    let (sa, ca) = a.sin_cos();
    let (sb, cb) = b.sin_cos();
    let (sc, cc) = c.sin_cos();
    let rotate = |v: Vec3| {
        let v = Vec3::new(v.x, ca * v.y - sa * v.z, sa * v.y + ca * v.z);
        let v = Vec3::new(cb * v.x + sb * v.z, v.y, cb * v.z - sb * v.x);
        Vec3::new(cc * v.x - sc * v.y, sc * v.x + cc * v.y, v.z)
    };
    let mut rotated = String::new();
    for (i, line) in TRACE.lines().enumerate() {
        let r = row::<17>(line);
        let mut vectors = [2, 5, 8, 11, 14].map(|j| rotate(vector(&r, j)));
        if i == 0 {
            let frame = Frame::from_xz(vectors[2], vectors[4]).unwrap();
            vectors[2..].copy_from_slice(&[frame.x(), frame.y(), frame.z()]);
        } else {
            let x = vectors[3];
            let frame = Frame::from_xz(x, x.cross(vectors[4])).unwrap();
            vectors[3..].copy_from_slice(&[frame.x(), frame.y()]);
        }
        write!(rotated, "{} {}", r[0], r[1]).unwrap();
        write_vectors(&mut rotated, &vectors);
    }
    rotated
}

// Exercise off-grid inputs, crossrange motion, centisecond rollovers
// and different thrust limits. Fixed LCG seeds make failures reproducible.
fn perturbed_trace(mut seed: u32) -> String {
    let mut vary = |amount: f64| {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        amount * (2. * f64::from(seed) / f64::from(u32::MAX) - 1.)
    };
    let mass_fraction = 1. + vary(0.35);
    let mut inputs = String::new();
    for (index, line) in TRACE.lines().enumerate() {
        let mut r = row::<17>(line);
        if index == 0 {
            r[1] += vary(40.); // time-to-go seed
            r[5] += vary(5e-8);
            r[7] += vary(1e-8);
        } else {
            if index > 1 {
                r[0] += vary(4.).round();
            }
            r[1] *= mass_fraction;
            r[2] += vary(0.5);
            r[3] += vary(3.);
            r[4] += vary(0.4);
            for v in &mut r[5..8] {
                *v += vary(0.035);
            }
            for g in &mut r[8..11] {
                *g += vary(0.0004);
            }
        }
        write!(inputs, "{} {}", r[0], r[1]).unwrap();
        write_vectors(&mut inputs, &[2, 5, 8, 11, 14].map(|j| vector(&r, j)));
    }
    inputs
}

fn check_variant(recorder: &OsStr, csv: &mut impl Write, label: &str, inputs: &str) {
    // Leave the last input on disk for inspection if this check fails.
    let path = "target/yaagc/variant.txt";
    fs::write(path, inputs).unwrap();
    let original = run_agc(recorder, path, &["--detailed"]);
    let steps = run_rust(inputs);
    assert_matches(label, compare(label, &steps, &original, csv));
}

fn check_variants(recorder: &OsStr, csv: &mut impl Write) {
    // Radians around X, Y and Z respectively. The final two cases also
    // exercise a positive residual with a -0 high divisor and TTF = -375.
    let rotations = [
        [0.45, 0., 0.],
        [0.6, 0.033, 0.025],
        [-0.389, 0.21, -0.002],
        [-0.713, -0.01, 0.02],
        [1.39, -0.002, 0.13],
        [-0.1, 0.78, 0.5],
        [
            -1.3425605875745799,
            -0.13456917171944593,
            -0.19243434807898496,
        ],
        [
            -0.5056262134384415,
            -0.14156306884263015,
            -0.42372642572787234,
        ],
    ];
    for (i, angles) in rotations.into_iter().enumerate() {
        check_variant(
            recorder,
            csv,
            &format!("rotation {}", i + 1),
            &rotated_trace(angles),
        );
    }
    for seed in 1..=100 {
        check_variant(
            recorder,
            csv,
            &format!("variation {seed}"),
            &perturbed_trace(seed),
        );
    }
    println!("All 100 perturbed traces agree at register precision.");
}

// Supply the current demo's coast and powered states to the original.
// Each controller computes its own ignition correction and carries its own
// guidance memory forward. Only the Rust commands drive the simulation.
fn check_demo(recorder: &OsStr, csv: &mut impl Write) {
    use simulation::{MASS, ROTATION, SITE, coast, descent};
    let mut coast_rows = String::new();
    let plan = apollo11::plan_ignition(SITE, ROTATION, MASS, |time| {
        let state = coast(time)?;
        write!(coast_rows, "{}", (time * 100.).round()).unwrap();
        write_vectors(
            &mut coast_rows,
            &[state.position, state.velocity, state.gravity()?],
        );
        Ok(state)
    })
    .unwrap();
    let mut inputs = format!("{} {MASS}", plan.iterations);
    write_vectors(&mut inputs, &[SITE, ROTATION]);
    inputs.push_str(&coast_rows);

    let mut steps = Vec::new();
    descent(plan, |time, sample, pass, guidance, _| {
        let cs = (time - apollo11::TRIM_TIME) * 100.;
        write!(inputs, "{cs} {}", sample.mass).unwrap();
        write_vectors(
            &mut inputs,
            &[
                sample.state.position,
                sample.state.velocity,
                sample.gravity,
                sample.body.x(),
                sample.body.y(),
            ],
        );
        steps.push(Step {
            cs,
            frame: guidance.frame(),
            site: guidance.site(),
            pass,
            next: guidance.program(),
        });
    })
    .unwrap();
    assert_eq!(steps.first().unwrap().pass.program, Program::P63);
    assert_eq!(steps.last().unwrap().pass.program, Program::P65);
    let path = "target/yaagc/demo.txt";
    fs::write(path, inputs).unwrap();
    let original = run_agc(recorder, path, &["--demo"]);
    let (ignition, burn) = original.split_once('\n').unwrap();
    let result = row::<5>(ignition);
    assert!((plan.time - result[0] / 100.).abs() < 1e-12);
    assert!((plan.direction - decoded_direction(vector(&result, 1), 12800.)).norm() < 1e-12);
    assert_eq!(plan.out_of_plane, result[4]);
    assert_matches("demo", compare("demo", &steps, burn, csv));
}

fn write_vectors(line: &mut String, vectors: &[Vec3]) {
    for v in vectors {
        write!(line, " {} {} {}", v.x, v.y, v.z).unwrap();
    }
    line.push('\n');
}

#[test]
fn replay_luminary() {
    fs::create_dir_all("target/yaagc").unwrap();
    let mut csv = std::io::BufWriter::new(File::create("target/yaagc/replay.csv").unwrap());
    writeln!(csv, "run,burn_s,rust_mode,agc_mode,rust_next,agc_next,site_error_m,rust_site_z_m,agc_site_z_m,\
                   rust_accel,agc_accel,accel_error,axis_error,rust_time_s,agc_time_s,time_error_s,window_error,outside_limits,precision_match").unwrap();
    let steps = run_rust(TRACE);
    let recorder = std::env::var_os("AGC_RECORDER");
    let live = recorder
        .as_ref()
        .map(|r| run_agc(r, "tests/yaagc/navigation.txt", &["--detailed"]));
    let results = compare(
        "independent",
        &steps,
        live.as_deref().unwrap_or(ORIGINAL),
        &mut csv,
    );
    if let Some(ref recorder) = recorder {
        // Feeding Rust's pre-pass LAND into the AGC only helps diagnose
        // accumulated error. This control is never scored.
        let mut file = File::create(PRIOR_SITES).unwrap();
        let mut p = vector(&row::<17>(TRACE.lines().next().unwrap()), 2);
        for step in &steps {
            writeln!(file, "{} {} {}", p.x, p.y, p.z).unwrap();
            p = step.site;
        }
        let control = run_agc(
            recorder,
            "tests/yaagc/navigation.txt",
            &["--replay", PRIOR_SITES],
        );
        compare("shared_site", &steps, &control, &mut csv);
    }
    assert_matches("independent", results);
    if let Some(recorder) = recorder {
        check_variants(&recorder, &mut csv);
        check_demo(&recorder, &mut csv);
    }
    csv.flush().unwrap();
    println!("Per-pass differences in target/yaagc/replay.csv");
}
