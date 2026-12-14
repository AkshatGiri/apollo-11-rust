//! Replay complete synthetic sensor histories in the assembled Luminary image.
use apollo11::dsky::{Dsky, Key};
use apollo11::executive::{Alarm, Job};
use apollo11::simulation::{Flight, MASS, ROTATION, SITE, coast, pilot_step};
use apollo11::{
    Antenna, Beam, Command, Frame, PULSES_PER_NEWTON, Pilot, Program, Vec3, plan_ignition,
};
use std::fmt::Write;
use std::process::{Command as Process, Stdio};

fn vector(input: &mut String, v: Vec3) {
    write!(input, " {} {} {}", v.x, v.y, v.z).unwrap();
}
fn angles(input: &mut String, frame: Frame) {
    let v = frame.gimbals();
    for x in [v.x, v.y, v.z] {
        write!(
            input,
            " {}",
            (x * 16384. / std::f64::consts::PI).round() as i32
        )
        .unwrap();
    }
}

fn start(f: &Flight) -> String {
    let mut rows = String::new();
    let plan = plan_ignition(SITE, ROTATION, MASS, |time| {
        let s = coast(time)?;
        write!(rows, "\n{}", (time * 100.).round()).unwrap();
        for v in [s.position, s.velocity, s.gravity()?] {
            vector(&mut rows, v);
        }
        Ok(s)
    })
    .unwrap();
    let mut input = format!("{} {MASS}", plan.iterations);
    vector(&mut input, SITE);
    vector(&mut input, ROTATION);
    input.push_str(&rows);
    let n = f.navigation().sample(f.body());
    write!(input, "\n{} {}", n.mass, n.thrust_acceleration).unwrap();
    for v in [
        n.state.position,
        n.state.velocity,
        n.gravity,
        f.navigation().up(),
    ] {
        vector(&mut input, v);
    }
    let nav = f.navigation();
    writeln!(
        input,
        " {} {} {}",
        nav.speed(),
        nav.altitude_rate(),
        nav.altitude()
    )
    .unwrap();
    input
}

fn sensors(f: &Flight, input: &mut String) {
    let record = f.record();
    let radar = f.readings();
    let pos = if radar.antenna == Antenna::Descent {
        1
    } else {
        2
    };
    let (pitch, roll, clicks) = match record.pilot {
        Pilot::Redesignate { elevation, azimuth } => (elevation, azimuth, 0),
        Pilot::AttitudeHold { clicks } => (0, 0, clicks),
        _ => (0, 0, 0),
    };
    let proceed = i32::from(record.pilot == Pilot::Proceed);
    let manual = i32::from(record.pilot == Pilot::ManualThrottle);
    write!(
        input,
        "{} {pos} {proceed} {pitch} {roll} {clicks} {manual}",
        f.executive().clock()
    )
    .unwrap();
    angles(input, f.body());
    if let Some(interval) = record.navigation {
        let [x, y, z] = interval.counts;
        let height = radar.range_count.map_or(-1, |n| n as i32);
        write!(input, " {x} {y} {z} {height}").unwrap();
        if let Some(v) = radar.velocity_sample {
            let axis = match v.beam {
                Beam::X => 2,
                Beam::Y => 1,
                Beam::Z => 0,
            };
            let [a, b, c] = v.at_sample.counts;
            write!(
                input,
                " {axis} {} {} {a} {b} {c}",
                v.sum, v.at_sample.centiseconds
            )
            .unwrap();
            angles(input, v.body);
        } else {
            input.push_str(" -1");
        }
    }
    if let Some(rate) = record.rate {
        let [x, y, z] = rate.since_control.counts;
        write!(input, " {x} {y} {z}").unwrap();
    }
    input.push('\n');
}

// The linked recorder prints double-precision quantities as integer
// register counts. Steering has a separate scale and is compared as a unit
// direction because the interface passes vectors on to the attitude loop.
const FIELDS: [&str; 28] = [
    "time",
    "MASS",
    "R.x",
    "R.y",
    "R.z",
    "V.x",
    "V.y",
    "V.z",
    "GDT/2.x",
    "GDT/2.y",
    "GDT/2.z",
    "MODREG",
    "/AFC/",
    "TTF/8 or VDGVERT",
    "LAND.x or HDOTDISP",
    "LAND.y or altitude",
    "LAND.z",
    "PIF output",
    "FWEIGHT",
    "VHORIZ",
    "TREDES",
    "LOOKANGL",
    "TTFDISP",
    "RANGEDSP",
    "FAILREG",
    "FAILREG+1",
    "FAILREG+2",
    "HFLSHFLG/VFLSHFLG",
];

struct Expected {
    words: Vec<i64>,
    command: Command,
    relays: [u16; 10],
    noun68: [u16; 10],
    jets: Vec<[i64; 6]>,
}

fn registers(f: &Flight) -> Expected {
    let fix = f.navigation().sample(f.body());
    let ticks = |v: f64, scale: f64| (v * 268435456. / scale).round() as i64;
    let mut out = vec![f.executive().clock() as i64, ticks(fix.mass, 65536.)];
    for (v, s) in [
        (fix.state.position, 16777216.),
        (fix.state.velocity, 12800.),
        (fix.gravity, 12800.),
    ] {
        out.extend([v.x, v.y, v.z].map(|x| ticks(x, s)));
    }
    let p = f.pass();
    out.push(match p.program {
        Program::P63 => 63,
        Program::P64 => 64,
        Program::P65 => 65,
        Program::P66 => 66,
        Program::P67 => 67,
    });
    out.push(ticks(p.command.acceleration().unwrap_or_default(), 625.));
    if !matches!(p.command, Command::Automatic { .. }) {
        let target_rate = match p.command {
            Command::RateOfDescent { target_rate, .. } => target_rate,
            _ => 0.,
        };
        out.extend([
            ticks(target_rate, 12800.),
            ticks(p.altitude_rate, 12800.),
            ticks(p.altitude, 16777216.),
            0,
        ]);
    } else {
        out.push(ticks(-p.time_to_go.unwrap_or(0.), 1310.72));
        let site = f.site();
        out.extend([site.x, site.y, site.z].map(|x| ticks(x, 16777216.)));
    }
    out.extend([
        i64::from(f.record().throttle_pulses.unwrap_or_default()),
        (f.force_correction() * PULSES_PER_NEWTON * 16384.).round() as i64,
        ticks(p.horizontal_speed, 12800.),
    ]);
    out.extend([
        i64::from(p.redesignation_seconds),
        i64::from(p.lpd_angle.unwrap_or_default()),
        i64::from(p.display_time.unwrap_or_default()),
        if matches!(p.command, Command::Automatic { .. }) {
            ticks(p.slant_range, 16777216.)
        } else {
            0
        },
    ]);
    out.extend(f.executive().alarms().map(i64::from));
    out.push(i64::from(f.radar().altitude_warning()) + 2 * i64::from(f.radar().velocity_warning()));
    assert_eq!(out.len(), FIELDS.len());
    let mut keys = Dsky::default();
    let mut copy = *f;
    for key in [Key::Noun, Key::Digit(6), Key::Digit(8), Key::Enter] {
        keys.press(&mut copy, key);
    }
    let panel = keys.panel(&copy);
    assert_eq!(panel.display.noun, "68");
    assert!(!panel.operator_error);
    Expected {
        words: out,
        command: p.command,
        relays: Dsky::default().panel(f).display.relays(),
        noun68: panel.display.relays(),
        jets: Vec::new(),
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Profile {
    Automatic,
    Crew,
    Manual,
    Recovery,
}

impl Profile {
    fn name(self) -> &'static str {
        match self {
            Self::Automatic => "automatic",
            Self::Crew => "crew",
            Self::Manual => "manual",
            Self::Recovery => "recovery",
        }
    }

    fn fly(self, f: &mut Flight, manual_passes: usize) {
        let p = f.pass();
        let action = match self {
            Self::Automatic => Pilot::Auto,
            Self::Manual if f.record().pilot == Pilot::Proceed => Pilot::Redesignate {
                elevation: 1,
                azimuth: 1,
            },
            Self::Manual if p.program == Program::P64 && p.altitude < 70. => {
                f.manual_throttle(Some(0.30)).unwrap();
                Pilot::Auto
            }
            Self::Manual if p.program == Program::P67 && manual_passes < 2 => Pilot::Auto,
            Self::Crew | Self::Manual | Self::Recovery => {
                pilot_step(f).unwrap();
                return;
            }
        };
        f.advance(action).unwrap();
    }
}

// Replay the held target at 100 ms intervals to expose the individual
// attitude and rate errors. The identical end attitude and rate check
// ties these samples to the controller actually used by the plant.
fn jets(before: &Flight, after: &Flight, input: &mut String) -> Vec<[i64; 6]> {
    let mut controller = *before.autopilot();
    if before.pass().program == Program::P66 {
        // The pilot sets a tilt at the start of this interval.
        controller.point(after.autopilot().target());
    }
    let steps = ((after.time() - before.time()) * 10.).ceil() as usize;
    writeln!(input, "{steps}").unwrap();
    let mut samples = Vec::new();
    for _ in 0..steps {
        let encode = |v: f64| {
            (v * 16384. / std::f64::consts::PI)
                .round()
                .clamp(-16383., 16383.) as i32
        };
        let a = controller.error();
        let rate = controller.rate() * 4.;
        let [p, q, r, dp, dq, dr] = [a.x, a.y, a.z, rate.x, rate.y, rate.z].map(encode);
        writeln!(input, "{p} {q} {r} {dp} {dq} {dr}").unwrap();
        controller
            .step(before.navigation().autopilot_mass())
            .unwrap();
        let pulses = controller.pulses();
        samples.push(std::array::from_fn(|j| {
            let p = pulses[j / 2];
            i64::from(if j % 2 == 0 {
                p.switching_error
            } else {
                p.ticks
            })
        }));
    }
    // Integration can stop partway through the final pulse at contact.
    if after.contact().is_none() {
        assert_eq!(controller.body(), after.body());
        assert_eq!(controller.rate(), after.autopilot().rate());
    }
    samples
}

fn compare(label: &str, report: &str, expected: &[Expected]) {
    // First line is the ignition result, scored separately in replay.rs.
    let mut rows = report.lines().skip(1).map(|line| {
        line.split_whitespace()
            .map(|v| v.parse().unwrap())
            .collect::<Vec<i64>>()
    });
    let mut cycles = 0;
    for (i, rust) in expected.iter().enumerate() {
        let agc = rows.next().expect("missing flight pass");
        let relays = FIELDS.len() + 6;
        assert_eq!(agc.len(), relays + 10);
        for (j, name) in FIELDS.iter().enumerate() {
            assert_eq!(
                rust.words[j],
                agc[j],
                "{label} pass {} at {} cs, {name}",
                i + 1,
                agc[0]
            );
        }
        assert_eq!(
            rust.relays.map(i64::from),
            agc[relays..],
            "{label} pass {} at {} cs, PINBALL",
            i + 1,
            agc[0]
        );
        if let Command::Automatic {
            direction, window, ..
        } = rust.command
        {
            let vector = |j: usize| {
                Vec3::new(agc[j] as f64, agc[j + 1] as f64, agc[j + 2] as f64)
                    .unit()
                    .unwrap()
            };
            let check = |field, v: Vec3, j| {
                let error = (v - vector(j)).norm();
                assert!(
                    error < 1e-12,
                    "{label} pass {} at {} cs, {field} differs by {error:e}",
                    i + 1,
                    agc[0]
                );
            };
            check("UNFC", direction, FIELDS.len());
            if let Some(window) = window {
                check("UNWC", window, FIELDS.len() + 3);
            }
        }
        let noun68 = rows.next().expect("missing N68");
        assert_eq!(
            rust.noun68.map(i64::from).as_slice(),
            noun68,
            "{label} pass {} at {} cs, N68",
            i + 1,
            agc[0]
        );
        for (j, jets) in rust.jets.iter().enumerate() {
            let original = rows.next().expect("missing jet commands");
            assert_eq!(
                &jets[..],
                original,
                "{label} pass {}, jet cycle {j} at {} cs",
                i + 1,
                agc[0]
            );
            cycles += 1;
        }
    }
    assert!(rows.next().is_none());
    eprintln!(
        "Verified {} connected {label} flight passes and {cycles} jet cycles.",
        expected.len()
    );
}

fn run(profile: Profile) {
    let label = profile.name();
    let mut f = Flight::new().unwrap();
    f.enable_radar(true);
    let mut input = start(&f);
    let mut expected = Vec::new();
    let mut modes = Vec::new();
    let mut manual_passes = 0;
    for _ in 0..500 {
        let mode = f.pass().program;
        if modes.last() != Some(&mode) {
            modes.push(mode);
        }
        if mode == Program::P67 {
            manual_passes += 1;
            assert!(f.record().throttle_pulses.is_none());
        }
        sensors(&f, &mut input);
        let mut row = registers(&f);
        // Inject the load after scoring the completed pass. The last
        // two failures fall just before and after the separate rate job.
        let event = match (profile, f.time() as u32) {
            (Profile::Recovery, 300 | 342 | 522 | 556 | 660) => Some(Alarm::NoCore),
            (Profile::Recovery, 510 | 671) => Some(Alarm::NoVac),
            _ => None,
        };
        writeln!(input, "{}", event.map_or(0, |a| a as u16)).unwrap();
        if let Some(alarm) = event {
            let next = f
                .executive()
                .waiting()
                .find(|&(_, job)| job == Job::Servicer)
                .unwrap();
            assert_eq!(f.overload(alarm), alarm);
            assert!(f.executive().waiting().eq([next]));
        }
        let before = f;
        profile.fly(&mut f, manual_passes);
        row.jets = jets(&before, &f, &mut input);
        expected.push(row);
        if f.contact().is_some() {
            break;
        }
    }
    use Program::{P63, P64, P65, P66, P67};
    match profile {
        Profile::Automatic => assert_eq!(modes, [P63, P64, P65]),
        Profile::Crew => assert_eq!(modes, [P63, P64, P66]),
        Profile::Recovery => {
            assert_eq!(modes, [P63, P64, P66]);
            assert_eq!(f.executive().restarts(), 7);
            assert_eq!(f.executive().alarms(), [0o1202, 0o1202, 0o41201]);
        }
        Profile::Manual => {
            assert_eq!(modes, [P63, P64, P67, P66]);
            assert_eq!(manual_passes, 2);
        }
    }
    let td = f.contact().expect("no contact");
    eprintln!(
        "{label} landed at {:.2} s, {:.3} m/s, {:.2} m from site",
        td.time,
        td.speed(),
        td.miss()
    );
    assert!(td.speed() < 1.);
    let Some(recorder) = std::env::var_os("AGC_RECORDER") else {
        return;
    };
    std::fs::create_dir_all("target/yaagc").unwrap();
    let path = format!("target/yaagc/{label}.in");
    std::fs::write(&path, input).unwrap();
    let result = Process::new(recorder)
        .arg(std::env::var_os("AGC_IMAGE").unwrap())
        .arg("--flight")
        .stdin(Stdio::from(std::fs::File::open(&path).unwrap()))
        .output()
        .unwrap();
    let report = String::from_utf8(result.stdout).unwrap();
    std::fs::write(format!("target/yaagc/{label}.txt"), &report).unwrap();
    assert!(
        result.status.success(),
        "{} at {label} row {}",
        String::from_utf8_lossy(&result.stderr),
        report.lines().count()
    );
    compare(label, &report, &expected);
}

#[test]
fn automatic_sensor_replay() {
    run(Profile::Automatic)
}
#[test]
fn pilot_sensor_replay() {
    run(Profile::Crew)
}
#[test]
fn redesignation_and_manual_throttle_replay() {
    run(Profile::Manual)
}

#[test]
fn overloaded_sensor_replay() {
    run(Profile::Recovery)
}
