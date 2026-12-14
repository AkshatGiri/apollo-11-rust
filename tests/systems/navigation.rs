use super::{compare, live};
use apollo11::{Frame, Navigation, PipaCalibration, PipaInterval, Sample, State, Vec3};
use std::fmt::Write;

fn check(inputs: &str, expected: &str) {
    let mut solution = None;
    compare(inputs, expected, |line| {
        let (mode, args) = line.split_once(' ').unwrap();
        let mut data = args.split_whitespace().map(|s| s.parse::<f64>().unwrap());
        let mass = (mode != "A").then(|| data.next().unwrap());
        let counts = std::array::from_fn(|_| data.next().unwrap() as i16);
        let mut v = || {
            Vec3::new(
                data.next().unwrap(),
                data.next().unwrap(),
                data.next().unwrap(),
            )
        };
        if let Some(mass) = mass {
            let sample = Sample {
                state: State {
                    position: v(),
                    velocity: v(),
                },
                gravity: v(),
                mass,
                body: Frame::IDENTITY,
                thrust_acceleration: 0.,
            };
            solution = Some(Navigation::new(sample, 1737400., v()).unwrap());
        }
        let nav = solution.as_mut().unwrap();
        let interval = PipaInterval {
            counts,
            centiseconds: 200,
        };
        if mode == "I" {
            nav.advance_calibrated(
                interval,
                PipaCalibration {
                    bias: v(),
                    scale: v(),
                },
            )
            .unwrap();
        } else {
            nav.advance(interval).unwrap();
        }
        registers(nav)
    });
}

fn registers(nav: &Navigation) -> Vec<i64> {
    let fix = nav.sample(Frame::IDENTITY);
    let ticks = |v: f64, scale: f64| (v * 268435456. / scale).round() as i64;
    let mut r = vec![ticks(fix.mass, 65536.)];
    for (x, s) in [
        (fix.state.position, 16777216.),
        (fix.state.velocity, 12800.),
        (fix.gravity, 12800.),
        (nav.up(), 2.),
        (nav.rotation_correction(), 3200.),
    ] {
        r.extend([x.x, x.y, x.z].map(|v| ticks(v, s)));
    }
    r.extend([
        ticks(nav.speed(), 12800.),
        ticks(nav.altitude_rate(), 12800.),
        ticks(nav.altitude(), 16777216.),
    ]);
    r
}

#[test]
fn average_gravity_and_mass_monitor() {
    let inputs = include_str!("../yaagc/inertial.in");
    let expected = include_str!("../yaagc/inertial.txt");
    check(inputs, expected);
    if let Some(output) = live(inputs) {
        assert_eq!(output, expected);
        let mut sweep = String::new();
        for i in 0..1000 {
            let x = 1_737_500 + i * 113 % 15_000;
            let y = i * 373 % 18900 - 9000;
            let z = i * 929 % 410000 - 380000;
            let px = i * 73 % 510 - 130;
            let py = i * 41 % 79 - 39;
            let pz = 7 - i * 39 % 430;
            let vx = i * 3 % 350 - 65;
            let vz = i * 47 % 1620;
            let mass = 7150 + i * 83 % 7700;
            writeln!(sweep,"N {mass} {px} {py} {pz} {x} {y} {z} {vx} -1.72 {vz} -1.619 0.0008 0.203 0 -0.000002661699489 0").unwrap();
        }
        for n in 0..10 {
            writeln!(sweep,"I 7500 329 -5 12 1737900 30 -700 -2 1 -0.15 -1.62 0 0.0006 0 -0.000002661699489 0 -0.0003 0.00004 0.0001 -0.00001 -0.000027 0.000043").unwrap();
            for i in 0..99 {
                writeln!(
                    sweep,
                    "A {} {} {}",
                    319 + (i * 17 + n) % 10,
                    i % 3 - 1,
                    2 - i % 5
                )
                .unwrap();
            }
        }
        check(&sweep, &live(&sweep).unwrap());
    }
}

#[test]
fn invalid_instruments_leave_the_last_fix_intact() {
    let state = State {
        position: Vec3::X * 1_737_500.,
        velocity: -Vec3::X,
    };
    let sample = Sample {
        state,
        gravity: state.gravity().unwrap(),
        mass: 7500.,
        body: Frame::IDENTITY,
        thrust_acceleration: 0.,
    };
    let mut nav = Navigation::new(sample, 1737400., Vec3::ZERO).unwrap();
    let original = nav;
    assert!(nav.advance(PipaInterval::default()).is_err());
    assert!(
        nav.advance(PipaInterval {
            counts: [-16384, 0, 0],
            centiseconds: 200
        })
        .is_err()
    );
    let bad = PipaCalibration {
        bias: Vec3::X * f64::NAN,
        scale: Vec3::ZERO,
    };
    assert!(
        nav.advance_calibrated(
            PipaInterval {
                counts: [321, 0, 0],
                centiseconds: 200
            },
            bad
        )
        .is_err()
    );
    assert_eq!(nav, original);
}
