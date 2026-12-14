use super::{compare, live};
use apollo11::{
    Command, Frame, Guidance, PULSES_PER_NEWTON, Phase, Pilot, PipaInterval, RateReadings, Sample,
    State, Throttle, Vec3,
};
use std::fmt::Write;

const SITE: Vec3 = Vec3::new(1_737_400.0, 0.0, 0.0);

fn check(inputs: &str, expected: &str) {
    let mut throttle = Throttle::default();
    let mut guidance =
        Guidance::new(Phase::Approach, 50., SITE, Vec3::ZERO, Frame::IDENTITY).unwrap();
    let mut rate_mode = false;
    compare(inputs, expected, |line| {
        let (mode, args) = line.split_once(' ').unwrap();
        let data = args
            .split_whitespace()
            .map(|s| s.parse::<f64>().unwrap())
            .collect::<Vec<_>>();
        let (mass, elapsed, delay) = (data[0], data[1] / 100., data[2] / 100.);
        let mut output = vec![];
        let pulse = if mode == "R" {
            let v = |i| Vec3::new(data[i], data[i + 1], data[i + 2]);
            let nav = Sample {
                state: State {
                    position: v(12),
                    velocity: v(15),
                },
                gravity: v(18),
                mass,
                body: super::body(&data[24..]),
                thrust_acceleration: 0.,
            };
            if !rate_mode {
                // A P67 handoff captures -2 m/s just before the first reading.
                let mut entry = nav;
                entry.state = State {
                    position: SITE + Vec3::X * 30.,
                    velocity: Vec3::X * -2.,
                };
                guidance.step(0., entry, Pilot::ManualThrottle).unwrap();
                guidance.step(0., entry, Pilot::Auto).unwrap();
            }
            let interval = |i: usize, cs: f64| PipaInterval {
                counts: std::array::from_fn(|j| data[i + j] as i16),
                centiseconds: cs as u16,
            };
            let readings = RateReadings {
                since_navigation: interval(6, data[4]),
                since_control: interval(9, data[5]),
                bias: v(21),
            };
            let pilot = Pilot::AttitudeHold {
                clicks: data[3] as i16,
            };
            let result = guidance
                .step_p66(elapsed, nav, pilot, readings, &throttle)
                .unwrap();
            let Command::RateOfDescent {
                target_rate,
                acceleration,
            } = result.pass.command
            else {
                panic!()
            };
            let ticks = |value: f64, scale: f64| (value * 268435456. / scale).round() as i64;
            output.extend([
                ticks(target_rate, 12800.),
                ticks(result.pass.altitude_rate, 12800.),
                ticks(result.measured_acceleration(), 625.),
                ticks(acceleration, 625.),
                ticks(result.pass.altitude, 16777216.),
                ticks(result.pass.horizontal_speed, 12800.),
            ]);
            throttle.update_p66(&result, elapsed, delay).unwrap()
        } else {
            assert_eq!(mode, "T");
            let command = Command::Automatic {
                acceleration: data[3],
                direction: Vec3::X,
                window: None,
            };
            throttle
                .update(command, mass, data[4] * mass, elapsed, delay)
                .unwrap()
                .unwrap()
        };
        rate_mode = mode == "R";
        let weight = throttle.force_correction(0.) * PULSES_PER_NEWTON * 16384.;
        output.extend([i64::from(pulse), weight.round() as i64]);
        output
    });
}

#[test]
fn consecutive_throttle_and_rate_passes() {
    let inputs = include_str!("../yaagc/controls.in");
    let expected = include_str!("../yaagc/controls.txt");
    check(inputs, expected);
    if let Some(output) = live(inputs) {
        assert_eq!(output, expected);
        let mut sweep = String::new();
        for i in 0..1000 {
            let mass = 6800 + (i * 1613) % 8200;
            let gap = [200, 200, 299, 300, 301][i % 5];
            let request = 0.5 + (i * 139 % 450) as f64 / 100.;
            let measured = 2. + (i * 73 % 200) as f64 / 100.;
            writeln!(sweep, "T {mass} {gap} {} {request} {measured}", 18 + i % 35).unwrap();
        }
        for i in 0..1000i32 {
            let mass = 8100 - i;
            let clicks = [1, 0, 1, -1, 0, -1][i as usize % 6];
            let age = [0, 100, 200, 101, 199][i as usize % 5];
            let x = 135 + i * 37 % 55;
            let y = (i * 17 % 19) - 9;
            let z = (i * 23 % 31) - 15;
            let rx = 1_737_450 + i * 79 % 300;
            let ry = i * 139 % 3000 - 1500;
            let rz = i * 41 % 2400 - 1200;
            let cs = 97 + i % 7;
            let delay = 21 + i % 24;
            let ax = i * 131 % 6000 - 3000;
            let ay = i * 337 % 4700 - 2350;
            let az = i * 103 % 800 - 400;
            writeln!(sweep, "R {mass} {cs} {delay} {clicks} {age} {cs} {} {} {} {x} {y} {z} {rx} {ry} {rz} -2.22 1.01 -4.28 -1.623 0.001 -0.002 0.0002 -0.0001 0.0003 {ax} {ay} {az}",
                x * age / 100,y * age / 100,z * age / 100).unwrap();
        }
        check(&sweep, &live(&sweep).unwrap());
        eprintln!("Verified 2,000 more THROTTLE and RODCOMP passes.");
    }
}
