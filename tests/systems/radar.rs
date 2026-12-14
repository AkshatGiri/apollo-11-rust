use super::{compare, live};
use apollo11::{
    Antenna, Beam, Frame, LandingRadar, Navigation, PipaInterval, Program, RadarDecision, Sample,
    State, Vec3, VelocityReading,
};
use std::fmt::Write;

fn solution(height: f64, velocity: Vec3) -> Navigation {
    let sample = Sample {
        state: State {
            position: Vec3::X * (1737400. + height),
            velocity,
        },
        gravity: -Vec3::X * 1.62,
        mass: 8000.,
        body: Frame::IDENTITY,
        thrust_acceleration: 0.,
    };
    Navigation::new(sample, 1737400., Vec3::ZERO).unwrap()
}

fn register(v: Vec3, scale: f64) -> [i64; 3] {
    [v.x, v.y, v.z].map(|x| (x * 268435456. / scale).round() as i64)
}

fn run(line: &str) -> Vec<i64> {
    let (mode, args) = line.split_once(' ').unwrap();
    let a: Vec<f64> = args
        .split_whitespace()
        .map(|s| s.parse().unwrap())
        .collect();
    let antenna = if a[0] == 1. {
        Antenna::Descent
    } else {
        Antenna::Hover
    };
    if mode == "B" {
        return [
            antenna.range_axis(),
            antenna.velocity_axis(Beam::X),
            antenna.velocity_axis(Beam::Y),
            antenna.velocity_axis(Beam::Z),
        ]
        .into_iter()
        .flat_map(|v| register(v, 2.))
        .collect();
    }
    let mut radar = LandingRadar::default();
    radar.antenna = antenna;
    radar.enabled = a[1] != 0.;
    if mode == "H" {
        let mut nav = solution(a[3], Vec3::ZERO);
        let update = radar
            .range(&mut nav, super::body(&a[4..]), a[2] as u32)
            .unwrap();
        let mut result = vec![
            (update.residual * 16.) as i64,
            i64::from(update.decision == RadarDecision::Rejected),
        ];
        result.extend(register(nav.state().position, 16777216.));
        return result;
    }

    assert_eq!(mode, "V");
    let mut nav = solution(250., Vec3::new(a[9], a[10], a[11]));
    let program = [
        Program::P63,
        Program::P64,
        Program::P65,
        Program::P66,
        Program::P67,
    ][a[3] as usize - 63];
    let beam = [Beam::Z, Beam::Y, Beam::X][a[4] as usize];
    let reading = VelocityReading {
        beam,
        sum: a[2] as i32,
        body: super::body(&a[13..]),
        at_sample: PipaInterval {
            counts: [a[6] as i16, a[7] as i16, a[8] as i16],
            centiseconds: a[5] as u16,
        },
    };
    let update = radar.velocity(&mut nav, program, reading).unwrap();
    let failed = update.decision == RadarDecision::Rejected;
    let mut result = vec![i64::from(failed), i64::from(failed && beam == Beam::Z)];
    result.extend(register(nav.state().velocity, 12800.));
    result
}

#[test]
fn landing_radar_beams_and_updates() {
    let input = include_str!("../yaagc/radar.in");
    let expected = include_str!("../yaagc/radar.txt");
    compare(input, expected, run);
    if let Some(output) = live(input) {
        assert_eq!(output, expected);
        let mut sweep = String::new();
        for i in 0..1000i32 {
            let position = i % 2 + 1;
            let h = (i * 241 % 15400) + 1;
            let divisor = if position == 1 { 0.235 } else { 0.308 };
            let count = (f64::from(h) / divisor).round() as i32;
            let reading = (count + i * 13 % 1401 - 700).max(0);
            let ax = i * 233 % 7000 - 3500;
            let ay = i * 337 % 2700 - 1350;
            let az = i * 103 % 800 - 400;
            writeln!(sweep, "H {position} 1 {reading} {h} {ax} {ay} {az}").unwrap();
        }
        for i in 0..1000i32 {
            let position = i % 2 + 1;
            let axis = i % 3;
            let beam = [Beam::Z, Beam::Y, Beam::X][axis as usize];
            let antenna = if position == 1 {
                Antenna::Descent
            } else {
                Antenna::Hover
            };
            let program = 63 + i % 5;
            let v = Vec3::new(f64::from(i * 71 % 79 - 45), 1.83, f64::from(i * 59 % 645));
            let ax = i * 311 % 32768 - 16384;
            let ay = i * 73 % 7600 - 3800;
            let az = i * 137 % 1500 - 750;
            let frame = super::body(&[ax as f64, ay as f64, az as f64]);
            let measured = v.dot(frame.unproject(antenna.velocity_axis(beam)));
            let count =
                (measured * 5. / beam.meters_per_second()).round() as i32 + i * 13 % 551 - 275;
            writeln!(
                sweep,
                "V {position} 1 {count} {program} {axis} 17 24 1 -15 {} {} {} {} {ax} {ay} {az}",
                v.x,
                v.y,
                v.z,
                v.norm()
            )
            .unwrap();
        }
        compare(&sweep, &live(&sweep).unwrap(), run);
    }
}

#[test]
fn repeated_failures_light_lamps_and_a_bad_z_suppresses_x() {
    let mut radar = LandingRadar::default();
    radar.enabled = true;
    radar.antenna = Antenna::Hover;
    let mut nav = solution(100., Vec3::ZERO);
    let original = nav;
    for light in [false, true] {
        let result = radar.range(&mut nav, Frame::IDENTITY, 1000).unwrap();
        assert_eq!(result.decision, RadarDecision::Rejected);
        assert_eq!(radar.altitude_warning(), light);
        assert_eq!(nav, original);
    }
    let reading = |beam, sum| VelocityReading {
        beam,
        sum,
        body: Frame::IDENTITY,
        at_sample: PipaInterval::default(),
    };
    for light in [false, true] {
        let result = radar
            .velocity(&mut nav, Program::P64, reading(Beam::Z, 1000))
            .unwrap();
        assert_eq!(result.decision, RadarDecision::Rejected);
        assert_eq!(radar.velocity_warning(), light);
        assert_eq!(nav, original);
    }
    let x = reading(Beam::X, 10);
    let result = radar.velocity(&mut nav, Program::P64, x).unwrap();
    assert_eq!(result.decision, RadarDecision::SkipX);
    assert!(!radar.velocity_warning());
    assert_eq!(nav, original);
    let result = radar.velocity(&mut nav, Program::P64, x).unwrap();
    assert_eq!(result.decision, RadarDecision::Applied);
    assert_ne!(nav.state().velocity, original.state().velocity);
    let result = radar.range(&mut nav, Frame::IDENTITY, 340).unwrap();
    assert_eq!(result.decision, RadarDecision::Applied);
    assert!(!radar.altitude_warning());
    assert_ne!(nav.state().position, original.state().position);
    assert_eq!(nav.altitude(), original.altitude());
    nav.finish_cycle().unwrap();
    assert!(nav.altitude() > original.altitude());
    assert_eq!(nav.altitude_rate(), original.altitude_rate());
    assert_eq!(nav.speed(), original.speed());
}

// Isolate R12's memory of earlier readings from the vehicle dynamics.
fn history(line: &str) -> Vec<i64> {
    let mut words = line.split_whitespace();
    assert_eq!(words.next(), Some("F"));
    let mut radar = LandingRadar::default();
    radar.antenna = Antenna::Hover;
    radar.enabled = words.next().unwrap() == "1";
    let mut nav = solution(100., Vec3::ZERO);
    let mut result = Vec::new();
    for axis in words.next().unwrap().chars() {
        let count = words.next().unwrap().parse::<i32>().unwrap();
        let state = if axis == 'H' {
            radar
                .range(&mut nav, Frame::IDENTITY, count as u32)
                .unwrap();
            register(nav.state().position, 16777216.)
        } else {
            let beam = match axis {
                'X' => Beam::X,
                'Y' => Beam::Y,
                'Z' => Beam::Z,
                _ => panic!("invalid beam"),
            };
            let reading = VelocityReading {
                beam,
                sum: count,
                body: Frame::IDENTITY,
                at_sample: PipaInterval::default(),
            };
            radar.velocity(&mut nav, Program::P64, reading).unwrap();
            register(nav.state().velocity, 12800.)
        };
        result.push(i64::from(radar.altitude_warning()) + 2 * i64::from(radar.velocity_warning()));
        result.extend(state);
    }
    assert!(words.next().is_none());
    result
}

#[test]
fn tracking_history_with_and_without_radar_corrections() {
    let input = include_str!("../yaagc/tracking.in");
    let expected = include_str!("../yaagc/tracking.txt");
    compare(input, expected, history);
    if let Some(output) = live(input) {
        assert_eq!(output, expected);
        let mut sweep = String::new();
        let mut seed = 0x19690720u32;
        let mut random = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            seed >> 8
        };
        for i in 0..1000 {
            let axes: String = (0..12)
                .map(|_| b"HXYZ"[(random() % 4) as usize] as char)
                .collect();
            write!(sweep, "F {} {axes}", i % 2).unwrap();
            for axis in axes.chars() {
                let count = match (axis, random() % 2) {
                    ('H', 1) => 1000,
                    ('H', _) => 300 + (random() % 61) as i32,
                    (_, 1) => 1000,
                    _ => (random() % 31) as i32 - 15,
                };
                write!(sweep, " {count}").unwrap();
            }
            sweep.push('\n');
        }
        compare(&sweep, &live(&sweep).unwrap(), history);
    }
}
