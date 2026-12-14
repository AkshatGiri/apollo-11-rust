use super::{compare, live};
use apollo11::{Frame, Guidance, Phase, Pilot, Sample, State, Vec3, simulation::SITE};
use std::fmt::Write;

fn target(line: &str) -> Vec<i64> {
    let mut fields = line.split_whitespace().skip(1);
    let elevation = fields.next().unwrap().parse().unwrap();
    let azimuth = fields.next().unwrap().parse().unwrap();
    let mut number = || fields.next().unwrap().parse::<f64>().unwrap();
    let mut vector = || Vec3::new(number(), number(), number());
    let position = vector();
    let y = vector();
    let x = y.cross(Vec3::Z).unit().unwrap();
    let body = Frame::from_xz(x, x.cross(y)).unwrap();
    let mut g = Guidance::new(Phase::Approach, 150., SITE, Vec3::ZERO, Frame::IDENTITY).unwrap();
    let mut nav = Sample {
        state: State {
            position: SITE + Vec3::new(2000., 0., -7000.),
            velocity: Vec3::new(-35., 0., 155.),
        },
        gravity: Vec3::X * (-1.62),
        mass: 8000.,
        body,
        thrust_acceleration: 3.,
    };
    g.step(0., nav, Pilot::Proceed).unwrap();
    nav.state.position = position;
    g.step(0., nav, Pilot::Redesignate { elevation, azimuth })
        .unwrap_or_else(|e| panic!("{line} {e:?}"));
    let v = g.site();
    [v.x, v.y, v.z].map(|x| (x * 16.).round() as i64).to_vec()
}

#[test]
fn crew_redesignation() {
    let input = include_str!("../yaagc/aim.in");
    let expected = include_str!("../yaagc/aim.txt");
    compare(input, expected, target);
    if let Some(out) = live(input) {
        assert_eq!(out, expected);
        let mut sweep = String::new();
        for i in 0..2000 {
            let el = i * 17 % 11 - 5;
            let az = i * 13 % 7 - 3;
            let x = 1_738_600 + i * 211 % 1300;
            let y = i * 17 % 1000 - 500;
            let z = i * 83 % 2700 - 8000;
            let y_axis = Frame::from_gimbals(Vec3::new(
                (i as f64).sin() * 0.6,
                0.1,
                ((i * 13) as f64).cos() * 0.3,
            ))
            .unwrap()
            .y();
            writeln!(
                sweep,
                "L {el} {az} {x} {y} {z} {} {} {}",
                y_axis.x, y_axis.y, y_axis.z
            )
            .unwrap();
        }
        compare(&sweep, &live(&sweep).unwrap(), target);
    }
}
