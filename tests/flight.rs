//! Closed-loop checks using the instrument model, jet dynamics and real program handoffs.
use apollo11::simulation::{Flight, SITE, pilot_step};
use apollo11::{Autopilot, Command, Error, Frame, Pilot, Program, RadarDecision, Vec3};

#[test]
fn jets_turn_brake_and_hold_even_from_a_half_turn() {
    use std::f64::consts::PI;
    for angles in [
        Vec3::X * PI,
        Vec3::Y * (-PI),
        Vec3::Z * PI,
        Vec3::new(-0.8, 0.3, 0.2),
    ] {
        let mut controller = Autopilot::new(Frame::IDENTITY);
        let target = Frame::from_gimbals(angles).unwrap();
        controller.point(target);
        controller.step(12000.).unwrap();
        assert_ne!(controller.body(), target);
        assert!(controller.rate().norm() > 0.);
        for _ in 0..400 {
            controller.step(12000.).unwrap();
        }
        assert!(
            controller.error().norm().to_degrees() < 2.,
            "{angles:?} {:?}",
            controller.error()
        );
        assert!(controller.rate().norm().to_degrees() < 0.5);
        let body = controller.body();
        assert!((body.x().cross(body.y()) - body.z()).norm() < 1e-12);
    }
}

fn approach() -> Flight {
    let mut flight = Flight::new().unwrap();
    flight.enable_radar(true);
    while flight.pass().altitude > 70. {
        flight.advance(Pilot::Auto).unwrap();
        assert!(flight.time() < 665.);
    }
    assert_eq!(flight.pass().program, Program::P64);
    flight
}

#[test]
fn manual_throttle_then_capture_the_descent_rate() {
    let mut f = approach();
    assert_eq!(f.tilt(0., 0.), Err(Error::InvalidInput));
    assert_eq!(f.manual_throttle(Some(f64::NAN)), Err(Error::InvalidInput));
    f.manual_throttle(Some(0.3)).unwrap();
    assert_eq!(f.advance(Pilot::Auto).unwrap().program, Program::P67);
    let held = f.body();
    assert_eq!(f.autopilot().target(), held);
    f.tilt(0., 0.).unwrap();
    assert_ne!(held, f.autopilot().target());
    f.advance(Pilot::Auto).unwrap();
    assert!((f.thrust() - 0.3 * apollo11::FULL_THRUST).abs() < 1.);
    f.manual_throttle(None).unwrap();
    let p = f.advance(Pilot::Auto).unwrap();
    let Command::RateOfDescent { target_rate, .. } = p.command else {
        panic!("no P66")
    };
    assert!((target_rate - p.altitude_rate).abs() < 0.001);
    let time = f.time();
    let next = f.advance(Pilot::AttitudeHold { clicks: -1 }).unwrap();
    assert_eq!(f.time(), time + 1.);
    let Command::RateOfDescent { target_rate: v, .. } = next.command else {
        panic!()
    };
    assert!((v - target_rate + 0.3048).abs() < 0.0001);
    assert_eq!(
        f.advance(Pilot::AttitudeHold { clicks: i16::MAX }),
        Err(Error::InvalidInput)
    );
    assert_eq!(f.time(), time + 1.);
    assert_eq!(f.pass(), next);
}

#[test]
fn pilot_can_brake_and_land_using_the_navigation_estimate() {
    let mut f = approach();
    let mut fastest = 0.0_f64;
    for _ in 0..100 {
        let pass = pilot_step(&mut f).unwrap();
        assert_eq!(pass.program, Program::P66);
        fastest = fastest.max(pass.horizontal_speed);
        if let Some(td) = f.contact() {
            assert!(fastest > 5.);
            assert!(td.speed() < 0.8);
            assert!(td.miss() < 5.);
            assert!(pass.horizontal_speed < 0.2);
            return;
        }
    }
    panic!("no contact");
}

#[test]
fn radar_reduces_vertical_drift_in_the_automatic_landing() {
    let mut heights = [0.; 2];
    for (i, enabled) in [false, true].into_iter().enumerate() {
        let mut f = Flight::new().unwrap();
        f.enable_radar(enabled);
        let mut modes = Vec::new();
        let mut beams = Vec::new();
        for _ in 0..400 {
            let pass = f.pass();
            if modes.last() != Some(&pass.program) {
                modes.push(pass.program);
            }
            if let Some((beam, update)) = f.readings().velocity {
                if enabled && update.decision == RadarDecision::Applied && !beams.contains(&beam) {
                    beams.push(beam);
                }
                if !enabled {
                    assert_ne!(update.decision, RadarDecision::Applied);
                }
            }
            let error = pass.altitude - (f.actual().position.norm() - SITE.norm());
            f.advance(Pilot::Auto).unwrap();
            if f.contact().is_some() {
                heights[i] = error.abs();
                break;
            }
        }
        assert_eq!(modes, [Program::P63, Program::P64, Program::P65]);
        assert_eq!(beams.len(), if enabled { 3 } else { 0 });
        let contact = f.contact().unwrap();
        assert!(contact.speed() < 1. && contact.miss() < 5.);
        assert!((contact.state.position.norm() - SITE.norm()).abs() < 1e-6);
        assert_eq!(f.thrust(), 0.);
        f.advance(Pilot::Auto).unwrap();
        assert_eq!(f.contact().unwrap(), contact);
    }
    assert!(heights[0] > 1. && heights[1] < 0.3, "{heights:?}");
}
