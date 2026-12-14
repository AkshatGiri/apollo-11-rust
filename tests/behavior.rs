//! Invariants, handoffs and invalid input, including quantized switch settings.
use apollo11::{
    Command, Error, Frame, Guidance, MOON_RATE, PULSES_PER_NEWTON, Phase, Pilot, Program, Sample,
    State, Throttle, Vec3, plan_ignition,
};

const SITE: Vec3 = Vec3::new(1_737_400.0, 0.0, 0.0);
const SPIN: Vec3 = Vec3::new(0.0, -MOON_RATE, 0.0);

fn approach(t: f64) -> Guidance {
    Guidance::new(Phase::Approach, t, SITE, Vec3::ZERO, Frame::IDENTITY).unwrap()
}

fn sample() -> Sample {
    Sample {
        state: State {
            position: SITE + Vec3::new(2000., 0., -7000.),
            velocity: Vec3::new(-35., 0., 155.),
        },
        gravity: Vec3::X * -1.62,
        mass: 8_000.,
        body: Frame::IDENTITY,
        thrust_acceleration: 1.62,
    }
}

#[test]
fn frame_is_right_handed_and_invertible() {
    let frame = Frame::from_xz(Vec3::new(3., 4., 2.), Vec3::new(-2., -3., 4.)).unwrap();
    let v = Vec3::new(1., -8., 32.);
    assert!((frame.unproject(frame.project(v)) - v).norm() < 1e-12);
    assert!((frame.x().cross(frame.y()) - frame.z()).norm() < 1e-12);
    assert_eq!(Frame::from_xz(v, -v), Err(Error::DegenerateGeometry));
    assert_eq!(Vec3::ZERO.unit(), Err(Error::DegenerateGeometry));
}

#[test]
fn lunar_rotation_advances_site_and_cancels_surface_speed() {
    let mut g = Guidance::new(Phase::Approach, 150., SITE, SPIN, Frame::IDENTITY).unwrap();
    let mut nav = sample();
    let rotated = (SITE + SPIN.cross(SITE) * 2.).unit().unwrap() * SITE.norm();
    nav.state.position = rotated + Vec3::X * 50.;
    nav.state.velocity = SPIN.cross(nav.state.position);
    let pass = g.step(2., nav, Pilot::ManualThrottle).unwrap();
    assert!((g.site() - rotated).norm() < 1e-9);
    assert!(g.site().z > 9.);
    assert!((pass.slant_range - 50.).abs() < 1e-9);
    assert!(pass.horizontal_speed < 1e-12);
    assert!(pass.altitude_rate.abs() < 1e-12);
}

#[test]
fn exact_target_trajectory_recovers_time_in_both_phases() {
    for phase in [Phase::Braking, Phase::Approach] {
        let target = phase.target();
        for t in [16., 60., 150.] {
            // Integrate backwards with constant jerk. This provides a
            // trajectory satisfying the cubic without using the root solver.
            let jerk = Vec3::Z * target.downrange_jerk;
            let v = target.velocity - target.acceleration * t + jerk * (0.5 * t * t);
            let r = target.position - target.velocity * t + target.acceleration * (0.5 * t * t)
                - jerk * (t * t * t / 6.);
            let solution = target.solve(r, v, t).unwrap();
            assert_eq!(solution.iterations, 1);
            assert!((solution.time_to_go - t).abs() < 1e-10);
            let expected = target.acceleration - jerk * (t - 2.2);
            assert!((solution.acceleration - expected).norm() < 1e-10);
        }
    }
}

#[test]
fn lead_time_cannot_project_past_the_target() {
    let target = Phase::Approach.target();
    let t = 1.0;
    let v = target.velocity - target.acceleration + Vec3::Z * (target.downrange_jerk / 2.);
    let r = target.position - target.velocity + target.acceleration * 0.5
        - Vec3::Z * (target.downrange_jerk / 6.);
    assert_eq!(
        target.solve(r, v, t).unwrap().acceleration,
        target.acceleration
    );
}

#[test]
fn redesignation_requires_proceed_and_expires_before_frame_freeze() {
    let click = Pilot::Redesignate {
        elevation: 1,
        azimuth: -1,
    };
    let mut g = approach(150.);
    g.step(0., sample(), click).unwrap();
    assert_eq!(g.site(), SITE);
    g.step(2., sample(), Pilot::Proceed).unwrap();
    let mut near = sample();
    near.state.position = SITE + Vec3::new(120., 0., -120.);
    near.state.velocity = Vec3::new(-5., 0., 6.);
    let pass = g.step(2., near, Pilot::Auto).unwrap();
    assert_eq!(pass.redesignation_seconds, 2);
    g.step(3., near, click).unwrap();
    assert_eq!(g.site(), SITE);
}

#[test]
fn manual_throttle_and_clicks_capture_rate_once() {
    let mut g = approach(150.);
    let mut nav = sample();
    assert_eq!(
        g.step(0., nav, Pilot::AttitudeHold { clicks: 0 })
            .unwrap()
            .program,
        Program::P64
    );
    nav.state.position = SITE + Vec3::X * 100.;
    nav.state.velocity = Vec3::X * -2.;
    let first = g.step(2., nav, Pilot::AttitudeHold { clicks: 2 }).unwrap();
    let target = |pass: apollo11::Pass| match pass.command {
        Command::RateOfDescent { target_rate, .. } => target_rate,
        _ => panic!("expected rate control"),
    };
    assert_eq!(first.program, Program::P66);
    // VDGVERT captures -2 m/s once, then accepts 014370 per click.
    let tick = 12800. / 268435456.;
    assert_eq!(target(first), (-41943. + 2. * 6392.) * tick);
    nav.state.velocity = Vec3::X * -1.;
    assert_eq!(target(g.step(1., nav, Pilot::Auto).unwrap()), target(first));
    let faster = g.step(1., nav, Pilot::AttitudeHold { clicks: -1 }).unwrap();
    assert_eq!(target(faster), (-41943. + 6392.) * tick);
    let manual = g.step(1., nav, Pilot::ManualThrottle).unwrap();
    assert_eq!(manual.program, Program::P67);
    assert_eq!(manual.command.acceleration(), None);
    assert_eq!(
        target(g.step(2., nav, Pilot::Auto).unwrap()),
        -20972. * tick
    );
}

#[test]
fn failed_pass_rolls_back_site_clock_and_mode() {
    let mut g = Guidance::new(Phase::Approach, 150., SITE, SPIN, Frame::IDENTITY).unwrap();
    let original = g;
    let mut nav = sample();
    nav.body = Frame::from_xz(-Vec3::X, Vec3::Z).unwrap();
    assert_eq!(
        g.step(2., nav, Pilot::AttitudeHold { clicks: 1 }),
        Err(Error::DegenerateGeometry)
    );
    assert_eq!(g, original);

    // Construct a cubic whose only real root is in the past.
    nav = sample();
    nav.state.position = SITE + Vec3::new(10., 0., 200.);
    assert_eq!(g.step(2., nav, Pilot::Auto), Err(Error::TimeToGo));
    assert_eq!(g, original);
    let mut untouched = original;
    assert_eq!(
        g.step(2., sample(), Pilot::Auto),
        untouched.step(2., sample(), Pilot::Auto)
    );
}

#[test]
fn invalid_data_never_becomes_a_command() {
    let mut g = approach(150.);
    for invalid in [0., -1., f64::INFINITY, f64::NAN] {
        assert_eq!(
            g.step(
                0.,
                Sample {
                    mass: invalid,
                    ..sample()
                },
                Pilot::Auto
            ),
            Err(Error::InvalidInput)
        );
        assert_eq!(
            Guidance::new(Phase::Braking, invalid, SITE, SPIN, Frame::IDENTITY),
            Err(Error::InvalidInput)
        );
    }
    let mut nav = sample();
    nav.state.velocity.y = f64::NAN;
    assert_eq!(
        g.step(0., nav, Pilot::ManualThrottle),
        Err(Error::InvalidInput)
    );
    assert_eq!(g.step(-1., sample(), Pilot::Auto), Err(Error::InvalidInput));
    assert_eq!(g, approach(150.));
    assert_eq!(
        plan_ignition(SITE, SPIN, 15000., |_| Err(Error::InvalidInput)),
        Err(Error::InvalidInput)
    );
}

#[test]
fn unrepresentable_inputs_fail_without_advancing_the_clock() {
    for (time, site, rotation) in [
        (1310.72, SITE, SPIN),
        (150., Vec3::X * 16_777_216., SPIN),
        (150., SITE, Vec3::Y * (100. / 131_072.)),
    ] {
        assert_eq!(
            Guidance::new(Phase::Approach, time, site, rotation, Frame::IDENTITY),
            Err(Error::InvalidInput)
        );
    }

    let mut g = Guidance::new(Phase::Approach, 150., SITE, SPIN, Frame::IDENTITY).unwrap();
    let before = g;
    let mut fast = sample();
    fast.state.velocity.y = 12_800.;
    let heavy = Sample {
        mass: 65_536.,
        ..sample()
    };
    for (elapsed, nav) in [(1310.72, sample()), (1.99, fast), (2.01, heavy)] {
        assert_eq!(g.step(elapsed, nav, Pilot::Auto), Err(Error::InvalidInput));
        assert_eq!(g, before);
    }
}

#[test]
fn throttle_weight_expires_and_is_cleared_on_rate_entry() {
    let auto = Command::Automatic {
        acceleration: 2.,
        direction: Vec3::X,
        window: None,
    };
    let mut throttle = Throttle::default();
    let first = throttle
        .update(auto, 8000., 12000., 2., 0.3)
        .unwrap()
        .unwrap();
    assert_eq!(first, 319);
    // THDUMP with a 30 cs processing delay, two-second and one-second periods.
    assert_eq!(throttle.force_correction(2.), 85.875 / PULSES_PER_NEWTON);
    assert_eq!(throttle.force_correction(3.), 0.);
    let before = throttle;
    assert_eq!(
        throttle.update(auto, 8000., f64::NAN, 2., 0.3),
        Err(Error::InvalidInput)
    );
    assert_eq!(before, throttle);
    let rate = Command::RateOfDescent {
        acceleration: 2.,
        target_rate: -1.,
    };
    assert_eq!(
        throttle.update(rate, 8000., 12000., 1., 0.3).unwrap(),
        Some(first)
    );
    assert_eq!(throttle.force_correction(1.), 173.75 / PULSES_PER_NEWTON);
    assert_eq!(
        throttle
            .update(Command::Manual, 8000., 12000., 1., 0.3)
            .unwrap(),
        None
    );
    assert_eq!(throttle, Throttle::default());
}

#[test]
fn nonconverging_ignition_has_a_bounded_number_of_coast_queries() {
    let mut calls = 0;
    // The predicted position stays fixed no matter how the planner adjusts time.
    let result = plan_ignition(SITE, Vec3::ZERO, 15_000., |_| {
        calls += 1;
        Ok(State {
            position: SITE + Vec3::new(-39_782., 100., -436_655.),
            velocity: Vec3::new(420., 1., 1645.),
        })
    });
    assert_eq!(result, Err(Error::Ignition));
    assert_eq!(calls, 40);
}

#[test]
fn tilted_vehicle_needs_more_thrust_to_hold_a_rate() {
    let mut g = approach(150.);
    let mut nav = sample();
    nav.state.position = SITE + Vec3::X * 60.;
    nav.state.velocity = Vec3::X * -1.;
    nav.body = Frame::from_xz(Vec3::new(0.8, 0., -0.6), Vec3::Z).unwrap();
    nav.thrust_acceleration = 1.62 / 0.8;
    g.step(0., nav, Pilot::ManualThrottle).unwrap();
    let pass = g.step(1., nav, Pilot::Auto).unwrap();
    assert_eq!(pass.program, Program::P66);
    // The thrust axis has a vertical projection of 0.8. Check hover to
    // the accuracy of the quantized gravity and CDU angle, plus the /AFC/ register.
    let acceleration = pass.command.acceleration().unwrap();
    assert!((acceleration * 0.8 - 1.62).abs() < 0.0001);
    assert_eq!(acceleration * 268435456. / 625., 869699.);
}
