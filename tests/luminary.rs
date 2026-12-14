//! Independent reference cases obtained by running Luminary 099 in yaAGC.
//! See tests/README.md for the memory setup, scales, and stopping points.
mod common;
use common::{decoded, decoded_direction};

use apollo11::{
    Command, Frame, Guidance, PULSES_PER_NEWTON, Phase, Pilot, PipaInterval, Program, RateReadings,
    Sample, State, Throttle, Vec3,
};

const SITE: Vec3 = Vec3::new(1_737_400.0, 0.0, 0.0);

fn sample(offset: Vec3, velocity: Vec3, mass: f64) -> Sample {
    Sample {
        state: State {
            position: SITE + offset,
            velocity,
        },
        gravity: Vec3::new(-1.62, 0.0, 0.0),
        mass,
        body: Frame::IDENTITY,
        thrust_acceleration: 1.62,
    }
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} vs {expected} (tolerance {tolerance})"
    );
}

fn direction(actual: Vec3, expected: Vec3, tolerance: f64) {
    close((actual - expected.unit().unwrap()).norm(), 0.0, tolerance);
}

// The same records that verify.sh checks against the simulator. Requiring the
// exact count keeps a missing or misspelled group from passing vacuously.
fn records<const N: usize, const COUNT: usize>(label: &str) -> [[f64; N]; COUNT] {
    let mut rows = include_str!("yaagc/reference.txt")
        .lines()
        .map(|line| line.split_once(' ').unwrap())
        .filter(|(tag, _)| *tag == label)
        .map(|(_, data)| common::row(data));
    let cases = std::array::from_fn(|_| {
        rows.next()
            .unwrap_or_else(|| panic!("missing {label} record"))
    });
    assert!(rows.next().is_none(), "extra {label} record");
    cases
}

// Column order mirrors pass() in reference.c.
struct Case {
    program: Program,
    estimate: f64,
    sample: Sample,
    time: f64,
    afc: f64,
    unfc: Vec3,
    cg_yz: f64,
    next: Program,
    window: Vec3,
    site: Vec3,
}

fn passes<const COUNT: usize>(label: &str) -> [Case; COUNT] {
    use common::{mode, vector};
    records::<22, COUNT>(label).map(|r| Case {
        program: mode(r[0]),
        estimate: r[1],
        sample: sample(vector(&r, 2), vector(&r, 5), r[8]),
        time: r[9],
        afc: r[10],
        unfc: vector(&r, 11),
        cg_yz: r[14],
        next: mode(r[15]),
        window: vector(&r, 16),
        site: vector(&r, 19),
    })
}

#[test]
fn quadratic_passes_match_the_assembled_program() {
    for case in passes::<7>("quadratic") {
        let phase = match case.program {
            Program::P63 => Phase::Braking,
            Program::P64 => Phase::Approach,
            _ => panic!("unexpected quadratic program"),
        };
        let mut guidance =
            Guidance::new(phase, case.estimate, SITE, Vec3::ZERO, Frame::IDENTITY).unwrap();
        let pass = guidance.step(0.0, case.sample, Pilot::Auto).unwrap();
        let Command::Automatic {
            acceleration,
            direction: axis,
            window: Some(window),
        } = pass.command
        else {
            panic!("missing automatic command")
        };
        // At low speeds a single count of the fixed-point cubic's
        // constant term is significant. See tests/README.md.
        let time_tolerance = common::time_limit(case.time);
        close(pass.time_to_go.unwrap(), case.time, time_tolerance);
        close(acceleration, case.afc, common::ACCELERATION);
        direction(axis, case.unfc, common::DIRECTION);
        close(guidance.frame().y().z, case.cg_yz, 0.00001);
        close(window.norm(), 1.0, 1e-12);
        direction(window, case.window, common::WINDOW);
        assert_eq!(guidance.program(), case.next);
        assert_eq!(pass.time_to_go, Some(decoded(case.time, 1310.72)));
        assert_eq!(acceleration, decoded(case.afc, 625.));
        direction(axis, decoded_direction(case.unfc, 625.), 1e-12);
        direction(window, decoded_direction(case.window, 2.), 1e-12);
    }
}

#[test]
fn vertical_guidance_matches_p65vert() {
    let [vertical] = passes("vertical");
    let approach = passes::<7>("quadratic")
        .into_iter()
        .find(|case| case.next == Program::P65)
        .expect("missing low gate");
    let mut g = Guidance::new(
        Phase::Approach,
        approach.estimate,
        SITE,
        Vec3::ZERO,
        Frame::IDENTITY,
    )
    .unwrap();
    let last = g.step(0., approach.sample, Pilot::Auto).unwrap();
    assert_eq!(last.program, Program::P64);
    assert_eq!(g.program(), Program::P65);
    let pass = g.step(2., vertical.sample, Pilot::Auto).unwrap();
    assert_eq!(pass.program, vertical.program);
    let Command::Automatic {
        acceleration,
        direction: axis,
        window: None,
    } = pass.command
    else {
        panic!()
    };
    close(acceleration, vertical.afc, common::VERTICAL_ACCELERATION);
    direction(axis, vertical.unfc, common::VERTICAL_DIRECTION);
    assert_eq!(acceleration, decoded(vertical.afc, 625.));
    direction(axis, decoded_direction(vertical.unfc, 625.), 1e-12);
}

#[test]
fn rate_control_matches_rodcomp_including_both_force_stops() {
    for [clicks, pipa, hdot, expected] in records::<4, 5>("rate") {
        let clicks = clicks as i16;
        let measured = pipa / 100.;
        let mut g = Guidance::new(Phase::Approach, 20., SITE, Vec3::ZERO, Frame::IDENTITY).unwrap();
        let mut nav = sample(Vec3::X * 30., Vec3::X * -2., 7400.);
        g.step(0., nav, Pilot::ManualThrottle).unwrap();
        // Returning from P67 captures -2 m/s. The following sample includes
        // the original's one second of PIPA and gravity integration.
        g.step(0., nav, Pilot::Auto).unwrap();
        let interval = PipaInterval {
            counts: [pipa as i16, 0, 0],
            centiseconds: 100,
        };
        let readings = RateReadings {
            since_navigation: interval,
            since_control: interval,
            bias: Vec3::ZERO,
        };
        let mut sensor_guidance = g;
        let sensor = sensor_guidance
            .step_p66(
                1.,
                nav,
                Pilot::AttitudeHold { clicks },
                readings,
                &Throttle::default(),
            )
            .unwrap();
        assert_eq!(sensor.pass.altitude_rate, decoded(hdot, 12800.));
        assert_eq!(
            sensor.pass.command.acceleration().unwrap(),
            decoded(expected, 625.)
        );

        // Clients may also supply their own navigation and thrust estimates.
        nav.thrust_acceleration = measured;
        nav.state.velocity.x += measured - 1.62;
        let pass = g.step(1., nav, Pilot::AttitudeHold { clicks }).unwrap();
        assert_eq!(pass.program, Program::P66);
        close(pass.altitude_rate, hdot, 0.00015);
        close(pass.command.acceleration().unwrap(), expected, 0.00015);
    }
}

#[test]
fn throttle_matches_thdump_on_entry_hold_and_release() {
    let mut throttle = Throttle::default();
    let mut pulse = |force: f64, measured| {
        let demand = Command::Automatic {
            acceleration: force / 8000.,
            direction: Vec3::X,
            window: None,
        };
        throttle
            .update(demand, 8000., measured, 4., 0.41)
            .unwrap()
            .unwrap()
    };
    // Four seconds between calls to isolate hysteresis from weighting.
    let cases = records::<5, 4>("throttle");
    for [force, measured, expected, _, _] in cases {
        assert_eq!(f64::from(pulse(force, measured)), expected);
    }
    let last_weight = cases.last().unwrap()[3];
    close(
        throttle.force_correction(2.) * PULSES_PER_NEWTON,
        last_weight,
        0.0005,
    );
    assert_eq!(throttle.force_correction(3.), 0.);
}

#[test]
fn ignition_matches_three_guidsub_passes_and_ddumcalc() {
    let state = State {
        position: SITE + Vec3::new(-39782., 100., -436655.),
        velocity: Vec3::new(420., 1., 1646.5),
    };
    let plan = apollo11::plan_ignition(SITE, Vec3::ZERO, 15000., |t| {
        assert_eq!(t, -664.4);
        Ok(state)
    })
    .unwrap();
    assert_eq!(plan.iterations, 1);
    let [[correction, x, y, z, cg_yz]] = records("ignition");
    close(plan.time, -664.4 + correction - 26., 0.01);
    direction(plan.direction, Vec3::new(x, y, z), common::DIRECTION);
    close(plan.guidance.frame().y().z, cg_yz, 0.00001);
    close(plan.time, -664.4 + correction - 26., 1e-12);
    direction(
        plan.direction,
        decoded_direction(Vec3::new(x, y, z), 12800.),
        1e-12,
    );
}

#[test]
fn pitch_and_roll_clicks_match_redesig() {
    let [case] = passes("redesignate");
    let mut g = Guidance::new(
        Phase::Approach,
        case.estimate,
        SITE,
        Vec3::ZERO,
        Frame::IDENTITY,
    )
    .unwrap();
    let nav = case.sample;
    g.step(0., nav, Pilot::Proceed).unwrap();
    let pass = g
        .step(
            0.,
            nav,
            Pilot::Redesignate {
                elevation: 1,
                azimuth: 1,
            },
        )
        .unwrap();
    // The stored components lie on the 1/8-meter grid. /LAND/ is kept
    // separately, so the Euclidean length need not equal it exactly.
    assert_eq!(g.site(), case.site);
    close(pass.time_to_go.unwrap(), case.time, 0.03);
    close(
        pass.command.acceleration().unwrap(),
        case.afc,
        common::ACCELERATION,
    );
}

#[test]
fn p64_uses_the_approach_target_on_the_pass_after_high_gate() {
    let [braking] = passes("last_braking");
    let [approach] = passes("first_approach");
    let mut g = Guidance::new(
        Phase::Braking,
        braking.estimate,
        SITE,
        Vec3::ZERO,
        Frame::IDENTITY,
    )
    .unwrap();
    let last = g.step(0., braking.sample, Pilot::Auto).unwrap();
    assert_eq!(last.program, braking.program);
    assert_eq!(g.program(), braking.next);
    close(
        last.time_to_go.unwrap(),
        braking.time,
        common::time_limit(braking.time),
    );
    let first = g.step(2., approach.sample, Pilot::Auto).unwrap();
    assert_eq!(first.program, approach.program);
    close(
        first.time_to_go.unwrap(),
        approach.time,
        common::time_limit(approach.time),
    );
    close(
        first.command.acceleration().unwrap(),
        approach.afc,
        common::ACCELERATION,
    );
    assert_eq!(first.redesignation_seconds, 99);
}

#[test]
fn ttfincr_in_a_rotated_guidance_frame() {
    let frame = Frame::from_xz(Vec3::X, Vec3::new(0., -0.6, 0.8)).unwrap();
    let spin = Vec3::Y * -apollo11::MOON_RATE;
    let mut g = Guidance::new(Phase::Approach, 152., SITE, spin, frame).unwrap();
    let nav = sample(
        Vec3::new(2000., 4200., -5600.),
        Vec3::new(-35., -93., 128.625),
        8000.,
    );
    let pass = g.step(2., nav, Pilot::Auto).unwrap();
    let Command::Automatic {
        acceleration,
        direction: axis,
        ..
    } = pass.command
    else {
        panic!()
    };
    let [[site_x, site_y, site_z, time, afc, x, y, z]] = records("rotation");
    assert_eq!(g.site(), Vec3::new(site_x, site_y, site_z));
    assert_eq!(pass.time_to_go, Some(decoded(time, 1310.72)));
    assert_eq!(acceleration, decoded(afc, 625.));
    direction(axis, decoded_direction(Vec3::new(x, y, z), 625.), 1e-12);
    close(g.site().z, site_z, 0.15);
    close(pass.time_to_go.unwrap(), time, common::time_limit(time));
    close(acceleration, afc, common::ACCELERATION);
    direction(axis, Vec3::new(x, y, z), common::DIRECTION);
}
