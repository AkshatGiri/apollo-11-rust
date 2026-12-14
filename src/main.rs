//! Print a simulated descent from throttle-up to surface contact.
mod console;
use apollo11::simulation;

use apollo11::{TRIM_TIME, plan_ignition};
use simulation::{MASS, ROTATION, SITE, coast, descent};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let option = args.next();
    if args.next().is_some() {
        return Err(console::USAGE.into());
    }
    match option.as_deref() {
        None => {}
        Some("--dsky") => return console::interact(),
        Some(option @ ("--flight" | "--pilot" | "--alarms")) => return console::demo(option),
        Some("--help" | "-h") => {
            println!("{}", console::USAGE);
            return Ok(());
        }
        _ => return Err(console::USAGE.into()),
    }
    println!("Simulated lunar descent, automatic guidance");
    println!(" burn s   mode   height m   climb m/s   horiz m/s   AGC range m   thrust kN");
    let mut previous = None;
    let plan = plan_ignition(SITE, ROTATION, MASS, coast)?;
    let (time, state, site) = descent(plan, |time, _, pass, _, force| {
        if previous != Some(pass.program) || (time - TRIM_TIME) % 40.0 == 0.0 || pass.altitude < 8.0
        {
            println!(
                "{time:7.1}   {:?}  {:9.1}   {:9.2}   {:9.2}  {:12.0}   {:9.2}",
                pass.program,
                pass.altitude,
                pass.altitude_rate,
                pass.horizontal_speed,
                pass.slant_range,
                force / 1000.0
            );
        }
        previous = Some(pass.program);
    })?;
    let speed = (state.velocity - ROTATION.cross(state.position)).norm();
    println!(
        "Contact at {time:.2} s, {speed:.2} m/s relative to the surface, {:.1} m from the tracked aim point.",
        (state.position - site).norm()
    );
    Ok(())
}

#[test]
fn closed_loop_reaches_the_site() {
    use apollo11::{FULL_THRUST, Program};
    let mut programs = Vec::new();
    let plan = plan_ignition(SITE, ROTATION, MASS, coast).unwrap();
    let (time, state, site) = descent(plan, |_, _, pass, _, thrust| {
        if programs.last() != Some(&pass.program) {
            programs.push(pass.program);
        }
        assert!(pass.altitude > 0.0);
        assert!((0.0..=FULL_THRUST).contains(&thrust));
    })
    .unwrap();
    assert_eq!(programs, [Program::P63, Program::P64, Program::P65]);
    assert!((700.0..720.0).contains(&time));
    assert!((state.position.norm() - SITE.norm()).abs() < 1e-6);
    assert!((state.position - site).norm() < 3.0);
    let relative = state.velocity - ROTATION.cross(state.position);
    assert!((relative.norm() - 0.9144).abs() < 0.01);
    assert!(relative.dot(state.position) < 0.0);
}
