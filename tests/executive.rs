//! Recovery tests exercise the running lander in addition to allocation.
use apollo11::executive::{Alarm, Executive, Job, ScheduleError};
use apollo11::simulation::{Flight, pilot_step};
use apollo11::{Command, Pilot, Program};

#[test]
fn core_sets_release_workspaces_and_recover_in_priority_order() {
    let mut cpu = Executive::default();
    for job in [
        Job::Servicer,
        Job::Guidance,
        Job::Calculation,
        Job::Display,
        Job::Background,
    ] {
        cpu.request(job).unwrap();
    }
    assert_eq!((cpu.jobs(), cpu.workspaces()), (5, 3));
    assert_eq!(cpu.dispatch(), Some(Job::Display));
    assert_eq!(cpu.dispatch(), Some(Job::Guidance));
    assert_eq!((cpu.jobs(), cpu.workspaces()), (3, 2));
    assert_eq!(cpu.overload(Alarm::NoVac), Alarm::NoVac);
    assert_eq!((cpu.jobs(), cpu.workspaces()), (2, 1));
    assert_eq!(cpu.dispatch(), Some(Job::Display));
    assert_eq!(cpu.dispatch(), Some(Job::Servicer));
    assert_eq!(cpu.dispatch(), None);
    assert_eq!(cpu.workspaces(), 0);
    assert!(!cpu.restart_light());
    for alarm in [Alarm::NoCore, Alarm::Waitlist, Alarm::NoCore] {
        assert_eq!(cpu.overload(alarm), alarm);
    }
    assert_eq!(cpu.alarms(), [0o1201, 0o1202, 0o41202]);
    cpu.restart();
    assert!(cpu.restart_light());
    cpu.reset_lights();
    assert_eq!(cpu.alarms(), [0; 3]);
    assert!(!cpu.restart_light());
    assert_eq!(cpu.restarts(), 5);
}

#[test]
fn a_due_servicer_displaces_unprotected_work_on_overload() {
    let mut cpu = Executive::default();
    for delay in [0, 16251, u16::MAX] {
        assert_eq!(cpu.schedule(delay, Job::Rate), Err(ScheduleError::Delay));
    }
    cpu.schedule(200, Job::Servicer).unwrap();
    cpu.schedule(210, Job::Display).unwrap();
    for _ in 0..5 {
        cpu.request(Job::Calculation).unwrap();
    }
    cpu.advance(199).unwrap();
    assert_eq!(cpu.jobs(), 5);
    cpu.advance(1).unwrap();
    assert_eq!(cpu.alarms(), [0o1201, 0, 0]);
    assert_eq!(cpu.dispatch(), Some(Job::Display));
    assert_eq!(cpu.dispatch(), Some(Job::Servicer));
    assert_eq!(cpu.timers(), 0);
    assert_eq!(cpu.jobs(), 0);
    assert_eq!(cpu.clock(), 200);
}

#[test]
fn automatic_guidance_survives_multiple_restarts_without_repeating_a_command() {
    let mut clean = Flight::new().unwrap();
    clean.enable_radar(true);
    let mut stressed = clean;
    for _ in 0..400 {
        match stressed.time() as u32 {
            130 | 544 => {
                stressed.overload(Alarm::NoCore);
            }
            340 => {
                stressed.overload(Alarm::NoVac);
            }
            512 => {
                stressed.overload(Alarm::Waitlist);
            }
            686 => stressed.restart(),
            _ => {}
        }
        assert_eq!(stressed.executive().timers(), 1);
        assert_eq!(clean.advance(Pilot::Auto), stressed.advance(Pilot::Auto));
        assert_eq!(clean.actual(), stressed.actual());
        assert_eq!(clean.thrust(), stressed.thrust());
        assert_eq!(clean.body(), stressed.body());
        assert_eq!(clean.contact(), stressed.contact());
        if let Some(contact) = stressed.contact() {
            assert_eq!(stressed.executive().restarts(), 5);
            assert!(contact.speed() < 1.);
            return;
        }
    }
    panic!("no touchdown");
}

#[test]
fn rate_mode_restarts_on_the_next_navigation_cycle_with_target_retained() {
    let mut flight = Flight::new().unwrap();
    flight.enable_radar(true);
    for _ in 0..400 {
        if pilot_step(&mut flight).unwrap().program == Program::P66 {
            break;
        }
    }
    let Command::RateOfDescent { target_rate, .. } = flight.pass().command else {
        panic!()
    };
    let start = flight.time();
    assert_eq!(flight.executive().timers(), 2);
    flight.overload(Alarm::NoCore);
    assert_eq!(flight.executive().timers(), 1);
    let Command::RateOfDescent {
        target_rate: new, ..
    } = flight.advance(Pilot::Auto).unwrap().command
    else {
        panic!()
    };
    assert_eq!(new, target_rate);
    assert_eq!(flight.time(), start + 2.);
    assert_eq!(flight.executive().timers(), 2);
    flight.tilt(0., 0.).unwrap();
    flight.advance(Pilot::Auto).unwrap();
    assert_eq!(flight.time(), start + 3.);
    for _ in 0..100 {
        pilot_step(&mut flight).unwrap();
        if let Some(td) = flight.contact() {
            assert!(td.speed() < 1.);
            return;
        }
    }
    panic!("no touchdown");
}
