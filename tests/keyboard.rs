//! Flight-connected keyboard and display interactions.
use apollo11::dsky::{Dsky, Key};
use apollo11::executive::Alarm;
use apollo11::simulation::Flight;
use apollo11::{Pilot, Program};

fn enter(keys: &mut Dsky, f: &mut Flight, verb: u8, noun: Option<u8>) {
    keys.press(f, Key::Verb);
    keys.press(f, Key::Digit(verb / 10));
    keys.press(f, Key::Digit(verb % 10));
    if let Some(n) = noun {
        keys.press(f, Key::Noun);
        keys.press(f, Key::Digit(n / 10));
        keys.press(f, Key::Digit(n % 10));
    }
    keys.press(f, Key::Enter);
}

#[test]
fn hold_suspend_resume_and_release_monitors() {
    let mut f = Flight::new().unwrap();
    let mut keys = Dsky::default();
    let panel = keys.panel(&f);
    assert_eq!(panel.program, 63);
    assert_eq!(panel.display.noun, "63");
    assert!(!panel.flashing);
    assert!(!f.radar().enabled);
    enter(&mut keys, &mut f, 57, None);
    assert!(f.radar().enabled);
    enter(&mut keys, &mut f, 16, Some(68));
    let monitor = keys.panel(&f);
    assert_eq!(monitor.display.verb, "16");
    assert!(monitor.key_release);
    f.advance(Pilot::Auto).unwrap();
    assert_ne!(monitor.display, keys.panel(&f).display);
    enter(&mut keys, &mut f, 6, Some(63));
    let held = keys.panel(&f);
    f.advance(Pilot::Auto).unwrap();
    assert_eq!(held, keys.panel(&f));
    keys.press(&mut f, Key::Release);
    assert_eq!(keys.panel(&f).display.noun, "68");
    keys.press(&mut f, Key::Release);
    assert_eq!(keys.panel(&f).display.noun, "63");
    assert!(!keys.panel(&f).key_release);
    enter(&mut keys, &mut f, 58, None);
    assert!(!f.radar().enabled);
}

#[test]
fn invalid_input_reset_lamp_test_and_alarm_history() {
    let mut f = Flight::new().unwrap();
    let mut keys = Dsky::default();
    keys.press(&mut f, Key::Verb);
    keys.press(&mut f, Key::Digit(2));
    assert_eq!(keys.panel(&f).display.verb, "2 ");
    keys.press(&mut f, Key::Clear);
    assert_eq!(keys.panel(&f).display.verb, "  ");
    enter(&mut keys, &mut f, 6, Some(9));
    assert!(keys.panel(&f).operator_error);
    keys.press(&mut f, Key::Reset);
    assert!(!keys.panel(&f).operator_error);
    keys.press(&mut f, Key::Release);
    enter(&mut keys, &mut f, 35, None);
    assert_eq!(keys.panel(&f).program, 88);
    for _ in 0..3 {
        f.advance(Pilot::Auto).unwrap();
    }
    assert!(!keys.panel(&f).lamp_test);
    f.overload(Alarm::NoCore);
    f.overload(Alarm::NoVac);
    assert!(keys.panel(&f).program_alarm);
    enter(&mut keys, &mut f, 15, Some(9));
    assert_eq!(
        keys.panel(&f).display.registers,
        [" 01202", " 01201", " 00000"]
    );
    keys.press(&mut f, Key::Reset);
    assert_eq!(
        keys.panel(&f).display.registers,
        [" 00000", " 00000", " 00000"]
    );
    assert!(!keys.panel(&f).program_alarm);
}

#[test]
fn proceed_acknowledges_an_approach_and_allows_one_click_to_move_the_site() {
    let mut f = Flight::new().unwrap();
    let mut keys = Dsky::default();
    for _ in 0..300 {
        if f.advance(Pilot::Auto).unwrap().program == Program::P64 {
            break;
        }
    }
    let mut ignored = f;
    let mut baseline = f;
    let panel = keys.panel(&f);
    assert_eq!(panel.display.noun, "64");
    assert!(panel.flashing);
    assert_eq!(panel.display.registers[0].as_bytes()[3], b' ');
    keys.press(&mut f, Key::Proceed);
    assert!(!keys.panel(&f).flashing);
    let pilot = Pilot::Redesignate {
        elevation: 1,
        azimuth: 0,
    };
    f.advance(pilot).unwrap();
    ignored.advance(pilot).unwrap();
    baseline.advance(Pilot::Auto).unwrap();
    assert_eq!(baseline.site(), ignored.site());
    assert!((baseline.site() - f.site()).norm() > 10.);
}

#[test]
fn restart_releases_the_keyboard_and_cancels_the_monitor() {
    let mut flight = Flight::new().unwrap();
    let mut keys = Dsky::default();
    enter(&mut keys, &mut flight, 16, Some(68));
    keys.press(&mut flight, Key::Verb);
    keys.press(&mut flight, Key::Digit(3));
    flight.overload(Alarm::NoVac);
    let panel = keys.panel(&flight);
    assert!(panel.program_alarm);
    assert!(!panel.key_release);
    assert_eq!(panel.display.verb, "06");
    assert_eq!(panel.display.noun, "63");
    enter(&mut keys, &mut flight, 5, Some(9));
    assert_eq!(keys.panel(&flight).display.registers[0], " 01201");
    keys.press(&mut flight, Key::Release);
    assert!(!keys.panel(&flight).key_release);
}

#[test]
fn radar_monitors_follow_the_sampled_beam_and_keep_the_last_approach_clock() {
    let mut f = Flight::new().unwrap();
    let mut keys = Dsky::default();
    enter(&mut keys, &mut f, 57, None);
    enter(&mut keys, &mut f, 16, Some(67));
    assert_eq!(
        keys.panel(&f).display.registers,
        ["-00000", "+00000", "+00000"]
    );
    for _ in 0..200 {
        f.advance(Pilot::Auto).unwrap();
    }
    let before = keys.panel(&f).display.registers;
    assert!(before.iter().all(|s| !s.ends_with("00000")));
    f.advance(Pilot::Auto).unwrap();
    let after = keys.panel(&f).display.registers;
    assert_eq!(after[0], before[0]);
    assert_ne!(after[1], before[1]);
    assert_eq!(after[2], before[2]);

    enter(&mut keys, &mut f, 16, Some(68));
    while f.pass().altitude > 70. {
        f.advance(Pilot::Auto).unwrap();
        assert!(f.time() < 665.);
    }
    let approach = keys.panel(&f).display.registers;
    f.advance(Pilot::AttitudeHold { clicks: 1 }).unwrap();
    for _ in 0..4 {
        assert_eq!(f.pass().program, Program::P66);
        let display = keys.panel(&f).display;
        assert_eq!(display.verb, "16");
        assert_eq!(display.registers[..2], approach[..2]);
        f.advance(Pilot::Auto).unwrap();
    }
}

#[test]
fn automatic_vertical_descent_continues_the_clock_through_zero() {
    let mut f = Flight::new().unwrap();
    let mut keys = Dsky::default();
    enter(&mut keys, &mut f, 57, None);
    enter(&mut keys, &mut f, 16, Some(68));
    let mut negative = false;
    let mut positive = false;
    for _ in 0..400 {
        if f.pass().program == Program::P65 {
            let time = &keys.panel(&f).display.registers[1];
            negative |= time.starts_with('-');
            positive |= time.starts_with('+') && time != "+00 00";
        }
        if f.contact().is_some() {
            break;
        }
        f.advance(Pilot::Auto).unwrap();
    }
    assert!(negative && positive);
}
