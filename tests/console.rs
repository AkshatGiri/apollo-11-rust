//! Run the public binary with the same commands as a terminal user.
use std::io::Write;
use std::process::{Command, Stdio};

fn run(option: &str, input: &str) -> String {
    let mut child = Command::new(env!("CARGO_BIN_EXE_apollo11"))
        .arg(option)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(input.as_bytes())
        .unwrap();
    let result = child.wait_with_output().unwrap();
    assert!(result.status.success());
    String::from_utf8(result.stdout).unwrap()
}

#[test]
fn crew_can_acknowledge_overloads_redesignate_and_land() {
    let text = run(
        "--dsky",
        "V57E\nuntil P64\nPRO\naim 1 0\nalarm 1202\nV05N09E\nRSET\nKEY REL\nuntil 70m\nrate +1\ntilt -8 0\nstep\npilot\nquit\n",
    );
    for item in [
        "LR OFF",
        "LR ON",
        "FLASH",
        "PROG 1202",
        "01202",
        "P66 rate setting",
        "Contact at",
    ] {
        assert!(text.contains(item), "missing {item} in {text}");
    }
    assert!(!text.contains("OPR ERR"));
    assert!(!text.contains("Unknown command"));
    for row in text.lines().filter(|row| row.starts_with("  │")) {
        assert_eq!(row.chars().nth(50), Some('│'), "{row}");
    }
}

#[test]
fn a_bad_command_leaves_the_keyboard_and_vehicle_usable() {
    let text = run(
        "--dsky",
        "V06N09E\nrset\nkey rel\nhelp\nbad-command\nuntil 70m\nthrottle 30\nstep\nauto\nrate -1\nV16N68E\nstep\nKEY REL\nnew\nquit\n",
    );
    for item in [
        "OPR ERR",
        "Unknown command",
        "67     06",
        "66     06",
        "66     16",
        "LR OFF",
    ] {
        assert!(text.contains(item), "missing {item} in {text}");
    }
}

#[test]
fn scripted_pilot_releases_manual_throttle() {
    let text = run("--dsky", "V57E\nuntil 70m\nthrottle 30\npilot\nquit\n");
    assert!(text.contains("67     06"));
    assert!(text.contains("P66 rate setting"));
    assert!(text.contains("Contact at"));
    assert!(!text.contains("invalid numerical input"));
}

#[test]
fn all_demonstrations_reach_contact() {
    let auto = run("--flight", "");
    let pilot = run("--pilot", "");
    let alarms = run("--alarms", "");
    assert!(pilot.contains("P66") && pilot.contains("Contact at"));
    assert!(auto.contains("P65") && auto.contains("Contact at"));
    assert_eq!(alarms.matches("Software restart").count(), 5);
    assert_eq!(auto.lines().last(), alarms.lines().last());
}
