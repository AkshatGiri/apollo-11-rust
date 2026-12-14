//! A line-oriented landing console. Also accepts scripts on standard input.
use apollo11::{
    Command, Pilot, Program,
    dsky::{Dsky, Key},
    executive::Alarm,
    simulation::{Flight, Touchdown, pilot_step},
};
use std::io::{self, BufRead, IsTerminal, Write};

type ResultBox<T> = Result<T, Box<dyn std::error::Error>>;

pub const USAGE: &str = "Usage  cargo run -- [option]

  (no option)   Original automatic guidance example with ideal navigation
  --flight      Fly with sensors, throttle, jet dynamics and radar updates
  --pilot       Script a P64 to P66 takeover using the navigation estimate
  --alarms      Automatic flight with five simulated executive overloads
  --dsky        Open the interactive display and keyboard
  --help        Show these options";

const HELP: &str = "Time advances only on flight commands. The DSKY starts at throttle-up.

  Enter / step           Fly to the next guidance pass
  run N                  Advance N guidance passes
  until P64 / until 70m  Stop on a program or below an indicated height
  land / pilot           Keep current controls or let the pilot fly on auto throttle
  aim P R                P64 pitch and roll clicks after PRO, then one pass
  rate N                 P66 signed clicks, +1 slows descent by 1 ft/s
  tilt D C               P66/P67 thrust tilt in degrees downrange, crossrange
  throttle 30 / auto     P67 percent thrust or automatic throttle, then one pass
  alarm 1201|1202|1203   Exhaust VAC, core sets or timers and recover
  restart                Simulate a hardware restart
  new / quit             Start another flight or leave the console

  V57E / V58E            Permit or inhibit radar corrections
  V06N63E / V16N68E      Display once or monitor a decimal noun
  V05N09E / V15N09E      Inspect or monitor the octal alarm history
  V35E                   Test the lights for five simulated seconds
  KEY REL / RSET / PRO   Release the display, reset lights or acknowledge P64
  VERB NOUN ENTR CLR     Single keys and digit strings also work

  N60  horizontal speed    climb rate        altitude
  N63  inertial speed      climb rate        altitude
  N64  seconds / LPD deg   climb rate        altitude
  N66  radar range         antenna position
  N67  radar X velocity    radar Y velocity  radar Z velocity
  N68  site range          time to go        radar altitude residual

N60, N63 and N64 use tenths of ft/s and feet. N66 uses feet and N67 uses ft/s.
N68 uses tenths of nautical miles, signed MM SS, and feet.";

fn contact(td: Touchdown) {
    println!(
        "Contact at {:.2} s, {:.2} m/s relative to the surface, {:.1} m from the tracked aim point.",
        td.time,
        td.speed(),
        td.miss()
    );
}

pub fn demo(option: &str) -> ResultBox<()> {
    let mut flight = Flight::new()?;
    flight.enable_radar(true);
    let pilot = option == "--pilot";
    println!("Simulated lunar descent with radar updates and jet control");
    if pilot {
        println!("Scripted pilot takes over below 70 m.");
    }
    println!(" burn s   mode   height m   climb m/s   horiz m/s   thrust kN   restarts");
    let mut previous = None;
    while flight.time() < 1000. {
        let p = flight.pass();
        let time = flight.time();
        if option == "--alarms" {
            // Deliberate job pressure, at illustrative burn times.
            let alarm = match time as u32 {
                300 | 342 | 522 | 556 => Some(Alarm::NoCore),
                510 => Some(Alarm::NoVac),
                _ => None,
            };
            if let Some(alarm) = alarm {
                let code = flight.overload(alarm);
                println!(
                    "  {time:.0} s   PROG {code}    Software restart, {:?} retained",
                    p.program
                );
            }
        }
        if previous != Some(p.program)
            || (time - 26.) % 40. == 0.
            || p.altitude < 8.
            || (p.program == Program::P66 && time % 10. == 0.)
        {
            println!(
                "{time:7.1}   {:?}  {:9.1}   {:9.2}   {:9.2}   {:9.2}   {:8}",
                p.program,
                p.altitude,
                p.altitude_rate,
                p.horizontal_speed,
                flight.thrust() / 1000.,
                flight.executive().restarts()
            );
        }
        previous = Some(p.program);
        if pilot {
            pilot_step(&mut flight)?;
        } else {
            flight.advance(Pilot::Auto)?;
        }
        if let Some(td) = flight.contact() {
            contact(td);
            return Ok(());
        }
    }
    Err("No surface contact within 1,000 seconds of ignition.".into())
}

fn render(f: &Flight, keys: &Dsky, color: bool) {
    let panel = keys.panel(f);
    let d = &panel.display;
    let label = match d.noun.as_str() {
        "60" => [
            "HORIZONTAL  0.1 ft/s",
            "CLIMB       0.1 ft/s",
            "ALTITUDE          ft",
        ],
        "63" => [
            "SPEED       0.1 ft/s",
            "CLIMB       0.1 ft/s",
            "ALTITUDE          ft",
        ],
        "64" => [
            "REDES s      LPD deg",
            "CLIMB       0.1 ft/s",
            "ALTITUDE          ft",
        ],
        "66" => ["RADAR RANGE       ft", "ANTENNA             ", ""],
        "67" => [
            "RADAR X         ft/s",
            "RADAR Y         ft/s",
            "RADAR Z         ft/s",
        ],
        "68" => [
            "SITE RANGE    0.1 NM",
            "TIME TO GO     mm ss",
            "RADAR DELTA H     ft",
        ],
        "09" => [
            "FIRST ALARM    octal",
            "SECOND ALARM   octal",
            "LATEST ALARM   octal",
        ],
        _ => [""; 3],
    };
    let (green, gold, off) = if color {
        ("\x1b[1;92m", "\x1b[1;93m", "\x1b[0m")
    } else {
        ("", "", "")
    };
    let lamp = |on: bool, text: &str| {
        if on {
            format!("{gold}{text:<8}{off}")
        } else {
            "        ".into()
        }
    };
    let radar = if f.radar().enabled { "ON" } else { "OFF" };
    let flash = if panel.flashing { "  FLASH" } else { "" };
    println!();
    println!(
        "  LUMINARY 099     T+{:07.2} s     LR {radar:<3}     {:.2} kN",
        f.time(),
        f.thrust() / 1000.
    );
    println!("  ┌───────────────────┬───────────────────────────┐");
    println!(
        "  │ {} {} │   PROG   VERB   NOUN      │",
        lamp(panel.program_alarm, "PROG"),
        lamp(panel.restart, "RESTART")
    );
    println!(
        "  │ {} {} │    {green}{:02}     {}     {}{off}       │{flash}",
        lamp(panel.altitude, "ALT"),
        lamp(panel.velocity, "VEL"),
        panel.program,
        d.verb,
        d.noun
    );
    println!(
        "  │ {} {} │   ─────────────────────   │",
        lamp(panel.key_release, "KEY REL"),
        lamp(panel.operator_error, "OPR ERR")
    );
    for (i, reg) in d.registers.iter().enumerate() {
        println!(
            "  │                R{} │         {green}{reg}{off}            │  {}",
            i + 1,
            label[i]
        );
    }
    println!("  └───────────────────┴───────────────────────────┘");
    if panel.flashing && !panel.lamp_test {
        println!("  PRO enables P64 landing point redesignation.");
    }
    if let Command::RateOfDescent { target_rate, .. } = f.pass().command {
        println!("  P66 rate setting {target_rate:+.2} m/s   Pilot controls attitude.");
    }
    if let Some(td) = f.contact() {
        contact(td);
    }
}

fn keyboard(line: &str, keys: &mut Dsky, flight: &mut Flight) -> Result<(), String> {
    let mut input = Vec::new();
    let normalized = line
        .replace("key rel", "k")
        .replace("keyrel", "k")
        .replace("verb", "v")
        .replace("noun", "n")
        .replace("entr", "e")
        .replace("clr", "c")
        .replace("pro", "p")
        .replace("rset", "r");
    for c in normalized.chars().filter(|c| !c.is_whitespace()) {
        input.push(match c {
            'v' => Key::Verb,
            'n' => Key::Noun,
            'e' => Key::Enter,
            'p' => Key::Proceed,
            'k' => Key::Release,
            'c' => Key::Clear,
            'r' => Key::Reset,
            '0'..='9' => Key::Digit(c as u8 - b'0'),
            _ => return Err("Unknown command. Type help for controls.".into()),
        });
    }
    for key in input {
        keys.press(flight, key);
    }
    Ok(())
}

fn until(f: &mut Flight, condition: &str) -> ResultBox<()> {
    enum Stop {
        Mode(Program),
        Height(f64),
        Contact,
    }
    let stop = match condition {
        "p64" if matches!(f.pass().program, Program::P63 | Program::P64) => {
            Stop::Mode(Program::P64)
        }
        "p65" if matches!(f.pass().program, Program::P63 | Program::P64 | Program::P65) => {
            Stop::Mode(Program::P65)
        }
        "land" | "pilot" => Stop::Contact,
        height => {
            let h = height
                .strip_suffix('m')
                .ok_or("Choose a reachable automatic program or a height such as 70m.")?
                .parse::<f64>()?;
            if !h.is_finite() || h < 0. {
                return Err("Use a nonnegative height in meters.".into());
            }
            Stop::Height(h)
        }
    };
    for _ in 0..1000 {
        let reached = match stop {
            Stop::Mode(program) => f.pass().program == program,
            Stop::Height(height) => f.pass().altitude <= height,
            Stop::Contact => false,
        };
        if reached || f.contact().is_some() {
            return Ok(());
        }
        if condition == "pilot" {
            pilot_step(f)?;
        } else {
            f.advance(Pilot::Auto)?;
        }
    }
    Err("Stopped after 1,000 passes without reaching the requested condition.".into())
}

fn set_throttle(f: &mut Flight, setting: Option<f64>) -> ResultBox<()> {
    let mut next = *f;
    next.manual_throttle(setting)?;
    next.advance(Pilot::Auto)?;
    *f = next;
    Ok(())
}

fn execute(line: &str, f: &mut Flight, keys: &mut Dsky) -> ResultBox<()> {
    match line.split_whitespace().collect::<Vec<_>>().as_slice() {
        ["help" | "?"] => println!("{HELP}"),
        ["new"] => {
            *f = Flight::new()?;
            *keys = Dsky::default();
        }
        [] | ["step"] => {
            f.advance(Pilot::Auto)?;
        }
        ["run", n] => {
            let count = n.parse::<usize>()?;
            if !(1..=1000).contains(&count) {
                return Err("Use 1 through 1,000 passes.".into());
            }
            for _ in 0..count {
                if f.contact().is_some() {
                    break;
                }
                f.advance(Pilot::Auto)?;
            }
        }
        ["land" | "pilot"] => until(f, line)?,
        ["until", condition] if !matches!(*condition, "pilot" | "land") => until(f, condition)?,
        ["rate", n] => {
            let clicks = n.parse::<i16>()?;
            if clicks == 0 && f.pass().program != Program::P66 {
                return Err("Select P66 with a nonzero click count.".into());
            }
            if f.pass().program == Program::P67 {
                return Err("Select auto throttle before adjusting the descent rate.".into());
            }
            f.advance(Pilot::AttitudeHold { clicks })?;
        }
        ["aim", p, r] => {
            if f.pass().program != Program::P64
                || f.pass().redesignation_seconds == 0
                || f.awaiting_proceed()
            {
                return Err("Aim requires P64, PRO and time left to redesignate.".into());
            }
            f.advance(Pilot::Redesignate {
                elevation: p.parse()?,
                azimuth: r.parse()?,
            })?;
        }
        ["tilt", d, c] => {
            if !matches!(f.pass().program, Program::P66 | Program::P67) {
                return Err("Tilt requires pilot control in P66 or P67.".into());
            }
            f.tilt(
                d.parse::<f64>()?.to_radians(),
                c.parse::<f64>()?.to_radians(),
            )?;
        }
        ["throttle", percent] => set_throttle(f, Some(percent.parse::<f64>()? / 100.))?,
        ["auto"] => set_throttle(f, None)?,
        ["alarm", n] => {
            let alarm = match *n {
                "1201" => Alarm::NoVac,
                "1202" => Alarm::NoCore,
                "1203" => Alarm::Waitlist,
                _ => return Err("Choose 1201, 1202 or 1203.".into()),
            };
            println!(
                "PROG {}    Software restart {}    V05N09E shows the alarm history.",
                f.overload(alarm),
                f.executive().restarts()
            );
        }
        ["restart"] => f.restart(),
        _ => keyboard(line, keys, f)?,
    }
    Ok(())
}

pub fn interact() -> ResultBox<()> {
    let stdin = io::stdin();
    let terminal = stdin.is_terminal() && io::stdout().is_terminal();
    let color = terminal && std::env::var_os("NO_COLOR").is_none();
    let mut keys = Dsky::default();
    let mut f = Flight::new()?;
    println!("Lunar module   ·   Display and keyboard   ·   Simulation paused between commands");
    println!("Try V57E, then until P64, then PRO. Type help for more controls.");
    let mut lines = stdin.lock().lines();
    loop {
        render(&f, &keys, color);
        if terminal {
            print!("dsky > ");
            io::stdout().flush()?;
        }
        let Some(line) = lines.next() else {
            break;
        };
        let command = line?.trim().to_ascii_lowercase();
        if matches!(command.as_str(), "quit" | "exit" | "q") {
            break;
        }
        if let Err(error) = execute(&command, &mut f, &mut keys) {
            println!("  {error}");
        }
    }
    Ok(())
}
