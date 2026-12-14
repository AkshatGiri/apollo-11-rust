//! Landing displays and keyboard handling.
mod display;
pub use display::Display;

use crate::fixed::{D, POSITION};
use crate::landing::VELOCITY;
use crate::simulation::Flight;
use crate::{Antenna, Program};

/// Keys used by the landing display and monitor verbs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    /// Select the two verb digits.
    Verb,
    /// Select the two noun digits.
    Noun,
    /// One decimal digit from 0 to 9.
    Digit(u8),
    /// Execute the verb and noun in the windows.
    Enter,
    /// Clear the current two-digit entry.
    Clear,
    /// Give the display back to a suspended monitor or to guidance.
    Release,
    /// Acknowledge the flashing P64 request.
    Proceed,
    /// Clear alarm registers and error lights.
    Reset,
}

/// Visible state of the landing DSKY.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Panel {
    /// Number in the PROG window.
    pub program: u8,
    /// Verb, noun and three data registers.
    pub display: Display,
    /// VERB and NOUN are flashing.
    pub flashing: bool,
    /// KEY REL, the crew owns the display.
    pub key_release: bool,
    /// OPR ERR, invalid input or unsupported verb/noun pair.
    pub operator_error: bool,
    /// PROG, an alarm has been recorded.
    pub program_alarm: bool,
    /// Hardware restart warning.
    pub restart: bool,
    /// ALT, the landing radar altitude warning.
    pub altitude: bool,
    /// VEL, the landing radar velocity warning.
    pub velocity: bool,
    /// The five-second lamp test is in progress.
    pub lamp_test: bool,
}

#[derive(Clone, Copy, Debug)]
enum Field {
    Verb,
    Noun,
}

#[derive(Clone, Debug)]
struct Entry {
    display: Display,
    field: Field,
}

impl Entry {
    fn selected(&mut self) -> &mut String {
        match self.field {
            Field::Verb => &mut self.display.verb,
            Field::Noun => &mut self.display.noun,
        }
    }
}

/// PINBALL's display and monitor subset for powered descent. The keyboard
/// edits a snapshot so guidance cannot change digits under the operator.
#[derive(Default, Clone, Debug)]
pub struct Dsky {
    entry: Option<Entry>,
    held: Option<Display>,
    monitor: Option<u8>,
    error: bool,
    test_until: f64,
    restarts: u32,
}

impl Dsky {
    /// Read the current panel without changing keyboard or guidance state.
    pub fn panel(&self, flight: &Flight) -> Panel {
        // STARTSB2 clears DSPLOCK, MONSAVE, VERBREG and NOUNREG.
        if self.restarts != flight.executive().restarts() {
            return Self::default().read_panel(flight);
        }
        self.read_panel(flight)
    }

    fn read_panel(&self, flight: &Flight) -> Panel {
        let testing = flight.time() < self.test_until;
        let automatic = self.entry.is_none() && self.held.is_none() && self.monitor.is_none();
        let program = match flight.pass().program {
            Program::P63 => 63,
            Program::P64 => 64,
            Program::P65 => 65,
            Program::P66 => 66,
            Program::P67 => 67,
        };
        let display = if testing {
            Display {
                verb: "88".into(),
                noun: "88".into(),
                registers: std::array::from_fn(|_| "+88888".into()),
            }
        } else if let Some(entry) = &self.entry {
            entry.display.clone()
        } else if let Some(held) = &self.held {
            held.clone()
        } else {
            let noun = self.monitor.unwrap_or(match program {
                63 => 63,
                64 => 64,
                _ => 60,
            });
            let mut display = read(flight, noun).expect("validated display");
            if self.monitor.is_some() {
                display.verb = if noun == 9 { "15" } else { "16" }.into();
            }
            display
        };
        Panel {
            program: if testing { 88 } else { program },
            display,
            flashing: testing || (automatic && flight.awaiting_proceed()),
            key_release: testing || !automatic,
            operator_error: testing || self.error,
            program_alarm: testing || flight.executive().alarms()[0] != 0,
            restart: testing || flight.executive().restart_light(),
            altitude: testing || flight.radar().altitude_warning(),
            velocity: testing || flight.radar().velocity_warning(),
            lamp_test: testing,
        }
    }

    /// Process one key. Unsupported commands light OPR ERR. Neither the
    /// keyboard nor a simulated proceed action advances the flight clock.
    pub fn press(&mut self, flight: &mut Flight, key: Key) {
        let restarts = flight.executive().restarts();
        if self.restarts != restarts {
            *self = Self {
                restarts,
                ..Self::default()
            };
        }
        match key {
            Key::Verb | Key::Noun => {
                let display = self.panel(flight).display;
                let field = if key == Key::Verb {
                    Field::Verb
                } else {
                    Field::Noun
                };
                let mut entry = Entry { display, field };
                *entry.selected() = "  ".into();
                self.entry = Some(entry);
            }
            Key::Clear => {
                if let Some(entry) = &mut self.entry {
                    *entry.selected() = "  ".into();
                } else {
                    self.error = true;
                }
            }
            Key::Digit(n) => {
                if let Some(entry) = &mut self.entry
                    && n < 10
                {
                    let field = entry.selected();
                    if let Some(i) = field.find(' ') {
                        field.replace_range(i..i + 1, &n.to_string());
                        return;
                    }
                }
                self.error = true;
            }
            Key::Reset => {
                self.error = false;
                self.test_until = 0.;
                flight.reset_lights();
            }
            Key::Release => {
                if self.entry.take().is_none() && self.held.is_none() {
                    self.monitor = None;
                }
                self.held = None;
            }
            Key::Proceed => {
                self.release();
                flight.proceed();
            }
            Key::Enter => {
                if !self.enter(flight) {
                    self.error = true;
                }
            }
        }
    }

    fn release(&mut self) {
        self.entry = None;
        self.monitor = None;
        self.held = None;
    }

    fn enter(&mut self, flight: &mut Flight) -> bool {
        let Some(entry) = &self.entry else {
            return false;
        };
        let Ok(verb) = entry.display.verb.parse::<u8>() else {
            return false;
        };
        match verb {
            5 | 6 | 15 | 16 => {
                let Ok(noun) = entry.display.noun.parse::<u8>() else {
                    return false;
                };
                if (verb % 10 == 5) != (noun == 9) {
                    return false;
                }
                let Some(snapshot) = read(flight, noun) else {
                    return false;
                };
                self.entry = None;
                if verb >= 10 {
                    self.held = None;
                    self.monitor = Some(noun);
                } else {
                    self.held = Some(snapshot);
                }
            }
            32 | 34 => self.release(),
            33 => {
                self.release();
                flight.proceed();
            }
            35 => {
                self.release();
                self.test_until = flight.time() + 5.;
            }
            57 | 58 => {
                flight.enable_radar(verb == 57);
                self.entry = None;
                self.held = None;
            }
            _ => return false,
        }
        true
    }
}

fn read(flight: &Flight, noun: u8) -> Option<Display> {
    let p = flight.pass();
    let nav = flight.navigation();
    let velocity = |v: f64| (v * D as f64 / VELOCITY).round() as i32;
    let altitude = |v: f64| (v * D as f64 / POSITION).round() as i32;
    let rate = if p.program == Program::P66 {
        p.altitude_rate
    } else {
        nav.altitude_rate()
    };
    let h = if p.program == Program::P66 {
        p.altitude
    } else {
        nav.altitude()
    };
    let words = match noun {
        9 => flight.executive().alarms().map(i32::from),
        60 => [
            velocity(p.horizontal_speed),
            velocity(rate),
            altitude(nav.altitude()),
        ],
        63 => [velocity(nav.speed()), velocity(rate), altitude(h)],
        64 => [
            100 * i32::from(p.redesignation_seconds)
                + i32::from(p.lpd_angle.unwrap_or(0).clamp(0, 99)),
            velocity(rate),
            altitude(nav.altitude()),
        ],
        66 => [
            flight.radar_range() as i32,
            if flight.radar().antenna == Antenna::Descent {
                1
            } else {
                2
            },
            0,
        ],
        67 => flight.radar_velocity(),
        68 => {
            let (range, time) = flight.range_time_display();
            [
                altitude(range),
                time,
                altitude(flight.altitude_difference()),
            ]
        }
        _ => return None,
    };
    Display::from_words(noun, words)
}
