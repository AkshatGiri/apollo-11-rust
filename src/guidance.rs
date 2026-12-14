//! LUNLAND: one guidance pass, separated from interrupts and the executive.
use crate::fixed::{POSITION, Vector};
use crate::landing::{Axes, Motion, Site, Time};
use crate::rate::{self, Rate};
use crate::throttle::EngineInput;
use crate::{Error, Frame, Navigation, Phase, RatePass, RateReadings, State, Throttle, Vec3};

/// Navigation and attitude at the instant of a guidance pass.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    /// Current Moon-centered inertial state.
    pub state: State,
    /// Local gravitational acceleration in stable-member axes, m/s².
    pub gravity: Vec3,
    /// Current vehicle mass in kg.
    pub mass: f64,
    /// Navigation base axes (XNBPIP, YNBPIP, ZNBPIP). X is the thrust axis.
    pub body: Frame,
    /// Estimate of present thrust acceleration (m/s²) for P66. Include any
    /// correction for the averaging interval of the accelerometers.
    pub thrust_acceleration: f64,
}

/// Pilot actions since the last pass. Click counts are signed and consumed once.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Pilot {
    /// No switch inputs. P66 retains its captured rate, P67 returns to P66.
    #[default]
    Auto,
    /// Respond to the flashing P64 display, permitting later redesignations.
    Proceed,
    /// Move the P64 aim point, if enabled. One click is 0.5° in elevation
    /// or 2° in azimuth, in the sign convention of COUNT'EM.
    Redesignate {
        /// Signed pitch clicks.
        elevation: i16,
        /// Signed roll clicks.
        azimuth: i16,
    },
    /// Attitude hold. A nonzero switch count selects P66. Positive clicks
    /// increase altitude rate (slow a descent).
    AttitudeHold {
        /// Net rate-of-descent switch clicks.
        clicks: i16,
    },
    /// Select P67. Returning the throttle to automatic selects P66.
    ManualThrottle,
}

/// Active Luminary program.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Program {
    /// Automatic braking.
    P63,
    /// Automatic approach.
    P64,
    /// Automatic vertical descent.
    P65,
    /// Pilot attitude with automatic rate-of-descent throttle.
    P66,
    /// Pilot attitude and manual throttle.
    P67,
}

/// Outputs to the attitude and thrust controllers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Command {
    /// P63 through P65.
    Automatic {
        /// Requested specific thrust magnitude (/AFC/), in m/s² before limiting.
        acceleration: f64,
        /// Unit thrust direction after AFCCALC2's downrange limit.
        direction: Vec3,
        /// Window pointing direction. P65 leaves the previous reference alone.
        window: Option<Vec3>,
    },
    /// P66 commands only the engine.
    RateOfDescent {
        /// Desired radial velocity (VDGVERT), m/s, positive up.
        target_rate: f64,
        /// Requested specific thrust, limited to the P66 force range, m/s².
        acceleration: f64,
    },
    /// P67 produces no automatic command.
    Manual,
}

impl Command {
    /// Acceleration demand for the throttle controller, if under computer control.
    pub fn acceleration(self) -> Option<f64> {
        match self {
            Self::Automatic { acceleration, .. } | Self::RateOfDescent { acceleration, .. } => {
                Some(acceleration)
            }
            Self::Manual => None,
        }
    }
}

/// Guidance outputs and display quantities for the completed pass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pass {
    /// Program that produced this command. A phase change takes effect next pass.
    pub program: Program,
    /// Steering and throttle outputs.
    pub command: Command,
    /// Seconds to the current mathematical target in P63 or P64.
    pub time_to_go: Option<f64>,
    /// Height above landing site radius, m.
    pub altitude: f64,
    /// Radial velocity, m/s.
    pub altitude_rate: f64,
    /// Indicated speed in the guidance Y–Z plane (VHORIZ) for P63–P65,
    /// or in the local horizontal plane for P66–P67, m/s.
    pub horizontal_speed: f64,
    /// Indicated straight-line distance to the landing site in meters.
    /// Fixed-point RANGEDSP may read zero before surface contact.
    pub slant_range: f64,
    /// P64 depression angle in degrees, before display rounding.
    pub look_angle: Option<f64>,
    /// Whole-degree LOOKANGL from the onboard SPARCSIN approximation.
    pub lpd_angle: Option<i16>,
    /// TTFDISP in signed centiseconds. P65 continues the approach clock
    /// through zero even though it no longer solves for a time to target.
    pub display_time: Option<i32>,
    /// TREDES, seconds left to redesignate, capped at 99.
    pub redesignation_seconds: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Mode {
    Quadratic(Phase, Time),
    Vertical(Time),
    Rate(Rate),
    Manual,
}

impl Mode {
    fn program(self) -> Program {
        match self {
            Self::Quadratic(Phase::Braking, _) => Program::P63,
            Self::Quadratic(Phase::Approach, _) => Program::P64,
            Self::Vertical(_) => Program::P65,
            Self::Rate(_) => Program::P66,
            Self::Manual => Program::P67,
        }
    }

    // GUILDENSTERN reads the manual-throttle discrete before attitude hold.
    fn monitor(self, pilot: Pilot, altitude_rate: f64) -> Result<Self, Error> {
        if pilot == Pilot::ManualThrottle {
            return Ok(Self::Manual);
        }
        let clicks = match pilot {
            Pilot::AttitudeHold { clicks } => clicks,
            _ => 0,
        };
        let old_rate = match self {
            Self::Rate(rate) => rate,
            Self::Manual => Rate::capture(altitude_rate)?,
            _ if clicks != 0 => Rate::capture(altitude_rate)?,
            _ => return Ok(self),
        };
        Ok(Self::Rate(old_rate.adjust(clicks)?))
    }
}

/// Persistent guidance memory. The caller supplies a fresh navigation solution
/// every pass, normally every 2 s, or every 1 s during P66.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Guidance {
    mode: Mode,
    site: Site,
    axes: Axes,
    redesignation_enabled: bool,
}

impl Guidance {
    pub(crate) fn acknowledge(&mut self) {
        self.redesignation_enabled = true;
    }

    pub(crate) fn acknowledged(&self) -> bool {
        self.redesignation_enabled
    }

    /// Begin at a quadratic phase with an initial time-to-go estimate (s).
    /// `site` is the Moon-centered landing site at the initial epoch (m).
    /// `moon_rotation` is the angular velocity vector (rad/s). The initial
    /// estimate must be positive and below 1,310.72 s. The sample clock
    /// starts at zero.
    pub fn new(
        phase: Phase,
        time_to_go: f64,
        site: Vec3,
        moon_rotation: Vec3,
        frame: Frame,
    ) -> Result<Self, Error> {
        Ok(Self::from_parts(
            phase,
            Time::new(time_to_go)?,
            Site::new(site, moon_rotation)?,
            Axes::new(frame)?,
        ))
    }

    // Preserve /LAND/, CG and TTF/8 when switching from the ignition
    // planner to the first P63 pass.
    pub(crate) fn from_parts(phase: Phase, time: Time, site: Site, axes: Axes) -> Self {
        Self {
            mode: Mode::Quadratic(phase, time),
            site,
            axes,
            redesignation_enabled: false,
        }
    }

    /// Scheduled program before processing the next pilot input.
    pub fn program(&self) -> Program {
        self.mode.program()
    }

    /// Current landing site after rotation and any redesignations.
    pub fn site(&self) -> Vec3 {
        self.site.position
    }

    /// CG to use for the next pass.
    pub fn frame(&self) -> Frame {
        self.axes.frame
    }

    /// Advance by `elapsed` seconds and compute guidance for `sample`.
    /// Zero elapsed time is useful at the initial epoch. In automatic
    /// guidance the interval is rounded to centiseconds. Inputs outside
    /// the AGC's numerical range return [`Error::InvalidInput`]. On any
    /// error, the state is unchanged and the caller may retry the same pass.
    pub fn step(&mut self, elapsed: f64, sample: Sample, pilot: Pilot) -> Result<Pass, Error> {
        let mut next = *self;
        let (pass, _) = next.advance(elapsed, sample, pilot, None, None)?;
        *self = next;
        Ok(pass)
    }

    /// Run P66 using accelerometer counts and the last throttle correction.
    /// Supply the state at the last navigation update and the current body
    /// attitude. The thrust estimate in `sample` is unused. The switch action
    /// must enter or continue P66. On failure the guidance state is unchanged.
    pub fn step_p66(
        &mut self,
        elapsed: f64,
        sample: Sample,
        pilot: Pilot,
        readings: RateReadings,
        throttle: &Throttle,
    ) -> Result<RatePass, Error> {
        let mut next = *self;
        let (pass, engine) =
            next.advance(elapsed, sample, pilot, Some((readings, throttle)), None)?;
        let engine = engine.ok_or(Error::InvalidInput)?;
        *self = next;
        Ok(RatePass { pass, engine })
    }

    // Flight already snapshots the entire control loop transactionally.
    // Retain the two AGC words when navigation feeds guidance directly.
    pub(crate) fn advance(
        &mut self,
        elapsed: f64,
        sample: Sample,
        pilot: Pilot,
        readings: Option<(RateReadings, &Throttle)>,
        registers: Option<&Navigation>,
    ) -> Result<(Pass, Option<EngineInput>), Error> {
        if !elapsed.is_finite()
            || elapsed < 0.0
            || !sample.mass.is_finite()
            || sample.mass <= 0.0
            || (readings.is_none()
                && (!sample.thrust_acceleration.is_finite() || sample.thrust_acceleration < 0.0))
        {
            return Err(Error::InvalidInput);
        }
        let State { position, velocity } = sample.state;
        let up = position.unit()?;
        let mut radial_rate =
            registers.map_or(velocity.checked()?.dot(up), Navigation::altitude_rate);
        let mut engine = None;
        sample.gravity.checked()?;
        self.mode = self.mode.monitor(pilot, radial_rate)?;
        if readings.is_some() && self.program() != Program::P66 {
            return Err(Error::InvalidInput);
        }
        let program = self.program();
        match &mut self.mode {
            Mode::Quadratic(_, time) | Mode::Vertical(time) => {
                *time = time.advanced(self.site.advance(elapsed)?);
            }
            // Pilot modes bypass TTFINCR. Maintain the physical site for display.
            Mode::Rate(_) | Mode::Manual => {
                let site = self.site.position;
                self.site.position =
                    (site + self.site.rotation.cross(site) * elapsed).unit()? * site.norm();
            }
        }

        // A standalone Sample already supplies XNBPIP and YNBPIP. The
        // instrumented flight derives them from the gimbal counters.
        let axes = registers.map(|_| crate::instruments::body_axes(sample.body));
        // REDESIG precedes RGVGCALC. The cutoff uses the advanced estimate.
        if let Mode::Quadratic(Phase::Approach, time) = self.mode
            && self.redesignation_enabled
            && time.countdown() > 0
        {
            // REDFLAG also runs REDESIG on cycles with no new clicks.
            let (elevation, azimuth) = match pilot {
                Pilot::Redesignate { elevation, azimuth } => (elevation, azimuth),
                _ => (0, 0),
            };
            let (r, y) = match (registers, axes) {
                (Some(n), Some([_, y, _])) => (n.position, y),
                _ => (
                    Vector::encode(position, POSITION)?,
                    Vector::encode(sample.body.y(), 2.)?,
                ),
            };
            self.site.redesignate(r, y, elevation, azimuth)?;
        }

        let offset = position - self.site.position;
        let mut altitude =
            registers.map_or(position.norm() - self.site.radius(), Navigation::altitude);
        let motion = || match registers {
            Some(n) => Motion::from_registers(n.position, n.velocity, self.site, self.axes),
            None => Motion::new(sample.state, self.site, self.axes),
        };
        let thrust = |command| match registers {
            Some(n) => self.axes.thrust_registers(command, n.gravity, n.mass),
            None => self.axes.thrust(command, sample.gravity, sample.mass),
        };
        let (horizontal_speed, slant_range);
        let mut time_to_go = None;
        let mut look_angle = None;
        let mut lpd_angle = None;
        let mut display_time = None;
        let mut redesignation_seconds = 0;
        let command = match self.mode {
            Mode::Quadratic(phase, time) => {
                let motion = motion()?;
                (horizontal_speed, slant_range) = motion.display()?;
                let (time, command) = motion.solve(phase, time)?;
                let t = time.seconds();
                time_to_go = Some(t);
                display_time = Some(time.display_centiseconds());
                let thrust = thrust(command)?;
                self.axes = self.axes.next(phase, &motion, time)?;
                let window = match phase {
                    Phase::Braking => match registers {
                        Some(n) => n.up().unit()?,
                        None => motion.braking_window()?,
                    },
                    Phase::Approach => {
                        let sight = (-offset).unit()?;
                        look_angle = Some(
                            (-sight.dot(sample.body.x()))
                                .clamp(-1.0, 1.0)
                                .asin()
                                .to_degrees(),
                        );
                        let x = match axes {
                            Some([x, _, _]) => x,
                            None => Vector::encode(sample.body.x(), 2.)?,
                        };
                        lpd_angle = Some(motion.look_angle(x)?);
                        redesignation_seconds = time.countdown();
                        self.redesignation_enabled = (self.redesignation_enabled
                            || pilot == Pilot::Proceed)
                            && redesignation_seconds > 0;
                        motion.approach_window(x, self.axes)?
                    }
                };
                self.mode = if time.switches(phase) {
                    match phase {
                        Phase::Braking => Mode::Quadratic(Phase::Approach, time.start_approach()),
                        Phase::Approach => Mode::Vertical(time),
                    }
                } else {
                    Mode::Quadratic(phase, time)
                };
                Command::Automatic {
                    acceleration: thrust.acceleration,
                    direction: thrust.direction()?,
                    window: Some(window),
                }
            }
            Mode::Vertical(time) => {
                display_time = Some(time.display_centiseconds());
                let motion = motion()?;
                (horizontal_speed, slant_range) = motion.display()?;
                let thrust = thrust(motion.vertical()?)?;
                Command::Automatic {
                    acceleration: thrust.acceleration,
                    direction: thrust.direction()?,
                    window: None,
                }
            }
            Mode::Rate(target_rate) => {
                let solution = rate::solve(self.site, target_rate, sample, readings, registers)?;
                engine = Some(solution.engine);
                radial_rate = solution.display.radial_rate;
                altitude = solution.display.altitude;
                horizontal_speed = solution.display.horizontal_speed;
                slant_range = offset.norm();
                solution.command
            }
            Mode::Manual => {
                let display = rate::manual(self.site, sample, registers)?;
                radial_rate = display.radial_rate;
                altitude = display.altitude;
                horizontal_speed = display.horizontal_speed;
                slant_range = offset.norm();
                Command::Manual
            }
        };
        if ![altitude, radial_rate, horizontal_speed, slant_range]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(Error::InvalidInput);
        }
        Ok((
            Pass {
                program,
                command,
                time_to_go,
                altitude,
                altitude_rate: radial_rate,
                horizontal_speed,
                slant_range,
                look_angle,
                lpd_angle,
                display_time,
                redesignation_seconds,
            },
            engine,
        ))
    }
}
