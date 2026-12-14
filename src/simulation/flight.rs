//! Physical plant and sensor timing. The dynamics and synthetic radar hardware
//! are simulation choices. Guidance never receives the physical state directly
//! after initialization.
use super::{MASS, ROTATION, SITE, coast, propagate};
use crate::executive::{Alarm, Executive, Job};
use crate::{
    Antenna, Autopilot, Beam, Command, ENGINE_LAG, Error, FULL_THRUST, Frame, Guidance,
    LandingRadar, Navigation, PULSES_PER_NEWTON, PULSES_PER_SECOND, Pass, Pilot, PipaInterval,
    Program, RadarUpdate, RateReadings, Sample, State, TRIM_ACCELERATION, TRIM_TIME, Throttle,
    Vec3, VelocityReading, plan_ignition,
};

const DELAY: f64 = 0.30;
const DT: f64 = 0.01;
const DPS_EXHAUST_SPEED: f64 = 2955.88868;

#[derive(Clone, Copy, Debug)]
struct Actuator {
    actual: f64,
    requested: f64,
    delay: u16,
}

impl Actuator {
    fn command(&mut self, position: f64) {
        self.requested = position.clamp(348., 3841.);
        self.delay = ((DELAY + ENGINE_LAG) / DT).round() as u16;
    }

    fn force(&self) -> f64 {
        (self.actual / PULSES_PER_NEWTON).min(FULL_THRUST)
    }

    fn step(&mut self) -> f64 {
        if self.delay != 0 {
            self.delay -= 1;
            return self.force();
        }
        let old = self.force();
        let slew = PULSES_PER_SECOND * DT;
        self.actual += (self.requested - self.actual).clamp(-slew, slew);
        (old + self.force()) * 0.5
    }
}

// Ideal pulse generators retain the uncounted fraction across counter reads.
#[derive(Clone, Copy, Debug, Default)]
struct Accelerometers {
    counts: Vec3,
}

impl Accelerometers {
    fn read(&self, cs: u16) -> PipaInterval {
        let p = self.counts;
        PipaInterval {
            counts: [p.x, p.y, p.z].map(|v| v.round() as i16),
            centiseconds: cs,
        }
    }

    fn take_second(&mut self) -> PipaInterval {
        let interval = self.read(100);
        let [x, y, z] = interval.counts.map(f64::from);
        self.counts = self.counts - Vec3::new(x, y, z);
        interval
    }
}

/// Landing radar activity on the latest two-second navigation cycle.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct RadarCycle {
    /// Antenna orientation used for this cycle.
    pub antenna: Antenna,
    /// Normalized HMEAS used in this update.
    pub range_count: Option<u32>,
    /// Sample at the midpoint of the Doppler measurements.
    pub velocity_sample: Option<VelocityReading>,
    /// Height update, if tracking.
    pub height: Option<RadarUpdate>,
    /// Velocity beam and update, if sampled.
    pub velocity: Option<(Beam, RadarUpdate)>,
}

#[derive(Clone, Copy, Debug, Default)]
struct Receiver {
    radar: LandingRadar,
    cycle: RadarCycle,
    beam: Beam,
    pending: Option<VelocityReading>,
    last_range: u32,
    last_velocity: [i32; 3],
    delta_h: f64,
    height_good: u8,
    velocity_good: u8,
    doppler: [f64; 3],
    reading: bool,
    reading_velocity: bool,
}

impl Receiver {
    fn sample_velocity(&mut self, state: State, body: Frame, at_sample: PipaInterval) {
        if !self.reading_velocity {
            return;
        }
        // The LRVEL request is for five readings. Sample 8 cs apart
        // (INITREAD's nominal 4 cs per half interval), centered on the
        // gimbal and PIPA snapshot taken by RDGIMS at 17 cs.
        let beam = self.beam;
        let axis = body.unproject(self.radar.antenna.velocity_axis(beam));
        let speed = axis.dot(state.velocity - ROTATION.cross(state.position));
        let reading = self.pending.get_or_insert(VelocityReading {
            beam,
            sum: 0,
            body,
            at_sample,
        });
        // The receiver counts whole cycles. Retain the uncounted
        // fraction, as each velocity channel has its own pulse train.
        let fraction = &mut self.doppler[beam as usize];
        let phase = *fraction + speed / beam.meters_per_second();
        let pulses = phase.round();
        *fraction = phase - pulses;
        reading.sum += pulses as i32;
        if at_sample.centiseconds == 17 {
            self.last_velocity[beam as usize] = pulses as i32;
            reading.at_sample = at_sample;
            reading.body = body;
        }
        if at_sample.centiseconds == 33 {
            self.beam = beam.next();
        }
    }

    fn slant_range(&self, state: State, body: Frame) -> Result<Option<u32>, Error> {
        // Intersect the physical beam with the lunar sphere. The AGC only
        // sees the quantized distance. Simulate loss of lock past 50,000 ft.
        let beam = body.unproject(self.radar.antenna.range_axis()).unit()?;
        let r = state.position;
        let b = -r.dot(beam);
        let c = r.dot(r) - SITE.dot(SITE);
        let discriminant = b * b - c;
        if b <= 0. || discriminant < 0. {
            return Ok(None);
        }
        let slant = c / (b + discriminant.sqrt());
        if slant > 15_240. {
            return Ok(None);
        }
        let scale = if slant > 760. { 5 } else { 1 };
        Ok(Some(
            (slant / (LandingRadar::RANGE_INCREMENT * f64::from(scale))).round() as u32 * scale,
        ))
    }

    fn update(
        &mut self,
        nav: &mut Navigation,
        state: State,
        body: Frame,
        program: Program,
    ) -> Result<(), Error> {
        self.cycle = RadarCycle {
            antenna: self.radar.antenna,
            ..RadarCycle::default()
        };
        if !self.reading {
            self.reading = nav.altitude() <= 15240.;
            return Ok(());
        }
        // HIGATASK inhibits readings during the antenna move. Model one
        // cycle without measurements, then assume a good position discrete.
        if self.radar.antenna == Antenna::Descent && program != Program::P63 {
            self.radar.antenna = Antenna::Hover;
            self.pending = None;
            return Ok(());
        }
        self.reading_velocity |= nav.speed() < 609.6;
        let Some(counts) = self.slant_range(state, body)? else {
            self.height_good = 0;
            self.velocity_good = 0;
            self.pending = None;
            return Ok(());
        };
        self.last_range = counts;
        // STILBADH and STILBADV wait two cycles after acquisition.
        if self.height_good == 2 {
            self.cycle.range_count = Some(counts);
            let reading = self.radar.range(nav, body, counts)?;
            self.delta_h = reading.residual;
            self.cycle.height = Some(reading);
        } else {
            self.height_good += 1;
        }
        if let Some(reading) = self.pending.take() {
            if self.velocity_good == 2 {
                self.cycle.velocity_sample = Some(reading);
                self.cycle.velocity =
                    Some((reading.beam, self.radar.velocity(nav, program, reading)?));
            } else {
                self.velocity_good += 1;
            }
        }
        Ok(())
    }
}

/// First intersection of the simulated vehicle and the Moon.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Touchdown {
    /// Seconds since ignition.
    pub time: f64,
    /// Physical position and velocity at contact.
    pub state: State,
    /// Landing site tracked by guidance at contact.
    pub site: Vec3,
}

impl Touchdown {
    /// Contact speed relative to the rotating surface, m/s.
    pub fn speed(&self) -> f64 {
        (self.state.velocity - ROTATION.cross(self.state.position)).norm()
    }
    /// Straight-line distance to the tracked landing site, m.
    pub fn miss(&self) -> f64 {
        (self.state.position - self.site).norm()
    }
}

/// Sensor snapshots, crew input and throttle output for replaying one pass.
/// The initial pass starts from a navigation fix and has no PIPA intervals.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct FlightRecord {
    /// Net pilot action at this boundary.
    pub pilot: Pilot,
    /// Two-second reading, absent for the intervening P66 rate pass.
    pub navigation: Option<PipaInterval>,
    /// Intervals used for RODCOMP, present in P66.
    pub rate: Option<RateReadings>,
    /// Signed pulses sent to the actuator. None in manual throttle.
    pub throttle_pulses: Option<i32>,
}

/// Instrumented descent from throttle-up. The physical state is available
/// separately so that navigation error and contact can be measured.
#[derive(Clone, Copy, Debug)]
pub struct Flight {
    executive: Executive,
    record: FlightRecord,
    state: State,
    mass: f64,
    autopilot: Autopilot,
    engine: Actuator,
    pipa: Accelerometers,
    first_second: PipaInterval,
    receiver: Receiver,
    navigation: Navigation,
    guidance: Guidance,
    throttle: Throttle,
    pass: Pass,
    range_display: f64,
    time_display: i32,
    manual: Option<f64>,
    contact: Option<Touchdown>,
}

impl Flight {
    /// Initialize from the same ignition plan as the automatic baseline.
    /// Radar updates start inhibited until [`Self::enable_radar`] is called.
    pub fn new() -> Result<Self, Error> {
        let plan = plan_ignition(SITE, ROTATION, MASS, coast)?;
        let state = propagate(
            coast(plan.time)?,
            TRIM_TIME,
            plan.direction * TRIM_ACCELERATION,
        )?;
        let mut guidance = plan.guidance;
        let body = Frame::from_xz(plan.direction, state.position)?;
        let mass = MASS * (-TRIM_ACCELERATION * TRIM_TIME / DPS_EXHAUST_SPEED).exp();
        let initial = Sample {
            state,
            gravity: state.gravity()?,
            body,
            mass,
            thrust_acceleration: FULL_THRUST / mass,
        };
        let navigation = Navigation::new(initial, SITE.norm(), ROTATION)?;
        let (pass, _) = guidance.advance(
            0.,
            navigation.sample(body),
            Pilot::Auto,
            None,
            Some(&navigation),
        )?;
        let mut executive = Executive::default();
        executive
            .schedule(200, Job::Servicer)
            .expect("empty waitlist");
        let mut flight = Self {
            executive,
            record: FlightRecord::default(),
            state,
            mass,
            autopilot: Autopilot::new(body),
            engine: Actuator {
                actual: 3841.,
                requested: 3841.,
                delay: 0,
            },
            pipa: Accelerometers::default(),
            first_second: PipaInterval::default(),
            receiver: Receiver::default(),
            navigation,
            guidance,
            throttle: Throttle::default(),
            pass,
            range_display: pass.slant_range,
            time_display: pass.display_time.unwrap_or_default(),
            manual: None,
            contact: None,
        };
        flight.command(2., None)?;
        Ok(flight)
    }

    fn seconds(&self) -> u32 {
        TRIM_TIME as u32 + (self.executive.clock() / 100) as u32
    }

    /// Pending jobs and alarms. The scheduler clock starts at throttle-up.
    pub fn executive(&self) -> &Executive {
        &self.executive
    }

    /// Cause real resource exhaustion in the job model, then recover.
    pub fn overload(&mut self, alarm: Alarm) -> Alarm {
        let raised = self.executive.overload(alarm);
        self.recover();
        raised
    }

    /// Simulate a hardware restart at the current job boundary.
    pub fn restart(&mut self) {
        self.executive.restart();
        self.recover();
    }

    fn recover(&mut self) {
        // Complete the major-mode display refresh at this job boundary.
        let first = self.executive.dispatch();
        debug_assert_eq!(first, Some(Job::Display));
        if self.pass.program == Program::P66 {
            // RESTART? / STRTP66A resets FCOLD and FWEIGHT, retaining VDGVERT.
            self.throttle = Throttle::default();
        }
    }

    /// Acknowledge executive alarms and the RESTART indicator.
    pub fn reset_lights(&mut self) {
        self.executive.reset_lights();
    }

    /// True while P64 is asking the crew to permit redesignations.
    pub fn awaiting_proceed(&self) -> bool {
        self.pass.program == Program::P64
            && self.pass.redesignation_seconds > 0
            && !self.guidance.acknowledged()
    }

    /// Acknowledge the flashing P64 display without advancing time.
    pub fn proceed(&mut self) -> bool {
        if !self.awaiting_proceed() {
            return false;
        }
        self.guidance.acknowledge();
        true
    }

    /// Last normalized radar slant range count for N66.
    pub fn radar_range(&self) -> u32 {
        self.receiver.last_range
    }
    /// Latest single Doppler reading for each antenna axis, for N67.
    /// These are the three most recent midpoints, sampled at different times.
    pub fn radar_velocity(&self) -> [i32; 3] {
        self.receiver.last_velocity
    }
    // RGVGCALC and TDISPSET run through P65. After a pilot takeover,
    // N68 continues to display the last RANGEDSP and TTFDISP words.
    pub(crate) fn range_time_display(&self) -> (f64, i32) {
        (self.range_display, self.time_display)
    }

    /// Last radar altitude residual in meters for N68.
    pub fn altitude_difference(&self) -> f64 {
        self.receiver.delta_h
    }

    /// Measurements, switches and actuator pulses on the last guidance pass.
    pub fn record(&self) -> FlightRecord {
        self.record
    }

    /// Most recent guidance output.
    pub fn pass(&self) -> Pass {
        self.pass
    }
    /// Unexpired correction for the next throttle pass, in newtons.
    pub fn force_correction(&self) -> f64 {
        self.throttle.force_correction(0.)
    }

    /// Burn time in seconds.
    pub fn time(&self) -> f64 {
        self.contact
            .map_or(f64::from(self.seconds()), |contact| contact.time)
    }
    /// Physical state from the simulator.
    pub fn actual(&self) -> State {
        self.state
    }
    /// Estimated state and navigation display registers.
    pub fn navigation(&self) -> &Navigation {
        &self.navigation
    }
    /// Physical attitude.
    pub fn body(&self) -> Frame {
        self.autopilot.body()
    }
    /// Attitude, target, rates and jet commands.
    pub fn autopilot(&self) -> &Autopilot {
        &self.autopilot
    }
    /// Current aim point, including rotation and any P64 redesignations (m).
    pub fn site(&self) -> Vec3 {
        self.guidance.site()
    }
    /// Local up, crossrange and downrange directions at the landing site.
    pub fn frame(&self) -> Frame {
        self.guidance.frame()
    }
    /// Set pilot attitude in P66 or P67. Tilts in radians are positive
    /// for thrust toward downrange and crossrange, respectively.
    pub fn tilt(&mut self, downrange: f64, crossrange: f64) -> Result<(), Error> {
        if !(matches!(self.pass.program, Program::P66 | Program::P67)
            && downrange.abs() < std::f64::consts::FRAC_PI_2
            && crossrange.abs() < std::f64::consts::FRAC_PI_2)
        {
            return Err(Error::InvalidInput);
        }
        let up = self.navigation.state().position.unit()?;
        let heading = Frame::from_xz(up, self.frame().z())?;
        let direction = up + heading.y() * crossrange.tan() + heading.z() * downrange.tan();
        self.autopilot
            .point(Frame::from_xz(direction, heading.z())?);
        Ok(())
    }
    /// Current engine thrust in newtons.
    pub fn thrust(&self) -> f64 {
        if self.contact.is_some() {
            0.
        } else {
            self.engine.force()
        }
    }
    /// Permit or inhibit radar corrections. This leaves measurement collection active.
    pub fn enable_radar(&mut self, enabled: bool) {
        self.receiver.radar.enabled = enabled;
    }
    /// Receiver state including the two warning indicators.
    pub fn radar(&self) -> &LandingRadar {
        &self.receiver.radar
    }
    /// Readings processed in the last navigation cycle.
    pub fn readings(&self) -> RadarCycle {
        self.receiver.cycle
    }
    /// Contact terminates the simulation.
    pub fn contact(&self) -> Option<Touchdown> {
        self.contact
    }

    /// Select manual throttle at a fraction of full thrust, or return control
    /// to the computer. The mechanical stops still apply.
    pub fn manual_throttle(&mut self, fraction: Option<f64>) -> Result<(), Error> {
        if fraction.is_some_and(|f| !(0.0..=1.).contains(&f)) {
            return Err(Error::InvalidInput);
        }
        self.manual = fraction;
        Ok(())
    }

    /// Fly to the next guidance pass or first surface contact. Pilot actions
    /// apply at the new pass. Failed steps do not consume time or sensor data.
    pub fn advance(&mut self, pilot: Pilot) -> Result<Pass, Error> {
        self.advance_with_controls(|_| Ok(pilot))
    }

    // Keep a pilot's throttle switch and attitude changes in the same
    // transaction as the guidance pass that acts on them.
    pub(super) fn advance_with_controls(
        &mut self,
        controls: impl FnOnce(&mut Self) -> Result<Pilot, Error>,
    ) -> Result<Pass, Error> {
        if self.contact.is_some() {
            return Ok(self.pass);
        }
        let mut next = *self;
        let pilot = controls(&mut next)?;
        next.advance_inner(pilot)?;
        *self = next;
        Ok(self.pass)
    }

    fn advance_inner(&mut self, pilot: Pilot) -> Result<(), Error> {
        let mut elapsed = 0.;
        let previous = self.record;
        self.record = FlightRecord::default();
        loop {
            if self.integrate_second(elapsed)? {
                self.record = previous;
                return Ok(());
            }
            elapsed += 1.;
            let last = self.pipa.take_second();
            self.executive
                .advance(100)
                .map_err(|_| Error::InvalidInput)?;
            if self.seconds() % 2 == 1 {
                self.first_second = last;
            }
            while let Some(job) = self.executive.dispatch() {
                match job {
                    Job::Servicer => {
                        self.navigate(last)?;
                        self.executive
                            .schedule(200, Job::Servicer)
                            .map_err(|_| Error::InvalidInput)?;
                        self.executive
                            .request(Job::Guidance)
                            .map_err(|_| Error::InvalidInput)?;
                    }
                    Job::Guidance | Job::Rate => {
                        self.control(pilot, last, elapsed)?;
                        if job == Job::Guidance && self.pass.program == Program::P66 {
                            self.executive
                                .schedule(100, Job::Rate)
                                .map_err(|_| Error::InvalidInput)?;
                        }
                        return Ok(());
                    }
                    _ => unreachable!("only descent jobs are scheduled during a flight"),
                }
            }
        }
    }

    fn navigate(&mut self, last: PipaInterval) -> Result<(), Error> {
        let counts = std::array::from_fn(|i| self.first_second.counts[i] + last.counts[i]);
        let reading = PipaInterval {
            counts,
            centiseconds: 200,
        };
        self.record.navigation = Some(reading);
        self.navigation.advance(reading)?;
        self.receiver.update(
            &mut self.navigation,
            self.state,
            self.autopilot.body(),
            self.pass.program,
        )?;
        self.navigation.finish_cycle()
    }

    fn control(&mut self, pilot: Pilot, last: PipaInterval, elapsed: f64) -> Result<(), Error> {
        let pilot = if self.manual.is_some() {
            Pilot::ManualThrottle
        } else {
            pilot
        };
        self.record.pilot = pilot;
        let rate = pilot != Pilot::ManualThrottle
            && (matches!(self.pass.program, Program::P66 | Program::P67)
                || matches!(pilot, Pilot::AttitudeHold { clicks } if clicks != 0));
        if matches!(self.pass.command, Command::Automatic { .. })
            && (rate || pilot == Pilot::ManualThrottle)
        {
            self.autopilot.point(self.body());
        }
        let nav = self.navigation.sample(self.body());
        self.record.rate = rate.then_some(RateReadings {
            since_navigation: if self.seconds() % 2 == 1 {
                last
            } else {
                PipaInterval::default()
            },
            since_control: last,
            bias: Vec3::ZERO,
        });
        let (pass, engine) = self.guidance.advance(
            elapsed,
            nav,
            pilot,
            self.record.rate.map(|p| (p, &self.throttle)),
            Some(&self.navigation),
        )?;
        self.pass = pass;
        if let Some(ttf) = pass.display_time {
            self.time_display = ttf;
        }
        if matches!(pass.command, Command::Automatic { .. }) {
            self.range_display = pass.slant_range;
        }
        let pulses = engine
            .map(|engine| {
                self.throttle
                    .update_p66(&crate::RatePass { pass, engine }, elapsed, DELAY)
            })
            .transpose()?;
        self.command(elapsed, pulses)?;
        Ok(())
    }

    fn command(&mut self, elapsed: f64, pulses: Option<i32>) -> Result<(), Error> {
        let command = self.pass.command;
        if let Command::Automatic {
            direction, window, ..
        } = command
        {
            let reference = window.unwrap_or(self.autopilot.target().z());
            self.autopilot.point(Frame::from_xz(direction, reference)?);
        }
        let pulses = match command {
            Command::Automatic { acceleration, .. } => {
                Some(
                    self.throttle
                        .automatic(acceleration, &self.navigation, elapsed, DELAY)?,
                )
            }
            Command::RateOfDescent { .. } => pulses,
            Command::Manual => {
                self.throttle = Throttle::default();
                None
            }
        };
        self.record.throttle_pulses = pulses;
        if let Some(n) = pulses {
            self.engine.command(self.engine.actual + f64::from(n));
        } else if let Some(fraction) = self.manual {
            self.engine
                .command(fraction * FULL_THRUST * PULSES_PER_NEWTON);
        }
        Ok(())
    }

    fn integrate_second(&mut self, elapsed: f64) -> Result<bool, Error> {
        let mass = self.navigation.autopilot_mass();
        for i in 0..100 {
            self.autopilot.centisecond(mass)?;
            let force = self.engine.step();
            let thrust = self.body().x() * (force / self.mass);
            let next = propagate(self.state, DT, thrust)?;
            if next.position.norm() <= SITE.norm() {
                let (mut lo, mut hi) = (0., DT);
                for _ in 0..30 {
                    let mid = (lo + hi) / 2.;
                    if propagate(self.state, mid, thrust)?.position.norm() > SITE.norm() {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                self.state = propagate(self.state, hi, thrust)?;
                let dt = f64::from(i) * DT + hi;
                let time = f64::from(self.seconds()) + dt;
                let site = self.guidance.site();
                let remaining = dt + elapsed;
                let site = (site + ROTATION.cross(site) * remaining).unit()? * SITE.norm();
                self.contact = Some(Touchdown {
                    time,
                    state: self.state,
                    site,
                });
                return Ok(true);
            }
            self.state = next;
            self.mass -= force * DT / DPS_EXHAUST_SPEED;
            self.pipa.counts = self.pipa.counts + thrust * (DT * 100.);
            if self.seconds().is_multiple_of(2) && matches!(i, 0 | 8 | 16 | 24 | 32) {
                self.receiver
                    .sample_velocity(self.state, self.body(), self.pipa.read(i + 1));
            }
        }
        Ok(false)
    }
}
