//! Pilot rate-of-descent guidance, RODCOMP (Luminary 099 pp. 816–819).
use crate::fixed::{B, D, Dp, POSITION, ROTATION, Vector};
use crate::landing::{ACCELERATION, MASS, Site, VELOCITY};
use crate::throttle::EngineInput;
use crate::{Command, Error, Navigation, Pass, PipaInterval, Sample, Throttle, Vec3};

// Apollo 11 pad load, RODSCALE through MAXFORCE.
const CLICK: i64 = 0o14370;
const TAU: Dp = Dp::words(0o11300, 0);
const LAG_OVER_TAU: Dp = Dp::words(0o15164, 0o1420);
const MIN_FORCE: Dp = Dp::words(1, 0o27631);
const MAX_FORCE: Dp = Dp::words(0o13, 0o6551);
const GSCALE: Dp = Dp::words(800, 0);

/// P66 runs between navigation updates. The counts used for velocity can
/// span a different interval from those used to estimate thrust.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RateReadings {
    /// Accumulated counts since the state in the navigation sample (PIPTIME).
    pub since_navigation: PipaInterval,
    /// Counts since the last rate pass (LASTTPIP), including any counter reset.
    pub since_control: PipaInterval,
    /// Accelerometer bias in stable-member axes, m/s² (VBIAS).
    pub bias: Vec3,
}

/// A P66 guidance pass and the uncorrected observation for THROTTLE.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RatePass {
    /// Pilot guidance and display quantities.
    pub pass: Pass,
    pub(crate) engine: EngineInput,
}

impl RatePass {
    /// Raw measured specific thrust in m/s², before adding the previous correction.
    pub fn measured_acceleration(&self) -> f64 {
        self.engine.measured.decode(ACCELERATION)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Rate(pub Dp);

impl Rate {
    pub fn capture(rate: f64) -> Result<Self, Error> {
        Ok(Self(Dp::encode(rate, VELOCITY)?))
    }

    pub fn adjust(self, clicks: i16) -> Result<Self, Error> {
        if i64::from(clicks).abs() >= B {
            return Err(Error::InvalidInput);
        }
        let target = self.0 + Dp::new(i64::from(clicks) * CLICK);
        if target.ticks().abs() >= D {
            return Err(Error::InvalidInput);
        }
        Ok(Self(target))
    }
}

pub(crate) struct Solution {
    pub command: Command,
    pub display: PilotDisplay,
    pub engine: EngineInput,
}

pub(crate) struct PilotDisplay {
    pub altitude: f64,
    pub radial_rate: f64,
    pub horizontal_speed: f64,
}

// HDOTDISP and HCALC1 are refreshed by RODCOMP. P67 jumps directly
// to VHORCOMP with the velocity from the last two-second navigation cycle.
fn display(
    site: Site,
    position: Vector,
    velocity: Vector,
    hdot: Dp,
    age: Dp,
    registers: Option<&Navigation>,
) -> Result<PilotDisplay, Error> {
    // MUNRVG stored DELVS before the radar corrected the position.
    let correction = match registers {
        Some(n) => n.rotation_velocity,
        None => position
            .cross(Vector::encode(site.rotation, ROTATION)?)
            .double()
            .double(),
    };
    let surface = (velocity.double().double() + correction).shift_right(2);
    let vertical = position.unit()?.scale(hdot).double();
    let altitude = age.times(2048).truncated_product(hdot) + position.agreed().magnitude()?
        - Dp::encode(site.radius(), POSITION)?;
    Ok(PilotDisplay {
        altitude: altitude.decode(POSITION),
        radial_rate: hdot.decode(VELOCITY),
        horizontal_speed: (surface - vertical).magnitude()?.decode(VELOCITY),
    })
}

pub(crate) fn manual(
    site: Site,
    sample: Sample,
    registers: Option<&Navigation>,
) -> Result<PilotDisplay, Error> {
    if let Some(n) = registers {
        let mut d = display(
            site,
            n.position,
            n.velocity,
            n.rate,
            Dp::default(),
            registers,
        )?;
        d.altitude = n.altitude();
        return Ok(d);
    }
    let position = Vector::encode(sample.state.position, POSITION)?;
    let velocity = Vector::encode(sample.state.velocity, VELOCITY)?;
    let rate = position.unit()?.dot_shifted(velocity, 1);
    display(site, position, velocity, rate, Dp::default(), None)
}

pub(crate) fn solve(
    site: Site,
    target: Rate,
    sample: Sample,
    input: Option<(RateReadings, &Throttle)>,
    registers: Option<&Navigation>,
) -> Result<Solution, Error> {
    let (position, mut velocity, gravity, mass) = match registers {
        Some(n) => (n.position, n.velocity, n.gravity, n.mass),
        None => (
            Vector::encode(sample.state.position, POSITION)?,
            Vector::encode(sample.state.velocity, VELOCITY)?,
            Vector::encode(sample.gravity, VELOCITY)?,
            Dp::encode(sample.mass, MASS)?,
        ),
    };
    let (measured, correction, age) = if let Some((readings, throttle)) = input {
        let nav = readings.since_navigation;
        let control = readings.since_control;
        if nav.centiseconds >= 400 || !(1..400).contains(&control.centiseconds) {
            return Err(Error::InvalidInput);
        }
        let bias = Vector::encode(readings.bias, VELOCITY)?;
        let age = Dp::new(i64::from(nav.centiseconds));
        let fraction = age.divide(Dp::new(400))?;
        let drift = (gravity - bias).scale(fraction).double().double();
        velocity = drift + velocity + nav.delta_v()?;

        // DELVROD is stored with the opposite sign. Keep that sign through
        // VAD because a subsequent square can observe the individual words.
        let delta = (Vector::ZERO - control.delta_v()?) + bias;
        let interval = Dp::new(i64::from(control.centiseconds)).divide(Dp::new(2048))?;
        (
            delta.magnitude()?.divide(interval)?,
            throttle.rate_correction(mass)?,
            age,
        )
    } else {
        // A caller with a current navigation solution can supply an estimate
        // of the present thrust directly, without synthesizing PIPA pulses.
        (
            Dp::encode(sample.thrust_acceleration, ACCELERATION)?,
            Dp::default(),
            Dp::default(),
        )
    };

    let up = position.unit()?;
    let hdot = up.dot_shifted(velocity, 1);
    let error = (target.0 - hdot).divide(TAU)?;
    // SR2 discards two bits here. The earlier VSR instructions round.
    let gravity_term = Dp::new(gravity.magnitude()?.divide(GSCALE)?.ticks() / 4);
    let cosine = crate::instruments::thrust_axis(sample.body).dot(up);
    if cosine.ticks() <= 0 {
        return Err(Error::DegenerateGeometry);
    }
    let base = (error + gravity_term).divide(cosine)?;
    let hover = gravity_term.divide(cosine)?;
    let lag = (hover - (measured + correction)).truncated_product(LAG_OVER_TAU);
    let demand = base + lag;
    let low = MIN_FORCE.divide(mass)?;
    let high = MAX_FORCE.divide(mass)?;
    let request = if demand.ticks() < low.ticks() {
        low
    } else if demand.ticks() > high.ticks() {
        high
    } else {
        demand
    };
    Ok(Solution {
        command: Command::RateOfDescent {
            target_rate: target.0.decode(VELOCITY),
            acceleration: request.decode(ACCELERATION),
        },
        display: display(site, position, velocity, hdot, age, registers)?,
        engine: EngineInput {
            request,
            measured,
            mass,
        },
    })
}
