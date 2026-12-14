//! THROTTLE, MASSMULT and FWCOMP, Luminary 099 pp. 793–797.
use crate::fixed::{B, D, Dp};
use crate::landing::{ACCELERATION, MASS};
use crate::{Command, Error, RatePass};

/// Nominal throttle calibration in pulses per newton for the physical actuator.
pub const PULSES_PER_NEWTON: f64 = 0.079_795_987_2;
/// FRATE, 32 pulses per centisecond.
pub const PULSES_PER_SECOND: f64 = 3_200.0;
/// Time between the throttle movement and engine response (s).
pub const ENGINE_LAG: f64 = 0.2;

const SCALEFAC: Dp = Dp::words(0o307, 0o17534);
const LOW_CRIT: i64 = 2_124;
const HIGH_CRIT: i64 = 2_348;
const FULL: i64 = 3_467; // FMAXPOS
const STOP: i64 = 3_841; // FMAXODD
const EXTRA: i64 = 4_096; // FEXTRA drives the actuator to its stop.

/// Persistent THROTTLE state. Initialize after P63ZOOM's FLATOUT command.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Throttle {
    previous: i64, // FCOLD, whole pulses
    weight: Dp,    // FWEIGHT, one whole pulse per high-word count
    rate_mode: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct EngineInput {
    pub request: Dp,
    pub measured: Dp,
    pub mass: Dp,
}

fn mass_mult(acceleration: Dp, mass: Dp) -> Dp {
    let force = acceleration
        .truncated_product(mass)
        .product_shifted(SCALEFAC);
    // A nonzero top word after TPAGREE selects POSMAX.
    if force.ticks() >= D {
        Dp::words(B - 1, 0)
    } else {
        force
    }
}

// FWCOMP counts centiseconds. DOUBLE doubles A alone and leaves L from
// the preceding MP intact. Only the whole part of PIF drives the actuator.
fn weight(change: i64, delay: i64, period: i64) -> Result<Dp, Error> {
    let divisor = 2 * period;
    let lag = ((delay + 20) & 0xff) * B / divisor;
    let linear = Dp::new(lag * change);
    let ramp = change.abs() * change / (32 * divisor);
    let result = Dp::words(2 * linear.hi + ramp, linear.lo);
    if result.hi.abs() >= B {
        return Err(Error::InvalidInput);
    }
    Ok(result)
}

impl Throttle {
    /// FWEIGHT in newtons, valid for less than three seconds after a command.
    pub fn force_correction(&self, elapsed: f64) -> f64 {
        if elapsed >= 0.0 && (elapsed * 100.0).round() < 300.0 {
            self.weight.decode(B as f64) / PULSES_PER_NEWTON
        } else {
            0.0
        }
    }

    // RODCOMP converts the previous correction back to acceleration.
    // STRTP66A clears both words on entry.
    pub(crate) fn rate_correction(&self, mass: Dp) -> Result<Dp, Error> {
        if !self.rate_mode {
            return Ok(Dp::default());
        }
        self.weight
            .truncated_product(Dp::words(1, 0))
            .divide(mass)?
            .divide(SCALEFAC)
    }

    /// Convert the guidance command to a change in throttle in signed pulses.
    ///
    /// `mass` is in kg. `average_force` is the **uncorrected** measured
    /// thrust in N. `elapsed` is seconds since the last command at the weight
    /// check. `delay` is seconds from the sample to the new command. P67
    /// returns `None`. The hardware enforces the physical stops.
    pub fn update(
        &mut self,
        command: Command,
        mass: f64,
        average_force: f64,
        elapsed: f64,
        delay: f64,
    ) -> Result<Option<i32>, Error> {
        let Some(acceleration) = command.acceleration() else {
            *self = Self::default();
            return Ok(None);
        };
        let rate_mode = matches!(command, Command::RateOfDescent { .. });
        if mass <= 0.0 || acceleration < 0.0 || average_force < 0.0 {
            return Err(Error::InvalidInput);
        }
        let input = EngineInput {
            request: Dp::encode(acceleration, ACCELERATION)?,
            measured: Dp::encode(average_force / mass, ACCELERATION)?,
            mass: Dp::encode(mass, MASS)?,
        };
        self.apply(input, rate_mode, elapsed, delay).map(Some)
    }

    /// Pass RODCOMP's original register pairs directly to THROTTLE. Converting
    /// through SI units can lose a mixed-sign low word and change the pulse
    /// count. Timing arguments have the same meaning as in [`Self::update`].
    pub fn update_p66(
        &mut self,
        result: &RatePass,
        elapsed: f64,
        delay: f64,
    ) -> Result<i32, Error> {
        self.apply(result.engine, true, elapsed, delay)
    }

    // Preserve MASSMON's signed low word through MASSMULT. A round trip
    // through kilograms may give the same mass but a different pulse count.
    pub(crate) fn automatic(
        &mut self,
        acceleration: f64,
        nav: &crate::Navigation,
        elapsed: f64,
        delay: f64,
    ) -> Result<i32, Error> {
        let input = EngineInput {
            request: Dp::encode(acceleration, ACCELERATION)?,
            measured: nav.thrust,
            mass: nav.mass,
        };
        self.apply(input, false, elapsed, delay)
    }

    fn apply(
        &mut self,
        input: EngineInput,
        rate_mode: bool,
        elapsed: f64,
        delay: f64,
    ) -> Result<i32, Error> {
        let period = if rate_mode { 100 } else { 200 };
        let delay_cs = (delay * 100.0).round() as i64;
        if input.mass.ticks() == 0
            || !elapsed.is_finite()
            || elapsed < 0.0
            || !delay.is_finite()
            || delay < 0.0
            || delay_cs >= period
        {
            return Err(Error::InvalidInput);
        }
        let old = if rate_mode && !self.rate_mode {
            Self::default()
        } else {
            *self
        };
        let requested = mass_mult(input.request, input.mass);
        let mut present = mass_mult(input.measured, input.mass);
        if (elapsed * 100.0).round() < 300.0 {
            present = present + old.weight;
        }
        // WHERETO compares high words. FLATOUT1 exchanges A,L with
        // FCODD after loading A alone. L was cleared by the pad-load swap.
        let (target, preset) = if old.previous > HIGH_CRIT {
            if requested.hi <= LOW_CRIT {
                (requested, present.hi - STOP)
            } else {
                (Dp::words(present.hi, 0), EXTRA)
            }
        } else if requested.hi > HIGH_CRIT {
            (Dp::words(FULL, 0), EXTRA)
        } else {
            (requested, 0)
        };
        let change = (target - present).hi;
        let pulses = change + preset;
        if pulses.abs() >= B {
            return Err(Error::InvalidInput);
        }
        *self = Self {
            previous: target.hi,
            weight: weight(change, delay_cs, period)?,
            rate_mode,
        };
        Ok(pulses as i32)
    }
}
