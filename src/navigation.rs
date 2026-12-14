//! Lunar branch of SERVICER, Luminary 099 pp. 860–861 and 882–883.
use crate::fixed::{B, D, Dp, POSITION, ROTATION, Vector};
use crate::landing::{ACCELERATION, MASS, VELOCITY};
use crate::{Error, Frame, Sample, State, Vec3};

/// A reading of the three pulsed integrating pendulous accelerometers.
/// Each pulse represents a velocity change of 1 cm/s along a stable-member axis.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct PipaInterval {
    /// Signed X, Y and Z counts, each fitting one AGC word.
    pub counts: [i16; 3],
    /// Sampling interval in centiseconds.
    pub centiseconds: u16,
}

impl PipaInterval {
    fn raw(self) -> Result<Vector, Error> {
        let [x, y, z] = self.counts.map(i64::from);
        if [x, y, z].iter().any(|v| v.abs() >= B) {
            return Err(Error::InvalidInput);
        }
        Ok(Vector {
            x: Dp::words(x, 0),
            y: Dp::words(y, 0),
            z: Dp::words(z, 0),
        })
    }

    pub(crate) fn delta_v(self) -> Result<Vector, Error> {
        const KPIP1: Dp = Dp::words(0o321, 0o26706);
        Ok(self.raw()?.scale(KPIP1))
    }
}

/// Per-axis compensation for the inertial instruments (1/PIPA, p. 326).
/// The default assumes ideal accelerometers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PipaCalibration {
    /// Bias to subtract from each axis, m/s².
    pub bias: Vec3,
    /// Fractional correction to add to each count, e.g. 1e-6 for one ppm.
    pub scale: Vec3,
}

impl PipaCalibration {
    fn compensate(self, reading: PipaInterval) -> Result<Vector, Error> {
        let pulses = reading.raw()?;
        let correct = |count: Dp, bias: f64, scale: f64| {
            let scf = (scale * (512 * B) as f64).round();
            let bias = (bias * (32 * B) as f64).round();
            if !(scf.abs() < B as f64 && bias.abs() < B as f64) {
                return Err(Error::InvalidInput);
            }
            // MP BIT6 shifts the high and low words separately. MP BIT4
            // uses just the major part of the bias × 1/PIPADT product.
            let delta = Dp::new(count.hi * scf as i64 / 512);
            let drift = Dp::new((bias as i64 * 0o31000 / B) * 8);
            Ok(count + delta - drift)
        };
        Ok(Vector {
            x: correct(pulses.x, self.bias.x, self.scale.x)?,
            y: correct(pulses.y, self.bias.y, self.scale.y)?,
            z: correct(pulses.z, self.bias.z, self.scale.z)?,
        })
    }
}

const SHIFT11: Dp = Dp::new(D / 2048);
const KPIP2: Dp = Dp::words(0o150, 0o33343);

/// The LM's stable-member navigation registers and the latest SERVICER
/// display quantities. Carry the original signed words between updates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Navigation {
    pub(crate) position: Vector,
    pub(crate) velocity: Vector,
    pub(crate) start_velocity: Vector,
    pub(crate) start_gravity: Vector,
    pub(crate) gravity: Vector,
    pub(crate) up: Vector,
    pub(crate) rotation_velocity: Vector,
    pub(crate) speed: Dp,
    pub(crate) height: Dp,
    pub(crate) rate: Dp,
    pub(crate) mass: Dp,
    pub(crate) thrust: Dp,
    rotation: Vector,
    site_radius: Dp,
}

impl Navigation {
    /// Load a starting solution, landing radius in meters and lunar rotation
    /// vector in rad/s. The attitude is sampled separately at each guidance pass.
    pub fn new(sample: Sample, site_radius: f64, rotation: Vec3) -> Result<Self, Error> {
        let position = Vector::encode(sample.state.position, POSITION)?;
        let velocity = Vector::encode(sample.state.velocity, VELOCITY)?;
        let site_radius = Dp::encode(site_radius, POSITION)?;
        let rotation = Vector::encode(rotation, ROTATION)?;
        let up = position.unit()?;
        let mass = Dp::encode(sample.mass, MASS)?;
        if site_radius.ticks() <= 0 || mass.ticks() <= 0 || sample.thrust_acceleration < 0. {
            return Err(Error::InvalidInput);
        }
        let gravity = Vector::encode(sample.gravity, VELOCITY)?;
        Ok(Self {
            position,
            velocity,
            start_velocity: velocity,
            start_gravity: gravity,
            gravity,
            up,
            rotation_velocity: position.cross(rotation).double().double(),
            speed: velocity.magnitude()?,
            height: position.magnitude()? - site_radius,
            rate: up.dot_shifted(velocity, 1),
            mass,
            thrust: Dp::encode(sample.thrust_acceleration, ACCELERATION)?,
            rotation,
            site_radius,
        })
    }

    /// Position and velocity estimate in Moon-centered inertial coordinates.
    pub fn state(&self) -> State {
        State {
            position: self.position.decode(POSITION),
            velocity: self.velocity.decode(VELOCITY),
        }
    }

    /// Navigation solution ready for [`crate::Guidance::step`].
    pub fn sample(&self, body: Frame) -> Sample {
        Sample {
            state: self.state(),
            gravity: self.gravity.decode(VELOCITY),
            mass: self.mass.decode(MASS),
            body,
            thrust_acceleration: self.thrust.decode(ACCELERATION),
        }
    }

    /// Mass in kg seen by the digital autopilot. The 1/ACCS routine
    /// reads just the high word, in 4 kg increments. A negative low word
    /// can make this slightly larger than the two-word mass estimate.
    pub fn autopilot_mass(&self) -> f64 {
        self.mass.hi as f64 * (MASS / B as f64)
    }

    /// Local vertical in stable-member axes (UNIT/R/).
    pub fn up(&self) -> Vec3 {
        self.up.decode(2.)
    }

    /// Correction to add to inertial velocity for surface motion, m/s (DELVS).
    pub fn rotation_correction(&self) -> Vec3 {
        self.rotation_velocity.decode(VELOCITY / 4.)
    }

    /// Estimated altitude over the site radius, m (HCALC). After a radar
    /// correction this changes at [`Self::finish_cycle`].
    pub fn altitude(&self) -> f64 {
        self.height.decode(POSITION)
    }

    /// Estimated altitude rate at the inertial update, m/s (HDOTDISP).
    pub fn altitude_rate(&self) -> f64 {
        self.rate.decode(VELOCITY)
    }

    /// Inertial speed before radar corrections, m/s (ABVEL).
    pub fn speed(&self) -> f64 {
        self.speed.decode(VELOCITY)
    }

    /// Integrate one nominal two-second sample of calibrated pulses. As in
    /// MUNRVG, PGUIDE times position propagation and both half-gravity terms
    /// assume the two-second SERVICER cadence. On error no registers change.
    pub fn advance(&mut self, reading: PipaInterval) -> Result<(), Error> {
        self.advance_calibrated(reading, PipaCalibration::default())
    }

    /// Apply the instrument scale and bias corrections before integrating.
    pub fn advance_calibrated(
        &mut self,
        reading: PipaInterval,
        calibration: PipaCalibration,
    ) -> Result<(), Error> {
        if reading.centiseconds == 0 {
            return Err(Error::InvalidInput);
        }
        let dt = Dp::new(i64::from(reading.centiseconds)).divide(SHIFT11)?;
        let pulses = calibration.compensate(reading)?;
        let mut next = *self;
        next.start_velocity = self.velocity;
        next.start_gravity = self.gravity;
        // GETABVAL and MASSMON. The DV and MP operands are single words,
        // including the high word of MASS. DPSVEX is negative.
        let count = pulses.magnitude()?.hi;
        let mass_loss = count * 0o1507 / (0o77777 - 0o42341);
        next.mass = self.mass - Dp::new(mass_loss * self.mass.hi);
        next.thrust = Dp::new(count * 0o4143); // THROTTLE through /AF/CNST

        let half_delta = pulses.scale(KPIP2);
        let midpoint = half_delta + self.gravity;
        next.position = (midpoint + self.velocity).scale(dt) + self.position;
        // MUNRVG uses the magnitude left by UNIT in pushdown slot 36.
        next.height = next.mungrav()? - self.site_radius;
        next.velocity = next.gravity + midpoint + half_delta + self.velocity;
        next.speed = next.velocity.magnitude()?;
        next.rate = next.up.dot_shifted(next.velocity, 1);
        next.rotation_velocity = next.position.cross(self.rotation).double().double();
        *self = next;
        Ok(())
    }

    /// Finish a SERVICER cycle after processing any landing radar data.
    /// NOR29NOW refreshes the displayed height from the corrected position.
    /// The speed and altitude rate retain their inertial values.
    pub fn finish_cycle(&mut self) -> Result<(), Error> {
        // ABVAL takes the original words, unlike UNIT in MUNGRAV.
        self.height = self.position.magnitude()? - self.site_radius;
        Ok(())
    }

    // MUNGRAV stores the two-second gravity impulse at half scale.
    // Only the caller in MUNRVG uses the radius to set HCALC.
    pub(crate) fn mungrav(&mut self) -> Result<Dp, Error> {
        const NEG_MU_DT: Dp = Dp::words(0o64453 - 0o77777, 0o55670 - 0o77777);
        let radius = self.position.agreed();
        self.up = radius.unit()?;
        let r2 = radius.magnitude_squared().times(64);
        if r2.ticks() >= D {
            return Err(Error::InvalidInput);
        }
        let magnitude = NEG_MU_DT.divide(r2)?.truncated_product(SHIFT11);
        self.gravity = self.up.scale_from_scalar(magnitude);
        radius.magnitude()
    }
}
