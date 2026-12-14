//! R12 landing radar. SETPOS, POSUPDAT and VELUPDAT, Luminary 099 pp. 884–896.
//! The interface starts at HMEAS and VMEAS, after the radar interrupt has
//! normalized the range scale and removed the velocity counter bias.
use crate::fixed::{B, Dp, POSITION, Vector};
use crate::instruments::{antenna_to_body, body_axes, body_to_stable};
use crate::landing::VELOCITY;
use crate::{Error, Frame, Navigation, PipaInterval, Program, Vec3};

/// Landing radar antenna position.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Antenna {
    /// Position 1, before high gate.
    #[default]
    Descent,
    /// Position 2, after repositioning.
    Hover,
}

/// One velocity component is sampled on each radar cycle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Beam {
    /// X component in antenna coordinates.
    #[default]
    X,
    /// Y component in antenna coordinates.
    Y,
    /// Z component in antenna coordinates.
    Z,
}

impl Beam {
    /// Sequence selected by LRVJOB, starting with X.
    pub fn next(self) -> Self {
        match self {
            Self::X => Self::Y,
            Self::Y => Self::Z,
            Self::Z => Self::X,
        }
    }

    fn scale(self) -> Dp {
        match self {
            Self::X => Dp::words(0o63105 - 0o77777, 0o61733 - 0o77777),
            Self::Y => Dp::words(0o30153, 0o23101),
            Self::Z => Dp::words(0o21241, 0o3216),
        }
    }

    /// Signed m/s per count in a single reading. VMEAS sums five readings.
    pub fn meters_per_second(self) -> f64 {
        self.scale().decode(5. * 6400. / 65536.)
    }
}

impl Antenna {
    // CDUSPOT X and Y from the G prelaunch load, p. 8.
    fn transform(self, vector: Vector) -> Vector {
        let (alpha, beta) = match self {
            Self::Descent => (0o1027, 0o4204),
            Self::Hover => (0o1022, 0o4),
        };
        antenna_to_body(vector, alpha, beta)
    }

    fn height_beam(self) -> Vector {
        self.transform(Vector {
            x: Dp::words(0o61000 - 0o77777, 0o71210 - 0o77777),
            y: Dp::default(),
            z: Dp::words(0o72333 - 0o77777, 0o45546 - 0o77777),
        })
    }

    fn beam(self, axis: Beam) -> Vector {
        let half = Dp::words(B / 2, 0);
        match axis {
            Beam::X => self.transform(Vector {
                x: half,
                ..Vector::ZERO
            }),
            Beam::Y => self.transform(Vector {
                y: half,
                ..Vector::ZERO
            }),
            Beam::Z => self.beam(Beam::X).cross(self.beam(Beam::Y)).double(),
        }
    }

    /// Direction of the range beam in vehicle axes.
    pub fn range_axis(self) -> Vec3 {
        self.height_beam().decode(2.)
    }

    /// Direction of a velocity beam in vehicle axes.
    pub fn velocity_axis(self, beam: Beam) -> Vec3 {
        self.beam(beam).decode(2.)
    }
}

/// Sum of five radar readings and the instrument snapshot at their midpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VelocityReading {
    /// Axis selected by LRVJOB.
    pub beam: Beam,
    /// VMEAS in signed, bias-corrected counts.
    pub sum: i32,
    /// Body orientation when sampled.
    pub body: Frame,
    /// PIPA counts from the previous navigation update to the midpoint.
    pub at_sample: PipaInterval,
}

/// Result of checking a landing radar measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadarDecision {
    /// The reading was incorporated.
    Applied,
    /// The crew has inhibited updates, or the measurement has zero weight.
    Inhibited,
    /// The measurement failed the reasonableness test.
    Rejected,
    /// A failed Z measurement can also indicate an unreliable X reading.
    SkipX,
}

/// Residual and effective gain for a single radar update.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RadarUpdate {
    /// Measured minus predicted altitude in m, or velocity in m/s.
    pub residual: f64,
    /// Fraction of the residual incorporated into navigation.
    pub weight: f64,
    /// Outcome of the update checks.
    pub decision: RadarDecision,
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
struct Failures {
    since_bad: Option<u8>,
    light: bool,
}

impl Failures {
    // LRLCTR/LRRCTR and LRMCTR/LRSCTR. A second failure within four
    // readings sets the lamp. A good measurement clears it.
    fn record(&mut self, bad: bool) {
        self.since_bad = self.since_bad.map(|n| n.saturating_add(1));
        self.light = bad && self.since_bad.is_some_and(|distance| distance < 4);
        if bad {
            self.since_bad = Some(0);
        }
    }
}

/// Stateful landing radar monitor. The crew authorizes navigation updates
/// separately from the hardware's acquisition of measurements.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LandingRadar {
    /// Actual antenna position.
    pub antenna: Antenna,
    /// V57 permits updates, V58 inhibits them. Data are tested in either case.
    pub enabled: bool,
    height: Failures,
    velocity: Failures,
    skip_x: bool,
}

impl LandingRadar {
    /// Low-scale slant range in meters per count. High-scale readings use
    /// five times this value before normalization.
    pub const RANGE_INCREMENT: f64 = 0.328_879_2;

    /// Height reasonableness warning from R12.
    pub fn altitude_warning(&self) -> bool {
        self.height.light
    }

    /// Velocity reasonableness warning from R12.
    pub fn velocity_warning(&self) -> bool {
        self.velocity.light
    }

    /// POSUPDAT. Supply a normalized low-scale slant range (HMEAS).
    /// Call [`Navigation::finish_cycle`] after processing the available
    /// readings to refresh the displayed height.
    pub fn range(
        &mut self,
        nav: &mut Navigation,
        body: Frame,
        counts: u32,
    ) -> Result<RadarUpdate, Error> {
        const HSCAL: Dp = Dp::words(0o65363 - 0o77777, 0o64451 - 0o77777);
        const HMAX: i64 = 0o35610;
        const WH: i64 = 0o13146;
        const DELQFIX: i64 = 0o1717; // 200 feet in the mission load
        if counts > 5 * 0o77777 {
            return Err(Error::InvalidInput);
        }
        // VXM post-multiplies the antenna beam by XNBPIP. The G load
        // sets both Doppler correction constants to zero.
        let h = self.antenna.height_beam();
        let [x, y, z] = body_axes(body);
        let column = |x, y, z| h.dot(Vector { x, y, z });
        let beam = Vector {
            x: column(x.x, y.x, z.x),
            y: column(x.y, y.y, z.y),
            z: column(x.z, y.z, z.z),
        };
        let range = Dp::new(i64::from(counts) << 7).truncated_product(HSCAL);
        let delta = beam.scale_from_scalar(range).dot(nav.up) - nav.height;
        let bad = self.antenna == Antenna::Hover
            && (delta.ticks().abs() - DELQFIX) * 8 >= nav.height.ticks();
        let mut update = RadarUpdate {
            residual: delta.decode(POSITION),
            weight: 0.,
            decision: RadarDecision::Inhibited,
        };
        let height = nav.height.hi * (B / 16) + nav.height.lo / 16; // SR4, ALSIGNAG
        if bad {
            update.decision = RadarDecision::Rejected;
        } else if self.enabled && (0..HMAX).contains(&height) {
            let gain = (HMAX - height) * WH / HMAX;
            let correction = delta.multiply_shifted(Dp::words(gain, 0), 1);
            let mut next = *nav;
            next.position = nav.up.scale_from_scalar(correction) + nav.position;
            next.mungrav()?;
            *nav = next;
            update.weight = gain as f64 / B as f64;
            update.decision = RadarDecision::Applied;
        }
        if self.antenna == Antenna::Hover {
            self.height.record(bad);
        }
        Ok(update)
    }

    /// VELUPDAT. Account for gravity, acceleration and surface rotation
    /// at the measurement epoch, then update the velocity at the end of the cycle.
    pub fn velocity(
        &mut self,
        nav: &mut Navigation,
        program: Program,
        reading: VelocityReading,
    ) -> Result<RadarUpdate, Error> {
        const VMAX: i64 = 0o1414;
        const VF: i64 = 0o116;
        let VelocityReading {
            beam,
            sum,
            body,
            at_sample,
        } = reading;
        if sum.unsigned_abs() >= 65536 || at_sample.centiseconds >= 200 {
            return Err(Error::InvalidInput);
        }
        let axis = body_to_stable(self.antenna.beam(beam), body);
        let measured = Dp::new(i64::from(sum) << 12).truncated_product(beam.scale());
        let fraction = Dp::new(i64::from(at_sample.centiseconds)).divide(Dp::new(200))?;
        let velocity = nav.start_gravity.scale_from_scalar(fraction).double()
            + nav.start_velocity
            + at_sample.delta_v()?;
        let surface = velocity.double().double() + nav.rotation_velocity;
        let limit = surface.magnitude()?.ticks() / 16 + Dp::encode(7.5 * 0.3048, 6400.)?.ticks();
        let delta = measured - surface.dot(axis);
        let mut update = RadarUpdate {
            residual: delta.decode(VELOCITY / 2.),
            weight: 0.,
            decision: RadarDecision::Inhibited,
        };
        let bad = delta.ticks().abs() >= limit;
        self.velocity.record(bad);
        if bad {
            self.skip_x |= beam == Beam::Z;
            update.decision = RadarDecision::Rejected;
        } else if std::mem::take(&mut self.skip_x) && beam == Beam::X {
            update.decision = RadarDecision::SkipX;
        } else if self.enabled {
            let gain = match program {
                Program::P65 | Program::P66 | Program::P67 => 0o3146,
                _ if nav.speed.hi <= VF => 0o6315,
                _ if nav.speed.hi >= VMAX => 0,
                _ => (VMAX - nav.speed.hi) * 0o11463 / VMAX,
            };
            if gain != 0 {
                let weighted = Dp::words(gain, 0).truncated_product(delta);
                nav.velocity = axis.scale_from_scalar(weighted) + nav.velocity;
                update.weight = gain as f64 / B as f64;
                update.decision = RadarDecision::Applied;
            }
        }
        Ok(update)
    }
}
