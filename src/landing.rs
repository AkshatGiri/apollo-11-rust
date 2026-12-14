//! Automatic powered descent. Operations follow Luminary 099 pp. 803–815
//! and ROOTPSRS on pp. 822–825. Inputs and outputs cross the API in SI.

use crate::fixed::{B, D, Dp, POSITION, ROTATION, Vector};
use crate::{Error, FULL_THRUST, Frame, Phase, State, Vec3};

// The same quantity can occupy registers with different binary scales.
pub(crate) const MASS: f64 = 65_536.0; // MASS
pub(crate) const VELOCITY: f64 = 12_800.0; // V
pub(crate) const GUIDANCE_VELOCITY: f64 = 102_400.0; // VGU
pub(crate) const ACCELERATION: f64 = 625.0; // /AFC/
const TIME: f64 = 1_310.72; // TTF/8 in seconds
const THREE_QUARTERS: Dp = Dp::new(D * 3 / 4);
const THREE_EIGHTHS: Dp = Dp::new(D * 3 / 8);

/// LAND and its separately stored radius /LAND/. TTFINCR uses the
/// same clock difference to advance the site and the target time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Site {
    pub position: Vec3,
    pub rotation: Vec3,
    radius: Dp,
    clock_low: i64,
}

impl Site {
    pub fn new(position: Vec3, rotation: Vec3) -> Result<Self, Error> {
        let radius = Dp::encode(position.norm(), POSITION)?;
        if radius.ticks() == 0 {
            return Err(Error::DegenerateGeometry);
        }
        Vector::encode(rotation, ROTATION)?;
        Ok(Self {
            position,
            rotation,
            radius,
            clock_low: 0,
        })
    }

    pub fn radius(self) -> f64 {
        self.radius.decode(POSITION)
    }

    // COUNT'EM accumulates signed SP click angles. REDESIG rotates the
    // sight line, limits its depression and intersects the stable X plane.
    pub fn redesignate(
        &mut self,
        position: Vector,
        axis: Vector,
        elevation: i16,
        azimuth: i16,
    ) -> Result<(), Error> {
        const DEPRCRIT: Dp = Dp::words(0o77534 - 0o77777, 0o45074 - 0o77777);
        let angle = |clicks: i16, each: i64| {
            let value = i64::from(clicks) * each;
            if value.abs() >= B {
                Err(Error::InvalidInput)
            } else {
                Ok(Dp::words(value, 0))
            }
        };
        let elevation = angle(elevation, 0o217)?;
        let azimuth = angle(azimuth, 0o1074)?;
        let site = Vector::encode(self.position, POSITION)?;
        let relative = site - position;
        let sight = relative.unit()?;
        let tilt = sight.cross(axis).double().scale(elevation);
        let mut ray = axis.scale_from_scalar(azimuth) - tilt + sight;
        if ray.x.ticks() > DEPRCRIT.ticks() {
            ray.x = DEPRCRIT;
        }
        let distance = relative.x.divide(ray.x)?;
        let target = ray.scale_from_scalar(distance) + position;
        self.position = target.unit()?.scale(self.radius).decode(2. * POSITION);
        Ok(())
    }

    pub fn advance(&mut self, elapsed: f64) -> Result<Dp, Error> {
        // DSU precedes SLR 11. Crossing a 2^14-centisecond boundary
        // can leave a negative low word even for a positive interval.
        let cs = (elapsed * 100.).round();
        if !cs.is_finite() || cs.abs() >= 131_072. {
            return Err(Error::InvalidInput);
        }
        let clock = self.clock_low + cs as i64;
        let low = clock.rem_euclid(B);
        let dt = Dp::words(clock.div_euclid(B), low - self.clock_low).times(2048);

        // VXSC, VXV, BVSU, NORMUNIT, VXSC, VSL1. The final left shift
        // makes the effective spacing of LAND components 1/8 meter.
        let land = Vector::encode(self.position, POSITION)?;
        let wm = Vector::encode(self.rotation, ROTATION)?;
        let updated = land - land.scale(dt).cross(wm);
        self.position = updated.unit()?.scale(self.radius).decode(2. * POSITION);
        self.clock_low = low;
        Ok(dt)
    }
}

/// Luminary stores the negative time to target. The high word alone is
/// used by QUADGUID and EXTLOGIC, so preserve it across guidance calls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Time(Dp);

impl Time {
    pub const ZERO: Self = Self(Dp::new(0));

    pub fn new(seconds: f64) -> Result<Self, Error> {
        let value = Dp::encode(-seconds, TIME)?;
        if value.ticks() >= 0 {
            return Err(Error::InvalidInput);
        }
        Ok(Self(value))
    }

    pub fn seconds(self) -> f64 {
        -self.0.decode(TIME)
    }

    // TDISPSET multiplies only the high word by BIT4.
    pub fn display_centiseconds(self) -> i32 {
        (self.0.hi * 8) as i32
    }

    pub fn advanced(self, dt: Dp) -> Self {
        Self(self.0 + dt)
    }

    pub fn start_approach(self) -> Self {
        // STARTP64 adds DELTTFAP to the high word.
        Self(self.0 - Dp::new(1375 * B))
    }

    // TDISPSET uses the high word of TTF/8 and MP's high product.
    // Two passes (four seconds) must remain before the frame freezes.
    pub fn countdown(self) -> u8 {
        let seconds = (-self.0.hi - 375) * 1311 / B; // TREDESCL = -.08
        (seconds - 4).clamp(0, 99) as u8
    }

    pub fn switches(self, phase: Phase) -> bool {
        -self.0.hi < (phase.switch_time() * B as f64 / TIME).round() as i64
    }
}

pub(crate) struct Thrust {
    pub acceleration: f64,
    pub limited: Vector,
}

impl Thrust {
    pub fn direction(&self) -> Result<Vec3, Error> {
        self.limited.decode(ACCELERATION).unit()
    }
}

/// Preserve the three stored half-unit vectors between passes. Rebuilding
/// an orthonormal matrix from them would lose low bits in the next MXV.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Axes {
    pub frame: Frame,
    x: Vector,
    y: Vector,
    z: Vector,
}

impl Axes {
    pub fn new(frame: Frame) -> Result<Self, Error> {
        Ok(Self {
            frame,
            x: Vector::encode(frame.x(), 2.)?,
            y: Vector::encode(frame.y(), 2.)?,
            z: Vector::encode(frame.z(), 2.)?,
        })
    }

    pub fn project(self, v: Vector) -> Vector {
        Vector {
            x: v.dot(self.x),
            y: v.dot(self.y),
            z: v.dot(self.z),
        }
    }

    fn unproject(self, v: Vector) -> Vector {
        let column = |x, y, z| v.dot(Vector { x, y, z });
        Vector {
            x: column(self.x.x, self.y.x, self.z.x),
            y: column(self.x.y, self.y.y, self.z.y),
            z: column(self.x.z, self.y.z, self.z.z),
        }
        .double()
    }

    // AFCCALC1/2. Measure the thrust for THROTTLE before limiting
    // the steering vector. The two outputs need not have the same norm.
    pub fn thrust(self, command: Vector, gravity: Vec3, mass: f64) -> Result<Thrust, Error> {
        self.thrust_registers(
            command,
            Vector::encode(gravity, VELOCITY)?,
            Dp::encode(mass, MASS)?,
        )
    }

    pub fn thrust_registers(
        self,
        command: Vector,
        gravity: Vector,
        mass: Dp,
    ) -> Result<Thrust, Error> {
        let g = gravity.divide(Dp::new(D * 100 / 2048))?;
        let thrust = self.unproject(command) - g;
        let acceleration = thrust.magnitude()?.decode(ACCELERATION);
        let force = Dp::encode(FULL_THRUST, ACCELERATION * 65536.)?;
        let limited = thrust.limit_downrange(force.divide(mass)?)?;
        Ok(Thrust {
            acceleration,
            limited,
        })
    }

    // CGCALC erects the orientation for the next pass. The unscaled angular
    // term in the assembly incorporates a factor of 1/4 in physical units.
    pub fn next(self, phase: Phase, state: &Motion, time: Time) -> Result<Self, Error> {
        let (start, gain) = match phase {
            Phase::Braking => (11250, Dp::new(D - 1)),
            Phase::Approach => (2500, Dp::new(0)),
        };
        // At either boundary AD produces negative zero. Both CCS
        // branches then proceed with the update, including the 30 s pass.
        if !(375..=start).contains(&-time.0.hi) {
            return Ok(self);
        }
        let x = state.land.unit()?;
        let lead = state.angular.scale(time.0.truncated_product(gain));
        let y = (lead + state.land - state.position)
            .unit()?
            .cross(state.land)
            .unit()?;
        let z = x.cross(y).double();
        let frame = Frame::from_xz(x.decode(2.), z.decode(2.))?;
        Ok(Self { frame, x, y, z })
    }
}

/// RGVGCALC. Position and relative velocity in the old frame feed this
/// pass. The original position and angular term also feed CGCALC.
pub(crate) struct Motion {
    position: Vector,
    land: Vector,
    angular: Vector,
    pub rg: Vector,
    pub vg: Vector,
}

impl Motion {
    pub fn new(state: State, site: Site, axes: Axes) -> Result<Self, Error> {
        let velocity = Vector::encode(state.velocity, VELOCITY)?;
        Self::from_velocity(state.position, velocity, site, axes)
    }

    pub fn from_velocity(
        position: Vec3,
        velocity: Vector,
        site: Site,
        axes: Axes,
    ) -> Result<Self, Error> {
        Self::from_registers(Vector::encode(position, POSITION)?, velocity, site, axes)
    }

    pub fn from_registers(
        position: Vector,
        velocity: Vector,
        site: Site,
        axes: Axes,
    ) -> Result<Self, Error> {
        let land = Vector::encode(site.position, POSITION)?;
        let wm = Vector::encode(site.rotation, ROTATION)?;
        let angular = (position.cross(wm) + velocity).shift_right(2);
        let rg = axes.project(position - land).double();
        let vg = axes.project(angular);
        Ok(Self {
            position,
            land,
            angular,
            rg,
            vg,
        })
    }

    // RGVGCALC stores RANGEDSP and VHORIZ. SL3 converts the VGU
    // magnitude to the scale of V, retaining the square root's guard.
    pub fn display(&self) -> Result<(f64, f64), Error> {
        let horizontal = Vector {
            x: Dp::new(0),
            ..self.vg
        };
        let speed = horizontal.magnitude_shifted(3)?.decode(VELOCITY);
        let range = self.rg.magnitude()?.decode(POSITION);
        Ok((speed, range))
    }

    // RGVGCALC, SPARCSIN -1. Unlike geometric elevation the display
    // uses a ninth-degree polynomial, then adds half a degree in SP.
    pub fn look_angle(&self, body_x: Vector) -> Result<i16, Error> {
        let line = (self.position - self.land).unit()?;
        let sine = (line.dot(body_x).hi * 4).clamp(1 - B, B - 1);
        let square = sine * sine / B;
        let poly = [-11803, 7300, 432, 10502]
            .into_iter()
            .fold(8397, |a, c| a * square / B + c);
        let angle = poly * (sine / 2) / B;
        Ok(((angle + 0o56) * 180 / B) as i16)
    }

    // EXBRAK uses the supplied UNIT/R/ rounded at half-unit scale.
    pub fn braking_window(&self) -> Result<Vec3, Error> {
        let up = self.position.decode(POSITION).unit()?;
        Vector::encode(up, 2.)?.decode(2.).unit()
    }

    // EXNORM uses only the high words in its projection thresholds and
    // both multiplies. The steering interface consumes the direction.
    pub fn approach_window(&self, body_x: Vector, axes: Axes) -> Result<Vec3, Error> {
        let sight = (self.land - self.position).unit()?;
        let projection = sight.cross(body_x).dot(axes.y).hi;
        let downrange = (0o1542 - projection).max(0); // sin(25°)/8
        let line_of_sight = (projection - 0o1022).max(0); // sin(15°)/8
        let blend = |z: Dp, s: Dp| (z.hi * downrange + s.hi * line_of_sight) as f64;
        Vec3::new(
            blend(axes.z.x, sight.x),
            blend(axes.z.y, sight.y),
            blend(axes.z.z, sight.z),
        )
        .unit()
    }

    pub fn vertical(&self) -> Result<Vector, Error> {
        let velocity = Vector::encode(Vec3::X * -0.9144, GUIDANCE_VELOCITY)?;
        (velocity - self.vg).divide(Dp::new(1000 * B))
    }

    pub fn solve(&self, phase: Phase, estimate: Time) -> Result<(Time, Vector), Error> {
        let target = phase.target();
        let rdg = Vector::encode(target.position, POSITION)?;
        let vdg = Vector::encode(target.velocity, GUIDANCE_VELOCITY)?;
        let adg = Vector::encode(target.acceleration, ACCELERATION)?;
        // TTF/8CL. Encode the mission load's starred terms independently,
        // before quantization. Each DMP drops its third word on STORE.
        let polynomial = [
            Dp::encode(target.downrange_jerk * TIME.powi(3) / 64., POSITION)?,
            Dp::encode(target.acceleration.z * 6., ACCELERATION)?,
            self.vg.z.truncated_product(THREE_QUARTERS)
                + Dp::encode(target.velocity.z * (18. / 8.), GUIDANCE_VELOCITY)?,
            (rdg.z - self.rg.z).truncated_product(THREE_EIGHTHS),
        ];
        let time = root(polynomial, estimate)?;

        // QUADGUID computes four single-precision weights. MPAC's low
        // word still contains the low word of TTF/8 for the VGU term.
        let t = -time.0.hi;
        if t <= 0 {
            return Err(Error::TimeToGo);
        }
        let ratio = (t - 28).max(0) * B / t; // LEADTIME = -28 counts
        let delta = ratio * ratio / B - ratio;
        let velocity = self.vg.scale(Dp::words(ratio + 2 * delta, time.0.lo));
        let target_velocity = vdg.scale(Dp::new((ratio + 4 * delta) * B));
        let distance = (rdg - self.rg)
            .divide(time.0)?
            .shift_right(2)
            .scale(Dp::new((ratio + 3 * delta) * B));
        let correction = (distance + target_velocity + velocity)
            .divide(time.0)?
            .scale(THREE_QUARTERS);
        Ok((
            time,
            correction + adg.scale(Dp::new((B - 1 + 6 * delta) * B)),
        ))
    }
}

// POWRSERS evaluates in descending degree order. The guard word is lost
// between coefficients, including in the derivative evaluated by ROOTPSRS.
fn evaluate(coefficients: &[Dp], x: Dp) -> Dp {
    coefficients[1..]
        .iter()
        .fold(coefficients[0], |p, &a| p.truncated_product(x) + a)
}

fn root(coefficients: [Dp; 4], estimate: Time) -> Result<Time, Error> {
    let [a, b, c, _] = coefficients;
    let derivative = [a.times(3), b.times(2), c];
    let mut t = estimate.0;
    if t.ticks() >= 0 {
        return Err(Error::TimeToGo);
    }
    let tolerance = t.truncated_product(Dp::new(D / 128)).ticks().abs();
    for _ in 0..8 {
        let slope = evaluate(&derivative, t);
        let residual = evaluate(&coefficients, t);
        let correction = residual.divide(slope).map_err(|_| Error::TimeToGo)?;
        t = t - correction;
        if t.ticks().abs() >= D {
            return Err(Error::TimeToGo);
        }
        if correction.ticks().abs() <= tolerance {
            return if t.ticks() < 0 {
                Ok(Time(t))
            } else {
                Err(Error::TimeToGo)
            };
        }
    }
    Err(Error::TimeToGo)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn elapsed_time_retains_the_low_clock_rollover() {
        let mut site = Site::new(Vec3::X * 1_737_400., Vec3::ZERO).unwrap();
        site.advance(325.97).unwrap();
        let dt = site.advance(2.07).unwrap();
        assert_eq!(dt.ticks(), 207 * 2048);
        assert_eq!((dt.hi, dt.lo), (26, -2048));
        let time = Time(Dp::words(-2566, -8940)).advanced(dt);
        assert_eq!((time.0.hi, time.0.lo), (-2540, -10988));
    }

    #[test]
    fn phase_switch_uses_the_high_word_and_a_strict_comparison() {
        for (phase, threshold) in [(Phase::Braking, 775), (Phase::Approach, 150)] {
            assert!(!Time(Dp::words(-threshold, 1)).switches(phase));
            assert!(Time(Dp::words(1 - threshold, -1)).switches(phase));
        }
    }

    #[test]
    fn the_range_display_can_underflow_before_contact() {
        let axes = Axes::new(Frame::IDENTITY).unwrap();
        let site = Site::new(Vec3::X * 1_737_400., Vec3::ZERO).unwrap();
        let state = State {
            position: site.position + Vec3::X * 7.75,
            velocity: Vec3::ZERO,
        };
        let motion = Motion::new(state, site, axes).unwrap();
        assert_eq!(motion.display().unwrap(), (0., 0.));
    }

    #[test]
    fn frame_updates_on_the_last_high_word_before_freezing() {
        let axes = Axes::new(Frame::IDENTITY).unwrap();
        let site = Vec3::X * 1_737_400.;
        let state = State {
            position: site + Vec3::new(150., 10., -100.),
            velocity: Vec3::ZERO,
        };
        let motion = Motion::new(state, Site::new(site, Vec3::ZERO).unwrap(), axes).unwrap();
        let next = |hi| {
            axes.next(Phase::Approach, &motion, Time(Dp::words(hi, 11_286)))
                .unwrap()
        };
        assert_ne!(next(-375), axes);
        assert_eq!(next(-374), axes);
    }
}
