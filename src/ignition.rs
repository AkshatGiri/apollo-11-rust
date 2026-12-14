//! P63 IGNALG and DDUMCALC, Luminary 099 pp. 785–788.
use crate::fixed::{Dp, POSITION, Vector};
use crate::landing::{Axes, GUIDANCE_VELOCITY, Motion, Site, Time, VELOCITY};
use crate::{Error, Frame, Guidance, Phase, State, Vec3};

/// Seconds of trim thrust between nominal ignition and throttle-up (ZOOMTIME).
pub const TRIM_TIME: f64 = 26.0;
/// Nominal trim acceleration (TRIMACCL), m/s².
pub const TRIM_ACCELERATION: f64 = 0.350_132_708;

/// Result of planning the powered descent burn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ignition {
    /// Ignition time in seconds relative to the predicted landing epoch.
    pub time: f64,
    /// Trim thrust axis in stable-member coordinates.
    pub direction: Vec3,
    /// Signed distance of the site from the orbital plane (m).
    pub out_of_plane: f64,
    /// Number of outer IGNALOOP passes, each with three guidance iterations.
    pub iterations: u8,
    /// P63 state initialized for the predicted throttle-up epoch.
    pub guidance: Guidance,
}

/// Find ignition time using a caller-supplied coasting trajectory.
///
/// `site_at_landing` is a position in stable-member axes at the nominal
/// landing epoch. `coast` supplies an **unpowered** Moon-centered state at
/// a signed time in seconds relative to that epoch. The first request is
/// at -664.4 s. The caller chooses the orbit propagator and any perturbations.
/// As in IGNALG, the stable member must be approximately aligned with the
/// landing frame (X up at the site, Z in the direction of flight).
pub fn plan_ignition(
    site_at_landing: Vec3,
    moon_rotation: Vec3,
    mass: f64,
    mut coast: impl FnMut(f64) -> Result<State, Error>,
) -> Result<Ignition, Error> {
    if !mass.is_finite() || mass <= 0.0 {
        return Err(Error::InvalidInput);
    }
    // Input coordinates are already in stable-member axes, so the
    // transformation of VATT1 by REFSMMAT is an identity at half scale.
    let reference = Axes::new(Frame::IDENTITY)?;
    let mut axes = reference;
    let mut site = Site::new(site_at_landing, moon_rotation)?;
    let mut epoch = -66_440; // GUIDDURN, centiseconds before predicted landing
    let mut previous = 0;
    let mut estimate = Time::ZERO;
    let mut trim = Vector::ZERO;

    for iterations in 1..=40 {
        let state = coast(epoch as f64 / 100.)?;
        let gravity = state.gravity()?;
        let elapsed = (epoch - previous) as f64 / 100.;
        estimate = estimate.advanced(site.advance(elapsed)?);
        previous = epoch;

        // ?GUIDSUB advances the clock only on the first pass. CALCRGVG
        // adds the trim velocity from the preceding EXGSUB to VATT1.
        let vatt = Vector::encode(state.velocity, 3200.)?;
        let coast_velocity = reference.project(vatt).shift_right(1);
        let mut guidance_pass = || -> Result<_, Error> {
            let velocity = coast_velocity + trim;
            let motion = Motion::from_velocity(state.position, velocity, site, axes)?;
            let (time, command) = motion.solve(Phase::Braking, estimate)?;
            let thrust = axes.thrust(command, gravity, mass)?;
            axes = axes.next(Phase::Braking, &motion, time)?;
            estimate = time;
            // VXSC reads two words starting at ZOOMTIME, including the
            // adjacent TENDBRAK. TRIMACCL is in units of 2^-8 m/cs².
            let zoom = Dp::words(2600, 775);
            let acceleration = Dp::encode(TRIM_ACCELERATION, 10_000. / 256.)?;
            trim = thrust.limited.unit()?.scale(zoom).scale(acceleration);
            Ok((velocity, motion))
        };
        guidance_pass()?;
        guidance_pass()?;
        let (velocity, motion) = guidance_pass()?;

        // DDUMCALC accepts a correction strictly below eight centiseconds.
        let correction = ignition_correction(&motion)?;
        epoch += correction;
        if correction.abs() < 8 {
            let dt = correction as f64 / 100.;
            let normal = velocity
                .cross(Vector::encode(state.position, POSITION)?)
                .unit()?;
            let out_of_plane = normal
                .dot(Vector::encode(site.position, POSITION)?)
                .times(2);
            estimate = estimate.advanced(site.advance(dt)?);
            return Ok(Ignition {
                time: epoch as f64 / 100. - TRIM_TIME,
                direction: trim.decode(VELOCITY).unit()?,
                out_of_plane: out_of_plane.decode(POSITION),
                iterations,
                guidance: Guidance::from_parts(Phase::Braking, estimate, site, axes),
            });
        }
    }
    Err(Error::Ignition)
}

fn ignition_correction(motion: &Motion) -> Result<i64, Error> {
    // G prelaunch load p. 7. DDUMCALC forms a range at 2^28 m and a
    // velocity at 2^10 m/cs. SRR 10 converts the quotient to whole cs.
    let rign_x = Dp::encode(-39_782.453_328, POSITION)?;
    let rign_z = Dp::encode(-436_655.657, POSITION)?;
    let vign = Dp::encode(1_690.256_208, GUIDANCE_VELOCITY)?;
    let kx = Dp::encode(-0.617_631, 16.)?;
    let ky = Dp::encode(-2.477_034_120_7e-6 * 65_536., 1.)?;
    let kv = Dp::encode(-410. * GUIDANCE_VELOCITY, POSITION * 16.)?;

    let (r, v) = (motion.rg, motion.vg);
    let speed = v.z - v.x.rounded_product(kx).times(16);
    let z = (rign_z - r.z).shift_right(4);
    let y = r.y.squared().rounded_product(ky).times(16);
    let x = (r.x - rign_x).rounded_product(kx);
    let velocity = (v.magnitude()? - vign).rounded_product(kv);
    let dt = (velocity + x + y + z)
        .divide(speed)
        .map_err(|_| Error::Ignition)?;
    Ok(dt.shift_right(10).ticks())
}
