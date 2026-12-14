//! Closed-loop exercises on a synthetic orbit with a spherical Moon.
//! [`descent`] is the automatic guidance reference. [`Flight`] separates
//! the vehicle from its instruments and accepts pilot inputs.

mod flight;
pub use flight::{Flight, FlightRecord, RadarCycle, Touchdown};

use crate::{
    Command, ENGINE_LAG, Error, FULL_THRUST, Frame, Guidance, Ignition, MOON_RATE,
    PULSES_PER_NEWTON, PULSES_PER_SECOND, Pass, Pilot, Sample, State, TRIM_ACCELERATION, TRIM_TIME,
    Throttle, Vec3,
};

/// Reference site at the nominal landing epoch, m.
pub const SITE: Vec3 = Vec3::new(1_737_400.0, 0.0, 0.0);
/// Angular velocity of the Moon in the simulated stable member, rad/s.
pub const ROTATION: Vec3 = Vec3::new(0.0, -MOON_RATE, 0.0);
/// Simulated ignition mass, kg.
pub const MASS: f64 = 15_000.0;

// Velocity Verlet integration with constant specific thrust over each step.
fn propagate(mut state: State, duration: f64, thrust: Vec3) -> Result<State, Error> {
    let steps = (duration.abs() / 0.25).ceil().max(1.0) as u32;
    let dt = duration / f64::from(steps);
    for _ in 0..steps {
        let half = state.velocity + (state.gravity()? + thrust) * (0.5 * dt);
        state.position = state.position + half * dt;
        state.velocity = half + (state.gravity()? + thrust) * (0.5 * dt);
    }
    Ok(state)
}

/// Synthetic unpowered trajectory, seconds from the nominal landing epoch.
pub fn coast(time: f64) -> Result<State, Error> {
    // Approximate periapsis 15 km up and about 440 km short of the site.
    let angle: f64 = -0.254;
    let radial = Vec3::new(angle.cos(), 0.0, angle.sin());
    let tangent = Vec3::new(-angle.sin(), 0.0, angle.cos());
    let orbit = State {
        position: radial * (SITE.norm() + 15_000.0),
        velocity: tangent * 1_704.0,
    };
    propagate(orbit, time + 664.4, Vec3::ZERO)
}

// Model the engine's mechanical stops and slew separately from guidance.
// A delivery delay and a linear ramp turn pulse commands into interval averages.
const DELAY: f64 = 0.3;
const PERIOD: f64 = 2.0;
const EXHAUST_VELOCITY: f64 = 3_050.0;

struct Engine {
    pulses: f64,
    average_force: f64,
    throttle: Throttle,
}

impl Engine {
    fn fire(&mut self, command: Command, mass: f64) -> Result<f64, Error> {
        let change = self
            .throttle
            .update(command, mass, self.average_force, PERIOD, DELAY)?
            .expect("automatic descent");
        let old_force = (self.pulses / PULSES_PER_NEWTON).min(FULL_THRUST);
        let next = (self.pulses + f64::from(change)).clamp(348.0, 3841.0);
        let ramp = (next - self.pulses).abs() / PULSES_PER_SECOND;
        self.pulses = next;
        let new_force = (next / PULSES_PER_NEWTON).min(FULL_THRUST);
        let fraction = (DELAY + ENGINE_LAG + ramp / 2.0) / PERIOD;
        self.average_force = old_force * fraction + new_force * (1.0 - fraction);
        Ok(self.average_force)
    }
}

/// Fly the guidance-only reference case with perfect navigation and immediate
/// steering. The callback receives the burn time, navigation sample, completed
/// pass, guidance state and average thrust in newtons. Returns contact time,
/// surface state and landing site. The replay tests use these same samples.
pub fn descent(
    plan: Ignition,
    mut report: impl FnMut(f64, Sample, Pass, &Guidance, f64),
) -> Result<(f64, State, Vec3), Box<dyn std::error::Error>> {
    let mut state = propagate(
        coast(plan.time)?,
        TRIM_TIME,
        plan.direction * TRIM_ACCELERATION,
    )?;
    let mut guidance = plan.guidance;
    let mut body = Frame::from_xz(plan.direction, state.position)?;
    let mut mass = MASS * (-TRIM_ACCELERATION * TRIM_TIME / EXHAUST_VELOCITY).exp();
    // P63ZOOM has driven the throttle to its stop.
    let mut engine = Engine {
        pulses: 3841.0,
        average_force: FULL_THRUST,
        throttle: Throttle::default(),
    };
    for tick in 0..500 {
        let time = TRIM_TIME + f64::from(tick) * PERIOD;
        let sample = Sample {
            state,
            gravity: state.gravity()?,
            mass,
            body,
            thrust_acceleration: engine.average_force / mass,
        };
        let elapsed = if tick == 0 { 0.0 } else { PERIOD };
        let pass = guidance.step(elapsed, sample, Pilot::Auto)?;
        let Command::Automatic { direction, .. } = pass.command else {
            unreachable!()
        };
        let force = engine.fire(pass.command, mass)?;
        report(time, sample, pass, &guidance, force);
        body = Frame::from_xz(direction, Vec3::Z)?;
        let thrust = direction * (force / mass);
        let next = propagate(state, PERIOD, thrust)?;
        if next.position.norm() <= SITE.norm() {
            // Locate first surface contact within the final interval.
            let (mut lo, mut hi) = (0.0, PERIOD);
            for _ in 0..30 {
                let mid = (lo + hi) / 2.0;
                if propagate(state, mid, thrust)?.position.norm() > SITE.norm() {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let site =
                (guidance.site() + ROTATION.cross(guidance.site()) * hi).unit()? * SITE.norm();
            return Ok((time + hi, propagate(state, hi, thrust)?, site));
        }
        state = next;
        mass -= force * PERIOD / EXHAUST_VELOCITY;
    }
    Err("no surface contact within 500 guidance passes".into())
}

/// Fly one guidance interval with a synthetic pilot. Acknowledge P64, take
/// over below 70 m, and ease the descent near the surface. If the throttle
/// is manual, switch it back to automatic to capture a fresh P66 rate.
/// The pilot uses the navigation estimate and tracked site to judge drift.
pub fn pilot_step(flight: &mut Flight) -> Result<Pass, Error> {
    flight.advance_with_controls(pilot_controls)
}

fn pilot_controls(flight: &mut Flight) -> Result<Pilot, Error> {
    flight.manual_throttle(None)?;
    let pass = flight.pass();
    let action = match pass.command {
        Command::Automatic { .. } if pass.program == crate::Program::P64 => {
            if pass.altitude < 70. {
                Pilot::AttitudeHold { clicks: 1 }
            } else if flight.awaiting_proceed() {
                Pilot::Proceed
            } else {
                Pilot::Auto
            }
        }
        Command::RateOfDescent { target_rate, .. } => {
            let nav = flight.navigation().state();
            let local = Frame::from_xz(nav.position, flight.frame().z())?;
            let drift = local.project(nav.velocity - ROTATION.cross(nav.position));
            let distance = local.project(flight.site() - nav.position);
            // Close the remaining distance over ten seconds, subject to
            // enough room to stop at 0.15 m/s². Allow up to ~13° of tilt.
            let tilt = |range: f64, speed: f64| {
                let limit = (2. * 0.15 * range.abs()).sqrt();
                let desired = (range / 10.).clamp(-limit, limit);
                (0.1 * (desired - speed)).clamp(-0.22, 0.22)
            };
            flight.tilt(tilt(distance.z, drift.z), tilt(distance.y, drift.y))?;
            let clicks = if pass.altitude < 15. {
                i16::from(target_rate < -0.70)
            } else {
                -i16::from(target_rate > -1.15)
            };
            Pilot::AttitudeHold { clicks }
        }
        _ => Pilot::Auto,
    };
    Ok(action)
}
