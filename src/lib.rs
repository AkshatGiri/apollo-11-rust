//! Apollo 11 lunar module powered descent, from Luminary 099.
//!
//! Start with [`simulation::Flight`] for a descent with simulated instruments,
//! crew controls, [`dsky`] and [`executive`] recovery. Use [`Navigation`] and
//! [`LandingRadar`] for instrument processing, [`Guidance`] for P63–P67, and
//! [`Throttle`] and [`Autopilot`] for engine pulses and attitude control.
//!
//! Use SI units throughout. Vectors are expressed in the inertial axes of the
//! stable member unless explicitly marked as guidance coordinates. Times to
//! target are positive here. The AGC kept the negative of that time in TTF.
//!
//! [`Guidance`] uses fixed-point arithmetic for P63–P66 and [`Throttle`] uses
//! whole pulses. The analytical [`Target::solve`] uses floating point.
//! Educational use only. This software is unsuitable for flight.

#![cfg_attr(doctest, doc = include_str!("../README.md"))]

mod autopilot;
pub mod dsky;
pub mod executive;
mod fixed;
mod geometry;
mod guidance;
mod ignition;
mod instruments;
mod landing;
mod navigation;
mod quadratic;
mod radar;
mod rate;
mod throttle;

pub mod simulation;

pub use autopilot::{Autopilot, Axis, Deadband, JetLaw, JetPulse};
pub use geometry::{Frame, Vec3};
pub use guidance::{Command, Guidance, Pass, Pilot, Program, Sample};
pub use ignition::{Ignition, TRIM_ACCELERATION, TRIM_TIME, plan_ignition};
pub use navigation::{Navigation, PipaCalibration, PipaInterval};
pub use quadratic::{Phase, Solution, Target};
pub use radar::{Antenna, Beam, LandingRadar, RadarDecision, RadarUpdate, VelocityReading};
pub use rate::{RatePass, RateReadings};
pub use throttle::{ENGINE_LAG, PULSES_PER_NEWTON, PULSES_PER_SECOND, Throttle};

/// Standard lunar gravitational parameter (MUM), in m³/s².
pub const LUNAR_MU: f64 = 4.902_778e12;
/// Lunar rotation rate (MOONRATE), in radians per second.
pub const MOON_RATE: f64 = 2.661_699_489_006_299e-6;
/// HIGHESTF in newtons. Used for the steering limit in AFCCALC2.
pub const FULL_THRUST: f64 = 43_454.676_9;

/// Conditions for which a guidance pass cannot produce a usable command.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    /// Non-finite value, out-of-range fixed-point input, invalid mass or timing.
    InvalidInput,
    /// A required direction or plane is undefined.
    DegenerateGeometry,
    /// ROOTPSRS failed or selected a non-future target (alarm 01406).
    TimeToGo,
    /// The pre-ignition correction is undefined or failed to converge (alarm 01412).
    Ignition,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidInput => "invalid numerical input to landing guidance",
            Self::DegenerateGeometry => "undefined direction or reference plane",
            Self::TimeToGo => "no usable time-to-go root (01406)",
            Self::Ignition => "ignition time failed to converge (01412)",
        })
    }
}

impl std::error::Error for Error {}

/// Moon-centered position (m) and inertial velocity (m/s) at one instant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    /// Radius vector from the center of the Moon.
    pub position: Vec3,
    /// Velocity in non-rotating axes.
    pub velocity: Vec3,
}

impl State {
    /// Point-mass lunar gravity in m/s², as in MUNGRAV.
    pub fn gravity(self) -> Result<Vec3, Error> {
        let r = self.position;
        let gravity = r.unit()? * (-LUNAR_MU / r.dot(r));
        gravity.checked()
    }
}
