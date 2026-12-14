//! Analytical form of TTF/8CL, ROOTPSRS and QUADGUID, Luminary 099 pp. 807–810, 822–825.
use crate::{Error, Vec3};

/// The two phases that use quadratic guidance.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Phase {
    /// P63, braking toward high gate.
    Braking,
    /// P64, approach toward low gate.
    Approach,
}

/// Desired state at the mathematical target, in guidance coordinates.
/// The vehicle switches phases before reaching this state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Target {
    /// RDG, meters relative to the landing site.
    pub position: Vec3,
    /// VDG, meters per second relative to the surface.
    pub velocity: Vec3,
    /// ADG, net acceleration in m/s².
    pub acceleration: Vec3,
    /// JDG along the downrange axis, m/s³.
    pub downrange_jerk: f64,
}

/// One successful quadratic guidance solution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Solution {
    /// Positive seconds to the mathematical target.
    pub time_to_go: f64,
    /// Number of Newton corrections accepted by ROOTPSRS.
    pub iterations: u8,
    /// Net acceleration in guidance coordinates, before subtracting gravity.
    pub acceleration: Vec3,
}

impl Phase {
    /// Mission tape, G prelaunch erasable load, pp. 4–6. Times converted from
    /// centiseconds to seconds. Starred velocity and acceleration entries in
    /// memory already include the factors 18 and 6 used in the cubic.
    pub const fn target(self) -> Target {
        match self {
            Self::Braking => Target {
                position: Vec3::new(52.375_308, 0.0, -3_254.836_061),
                velocity: Vec3::new(-32.271_004_8, 0.0, -0.316_992),
                acceleration: Vec3::new(0.190_225_68, 0.0, -2.775_021_12),
                downrange_jerk: -0.005_738_399_496,
            },
            Self::Approach => Target {
                position: Vec3::new(33.858_708, 0.0, -8.166_811_2),
                velocity: Vec3::new(-1.521_866_4, 0.0, 0.075_590_4),
                acceleration: Vec3::new(-0.079_979_52, 0.0, -0.156_057_6),
                downrange_jerk: 0.000_550_993_056,
            },
        }
    }

    /// TENDBRAK and TENDAPPR, in seconds. EXTLOGIC uses a strict comparison.
    pub const fn switch_time(self) -> f64 {
        match self {
            Self::Braking => 62.0,
            Self::Approach => 12.0,
        }
    }
}

impl Target {
    /// Solve the continuous equations in floating point. For the onboard
    /// fixed-point algorithm, use [`crate::Guidance`].
    ///
    /// Uses the Apollo 11
    /// lead time of 2.2 s. Inputs are RGU (m), VGU (m/s) and the previous
    /// estimate advanced to this sample (s), all in guidance coordinates.
    pub fn solve(self, position: Vec3, velocity: Vec3, estimate: f64) -> Result<Solution, Error> {
        position.checked()?;
        velocity.checked()?;
        self.position.checked()?;
        self.velocity.checked()?;
        self.acceleration.checked()?;
        if !self.downrange_jerk.is_finite() || !estimate.is_finite() || estimate <= 0.0 {
            return Err(Error::InvalidInput);
        }

        // TTF/8CL with the substitution TTF = -t, in seconds.
        let coefficients = [
            self.downrange_jerk,
            -6.0 * self.acceleration.z,
            6.0 * velocity.z + 18.0 * self.velocity.z,
            24.0 * (position.z - self.position.z),
        ];
        let (t, iterations) = root(coefficients, estimate)?;

        // QUADGUID evaluates the polynomial ahead of the sample to allow
        // for processing and engine response. With no lead all weights are 1.
        let q = (t - 2.2).max(0.0) / t;
        let delta = q * q - q;
        let acceleration = self.acceleration * (1.0 + 6.0 * delta)
            - (velocity * (q + 2.0 * delta) + self.velocity * (q + 4.0 * delta)) * (6.0 / t)
            + (self.position - position) * (12.0 * (q + 3.0 * delta) / (t * t));
        Ok(Solution {
            time_to_go: t,
            iterations,
            acceleration: acceleration.checked()?,
        })
    }
}

// ROOTPSRS specialized to the cubic. BIT8 in a 14-bit fraction is 1/128.
// The criterion uses the *initial* guess, even after a large correction.
fn root([a, b, c, d]: [f64; 4], estimate: f64) -> Result<(f64, u8), Error> {
    let mut t = estimate;
    for pass in 1..=8 {
        let residual = ((a * t + b) * t + c) * t + d;
        let slope = (3.0 * a * t + 2.0 * b) * t + c;
        if slope == 0.0 || !slope.is_finite() {
            break;
        }
        let correction = residual / slope;
        t -= correction;
        if !t.is_finite() {
            break;
        }
        if correction.abs() <= estimate / 128.0 {
            return if t > 0.0 {
                Ok((t, pass))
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
    fn newton_selects_the_nearby_root() {
        let polynomial = [1.0, -6.0, 11.0, -6.0];
        for r in [1.0, 2.0, 3.0] {
            assert_eq!(root(polynomial, r), Ok((r, 1)));
        }
    }

    #[test]
    fn unusable_roots_fail() {
        // A stationary point, a two-cycle (when started at 1), and a past target.
        for p in [
            [1.0, 0.0, -3.0, 4.0],
            [1.0, 0.0, -2.0, 2.0],
            [0.0, 0.0, 1.0, 1.0],
        ] {
            assert_eq!(root(p, 1.0), Err(Error::TimeToGo));
        }
    }
}
