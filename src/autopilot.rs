//! Powered, undocked LM attitude control. F(MASS), COMMEQS, 1/ACCONT
//! and TJETLAW from Luminary 099 pp. 1460–1505. Assume working jets,
//! balanced couples and no sustained engine offset torque.
use crate::fixed::{B, Dp};
use crate::landing::MASS;
use crate::{Error, Frame, Vec3};
use std::f64::consts::PI;

/// Control axes in the undocked lunar module.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Axis {
    /// Rotation about the thrust axis.
    P,
    /// First diagonal control axis in the plane perpendicular to P.
    U,
    /// Other diagonal control axis.
    V,
}

/// Angular deadband selected by the digital autopilot interface.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Deadband {
    /// SETMINDB, 0.3 degrees.
    Narrow,
    /// PFLITEDB, 1 degree.
    #[default]
    Powered,
    /// SETMAXDB, 5 degrees.
    Wide,
}

impl Deadband {
    fn word(self) -> i64 {
        match self {
            Self::Narrow => 0o155,
            Self::Powered => 0o554,
            Self::Wide => 0o3434,
        }
    }
}

/// Output for one axis of TJETLAW. A new command can supersede a long pulse
/// on the next autopilot pass.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct JetPulse {
    /// Signed TIME6 ticks (625 μs each). Zero means coast.
    pub ticks: i16,
    /// Signed distance to the switching curve in AGC units (FIREFCT).
    pub switching_error: i16,
}

impl JetPulse {
    /// Signed firing duration in seconds.
    pub fn seconds(self) -> f64 {
        f64::from(self.ticks) / 1600.
    }
}

#[derive(Clone, Copy, Debug)]
struct Switching {
    inverse: i64, // 1/ANET1 of a balanced pair at 128/π
    positive: i64,
    negative: i64,
}

impl Switching {
    fn new(accel: i64, coupled: bool) -> Self {
        let inverse = 256 * B / accel;
        // At zero offset torque, 1/ACOAST is POSMAX. 1/NETMIN uses an
        // MP by POSMAX while DO1/NET+ already has ANET in the accumulator.
        let factor = |ratio: i64| -256 * inverse / (256 + ratio);
        Self {
            inverse,
            positive: factor(if coupled { accel * (B - 1) / B } else { accel }),
            negative: factor(accel),
        }
    }
}

/// Mass-dependent jet response and switching coefficients for powered flight.
#[derive(Clone, Copy, Debug)]
pub struct JetLaw {
    body: [i64; 3],
    uv: i64,
    coeff_q: i64,
    coeff_r: i64,
    roll: Switching,
    lateral: Switching,
    db: i64,
}

impl JetLaw {
    /// Compute the descent-stage 1/ACCS block from mass in kg and the
    /// selected deadband. The original clamps to the descent mass limits.
    pub fn new(mass: f64, deadband: Deadband) -> Result<Self, Error> {
        if mass <= 0. {
            return Err(Error::InvalidInput);
        }
        let m = Dp::encode(mass, MASS)?.hi.clamp(0o2357 + 0o666, 0o7361);
        // INERCONA / (MASS + INERCONC) + INERCONB. The remainder from
        // the final DV (P axis) is still in L when COMMEQS divides.
        let p_numerator = 0o141 * B + 0o7416;
        let p = p_numerator / (m + 0o217) + 0o61;
        let remainder = p_numerator % (m + 0o217);
        let q = (0o30 * B + 0o21261) / (m + 0o75642 - 0o77777) + 0o464;
        let r = (0o21 * B + 0o3766) / (m + 0o75705 - 0o77777) + 0o536;
        // Over the permitted descent mass range Q acceleration exceeds R.
        let epsilon = (((q - r) * B + remainder) / q).min(0o77777 - 0o62362);
        let coeff_r = epsilon * 0o13241 / B + 0o26501;
        let coeff_q = (epsilon - (B - 1)) * coeff_r / B;
        let uv = (-coeff_q * q / B + coeff_r * r / B) / 2;
        Ok(Self {
            body: [p, q, r],
            uv,
            coeff_q,
            coeff_r,
            roll: Switching::new(p, false),
            lateral: Switching::new(2 * uv, true),
            db: deadband.word(),
        })
    }

    /// Nominal single-jet accelerations in body axes (rad/s²).
    pub fn accelerations(&self) -> Vec3 {
        let [p, q, r] = self.body.map(|n| n as f64 * PI / (4. * B as f64));
        Vec3::new(p, q, r)
    }

    /// Acceleration from one jet in the U or V direction (rad/s²).
    pub fn lateral_acceleration(&self) -> f64 {
        self.uv as f64 * PI / (2. * B as f64)
    }

    /// COEFFQ and COEFFR used by ROT-TOUV.
    pub fn coefficients(&self) -> (f64, f64) {
        (
            self.coeff_q as f64 / B as f64,
            self.coeff_r as f64 / B as f64,
        )
    }

    /// Compute one axis command. Errors are actual minus desired in
    /// radians and radians per second. Inputs must fit ±π and ±π/4.
    pub fn pulse(&self, axis: Axis, error: f64, rate_error: f64) -> Result<JetPulse, Error> {
        let encode = |v: f64| {
            let n = (v * B as f64).round();
            if !n.is_finite() || n.abs() >= B as f64 {
                Err(Error::InvalidInput)
            } else {
                Ok(n as i64)
            }
        };
        let e = encode(error / PI)?;
        let rate = encode(rate_error / (PI / 4.))?;
        Ok(self.control(axis, e, rate))
    }

    fn control(&self, axis: Axis, angle: i64, rate: i64) -> JetPulse {
        let switch = if axis == Axis::P {
            self.roll
        } else {
            self.lateral
        };
        // NEGEDOT reflects into the upper half-plane, including zero.
        let direction = if rate <= 0 { -1 } else { 1 };
        let e = angle * direction;
        let rate = rate.abs();
        let (time, distance) = if e.abs() >= 1024 || rate >= 2048 {
            (rough(e, rate, self.db, switch.inverse), 1 - B)
        } else {
            // ROT-TOUV maps zero body torque to +0 in U and −0 in V.
            // CCS in BOTHAXES therefore reverses the V coefficient table.
            let sense = if axis == Axis::V {
                -direction
            } else {
                direction
            };
            fine(4 * e, 8 * rate, self.db, sense, switch)
        };
        JetPulse {
            ticks: (time * direction * 0o14400 / B) as i16,
            switching_error: distance as i16,
        }
    }
}

// Durations are scaled at four seconds until RETURNTJ converts to TIME6.
const FULL_TIME: i64 = 1024; // 250 ms, enough to span the next 100 ms pass
const MAX_TIME: i64 = 614; // 150 ms
fn minimum(time: i64) -> i64 {
    if time <= 82 { 0 } else { time }
}

// RUFLAW1/2 drive to ±6.5°/s. RUFLAW3 handles a high rate at small error.
fn rough(e: i64, rate: i64, db: i64, inverse: i64) -> i64 {
    const RUF_RATE: i64 = 0o4476;
    if e.abs() < 1024 {
        let curve = (4 * e - db) / 16 + (rate * rate / B) * inverse / B;
        return if curve > 0 { -FULL_TIME } else { 0 };
    }
    let change = if e < 0 {
        RUF_RATE - rate
    } else {
        -RUF_RATE - rate
    };
    let time = change.abs() * inverse;
    let magnitude = if change.abs() >= B || time / B >= 2048 {
        FULL_TIME
    } else {
        minimum(time * 8 / B)
    };
    change.signum() * magnitude
}

fn fine(e: i64, rate: i64, db: i64, direction: i64, switch: Switching) -> (i64, i64) {
    let square = rate * rate / B / 4;
    let fire = db - e - square * switch.inverse / B;
    let to_axis = rate * switch.inverse / B;
    let (z1, z5) = if direction > 0 {
        (switch.positive, switch.negative)
    } else {
        (switch.negative, switch.positive)
    };
    // FLAT and AXISDIST are zero in this powered, balanced case, so the
    // drift-only minimum impulse zones 2 and 3 cannot be entered.
    if fire <= 0 {
        let h = 4 * fire * z1;
        let time = if to_axis > MAX_TIME || (MAX_TIME - to_axis).pow(2) / B <= h / B {
            FULL_TIME
        } else if h / B <= 2 {
            minimum(h / 205 + to_axis) // FORMULA3
        } else {
            h / 819 + to_axis + 154
        };
        return (-time, fire);
    }
    let coast = square * (B - 1) / B + e + db;
    if coast > 0 {
        return (0, fire);
    } // zone 4
    let h = 4 * coast * z5;
    let time = if h / B - to_axis * 410 / B <= 2 {
        minimum(h / (to_axis + 102) / 2) // FORMULA1
    } else if h / B - to_axis * 1229 / B <= 23 {
        (h + 7 * B + 0o25605) / (to_axis + 410) / 2 // FORMULA2
    } else {
        FULL_TIME
    };
    (time, fire)
}

impl JetLaw {
    // ROT-TOUV applies two single-precision MP instructions before adding.
    fn to_control(self, v: Vec3, scale: f64) -> [i64; 3] {
        let limit = |n: i64| n.clamp(1 - B, B - 1);
        let word = |x: f64| limit((x * B as f64 / scale).round() as i64);
        let q = word(v.y) * self.coeff_q / B;
        let r = word(v.z) * self.coeff_r / B;
        [word(v.x), limit(r - q), limit(r + q)]
    }

    /// Simultaneous P, U, V impulses for attitude and angular-rate errors
    /// expressed in the body frame (rad and rad/s). Saturate each word.
    pub fn pulses(self, error: Vec3, rate_error: Vec3) -> Result<[JetPulse; 3], Error> {
        let e = self.to_control(error.checked()?, PI);
        let rate = self.to_control(rate_error.checked()?, PI / 4.);
        Ok(std::array::from_fn(|i| {
            self.control([Axis::P, Axis::U, Axis::V][i], e[i], rate[i])
        }))
    }
}

// Log of the relative rotation, in the current body frame. Near a half
// turn the skew part vanishes. The longest column of I+R gives the axis.
fn body_error(body: Frame, target: Frame) -> Vec3 {
    let x = body.project(target.x());
    let y = body.project(target.y());
    let z = body.project(target.z());
    let cross = Vec3::new(y.z - z.y, z.x - x.z, x.y - y.x) * 0.5;
    let sin = cross.norm();
    let cos = 0.5 * (x.x + y.y + z.z - 1.);
    if sin > 1e-9 {
        return cross * (-sin.atan2(cos) / sin);
    }
    if cos >= 0. {
        return -cross;
    }
    let axis = if x.x >= y.y && x.x >= z.z {
        x + Vec3::X
    } else if y.y >= z.z {
        y + Vec3::Y
    } else {
        z + Vec3::Z
    };
    axis * (-PI.copysign(cross.dot(axis)) / axis.norm())
}

fn rotate(body: Frame, turn: Vec3) -> Result<Frame, Error> {
    let angle = turn.norm();
    if angle == 0. {
        return Ok(body);
    }
    let axis = body.unproject(turn) * (1. / angle);
    let (s, c) = angle.sin_cos();
    let rotate_axis = |v: Vec3| v * c + axis.cross(v) * s + axis * ((1. - c) * axis.dot(v));
    Frame::from_xz(rotate_axis(body.x()), rotate_axis(body.z()))
}

/// Simulated undocked digital autopilot. A 100 ms control cycle drives
/// ideal jet couples. The plant supplies attitude and rate feedback directly.
#[derive(Clone, Copy, Debug)]
pub struct Autopilot {
    body: Frame,
    target: Frame,
    rate: Vec3,
    pulses: [JetPulse; 3],
    acceleration: [Vec3; 3],
    substep: u8,
    /// Selected angular deadband.
    pub deadband: Deadband,
}

impl Autopilot {
    /// Begin at rest with the current attitude held.
    pub fn new(body: Frame) -> Self {
        Self {
            body,
            target: body,
            rate: Vec3::ZERO,
            pulses: [JetPulse {
                ticks: 0,
                switching_error: 0,
            }; 3],
            acceleration: [Vec3::ZERO; 3],
            substep: 0,
            deadband: Deadband::Powered,
        }
    }

    /// Measured vehicle attitude.
    pub fn body(&self) -> Frame {
        self.body
    }
    /// Inertial attitude being tracked.
    pub fn target(&self) -> Frame {
        self.target
    }
    /// Request an attitude. The vehicle takes time to turn.
    pub fn point(&mut self, target: Frame) {
        self.target = target;
    }
    /// Measured P, Q and R rates (rad/s).
    pub fn rate(&self) -> Vec3 {
        self.rate
    }
    /// Last P, U and V commands.
    pub fn pulses(&self) -> [JetPulse; 3] {
        self.pulses
    }
    /// Body rotation error (actual minus desired, rad).
    pub fn error(&self) -> Vec3 {
        body_error(self.body, self.target)
    }

    fn compute(&mut self, mass: f64) -> Result<(), Error> {
        let law = JetLaw::new(mass, self.deadband)?;
        self.pulses = law.pulses(self.error(), self.rate)?;
        // HEADTJET allows two pairs for large P-axis maneuvers.
        let p = self.pulses[0];
        let pairs = if p.switching_error < -1456 && p.ticks.abs() > 257 {
            2.
        } else {
            1.
        };
        // Invert ROT-TOUV for the plant. Two jets fire for each U/V couple.
        let (q, r) = law.coefficients();
        let uv = law.lateral_acceleration();
        self.acceleration = [
            Vec3::X * (2. * pairs * law.accelerations().x),
            Vec3::new(0., -uv / q, uv / r),
            Vec3::new(0., uv / q, uv / r),
        ];
        Ok(())
    }

    /// Advance one 100 ms control period given the estimated mass in kg.
    pub fn step(&mut self, mass: f64) -> Result<(), Error> {
        for _ in 0..10 {
            self.centisecond(mass)?;
        }
        Ok(())
    }

    pub(crate) fn centisecond(&mut self, mass: f64) -> Result<(), Error> {
        if self.substep == 0 {
            self.compute(mass)?;
        }
        const DT: f64 = 0.01;
        let mut turn = self.rate * DT;
        for (a, p) in self.acceleration.iter().zip(self.pulses) {
            let duration = (p.seconds().abs() - f64::from(self.substep) * DT).clamp(0., DT);
            let change = *a * (p.seconds().signum() * duration);
            turn = turn + change * (DT - duration * 0.5);
            self.rate = self.rate + change;
        }
        self.body = rotate(self.body, turn)?;
        self.substep = (self.substep + 1) % 10;
        Ok(())
    }
}
