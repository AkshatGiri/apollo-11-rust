//! The subset of Luminary's interpreter arithmetic used by landing guidance.
//! Each word has 14 magnitude bits. Keep both signed words because DAS can
//! leave their signs different. A later multiply can observe that distinction.
//! Either word can hold negative zero, which can affect a later division.
//! We check range at the SI boundary instead of simulating CPU alarms.

use crate::{Error, Vec3};
use std::ops::{Add, Neg, Sub};

/// Radix of each word and scale of a single-precision fraction.
pub(crate) const B: i64 = 1 << 14;
/// Scale of a double-precision fraction.
pub(crate) const D: i64 = B * B;

/// Full-scale meters for R and LAND.
pub(crate) const POSITION: f64 = 16_777_216.0;
pub(crate) const ROTATION: f64 = 100.0 / 131_072.0;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct Dp {
    pub hi: i64,
    pub lo: i64,
    high_negative_zero: bool,
    low_negative_zero: bool,
}

impl Dp {
    pub const fn new(ticks: i64) -> Self {
        Self {
            hi: ticks / B,
            lo: ticks % B,
            high_negative_zero: false,
            low_negative_zero: false,
        }
    }

    pub const fn words(hi: i64, lo: i64) -> Self {
        Self {
            hi,
            lo,
            high_negative_zero: false,
            low_negative_zero: false,
        }
    }

    // An MP with zero in memory yields +0. Otherwise the product sign
    // is determined by both factors, even when only the low word is nonzero.
    fn high_product(self, rhs: Self) -> Self {
        let mut p = Self::new(self.hi * rhs.hi);
        let negative = rhs.hi != 0 && ((self.hi < 0 || self.high_negative_zero) != (rhs.hi < 0));
        p.high_negative_zero = p.hi == 0 && negative;
        p.low_negative_zero = p.lo == 0 && negative;
        p
    }

    pub const fn ticks(self) -> i64 {
        self.hi * B + self.lo
    }

    pub fn encode(value: f64, scale: f64) -> Result<Self, Error> {
        let ticks = (value * D as f64 / scale).round();
        if !ticks.is_finite() || ticks.abs() >= D as f64 {
            return Err(Error::InvalidInput);
        }
        Ok(Self::new(ticks as i64))
    }

    pub fn decode(self, scale: f64) -> f64 {
        self.ticks() as f64 * scale / D as f64
    }

    // DMPSUB accumulates low×low, the two cross terms and high×high in
    // that order. Only the high word of low×low survives. The third word
    // is a guard word for VXSC. VXV discards it before the subtraction.
    fn product(self, rhs: Self) -> Triple {
        let mut guard = self.lo * rhs.lo / B;
        let mut mid = 0;
        for part in [self.hi * rhs.lo, self.lo * rhs.hi] {
            guard += part % B;
            mid += part / B + guard / B;
            guard %= B;
        }
        Triple {
            value: self.high_product(rhs) + Self::new(mid),
            guard,
            guard_negative_zero: false,
        }
    }

    pub fn truncated_product(self, rhs: Self) -> Self {
        self.product(rhs).value
    }

    // MASSMULT keeps the middle and low words after TPAGREE, so the guard
    // word becomes the fractional part of a pulse.
    pub fn product_shifted(self, rhs: Self) -> Self {
        let p = self.product(rhs);
        Self::new(p.value.ticks() * B + p.guard)
    }

    // A following SL can recover bits from the guard word before storage.
    pub fn multiply_shifted(self, rhs: Self, bits: u32) -> Self {
        let p = self.product(rhs);
        p.value.times(1 << bits) + Self::new((p.guard << bits) / B)
    }

    // DMPNSUB uses an integer multiplier to form the derivative coefficients.
    pub fn times(self, factor: i64) -> Self {
        Self::words(self.hi * factor, 0) + Self::new(self.lo * factor)
    }

    pub fn divide(self, divisor: Self) -> Result<Self, Error> {
        // BUFZERO moves the divisor's high word into the low dividend.
        // Opposite signs leave -0 in L after taking the absolute value.
        // yaAGC's DV conversion (SpToDecent) borrows one high count in
        // precisely that case. Keep the borrow at the normalized scale.
        let mut n = self.ticks();
        let mut negative_low = if divisor.hi == 0 {
            divisor.high_negative_zero != (n < 0)
        } else {
            self.lo.signum() == -n.signum() && self.lo != 0
        };
        let mut d = if divisor.ticks() < 0 {
            n = -n;
            -divisor
        } else {
            divisor
        };
        if n.abs() >= d.ticks() {
            return Err(Error::InvalidInput);
        }
        // DDV/BDDV forces sign agreement only for a small divisor or
        // a possible near-one quotient. V/SC supplies agreed words.
        if d.hi <= self.hi.abs() + 1 {
            if d.hi != 0 {
                negative_low = false;
            }
            d = Self::new(d.ticks());
        }
        while d.hi < B / 2 {
            d = d + d;
            n *= 2;
        }
        // DDOUBL can also shift a negative low word all the way to -0.
        if negative_low && n % B == 0 {
            n -= n.signum() * B;
        }
        if n.abs() / B == d.hi {
            // MAXDV uses the difference between low words.
            let minor = d.hi + n.abs() % B - d.lo;
            return Ok(Self::new(n.signum() * ((B - 1) * B + minor * B / d.hi)));
        }
        Ok(quotient(n, d))
    }

    // DSQSUB doubles the cross term before adding the high half of lo².
    // Splitting the result here preserves which bits a later push discards.
    fn square(self) -> Triple {
        let mut cross = Self::new(self.hi * self.lo);
        cross.low_negative_zero = cross.lo == 0
            && self.hi != 0
            && ((self.hi < 0) != (self.lo < 0 || self.low_negative_zero));
        let low = cross + cross + Self::new(self.lo * self.lo / B);
        Triple {
            value: Self::new(self.hi * self.hi) + Self::new(low.hi),
            guard: low.lo,
            guard_negative_zero: low.low_negative_zero,
        }
    }

    pub fn squared(self) -> Self {
        self.square().value
    }

    // SRR and VSR round the low word separately, including when it has
    // the opposite sign from the high word.
    pub fn shift_right(self, bits: u32) -> Self {
        let divisor = 1 << bits;
        let low = (self.lo + divisor / 2 * self.lo.signum()) / divisor;
        self.high_product(Self::words(B / divisor, 0)) + Self::new(low)
    }

    pub fn rounded_product(self, rhs: Self) -> Self {
        let Triple { value, guard, .. } = self.product(rhs);
        value + Self::new(guard * 2 / B)
    }

    fn add_with_carry(self, rhs: Self, carry: i64) -> Self {
        let lo = self.lo + rhs.lo + carry;
        let hi = self.hi + rhs.hi + lo / B;
        Self {
            hi,
            lo: lo % B,
            high_negative_zero: hi == 0
                && (self.hi != 0
                    || rhs.hi != 0
                    || self.high_negative_zero
                    || rhs.high_negative_zero),
            low_negative_zero: lo == -B
                || (lo == 0
                    && (self.lo != 0
                        || rhs.lo != 0
                        || self.low_negative_zero
                        || rhs.low_negative_zero)),
        }
    }
}

impl Add for Dp {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        self.add_with_carry(rhs, 0)
    }
}

impl Neg for Dp {
    type Output = Self;

    fn neg(self) -> Self {
        Self {
            hi: -self.hi,
            lo: -self.lo,
            high_negative_zero: self.hi == 0 && !self.high_negative_zero,
            low_negative_zero: self.lo == 0 && !self.low_negative_zero,
        }
    }
}

impl Sub for Dp {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        self + -rhs
    }
}

// DOTSUB and VSQSUB accumulate a third word. Combining the words into a
// single integer before SQRTSUB would change how a negative low word shifts.
#[derive(Clone, Copy)]
struct Triple {
    value: Dp,
    guard: i64,
    guard_negative_zero: bool,
}

impl Add for Triple {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        let low = self.guard + rhs.guard;
        Self {
            value: self.value.add_with_carry(rhs.value, low / B),
            guard: low % B,
            guard_negative_zero: low == -B
                || (low == 0
                    && (self.guard != 0 || self.guard_negative_zero || rhs.guard_negative_zero)),
        }
    }
}

impl Triple {
    // SQRTSUB (listing pp. 1079–1081). Move the first nonzero word
    // into the high position, then normalize in pairs of bits.
    fn sqrt_normalized(mut self) -> Result<(Dp, u32), Error> {
        if self.value.ticks() * B + self.guard <= 0 {
            return Ok((Dp::new(0), 0));
        }
        if self.value.hi >= B {
            return Err(Error::InvalidInput);
        }
        let mut shift = 0;
        while self.value.hi == 0 {
            self.value = Dp {
                low_negative_zero: self.guard_negative_zero,
                ..Dp::words(self.value.lo, self.guard)
            };
            self.guard = 0;
            self.guard_negative_zero = false;
            shift += 7;
        }

        // Work with half the normalized square. SR in the first branch
        // shifts the signed low word separately, truncating toward zero.
        let half = if self.value.hi >= B / 4 {
            let low = Dp {
                low_negative_zero: self.value.lo == -1 || self.value.low_negative_zero,
                ..Dp::new(self.value.lo / 2)
            };
            Dp::new(self.value.hi * (B / 2)) + low
        } else {
            self = self + self;
            shift += 1;
            while self.value.hi < B / 8 {
                self = self + self;
                self = self + self;
                shift += 1;
            }
            self.value
        };

        // The first Newton step uses only the high word. The second
        // retains two words of the quotient.
        let (slope, bias) = if half.hi >= B / 4 {
            (0o22650, 0o6552)
        } else {
            (0o32506, 0o4604)
        };
        let seed = slope * half.hi / B + bias;
        let first = seed + (half.hi * B / seed) / 2;
        // The second DV reads both words. As in DDV, -0 in L borrows
        // one high count during yaAGC's conversion of the dividend.
        let dividend = half.ticks() - i64::from(half.low_negative_zero) * B;
        let second = first * (B / 2) + dividend * B / first;
        Ok((Dp::new(second.min(D - 1)), shift))
    }

    fn sqrt(self) -> Result<Dp, Error> {
        let (value, shift) = self.sqrt_normalized()?;
        Ok(Dp::new(value.ticks() >> shift))
    }
}

// GENDDV divides by the normalized high word, then corrects the remainder
// with the high half of the quotient × low-word product. A negative
// correction borrows from the first quotient digit before the second DV.
fn quotient(numerator: i64, denominator: Dp) -> Dp {
    let n = numerator.abs();
    let q = n / denominator.hi;
    let r = n % denominator.hi - q * denominator.lo / B;
    let value = q * B + (r * B).div_euclid(denominator.hi);
    // GENDDV can end before the second DV when the two terms cancel.
    // The exact cancellation leaves -0 in the low word, visible to DSQ.
    let result = Dp {
        low_negative_zero: r == 0 && denominator.lo > 0 && n != 0,
        ..Dp::new(value)
    };
    if numerator < 0 { -result } else { result }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Vector {
    pub x: Dp,
    pub y: Dp,
    pub z: Dp,
}

impl Vector {
    pub const ZERO: Self = Self {
        x: Dp::new(0),
        y: Dp::new(0),
        z: Dp::new(0),
    };

    pub fn encode(v: Vec3, scale: f64) -> Result<Self, Error> {
        Ok(Self {
            x: Dp::encode(v.x, scale)?,
            y: Dp::encode(v.y, scale)?,
            z: Dp::encode(v.z, scale)?,
        })
    }

    pub fn decode(self, scale: f64) -> Vec3 {
        Vec3::new(
            self.x.decode(scale),
            self.y.decode(scale),
            self.z.decode(scale),
        )
    }

    fn map(self, f: impl Fn(Dp) -> Dp) -> Self {
        Self {
            x: f(self.x),
            y: f(self.y),
            z: f(self.z),
        }
    }

    pub fn scale(self, factor: Dp) -> Self {
        self.map(|v| v.rounded_product(factor))
    }

    // DVXSC has the scalar in MPAC. The cross terms enter DAS in
    // the opposite order from VVXSC, observable for mixed-sign words.
    pub fn scale_from_scalar(self, factor: Dp) -> Self {
        self.map(|v| factor.rounded_product(v))
    }

    pub fn divide(self, divisor: Dp) -> Result<Self, Error> {
        let d = Dp::new(divisor.ticks());
        let ratio = |v: Dp| Dp::new(v.ticks()).divide(d);
        Ok(Self {
            x: ratio(self.x)?,
            y: ratio(self.y)?,
            z: ratio(self.z)?,
        })
    }

    pub fn double(self) -> Self {
        self + self
    }

    pub fn shift_right(self, bits: u32) -> Self {
        self.map(|v| v.shift_right(bits))
    }

    // DOTSUB accumulates all three guard words before the matrix
    // instructions discard the final one.
    fn dot_product(self, rhs: Self) -> Triple {
        self.x.product(rhs.x) + self.y.product(rhs.y) + self.z.product(rhs.z)
    }

    pub fn dot(self, rhs: Self) -> Dp {
        self.dot_product(rhs).value
    }

    pub fn dot_shifted(self, rhs: Self, bits: u32) -> Dp {
        let dot = self.dot_product(rhs);
        dot.value.times(1 << bits) + Dp::new((dot.guard << bits) / B)
    }

    pub fn cross(self, rhs: Self) -> Self {
        Self {
            x: self.y.product(rhs.z).value + (-self.z).product(rhs.y).value,
            y: self.z.product(rhs.x).value + (-self.x).product(rhs.z).value,
            z: self.x.product(rhs.y).value + (-self.y).product(rhs.x).value,
        }
    }

    fn square(self) -> Triple {
        self.x.square() + self.y.square() + self.z.square()
    }

    // UNIT also leaves the square of the radius in pushdown slots 34–35.
    pub fn magnitude_squared(self) -> Dp {
        self.square().value
    }

    pub fn magnitude(self) -> Result<Dp, Error> {
        self.square().sqrt()
    }

    // A following SL instruction can still recover guard bits of SQRT.
    pub fn magnitude_shifted(self, bits: u32) -> Result<Dp, Error> {
        let (value, shift) = self.square().sqrt_normalized()?;
        Ok(Dp::new((value.ticks() << bits) >> shift))
    }

    // AFCCALC2 pushes the two squares to double precision before
    // subtracting them from the full triple-precision square of the limit.
    pub fn limit_downrange(mut self, maximum: Dp) -> Result<Self, Error> {
        let mut remaining = maximum.square();
        remaining.value = remaining.value - self.x.squared() - self.y.squared();
        let limit = remaining.sqrt()?;
        if self.z.ticks() < -limit.ticks() {
            self.z = -limit;
        }
        Ok(self)
    }

    // VECAGREE forces word signs to agree before UNIT.
    pub fn agreed(self) -> Self {
        self.map(|a| Dp::new(a.ticks()))
    }

    // NORMUNIT and UNIT. A vector with three zero high words is boosted by
    // adding 2^13 times itself. UNITDV returns a half-unit vector.
    pub fn unit(self) -> Result<Self, Error> {
        let mut v = self.agreed();
        if v.x.hi == 0 && v.y.hi == 0 && v.z.hi == 0 {
            v = v.map(|a| Dp::new(a.lo * (1 + B / 2)));
        }
        let (length, shift) = v.square().sqrt_normalized()?;
        if length.hi == 0 {
            return Err(Error::DegenerateGeometry);
        }
        Ok(v.map(|a| quotient((a.ticks() << shift) / 2, length)))
    }
}

impl Add for Vector {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            x: self.x + rhs.x,
            y: self.y + rhs.y,
            z: self.z + rhs.z,
        }
    }
}

impl Sub for Vector {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            z: self.z - rhs.z,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn storing_before_rounding_loses_the_guard_word() {
        // The low-gate position error is scaled by 3/8 in TTF/8CL.
        let error = Dp::new(245);
        let factor = Dp::new(D * 3 / 8);
        assert_eq!(error.truncated_product(factor).ticks(), 91);
        assert_eq!(error.rounded_product(factor).ticks(), 92);
        assert_eq!((-error).truncated_product(factor).ticks(), -91);
        assert_eq!((-error).rounded_product(factor).ticks(), -92);
    }

    #[test]
    fn ddv_observes_the_zero_sign_of_the_high_word() {
        // The two slopes have the same value. Only the high word's sign
        // differs, as in the BUFZERO path on a rotated P64 replay.
        let plus = Dp::words(0, 14292);
        let minus = -Dp::words(0, -14292);
        assert_eq!(plus.ticks(), minus.ticks());
        let residual = Dp::new(-15);
        assert_eq!(residual.divide(plus).unwrap().ticks(), -16 * B - 807);
        assert_eq!(residual.divide(minus).unwrap().ticks(), -17 * B - 3205);
        assert_eq!(Dp::new(1).divide(-Dp::new(-13569)).unwrap().ticks(), 0);
    }

    #[test]
    fn normalizing_a_mixed_sign_dividend_can_create_negative_zero() {
        // Five DDOUBL instructions leave -0 in the low word of |MPAC|.
        let residual = Dp::words(-1, 14_848);
        let slope = Dp::words(313, 8271);
        assert_eq!(residual.divide(slope).unwrap().ticks(), -3 * B - 4363);
    }

    #[test]
    fn thrust_limit_preserves_negative_zero_through_squaring() {
        // AFCCALC2 at burn second 210 in variation 62. DDV's remainder
        // exactly cancels. A positive low zero would change the limit.
        let max = Dp::words(17, 6257).divide(Dp::words(2565, 10_344)).unwrap();
        assert_eq!(max.ticks(), 111 * B);
        assert!(max.low_negative_zero);
        let thrust = Vector {
            x: Dp::words(9, 10_935),
            y: Dp::new(-207),
            z: Dp::words(-126, -4063),
        };
        let limited = thrust.limit_downrange(max).unwrap();
        assert_eq!(limited.z.ticks(), -110 * B - 9359);
    }

    #[test]
    fn square_root_shifts_the_low_word_with_its_own_sign() {
        // Inputs to SQRTSUB and resulting /AFC/ from two rotated replays.
        for (mid, guard, result) in [
            (15_436, -3484, 124 * B + 3945),
            (9745, -1679, 98 * B + 11_735),
        ] {
            assert_eq!(
                Triple {
                    value: Dp::new(mid),
                    guard,
                    guard_negative_zero: false
                }
                .sqrt()
                .unwrap()
                .ticks(),
                result
            );
        }
    }

    #[test]
    fn division_and_normalization_reject_undefined_results() {
        assert_eq!(Dp::new(0).divide(Dp::new(0)), Err(Error::InvalidInput));
        assert_eq!(Dp::new(-1).divide(Dp::new(1)), Err(Error::InvalidInput));
        assert_eq!(Vector::ZERO.unit(), Err(Error::DegenerateGeometry));
    }
}
