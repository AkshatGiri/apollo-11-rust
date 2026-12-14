//! Coupling data unit angles and AX*SR*T (Luminary 099 pp. 1259–1265).
use crate::Frame;
use crate::fixed::{B, Dp, Vector};

#[derive(Clone, Copy, Debug)]
struct Trig {
    sin: Dp,
    cos: Dp,
}

impl Trig {
    // CD*TR*GS uses the interpreter's Hastings polynomial (pp. 1082–1083).
    // After quadrant reduction, x is the angle in half revolutions.
    fn precision(angle: i64) -> Self {
        let sine = |angle| {
            let x = Dp::words(fold(angle), 0);
            let square = x.squared();
            let mut y = Dp::words(0o236, 0o32757);
            for coefficient in [
                -Dp::words(0o77777 - 0o75466, 0o77777 - 0o71471),
                Dp::words(0o12146, 0o21276),
                -Dp::words(0o77777 - 0o53250, 0o77777 - 0o60764),
                Dp::words(0o14441, 0o37325),
            ] {
                y = y.truncated_product(square) + coefficient;
            }
            y.multiply_shifted(x, 2)
        };
        Self {
            sin: sine(angle),
            cos: sine(B / 2 - angle.abs()),
        }
    }

    // QUICTRIG calls SPSIN and SPCOS on the single CDU words. A quarter
    // turn takes the ARG90 shortcut to POSMAX, one count short of unity.
    fn quick(angle: i64) -> Self {
        let sine = |angle| {
            let x = fold(angle) * 2;
            let value = if x.abs() == B {
                x.signum() * (B - 1)
            } else {
                let sq = x * x / B;
                let t = sq * 0o1124 / B + (0o65552 - 0o77777);
                let t = t * sq / B + 0o31103;
                t * x * 2 / B
            };
            Dp::new(value.clamp(1 - B, B - 1) * (B / 2))
        };
        // SPSIN reads a two's-complement CDU word as one's complement.
        let raw = (angle + B).rem_euclid(2 * B) - B;
        let angle = raw + i64::from(raw < 0);
        Self {
            sin: sine(angle),
            cos: sine(angle + B / 2),
        }
    }

    // DMPSUB discards the third word before DAS and DDOUBL.
    fn rotate(self, a: Dp, b: Dp) -> (Dp, Dp) {
        let x = a.truncated_product(self.cos) - b.truncated_product(self.sin);
        let y = a.truncated_product(self.sin) + b.truncated_product(self.cos);
        (x + x, y + y)
    }
}

fn fold(angle: i64) -> i64 {
    let x = (angle + B).rem_euclid(2 * B) - B;
    if x.abs() > B / 2 {
        x.signum() * B - x
    } else {
        x
    }
}

/// Transform a vector from antenna axes to the navigation base (SETPOS).
pub(crate) fn antenna_to_body(mut v: Vector, alpha: i64, beta: i64) -> Vector {
    (v.z, v.x) = Trig::precision(-beta).rotate(v.z, v.x);
    (v.x, v.y) = Trig::precision(0).rotate(v.x, v.y);
    (v.y, v.z) = Trig::precision(-alpha).rotate(v.y, v.z);
    v
}

fn cdu(frame: Frame) -> [i64; 3] {
    let angles = frame.gimbals();
    [angles.x, angles.y, angles.z].map(|a| (a * B as f64 / std::f64::consts::PI).round() as i64)
}

// The stable-member transformation is YZX, with the innermost X rotation
// applied first. CDU*NBSM uses CDUTRIGS and VELUPDAT selects QUICTRIG.
fn transform(mut v: Vector, [x, y, z]: [Trig; 3]) -> Vector {
    (v.y, v.z) = x.rotate(v.y, v.z);
    (v.x, v.y) = z.rotate(v.x, v.y);
    (v.z, v.x) = y.rotate(v.z, v.x);
    v
}

pub(crate) fn body_to_stable(v: Vector, frame: Frame) -> Vector {
    transform(v, cdu(frame).map(Trig::quick))
}

pub(crate) fn thrust_axis(frame: Frame) -> Vector {
    let unit_x = Vector {
        x: Dp::words(B / 2, 0),
        ..Vector::ZERO
    };
    transform(unit_x, cdu(frame).map(Trig::precision))
}

// FLESHPOT forms the X and Z columns of XNBPIP from the fast trigonometric
// values and constructs Y by cross product. Each DMPSUB drops its guard.
pub(crate) fn body_axes(frame: Frame) -> [Vector; 3] {
    let [x, y, z] = cdu(frame).map(Trig::quick);
    let product = |a: Dp, b: Dp| a.truncated_product(b).times(2);
    let axis_x = Vector {
        x: product(y.cos, z.cos),
        y: z.sin,
        z: product(-y.sin, z.cos),
    };
    let xz = x.sin.truncated_product(z.sin);
    let axis_z = Vector {
        x: product(y.sin, x.cos) + xz.truncated_product(y.cos).times(4),
        y: product(-x.sin, z.cos),
        z: product(y.cos, x.cos) - xz.truncated_product(y.sin).times(4),
    };
    [axis_x, axis_z.cross(axis_x).double(), axis_z]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn precision_and_quick_cdu_angles() {
        // Save the values just before, at and just after each 45° boundary.
        // With the recorder, also check every possible CDU input word.
        let boundaries = include_str!("../tests/yaagc/trig.txt");
        let full = std::env::var_os("AGC_TRIG").map(|path| std::fs::read_to_string(path).unwrap());
        let data = full.as_deref().unwrap_or(boundaries);
        let mut rows = data.lines();
        let mut saved = boundaries.lines();
        for n in -B..B {
            let boundary = matches!(n.rem_euclid(4096), 0 | 1 | 4095);
            if !boundary && full.is_none() {
                continue;
            }
            let line = rows.next().unwrap();
            if boundary {
                assert_eq!(saved.next(), Some(line), "saved CDU {n}");
            }
            let got: Vec<i64> = line
                .split_whitespace()
                .map(|s| s.parse().unwrap())
                .collect();
            let precise = Trig::precision(n);
            let quick = Trig::quick(n);
            assert_eq!(
                got,
                [
                    n,
                    precise.sin.ticks(),
                    precise.cos.ticks(),
                    quick.sin.ticks(),
                    quick.cos.ticks()
                ],
                "CDU {n}"
            );
        }
        assert!(rows.next().is_none());
        assert!(saved.next().is_none());
    }

    #[test]
    fn prelaunch_angles() {
        for (cdu, s, c) in [
            (0, 0, 134217728),
            (0o4204, 54484665, 122661404),
            (0o1027, 13744584, 133512116),
            (4, 102943, 134217693),
            (0o1022, 13616574, 133525232),
        ] {
            let trig = Trig::precision(cdu);
            assert_eq!((trig.sin.ticks(), trig.cos.ticks()), (s, c), "CDU {cdu:o}");
        }
    }
}
