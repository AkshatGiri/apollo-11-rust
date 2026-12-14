//! Landing nouns from PINBALL, pp. 301–321 and 418–423.
use crate::fixed::{B, D, Dp};

/// The numeric DSKY windows. Each data register has a leading sign position
/// and five digit positions. Spaces are blank segments.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Display {
    /// Two verb digits.
    pub verb: String,
    /// Two noun digits.
    pub noun: String,
    /// R1, R2 and R3 from top to bottom.
    pub registers: [String; 3],
}

// Tables use three different places for the binary point. Preserve the
// low product through the shift, then DSPRND adds five parts per million.
fn decimal(word: i32, factor: Dp, shift: u32) -> String {
    // PINBALL also preserves the minus zero from the negative LR X scale.
    let negative = (word < 0) != (factor.ticks() < 0);
    let sign = if negative { '-' } else { '+' };
    let product = Dp::new(i64::from(word).abs())
        .product_shifted(factor)
        .ticks()
        .abs();
    let scaled = product << shift;
    let magnitude = (scaled / B) % D;
    // DSPSIGN complements MPAC and MPAC+1 only. MPAC+2 keeps the
    // original sign through the first SHORTMP and is then cleared.
    let guard = if negative { -(scaled % B) } else { scaled % B };
    let rounded = (magnitude + 0o2476).min(D - 1);
    let first = rounded * 10 + guard * 10 / B;
    let digits = first * 10_000 / D;
    format!("{sign}{digits:05}")
}
fn velocity(word: i32) -> String {
    decimal(word, Dp::words(0o1031, 0o21032), 7)
}
fn altitude(word: i32) -> String {
    decimal(word, Dp::words(0o1046, 0o15700), 14)
}

fn time(cs: i32) -> String {
    let seconds = ((cs.abs() + 50) / 100).min(3599);
    let sign = if cs < 0 { '-' } else { '+' };
    format!("{sign}{:02} {:02}", seconds / 60, seconds % 60)
}

impl Display {
    /// Format a display from native AGC register values. Each DP value is
    /// the signed count 16384 × major + minor, without SI conversion.
    ///
    /// * N09 takes the three unsigned octal FAILREG words.
    /// * N60 and N63 take VHORIZ or ABVEL, HDOTDISP, and HCALC or HCALC1.
    /// * N64 takes 100 × TREDES + LOOKANGL, HDOTDISP, and HCALC.
    /// * N66 takes the radar count, antenna position and an unused word.
    /// * N67 takes one signed velocity count per antenna axis, in X, Y, Z order.
    /// * N68 takes RANGEDSP, TTFDISP (centiseconds) and DELTAH.
    pub fn from_words(noun: u8, words: [i32; 3]) -> Option<Self> {
        if words.iter().any(|&v| i64::from(v).abs() >= D) {
            return None;
        }
        let [a, b, c] = words;
        let registers = match noun {
            9 if words.iter().all(|v| (0..=0o77777).contains(v)) => {
                words.map(|v| format!(" {v:05o}"))
            }
            60 | 63 => [velocity(a), velocity(b), altitude(c)],
            64 if (0..=9999).contains(&a) => [
                format!("+{:02} {:02}", a / 100, a % 100),
                velocity(b),
                altitude(c),
            ],
            66 if (0..=3).contains(&b) => [
                decimal(a, Dp::words(0o5520, 0o15312), 14),
                format!("+{b:05}"),
                "      ".into(),
            ],
            67 => [
                decimal(a, Dp::words(0o74477 - 0o77777, 0o50643 - 0o77777), 14),
                decimal(b, Dp::words(0o6265, 0o16004), 14),
                decimal(c, Dp::words(0o4426, 0o31433), 14),
            ],
            68 => [
                decimal(a, Dp::words(0o34772, 0o7016), 0),
                time(b),
                altitude(c),
            ],
            _ => return None,
        };
        Some(Self {
            verb: if noun == 9 { "05" } else { "06" }.into(),
            noun: format!("{noun:02}"),
            registers,
        })
    }

    /// Numeric DSPTAB entries in memory order. Excludes dirty bits, the
    /// separate major-mode relay and the annunciator word.
    pub fn relays(&self) -> [u16; 10] {
        // RELTAB, low five bits. COUNT 0 is the rightmost digit of R3.
        const CODES: [u16; 10] = [0o25, 0o03, 0o31, 0o33, 0o17, 0o36, 0o34, 0o23, 0o35, 0o37];
        let mut result = [0; 10];
        let mut insert = |start: usize, s: &str| {
            for (i, c) in s.chars().take(1 + start).enumerate() {
                let index = start - i;
                let code = c.to_digit(10).map_or(0, |n| CODES[n as usize]);
                result[index / 2] |= code << (index % 2 * 5);
            }
        };
        insert(19, &self.verb);
        insert(17, &self.noun);
        for (i, reg) in self.registers.iter().enumerate() {
            insert(14 - 5 * i, reg.get(1..).unwrap_or_default());
        }
        for (index, reg) in [5, 3, 0].into_iter().zip(&self.registers) {
            match reg.as_bytes().first() {
                Some(b'+') => result[index + 1] |= 0o2000,
                Some(b'-') => result[index] |= 0o2000,
                _ => {}
            }
        }
        result
    }
}
