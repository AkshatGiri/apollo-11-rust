use super::{compare, live};
use apollo11::dsky::Display;
use std::fmt::Write;

fn relays(line: &str) -> Vec<i64> {
    let mut fields = line.split_whitespace().skip(1);
    let noun = fields.next().unwrap().parse().unwrap();
    let registers = std::array::from_fn(|_| fields.next().unwrap().parse().unwrap());
    Display::from_words(noun, registers)
        .unwrap()
        .relays()
        .map(i64::from)
        .to_vec()
}

#[test]
fn pinball_display_words() {
    let input = include_str!("../yaagc/dsky.in");
    let expected = include_str!("../yaagc/dsky.txt");
    compare(input, expected, relays);
    if let Some(out) = live(input) {
        assert_eq!(out, expected);
        let mut sweep = String::new();
        for i in 0..2000i32 {
            let sample = |m: i32| ((i as i64 * 14812099 + 11) % i64::from(m)) as i32;
            let c = sample(280000) - 20000;
            let b = sample(800000) - 450000;
            let (noun, raw) = match i % 7 {
                0 => (60, [sample(6000000), b, c]),
                1 => (63, [sample(48000000), b, c]),
                2 => (64, [sample(10000), b, c]),
                3 => (66, [sample(65000), i % 4, 0]),
                4 => (68, [sample(10000000), -sample(410000), c]),
                5 => (
                    67,
                    [
                        sample(10000) - 5000,
                        sample(9740) - 5000,
                        sample(8913) - 4000,
                    ],
                ),
                _ => (9, [sample(32768), sample(512), sample(16000)]),
            };
            let [r1, r2, r3] = raw;
            writeln!(sweep, "D {noun} {r1} {r2} {r3}").unwrap();
        }
        compare(&sweep, &live(&sweep).unwrap(), relays);
    }
}
