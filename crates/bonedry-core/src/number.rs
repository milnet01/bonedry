//! One reader of decimal numbers. The standard one brings a table of 10 KB that does not compress, too much for the web module.

use std::cmp::Ordering;

/// Further digits only say whether the number is above what these say: no halfway point between two `f64` has more.
const DIGITS: usize = 800;
const INFINITE: u64 = f64::INFINITY.to_bits();

/// Read `text` as `str::parse::<f64>` does, to the last bit; but the words `inf` and `nan` are no numbers here.
#[inline(never)]
pub fn parse_f64(text: &str) -> Option<f64> {
    let unsigned = text.strip_prefix(['-', '+']).unwrap_or(text);
    let (mantissa, tens) = match unsigned.find(['e', 'E']) {
        Some(at) => (&unsigned[..at], exponent(&unsigned[at + 1..])?),
        None => (unsigned, 0),
    };
    let (mut digits, mut exp, mut dot, mut any) = (Vec::new(), tens, false, false);
    for c in mantissa.bytes() {
        match c {
            b'.' if !dot => dot = true,
            b'0'..=b'9' => {
                any = true;
                let kept = digits.len() < DIGITS;
                if kept && (c != b'0' || !digits.is_empty()) {
                    digits.push(c - b'0');
                } else if !kept && c != b'0' {
                    digits[DIGITS - 1] |= 1;
                }
                exp += i64::from(!kept) - i64::from(dot);
            }
            _ => return None,
        }
    }
    if !any {
        return None;
    }
    while digits.last() == Some(&0) {
        digits.pop();
        exp += 1;
    }
    let size = nearest(&digits, exp);
    Some(if text.starts_with('-') { -size } else { size })
}

/// The whole number after an `e`, cut off where any `f64` has long become 0 or infinite.
fn exponent(text: &str) -> Option<i64> {
    let digits = text.strip_prefix(['-', '+']).unwrap_or(text);
    if digits.is_empty() {
        return None;
    }
    let mut n = 0i64;
    for c in digits.bytes() {
        n = (n * 10 + i64::from(char::from(c).to_digit(10)?)).min(1 << 50);
    }
    Some(if text.starts_with('-') { -n } else { n })
}

/// The `f64` nearest to `digits` times ten to the `exp`.
fn nearest(digits: &[u8], exp: i64) -> f64 {
    let top = digits.len() as i64 + exp;
    if digits.is_empty() || top < -330 {
        return 0.0;
    }
    if top > 310 {
        return f64::INFINITY;
    }
    let head = &digits[..digits.len().min(19)];
    let lead = head.iter().fold(0u64, |n, d| n * 10 + u64::from(*d));
    let mut guess = lead as f64;
    let mut left = exp + (digits.len() - head.len()) as i64;
    let exact = head.len() == digits.len() && lead < 1 << 53 && left.abs() <= 22;
    // Ten to the 22nd is the highest power of ten that an `f64` holds exactly.
    while left != 0 {
        let step = left.clamp(-22, 22);
        let power = (0..step.abs()).fold(1.0, |p, _| p * 10.0);
        guess = if step > 0 { guess * power } else { guess / power };
        left -= step;
    }
    if exact {
        return guess;
    }
    // The guess is a few steps off at most: go to the neighbour until the number lies between the halfway points.
    let mut bits = guess.to_bits();
    while bits < INFINITE {
        match against_halfway(digits, exp, bits) {
            Ordering::Greater => bits += 1,
            Ordering::Equal => return f64::from_bits(bits + (bits & 1)),
            Ordering::Less => break,
        }
    }
    while bits > 0 {
        match against_halfway(digits, exp, bits - 1) {
            Ordering::Less => bits -= 1,
            Ordering::Equal => return f64::from_bits(bits - (bits & 1)),
            Ordering::Greater => break,
        }
    }
    f64::from_bits(bits)
}

/// How `digits` times ten to the `exp` compares with the point halfway between the `f64` of these `bits` and the next.
fn against_halfway(digits: &[u8], exp: i64, bits: u64) -> Ordering {
    let (field, fraction) = ((bits >> 52) as i64, bits & ((1 << 52) - 1));
    let mantissa = if field == 0 { fraction } else { fraction | 1 << 52 };
    let halfway = 2 * mantissa + 1;
    let twos = exp - (field.max(1) - 1076);
    let mut ours = Vec::new();
    for d in digits {
        multiply_add(&mut ours, 10, u32::from(*d));
    }
    let mut theirs = vec![halfway as u32, (halfway >> 32) as u32];
    raise(if exp > 0 { &mut ours } else { &mut theirs }, 5, exp.abs());
    raise(if twos > 0 { &mut ours } else { &mut theirs }, 2, twos.abs());
    for n in [&mut ours, &mut theirs] {
        while n.last() == Some(&0) {
            n.pop();
        }
    }
    ours.len().cmp(&theirs.len()).then_with(|| ours.iter().rev().cmp(theirs.iter().rev()))
}

/// Multiply `n` by `base` to the `power`. The lowest part of a long number comes first.
fn raise(n: &mut Vec<u32>, base: u32, power: i64) {
    for _ in 0..power / 13 {
        multiply_add(n, base.pow(13), 0);
    }
    multiply_add(n, base.pow((power % 13) as u32), 0);
}

fn multiply_add(n: &mut Vec<u32>, by: u32, add: u32) {
    let mut carry = u64::from(add);
    for part in n.iter_mut() {
        carry += u64::from(*part) * u64::from(by);
        *part = carry as u32;
        carry >>= 32;
    }
    if carry > 0 {
        n.push(carry as u32);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn same(text: &str) {
        let (ours, std) = (parse_f64(text), text.parse::<f64>().ok());
        assert_eq!(ours.map(f64::to_bits), std.map(f64::to_bits), "{text}: {ours:?}, and {std:?} by the standard reader");
    }

    fn random(seed: &mut u64) -> u64 {
        *seed ^= *seed << 13;
        *seed ^= *seed >> 7;
        *seed ^= *seed << 17;
        *seed
    }

    #[test]
    fn it_reads_as_the_standard_reader_does() {
        for text in [
            "", "+", "-", ".", "e5", ".e5", "1e", "1e+", "1e5.", "1.2.3", "--1", "+-1", "1 ", " 1", "1_0", "0x10", "1e1e1", "é", "1é", "1eé",
            "0", "-0", "+0", "00", "5.", ".5", "-.5e1", "+1E+2", "1e-0", "0e999999999999999999999", "0.000", "1", "007", "0.1", "123456.789",
            "9007199254740991", "9007199254740992", "9007199254740993", "9007199254740995", "9007199254740993.00000000000000000000001",
            "1e22", "1e23", "8.5e22", "1e-22", "1e-23", "123456789012345678901234567890", "3.14159265358979323846264338327950288",
            "1.7976931348623157e308", "1.7976931348623158e308", "1.7976931348623159e308", "-1e309", "1e400", "1e999999999999999999999",
            "4.9e-324", "2.4703282292062327e-324", "2.4703282292062328e-324", "2.5e-324", "1e-324", "1e-400", "1e-999999999999999999999",
            "2.2250738585072011e-308", "2.2250738585072012e-308", "2.2250738585072014e-308", "6.631236846766476e-316",
        ] {
            same(text);
        }
        for text in ["inf", "-Infinity", "nan"] {
            assert_eq!(parse_f64(text), None, "{text}");
        }
    }

    #[test]
    fn it_reads_every_size_and_length_as_the_standard_reader_does() {
        let mut seed = 0x9e37_79b9_7f4a_7c15;
        for _ in 0..20_000 {
            let v = f64::from_bits(random(&mut seed));
            if v.is_finite() {
                same(&format!("{v:?}"));
                same(&format!("{v:.3e}"));
                same(&format!("{v:.16e}"));
                same(&format!("{v:.25e}"));
            }
            let (whole, exp) = (random(&mut seed) >> (random(&mut seed) % 64), random(&mut seed) % 60);
            same(&format!("{whole}e-{exp}"));
            same(&format!("{}.{:06}", whole % 1000, exp * 16_661));
        }
    }

    #[test]
    fn a_number_halfway_between_two_goes_to_the_even_one() {
        let mut seed = 0x2545_f491_4f6c_dd1d;
        for round in 0..400 {
            // Every size, and often the smallest, where the steps stop shrinking.
            let low = random(&mut seed) % if round % 4 == 0 { 1 << 53 } else { INFINITE - 1 };
            let (a, b) = (f64::from_bits(low), f64::from_bits(low + 1));
            // Written out whole: both in full, and their mean by hand, digit for digit.
            let sum = add_decimal(&format!("{a:.1100}"), &format!("{b:.1100}"));
            let half = halve_decimal(&sum);
            same(&half);
            same(&format!("{half}1"));
            same(&format!("{half}{}1", "0".repeat(900)));
            // Just below it: one off the last digit that is not 0, and nines from there on.
            let last = half.rfind(|c: char| c != '0' && c != '.').unwrap();
            let digit = half.as_bytes()[last] - b'1';
            same(&format!("{}{digit}{}{}", &half[..last], half[last + 1..].replace('0', "9"), "9".repeat(900)));
        }
        same(&"9".repeat(5000));
        same(&format!("1{}e-5000", "0".repeat(5000)));
        same(&format!("0.{}1e5001", "0".repeat(5000)));
    }

    /// Two numbers with equally many decimals, added on paper.
    fn add_decimal(a: &str, b: &str) -> String {
        let width = a.len().max(b.len()) + 1;
        let (a, b) = (format!("{a:0>width$}"), format!("{b:0>width$}"));
        let (mut out, mut carry) = (Vec::new(), 0);
        for (x, y) in a.bytes().rev().zip(b.bytes().rev()) {
            if x == b'.' {
                out.push(x);
                continue;
            }
            let sum = x - b'0' + y - b'0' + carry;
            carry = sum / 10;
            out.push(b'0' + sum % 10);
        }
        out.reverse();
        String::from_utf8(out).unwrap()
    }

    fn halve_decimal(a: &str) -> String {
        let mut rest = 0;
        a.chars()
            .map(|c| match c.to_digit(10) {
                Some(d) => {
                    let n = rest * 10 + d;
                    rest = n % 2;
                    char::from_digit(n / 2, 10).unwrap()
                }
                None => c,
            })
            .collect()
    }
}
