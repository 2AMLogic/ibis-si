//! Pseudo-random bit patterns from maximal-length feedback shift registers.
//!
//! A register of `n` bits under the recurrence `x^n + x^k + 1` visits every
//! nonzero state once before it returns to its seed: a maximal-length
//! sequence, or m-sequence (S. W. Golomb, *Shift Register Sequences*,
//! Holden-Day, 1967). The register shifts left and emits its top bit; the
//! bit that enters at the bottom is the sum, modulo two, of that top bit
//! and the bit `k` places below it, so the output obeys
//! `o[j + n] = o[j] XOR o[j + k]`. [`Polynomial::Prbs15`], [`Polynomial::Prbs23`]
//! and [`Polynomial::Prbs31`] are test-sequence generators of ITU-T O.150.
//! A period of `2^n - 1` bits has `2^(n-1)` ones, a run of at most `n`
//! ones and a run of at most `n - 1` zeros. The same polynomial and seed
//! give the same bits.
//!
//! ```
//! use ibis_si::pattern::{Polynomial, Prbs};
//!
//! let bits: Vec<bool> = Prbs::new(Polynomial::Prbs7, 1)?.take(16).collect();
//! assert_eq!(bits.iter().map(|&b| u8::from(b)).collect::<Vec<_>>(), [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0]);
//! assert_eq!(Polynomial::Prbs7.period(), 127);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use serde::{Deserialize, Serialize};
use std::fmt;

/// A maximal-length polynomial `x^n + x^k + 1`, and the register it drives.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Polynomial {
    /// `x^7 + x^6 + 1`, of period 127.
    Prbs7,
    /// `x^15 + x^14 + 1`, of period 32767.
    Prbs15,
    /// `x^23 + x^18 + 1`, of period 8388607.
    Prbs23,
    /// `x^31 + x^28 + 1`, of period 2147483647.
    Prbs31,
}

impl Polynomial {
    pub const ALL: [Self; 4] = [Self::Prbs7, Self::Prbs15, Self::Prbs23, Self::Prbs31];

    /// The degree `n` and the tap `k`.
    pub fn taps(self) -> (u32, u32) {
        match self {
            Self::Prbs7 => (7, 6),
            Self::Prbs15 => (15, 14),
            Self::Prbs23 => (23, 18),
            Self::Prbs31 => (31, 28),
        }
    }

    /// `2^n - 1`: the bits before the sequence repeats.
    pub fn period(self) -> u64 {
        (1u64 << self.taps().0) - 1
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The all-zero register never leaves: every bit would be zero.
    ZeroSeed,
    /// The seed does not fit the polynomial's register.
    SeedTooLarge,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ZeroSeed => f.write_str("a zero seed locks the register at zero"),
            Self::SeedTooLarge => f.write_str("the seed does not fit the register"),
        }
    }
}

impl std::error::Error for Error {}

/// A maximal-length feedback register that yields bits without end.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Prbs {
    state: u64,
    taps: (u32, u32),
    mask: u64,
}

impl Prbs {
    /// The register of `poly` holding `seed`, which is nonzero and below
    /// `2^n`. Its first bit is the register's top bit.
    pub fn new(poly: Polynomial, seed: u64) -> Result<Self, Error> {
        let taps = poly.taps();
        let mask = (1u64 << taps.0) - 1;
        if seed == 0 {
            return Err(Error::ZeroSeed);
        }
        if seed > mask {
            return Err(Error::SeedTooLarge);
        }
        Ok(Self {
            state: seed,
            taps,
            mask,
        })
    }
}

impl Iterator for Prbs {
    type Item = bool;

    fn next(&mut self) -> Option<bool> {
        let (n, k) = self.taps;
        let top = self.state >> (n - 1) & 1;
        let below = self.state >> (n - 1 - k) & 1;
        self.state = (self.state << 1 | (top ^ below)) & self.mask;
        Some(top == 1)
    }
}
