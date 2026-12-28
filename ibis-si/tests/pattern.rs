//! The pseudo-random bit generator: its period, its taps and the seeds it
//! refuses.

use ibis_si::pattern::{Error, Polynomial, Prbs};

/// `x^e` modulo `p`, a polynomial of degree `n` over GF(2) written with its
/// terms as bits.
fn x_power(e: u64, n: u32, p: u64) -> u64 {
    fn multiply(a: u64, b: u64, n: u32, p: u64) -> u64 {
        let mut product = 0;
        for i in 0..n {
            if b >> i & 1 == 1 {
                product ^= a << i;
            }
        }
        for degree in (n..2 * n - 1).rev() {
            if product >> degree & 1 == 1 {
                product ^= p << (degree - n);
            }
        }
        product
    }
    let (mut power, mut result) = (2, 1);
    for bit in 0..64 {
        if e >> bit & 1 == 1 {
            result = multiply(result, power, n, p);
        }
        power = multiply(power, power, n, p);
    }
    result
}

/// The polynomial `x^n + x^k + 1` as bits.
fn polynomial(n: u32, k: u32) -> u64 {
    (1 << n) | (1 << k) | 1
}

#[test]
fn the_same_seed_gives_the_same_bits() {
    for poly in Polynomial::ALL {
        let first: Vec<bool> = Prbs::new(poly, 1).unwrap().take(1000).collect();
        let again: Vec<bool> = Prbs::new(poly, 1).unwrap().take(1000).collect();
        assert_eq!(first, again, "{poly:?}");
        let other: Vec<bool> = Prbs::new(poly, 2).unwrap().take(1000).collect();
        assert_ne!(first, other, "{poly:?}");
    }
}

/// The period is the full `2^n - 1`: `x` has that order modulo the
/// polynomial, which is what makes the sequence maximal-length. The prime
/// factors of each `2^n - 1` are listed so the order can be shown not to
/// divide a proper divisor.
#[test]
fn every_polynomial_has_its_full_period() {
    let factors: &[(Polynomial, &[u64])] = &[
        (Polynomial::Prbs7, &[127]),
        (Polynomial::Prbs15, &[7, 31, 151]),
        (Polynomial::Prbs23, &[47, 178_481]),
        (Polynomial::Prbs31, &[2_147_483_647]),
    ];
    for &(poly, primes) in factors {
        let (n, k) = poly.taps();
        let p = polynomial(n, k);
        let period = 2u64.pow(n) - 1;
        assert_eq!(primes.iter().product::<u64>(), period, "{poly:?}");
        assert_eq!(poly.period(), period, "{poly:?}");
        assert_eq!(x_power(period, n, p), 1, "{poly:?}: x^{period} is not 1");
        for &prime in primes {
            assert_ne!(
                x_power(period / prime, n, p),
                1,
                "{poly:?}: the period divides {period}/{prime}"
            );
        }
    }
}

/// Stepping the register: one period visits every nonzero state once, so
/// its `n`-bit windows are all distinct and it has one more 1 than 0.
#[test]
fn the_register_visits_every_state_once_a_period() {
    for poly in [Polynomial::Prbs7, Polynomial::Prbs15] {
        let (n, _) = poly.taps();
        let width = n as usize;
        let period = poly.period() as usize;
        let bits: Vec<u64> = Prbs::new(poly, 1)
            .unwrap()
            .take(2 * period)
            .map(u64::from)
            .collect();
        assert_eq!(&bits[..period], &bits[period..], "{poly:?}: not periodic");
        let windows: Vec<u64> = (0..period)
            .map(|i| bits[i..i + width].iter().fold(0, |w, &b| w << 1 | b))
            .collect();
        let mut sorted = windows.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), period, "{poly:?}: a state repeats");
        assert!(windows.iter().all(|&w| w != 0), "{poly:?}: the zero state");
        let ones = bits[..period].iter().sum::<u64>();
        assert_eq!(ones, 2u64.pow(n - 1), "{poly:?}: unbalanced");
    }
}

/// The output obeys the stated recurrence, which fixes the taps: with the
/// register shifting left and emitting its top bit, the bit entering at the
/// bottom being the sum of the top bit and the bit `k` places below it
/// gives `o[j + n] = o[j] ^ o[j + k]`.
#[test]
fn the_output_follows_the_stated_polynomial() {
    for poly in Polynomial::ALL {
        let (n, k) = poly.taps();
        let (n, k) = (n as usize, k as usize);
        let bits: Vec<bool> = Prbs::new(poly, 1).unwrap().take(4 * n).collect();
        for j in 0..bits.len() - n {
            assert_eq!(bits[j + n], bits[j] ^ bits[j + k], "{poly:?} at {j}");
        }
    }
}

#[test]
fn a_locking_seed_is_rejected() {
    for poly in Polynomial::ALL {
        assert_eq!(Prbs::new(poly, 0).unwrap_err(), Error::ZeroSeed, "{poly:?}");
        assert!(Prbs::new(poly, 1).is_ok(), "{poly:?}");
        let (n, _) = poly.taps();
        assert!(Prbs::new(poly, (1 << n) - 1).is_ok(), "{poly:?}");
        assert_eq!(
            Prbs::new(poly, 1 << n).unwrap_err(),
            Error::SeedTooLarge,
            "{poly:?}"
        );
        assert_eq!(
            Prbs::new(poly, u64::MAX).unwrap_err(),
            Error::SeedTooLarge,
            "{poly:?}"
        );
    }
}
