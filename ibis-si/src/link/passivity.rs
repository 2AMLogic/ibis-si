//! A finite-run bound on a scalar scattering mode's wave norm.
//!
//! For N input samples, zero-state causal convolution is a lower triangular
//! Toeplitz matrix T with the first N impulse samples in its first column.
//! Passivity requires ‖T‖₂ ≤ 1. All shorter runs are principal submatrices.
//!
//! Embed T in a circular convolution of length M ≥ 2N−1, padding the kernel
//! with zeros. The first N outputs for a zero-padded input see no wraparound,
//! so ‖T‖₂ is bounded by the norm of the full convolution. We can choose a
//! sign reversal at wraparound: its unitary Fourier basis then has frequencies
//! (2k+1)π/M, and its norm is the largest kernel magnitude on those M bins.
//! This staggered grid avoids an unnecessarily conservative DC bound for a
//! finite pulse. Every eigenvalue of the embedding is checked.

use super::fit::Cx;
use std::f64::consts::PI;

/// Upper bound on the ratio of outgoing to incident wave norms.
pub(super) fn gain_bound(impulse: &[f64]) -> f64 {
    let l1: f64 = impulse.iter().map(|v| v.abs()).sum();
    if !l1.is_finite() {
        return f64::INFINITY;
    }
    // Allow for summing the magnitudes and for roundoff in the transform.
    let margin = 8.0 * f64::EPSILON * impulse.len() as f64 * l1;
    if l1 + margin <= 1.0 {
        return l1 + margin;
    }
    let size = (2 * impulse.len()).next_power_of_two();
    let shift = usize::BITS - size.ilog2();
    let mut bins = vec![Cx::new(0.0, 0.0); size];
    // Modulate by half a bin and place the samples in bit-reversed order
    // for an in-place radix-two Fourier transform.
    for (k, &h) in impulse.iter().enumerate() {
        let (sin, cos) = (-PI * k as f64 / size as f64).sin_cos();
        bins[k.reverse_bits() >> shift] = Cx::new(h * cos, h * sin);
    }
    let mut width = 2;
    while width <= size {
        let half = width / 2;
        for j in 0..half {
            let (sin, cos) = (-2.0 * PI * j as f64 / width as f64).sin_cos();
            let twiddle = Cx::new(cos, sin);
            for group in bins.chunks_exact_mut(width) {
                let a = group[j];
                let b = group[j + half] * twiddle;
                group[j] = a + b;
                group[j + half] = a - b;
            }
        }
        width *= 2;
    }
    bins.into_iter().map(Cx::abs).fold(0.0, f64::max) + margin
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bound_uses_all_eigenvalues_of_the_finite_embedding() {
        // A three-tap mode with its largest gain strictly between DC and Nyquist.
        let h = [0.6, 0.3, -0.55];
        let size = 8;
        let mut peak = 0.0_f64;
        for k in 0..size {
            let mut sum = Cx::new(0.0, 0.0);
            for (j, &tap) in h.iter().enumerate() {
                let angle = -PI * (2 * k + 1) as f64 * j as f64 / size as f64;
                sum += Cx::new(angle.cos(), angle.sin()) * tap;
            }
            peak = peak.max(sum.abs());
        }
        assert!(peak > 1.0);
        assert!((gain_bound(&h) - peak).abs() < 1e-13);
        assert!(gain_bound(&[0.0, 0.25, -0.5]) < 1.0);
    }
}
