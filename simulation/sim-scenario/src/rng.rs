// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Deterministic 64-bit xorshift* PRNG (`Rng64`) for reproducible simulation scenarios.

use std::time::{SystemTime, UNIX_EPOCH};

const GOLDEN_GAMMA: u64 = 0x9e37_79b9_7f4a_7c15;
const XORSHIFT_MULT: u64 = 0x2545_f491_4f6c_dd1d;

/// Lightweight deterministic 64-bit xorshift* generator with reproducible child stream splitting.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Rng64(u64);

impl Rng64 {
    /// Creates a deterministic PRNG from an explicit seed (ensuring non-zero state).
    pub const fn new(seed: u64) -> Self {
        let mixed = seed.wrapping_mul(XORSHIFT_MULT) | 1;
        Self(mixed)
    }

    /// Creates a PRNG seeded from the current wall-clock timestamp.
    pub fn from_clock() -> Self {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(GOLDEN_GAMMA, |d| d.as_nanos() as u64);
        Self::new(nanos)
    }

    /// Spawns an independent deterministic child stream (analogous to `SeedSequence::spawn`).
    pub fn split(&mut self) -> Self {
        let child_seed = self.next_u64().wrapping_add(GOLDEN_GAMMA);
        Self::new(child_seed)
    }

    /// Returns the next uniformly distributed `u64`.
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(XORSHIFT_MULT)
    }

    /// Returns a double in `[0.0, 1.0)` with 53 bits of significand precision.
    pub fn unit(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    /// Returns a double uniformly distributed in `[lo, hi]` (or `lo` when `hi <= lo`).
    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        if hi <= lo {
            lo
        } else {
            lo + (hi - lo) * self.unit()
        }
    }

    /// Returns an integer uniformly distributed in `[lo, hi_inclusive]` (or `lo` when `hi_inclusive <= lo`).
    pub fn range_usize(&mut self, lo: usize, hi_inclusive: usize) -> usize {
        if hi_inclusive <= lo {
            return lo;
        }
        let span = (hi_inclusive - lo) as u64 + 1;
        lo + (self.next_u64() % span) as usize
    }
}
