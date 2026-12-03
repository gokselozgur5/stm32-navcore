//! Slew-rate limiter and symmetric deadband (NC-022).

/// Error type for slew rate limiter configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlewError {
    /// Limit or sample interval is non-positive or non-finite.
    InvalidParameter,
}

/// Slew-rate limiter bounding output change per step.
#[derive(Debug, Clone, Copy)]
pub struct SlewRateLimiter {
    max_rate: f32,
    dt: f32,
    prev_output: f32,
    initialized: bool,
}

impl SlewRateLimiter {
    /// Construct a new slew-rate limiter.
    pub fn new(max_rate: f32, dt: f32) -> Result<Self, SlewError> {
        if !max_rate.is_finite() || max_rate <= 0.0 || !dt.is_finite() || dt <= 0.0 {
            return Err(SlewError::InvalidParameter);
        }
        Ok(Self {
            max_rate,
            dt,
            prev_output: 0.0,
            initialized: false,
        })
    }
}

impl SlewRateLimiter {
    /// Reset internal state to uninitialized.
    pub fn reset(&mut self) {
        self.prev_output = 0.0;
        self.initialized = false;
    }

    /// Update filter with a new sample and bound output step change.
    pub fn update(&mut self, sample: f32) -> f32 {
        if !self.initialized {
            self.prev_output = sample;
            self.initialized = true;
            return sample;
        }
        let max_delta = self.max_rate * self.dt;
        let delta = sample - self.prev_output;
        let clamped_delta = if delta > max_delta {
            max_delta
        } else if delta < -max_delta {
            -max_delta
        } else {
            delta
        };
        let out = self.prev_output + clamped_delta;
        self.prev_output = out;
        out
    }
}

/// Symmetric deadband mapping inputs inside [-threshold, threshold] to 0.
#[derive(Debug, Clone, Copy)]
pub struct SymmetricDeadband {
    threshold: f32,
}

impl SymmetricDeadband {
    /// Construct a new symmetric deadband with non-negative threshold.
    pub fn new(threshold: f32) -> Result<Self, SlewError> {
        if !threshold.is_finite() || threshold < 0.0 {
            return Err(SlewError::InvalidParameter);
        }
        Ok(Self { threshold })
    }

    /// Return the deadband threshold.
    pub const fn threshold(&self) -> f32 {
        self.threshold
    }

    /// Apply deadband to sample.
    pub fn apply(&self, sample: f32) -> f32 {
        if sample > self.threshold {
            sample - self.threshold
        } else if sample < -self.threshold {
            sample + self.threshold
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slew_limiter_clamps_and_resets() {
        assert_eq!(SlewRateLimiter::new(0.0, 0.1).unwrap_err(), SlewError::InvalidParameter);
        assert_eq!(SlewRateLimiter::new(10.0, f32::NAN).unwrap_err(), SlewError::InvalidParameter);

        let mut limiter = SlewRateLimiter::new(10.0, 0.1).unwrap();
        assert!((limiter.update(5.0) - 5.0).abs() < 1e-6);
        assert!((limiter.update(10.0) - 6.0).abs() < 1e-6);
        assert!((limiter.update(0.0) - 5.0).abs() < 1e-6);
        limiter.reset();
        assert!((limiter.update(20.0) - 20.0).abs() < 1e-6);
    }

    #[test]
    fn symmetric_deadband_handles_boundaries() {
        assert_eq!(SymmetricDeadband::new(-0.1).unwrap_err(), SlewError::InvalidParameter);
        assert_eq!(SymmetricDeadband::new(f32::INFINITY).unwrap_err(), SlewError::InvalidParameter);

        let db = SymmetricDeadband::new(0.5).unwrap();
        assert!((db.threshold() - 0.5).abs() < 1e-6);
        assert!((db.apply(0.5) - 0.0).abs() < 1e-6);
        assert!((db.apply(-0.5) - 0.0).abs() < 1e-6);
        assert!((db.apply(1.25) - 0.75).abs() < 1e-6);
        assert!((db.apply(-1.25) + 0.75).abs() < 1e-6);
    }

    #[test]
    fn slew_limiter_rejects_negative_parameters() {
        assert_eq!(SlewRateLimiter::new(-1.0, 0.1).unwrap_err(), SlewError::InvalidParameter);
        assert_eq!(SlewRateLimiter::new(10.0, -0.01).unwrap_err(), SlewError::InvalidParameter);
    }

    #[test]
    fn slew_limiter_passes_through_within_limit() {
        let mut limiter = SlewRateLimiter::new(10.0, 0.1).unwrap();
        assert!((limiter.update(1.0) - 1.0).abs() < 1e-6);
        assert!((limiter.update(1.5) - 1.5).abs() < 1e-6);
        assert!((limiter.update(1.2) - 1.2).abs() < 1e-6);
    }

    #[test]
    fn symmetric_deadband_zero_threshold_is_identity() {
        let db = SymmetricDeadband::new(0.0).unwrap();
        assert!((db.apply(0.42) - 0.42).abs() < 1e-6);
        assert!((db.apply(-0.42) + 0.42).abs() < 1e-6);
    }

    #[test]
    fn symmetric_deadband_rejects_nan_threshold() {
        assert_eq!(SymmetricDeadband::new(f32::NAN).unwrap_err(), SlewError::InvalidParameter);
    }
}
