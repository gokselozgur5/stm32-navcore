//! Second-order notch filter for motor harmonic rejection (NC-019).

use crate::filters::{BiquadCoefficients, BiquadFilter, LowPassError};

/// Second-order notch filter built upon a DF2T biquad section.
#[derive(Clone, Copy, Debug)]
pub struct NotchFilter {
    biquad: BiquadFilter,
}

impl NotchFilter {
    /// Constructs a second-order notch filter.
    pub fn new(center_hz: f32, dt_s: f32, q: f32) -> Result<Self, LowPassError> {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(LowPassError::InvalidSampleInterval);
        }
        if !q.is_finite() || q <= 0.0 {
            return Err(LowPassError::InvalidQ);
        }
        if !center_hz.is_finite() || center_hz <= 0.0 || center_hz >= 0.5 / dt_s {
            return Err(LowPassError::InvalidCutoffFrequency);
        }
        let w0 = 2.0 * core::f32::consts::PI * center_hz * dt_s;
        let cos_w0 = libm::cosf(w0);
        let alpha = libm::sinf(w0) / (2.0 * q);
        let a0 = 1.0 + alpha;
        let b0 = 1.0 / a0;
        let b1 = (-2.0 * cos_w0) / a0;
        let a2 = (1.0 - alpha) / a0;
        let coeffs = BiquadCoefficients {
            b0,
            b1,
            b2: b0,
            a1: b1,
            a2,
        };
        Ok(Self {
            biquad: BiquadFilter::new(coeffs),
        })
    }

    /// Feeds one sample and returns the filtered output.
    pub fn update(&mut self, sample: f32) -> f32 {
        self.biquad.update(sample)
    }

    /// Resets internal filter states to zero.
    pub fn reset(&mut self) {
        self.biquad.reset();
    }

    /// Returns reference to the underlying biquad filter section.
    pub const fn biquad(&self) -> &BiquadFilter {
        &self.biquad
    }

    /// Returns reference to the filter biquad coefficients.
    pub fn coefficients(&self) -> &BiquadCoefficients {
        self.biquad.coefficients()
    }

    /// Dynamically retunes center frequency and Q factor in-place.
    pub fn set_frequency(&mut self, center_hz: f32, dt_s: f32, q: f32) -> Result<(), LowPassError> {
        let updated = Self::new(center_hz, dt_s, q)?;
        self.biquad.set_coefficients(*updated.biquad.coefficients());
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn notch_rejects_invalid_params_and_passes_dc() {
        assert_eq!(NotchFilter::new(50.0, 0.0, 2.0).unwrap_err(), LowPassError::InvalidSampleInterval);
        assert_eq!(NotchFilter::new(50.0, 0.01, 0.0).unwrap_err(), LowPassError::InvalidQ);
        assert_eq!(NotchFilter::new(50.0, 0.01, 2.0).unwrap_err(), LowPassError::InvalidCutoffFrequency);

        let mut notch = NotchFilter::new(20.0, 0.01, 4.0).unwrap();
        let mut out = 0.0;
        for _ in 0..200 {
            out = notch.update(1.0);
        }
        assert!((out - 1.0).abs() < 1e-3);
        notch.reset();
        assert!(notch.set_frequency(25.0, 0.01, 5.0).is_ok());
    }
}
