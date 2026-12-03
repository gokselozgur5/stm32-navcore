use stm32_navcore::filters::slew::{SlewError, SlewRateLimiter};

#[test]
fn slew_rate_limiter_rejects_invalid_params() {
    assert_eq!(
        SlewRateLimiter::new(0.0, 0.01).unwrap_err(),
        SlewError::InvalidParameter
    );
    assert_eq!(
        SlewRateLimiter::new(-5.0, 0.01).unwrap_err(),
        SlewError::InvalidParameter
    );
    assert_eq!(
        SlewRateLimiter::new(10.0, 0.0).unwrap_err(),
        SlewError::InvalidParameter
    );
    assert_eq!(
        SlewRateLimiter::new(f32::NAN, 0.01).unwrap_err(),
        SlewError::InvalidParameter
    );
    assert_eq!(
        SlewRateLimiter::new(10.0, f32::INFINITY).unwrap_err(),
        SlewError::InvalidParameter
    );
}

#[test]
fn slew_rate_limiter_first_sample_passes_unclamped() {
    let mut limiter = SlewRateLimiter::new(10.0, 0.1).unwrap();
    assert!((limiter.update(42.0) - 42.0).abs() < 1e-6);
}
