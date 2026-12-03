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

#[test]
fn slew_rate_limiter_clamps_positive_and_negative_steps() {
    let mut limiter = SlewRateLimiter::new(20.0, 0.1).unwrap();
    assert!((limiter.update(0.0) - 0.0).abs() < 1e-6);
    assert!((limiter.update(10.0) - 2.0).abs() < 1e-6);
    assert!((limiter.update(10.0) - 4.0).abs() < 1e-6);
    assert!((limiter.update(-10.0) - 2.0).abs() < 1e-6);
    assert!((limiter.update(1.5) - 1.5).abs() < 1e-6);
}

#[test]
fn slew_rate_limiter_reset_reinitializes_state() {
    let mut limiter = SlewRateLimiter::new(5.0, 0.1).unwrap();
    assert!((limiter.update(10.0) - 10.0).abs() < 1e-6);
    assert!((limiter.update(20.0) - 10.5).abs() < 1e-6);
    limiter.reset();
    assert!((limiter.update(-15.0) + 15.0).abs() < 1e-6);
}

use stm32_navcore::filters::slew::SymmetricDeadband;

#[test]
fn symmetric_deadband_maps_inside_and_shifts_outside() {
    assert_eq!(
        SymmetricDeadband::new(-0.01).unwrap_err(),
        SlewError::InvalidParameter
    );
    let db = SymmetricDeadband::new(0.25).unwrap();
    assert!((db.threshold() - 0.25).abs() < 1e-6);
    assert!((db.apply(0.0) - 0.0).abs() < 1e-6);
    assert!((db.apply(0.25) - 0.0).abs() < 1e-6);
    assert!((db.apply(-0.25) - 0.0).abs() < 1e-6);
    assert!((db.apply(1.0) - 0.75).abs() < 1e-6);
    assert!((db.apply(-1.0) + 0.75).abs() < 1e-6);
}
