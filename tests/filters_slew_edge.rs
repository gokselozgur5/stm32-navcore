use stm32_navcore::filters::slew::{SlewError, SlewRateLimiter, SymmetricDeadband};

#[test]
fn slew_rate_limiter_rejects_invalid_rate_and_dt() {
    assert_eq!(SlewRateLimiter::new(-1.0, 0.0), Err(SlewError::InvalidRate));
    let mut lim = SlewRateLimiter::new(10.0, 0.0).unwrap();
    assert_eq!(lim.update(5.0, 0.0), Err(SlewError::InvalidDt));
    assert_eq!(lim.update(5.0, -0.1), Err(SlewError::InvalidDt));
}

#[test]
fn slew_rate_limiter_clamps_rising_and_falling_steps() {
    let mut lim = SlewRateLimiter::new(10.0, 0.0).unwrap();
    assert!((lim.update(50.0, 0.1).unwrap() - 1.0).abs() < 1e-6);
    assert!((lim.update(-50.0, 0.2).unwrap() - (-1.0)).abs() < 1e-6);
}

#[test]
fn slew_rate_limiter_reset_restores_output() {
    let mut lim = SlewRateLimiter::new(10.0, 0.0).unwrap();
    lim.update(50.0, 0.1).unwrap();
    lim.reset(42.0);
    assert!((lim.update(42.0, 0.1).unwrap() - 42.0).abs() < 1e-6);
}

#[test]
fn symmetric_deadband_zeros_inside_and_shifts_outside() {
    let db = SymmetricDeadband::new(1.5).unwrap();
    assert_eq!(db.apply(1.0).unwrap(), 0.0);
    assert!((db.apply(2.5).unwrap() - 1.0).abs() < 1e-6);
    assert!((db.apply(-2.5).unwrap() - (-1.0)).abs() < 1e-6);
}
