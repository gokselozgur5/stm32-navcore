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
