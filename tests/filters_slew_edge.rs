use stm32_navcore::filters::slew::{SlewError, SlewRateLimiter, SymmetricDeadband};

#[test]
fn slew_rate_limiter_rejects_invalid_rate_and_dt() {
    assert_eq!(SlewRateLimiter::new(-1.0, 0.0), Err(SlewError::InvalidRate));
    let mut lim = SlewRateLimiter::new(10.0, 0.0).unwrap();
    assert_eq!(lim.update(5.0, 0.0), Err(SlewError::InvalidDt));
    assert_eq!(lim.update(5.0, -0.1), Err(SlewError::InvalidDt));
}
