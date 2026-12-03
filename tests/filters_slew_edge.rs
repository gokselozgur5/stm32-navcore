use stm32_navcore::filters::slew::{SlewRateLimiter, SymmetricDeadband};

#[test]
fn slew_rate_limiter_rejects_invalid_rate() {
    assert!(SlewRateLimiter::new(-1.0, 0.0).is_err());
    assert!(SymmetricDeadband::new(-0.5).is_err());
}

#[test]
fn slew_rate_limiter_clamps_rising_and_falling_steps() {
    let mut lim = SlewRateLimiter::new(1.0, 1.0).unwrap();
    assert!((lim.update(0.0) - 0.0).abs() < 1e-6);
    assert!((lim.update(50.0) - 1.0).abs() < 1e-6);
    assert!((lim.update(-50.0) - 0.0).abs() < 1e-6);
}

#[test]
fn slew_rate_limiter_reset_clears_state() {
    let mut lim = SlewRateLimiter::new(1.0, 1.0).unwrap();
    lim.update(50.0);
    lim.reset();
    assert!((lim.update(42.0) - 42.0).abs() < 1e-6);
}

#[test]
fn symmetric_deadband_zeros_inside_and_shifts_outside() {
    let db = SymmetricDeadband::new(1.5).unwrap();
    assert_eq!(db.apply(1.0), 0.0);
    assert!((db.apply(2.5) - 1.0).abs() < 1e-6);
    assert!((db.apply(-2.5) - (-1.0)).abs() < 1e-6);
}
