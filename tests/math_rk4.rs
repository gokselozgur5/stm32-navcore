use stm32_navcore::math::rk4::{rk4_step, rk4_step_scalar, Rk4Error};

#[test]
fn rk4_step_scalar_integrates_constant_derivative() {
    let y1 = rk4_step_scalar(0.0, 2.0, 0.5, |_, _| 4.0).unwrap();
    assert!((y1 - 4.0).abs() < 1e-6);
}

#[test]
fn rk4_step_scalar_integrates_exponential_ode() {
    let mut y = 1.0f32;
    let dt = 0.01f32;
    for i in 0..100 {
        let t = i as f32 * dt;
        y = rk4_step_scalar(t, y, dt, |_, state| state).unwrap();
    }
    let expected = libm::expf(1.0);
    assert!((y - expected).abs() < 1e-5);
}
