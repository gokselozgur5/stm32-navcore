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

#[test]
fn rk4_step_scalar_rejects_invalid_inputs() {
    assert_eq!(
        rk4_step_scalar(0.0, 1.0, 0.0, |_, y| y).unwrap_err(),
        Rk4Error::InvalidTimeStep
    );
    assert_eq!(
        rk4_step_scalar(f32::NAN, 1.0, 0.1, |_, y| y).unwrap_err(),
        Rk4Error::NonFinite
    );
    assert_eq!(
        rk4_step_scalar(0.0, f32::INFINITY, 0.1, |_, y| y).unwrap_err(),
        Rk4Error::NonFinite
    );
}

#[test]
fn rk4_step_integrates_vector_harmonic_oscillator() {
    let mut y = [1.0f32, 0.0f32];
    let dt = 0.01f32;
    for i in 0..100 {
        let t = i as f32 * dt;
        y = rk4_step(t, &y, dt, |_, state, dy| {
            dy[0] = state[1];
            dy[1] = -state[0];
        })
        .unwrap();
    }
    assert!((y[0] - libm::cosf(1.0)).abs() < 1e-5);
    assert!((y[1] + libm::sinf(1.0)).abs() < 1e-5);
}

#[test]
fn rk4_step_rejects_zero_or_negative_dt() {
    let y = [0.0f32; 2];
    assert_eq!(
        rk4_step(0.0, &y, -0.01, |_, _, _| {}).unwrap_err(),
        Rk4Error::InvalidTimeStep
    );
}
