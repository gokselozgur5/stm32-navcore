//! Runge-Kutta 4th-order (RK4) numerical integrator for ODE propagation.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rk4Error {
    NonFinite,
    InvalidTimeStep,
    ZeroStepCount,
}

#[inline]
pub(crate) fn validate_step(t: f32, dt: f32) -> Result<(), Rk4Error> {
    if !t.is_finite() || !dt.is_finite() {
        return Err(Rk4Error::NonFinite);
    }
    if dt <= 0.0 {
        return Err(Rk4Error::InvalidTimeStep);
    }
    Ok(())
}

/// Single RK4 step for scalar ODE: dy/dt = f(t, y).
pub fn rk4_step_scalar<F>(t: f32, y: f32, dt: f32, mut f: F) -> Result<f32, Rk4Error>
where
    F: FnMut(f32, f32) -> f32,
{
    validate_step(t, dt)?;
    if !y.is_finite() {
        return Err(Rk4Error::NonFinite);
    }
    let half_dt = 0.5 * dt;
    let k1 = f(t, y);
    let k2 = f(t + half_dt, y + half_dt * k1);
    let k3 = f(t + half_dt, y + half_dt * k2);
    let k4 = f(t + dt, y + dt * k3);
    if !k1.is_finite() || !k2.is_finite() || !k3.is_finite() || !k4.is_finite() {
        return Err(Rk4Error::NonFinite);
    }
    let next = y + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    if !next.is_finite() {
        return Err(Rk4Error::NonFinite);
    }
    Ok(next)
}

#[inline]
pub(crate) fn accumulate_rk4<const N: usize>(
    y: &[f32; N],
    k1: &[f32; N],
    k2: &[f32; N],
    k3: &[f32; N],
    k4: &[f32; N],
    dt: f32,
) -> Result<[f32; N], Rk4Error> {
    let mut out = [0.0f32; N];
    for i in 0..N {
        let sum = k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i];
        if !sum.is_finite() {
            return Err(Rk4Error::NonFinite);
        }
        out[i] = y[i] + (dt / 6.0) * sum;
        if !out[i].is_finite() {
            return Err(Rk4Error::NonFinite);
        }
    }
    Ok(out)
}

/// Single RK4 step for N-dimensional state vector: dy/dt = f(t, y).
pub fn rk4_step<const N: usize, F>(
    t: f32,
    y: &[f32; N],
    dt: f32,
    mut f: F,
) -> Result<[f32; N], Rk4Error>
where
    F: FnMut(f32, &[f32; N], &mut [f32; N]),
{
    validate_step(t, dt)?;
    let mut k1 = [0.0f32; N];
    let mut k2 = [0.0f32; N];
    let mut k3 = [0.0f32; N];
    let mut k4 = [0.0f32; N];
    let mut tmp = [0.0f32; N];
    let hdt = 0.5 * dt;

    f(t, y, &mut k1);
    for i in 0..N {
        tmp[i] = y[i] + hdt * k1[i];
    }
    f(t + hdt, &tmp, &mut k2);
    for i in 0..N {
        tmp[i] = y[i] + hdt * k2[i];
    }
    f(t + hdt, &tmp, &mut k3);
    for i in 0..N {
        tmp[i] = y[i] + dt * k3[i];
    }
    f(t + dt, &tmp, &mut k4);

    accumulate_rk4(y, &k1, &k2, &k3, &k4, dt)
}

/// Multi-step RK4 numerical integration for scalar ODE over N steps.
pub fn rk4_integrate_scalar<F>(
    mut t: f32,
    mut y: f32,
    dt: f32,
    steps: usize,
    mut f: F,
) -> Result<f32, Rk4Error>
where
    F: FnMut(f32, f32) -> f32,
{
    if steps == 0 {
        return Err(Rk4Error::ZeroStepCount);
    }
    validate_step(t, dt)?;
    for _ in 0..steps {
        y = rk4_step_scalar(t, y, dt, &mut f)?;
        t += dt;
    }
    Ok(y)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rk4_scalar_rejects_invalid_inputs() {
        assert_eq!(rk4_step_scalar(f32::NAN, 1.0, 0.1, |_, y| y), Err(Rk4Error::NonFinite));
        assert_eq!(rk4_step_scalar(0.0, f32::INFINITY, 0.1, |_, y| y), Err(Rk4Error::NonFinite));
        assert_eq!(rk4_step_scalar(0.0, 1.0, 0.0, |_, y| y), Err(Rk4Error::InvalidTimeStep));
        assert_eq!(rk4_step_scalar(0.0, 1.0, -0.1, |_, y| y), Err(Rk4Error::InvalidTimeStep));
        assert_eq!(rk4_step_scalar(0.0, 1.0, 0.1, |_, _| f32::NAN), Err(Rk4Error::NonFinite));
    }

    #[test]
    fn rk4_scalar_integrates_exponential() {
        let y1 = rk4_step_scalar(0.0, 1.0, 0.1, |_, y| y).unwrap();
        let expected = 0.1_f32.exp();
        assert!((y1 - expected).abs() < 1e-6);
    }

    #[test]
    fn rk4_vector_and_multistep_work() {
        assert_eq!(rk4_integrate_scalar(0.0, 1.0, 0.1, 0, |_, y| y), Err(Rk4Error::ZeroStepCount));
        let y10 = rk4_integrate_scalar(0.0, 1.0, 0.1, 10, |_, y| y).unwrap();
        assert!((y10 - 1.0_f32.exp()).abs() < 1e-4);

        let next = rk4_step(0.0, &[1.0, 0.0], 0.01, |_, s, out| {
            out[0] = -s[1];
            out[1] = s[0];
        })
        .unwrap();
        assert!((next[0] - 0.01_f32.cos()).abs() < 1e-6);
        assert!((next[1] - 0.01_f32.sin()).abs() < 1e-6);
    }
}
