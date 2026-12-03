use stm32_navcore::math::{Mat, MathError, Quaternion};

#[test]
fn mat_zeros_and_identity_have_expected_entries() {
    let z = Mat::<3, 3>::zeros();
    assert_eq!(z.0, [[0.0; 3]; 3]);
    let id = Mat::<3, 3>::identity();
    assert_eq!(id.0[0], [1.0, 0.0, 0.0]);
    assert_eq!(id.0[1], [0.0, 1.0, 0.0]);
    assert_eq!(id.0[2], [0.0, 0.0, 1.0]);
}

#[test]
fn quaternion_identity_and_normalize_preserve_unit_norm() {
    let q = Quaternion::new(2.0, 0.0, 0.0, 0.0)
        .normalize()
        .expect("non-zero quaternion should normalize");
    assert_eq!(q, Quaternion::new(1.0, 0.0, 0.0, 0.0));
    let zero = Quaternion::new(0.0, 0.0, 0.0, 0.0);
    assert_eq!(zero.normalize(), Err(MathError::InvalidNorm));
}

use stm32_navcore::math::pressure_hpa_to_altitude_m;

#[test]
fn pressure_hpa_to_altitude_m_rejects_nonpositive_inputs() {
    assert_eq!(
        pressure_hpa_to_altitude_m(0.0, 1013.25),
        Err(MathError::InvalidPressure)
    );
    assert_eq!(
        pressure_hpa_to_altitude_m(1013.25, -1.0),
        Err(MathError::InvalidPressure)
    );
}

use stm32_navcore::math::tilt_compensated_yaw;

#[test]
fn tilt_compensated_yaw_level_north_is_zero() {
    let yaw = tilt_compensated_yaw([1.0, 0.0, 0.0], [0.0; 3], Mat::<3, 3>::identity(), 0.0, 0.0)
        .expect("level north vector should succeed");
    assert!(yaw.abs() < 1e-6);
}
