use stm32_navcore::nav::vel_damping::{
    calculate_innovation, damp_velocity_step, fuse_velocity_step, VelDampingConfig, VelDampingError,
};

#[test]
fn vel_damping_config_validation() {
    let mut cfg = VelDampingConfig::default();
    assert!(cfg.validate().is_ok());

    cfg.tau_s = 0.0;
    assert_eq!(cfg.validate().unwrap_err(), VelDampingError::InvalidTimeConstant);

    cfg = VelDampingConfig::default();
    cfg.gps_gain = 1.5;
    assert_eq!(cfg.validate().unwrap_err(), VelDampingError::InvalidGain);

    cfg = VelDampingConfig::default();
    cfg.max_innovation_mps = -1.0;
    assert_eq!(
        cfg.validate().unwrap_err(),
        VelDampingError::InvalidGateThreshold
    );
}

#[test]
fn damp_velocity_step_decays_and_validates() {
    let damped = damp_velocity_step([10.0, -4.0, 2.0], 10.0, 10.0).unwrap();
    let expected_factor = libm::expf(-1.0);
    assert!((damped[0] - 10.0 * expected_factor).abs() < 1e-5);
    assert!((damped[1] + 4.0 * expected_factor).abs() < 1e-5);
    assert_eq!(
        damp_velocity_step([1.0, 0.0, 0.0], 10.0, 0.0).unwrap_err(),
        VelDampingError::InvalidSampleInterval
    );
    assert_eq!(
        damp_velocity_step([f32::NAN, 0.0, 0.0], 10.0, 0.1).unwrap_err(),
        VelDampingError::NonFinite
    );
}

#[test]
fn calculate_innovation_computes_vector_and_norm() {
    let (innov, norm) = calculate_innovation([1.0, 2.0, -1.0], [4.0, 6.0, -1.0]).unwrap();
    assert!((innov[0] - 3.0).abs() < 1e-6);
    assert!((innov[1] - 4.0).abs() < 1e-6);
    assert!((innov[2] - 0.0).abs() < 1e-6);
    assert!((norm - 5.0).abs() < 1e-6);
}

#[test]
fn fuse_velocity_step_blends_and_gates_outliers() {
    let fused = fuse_velocity_step([1.0, 0.0, 0.0], [3.0, 0.0, 0.0], 0.5, 5.0).unwrap();
    assert!((fused[0] - 2.0).abs() < 1e-6);
    assert_eq!(
        fuse_velocity_step([0.0, 0.0, 0.0], [10.0, 0.0, 0.0], 0.5, 5.0).unwrap_err(),
        VelDampingError::InnovationGateExceeded
    );
}
