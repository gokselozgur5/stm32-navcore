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
