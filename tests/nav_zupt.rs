use stm32_navcore::nav::zupt::{StancePhase, ZuptConfig, ZuptDetector, ZuptError};

#[test]
fn zupt_config_rejects_invalid_thresholds() {
    let mut cfg = ZuptConfig::default();
    cfg.accel_var_thresh = 0.0;
    assert_eq!(cfg.validate().unwrap_err(), ZuptError::InvalidThreshold);

    let mut cfg = ZuptConfig::default();
    cfg.gyro_norm_thresh = f32::NAN;
    assert_eq!(cfg.validate().unwrap_err(), ZuptError::NonFinite);

    let mut cfg = ZuptConfig::default();
    cfg.min_stance_samples = 0;
    assert_eq!(cfg.validate().unwrap_err(), ZuptError::InvalidThreshold);
}

#[test]
fn zupt_detector_rejects_small_window() {
    let cfg = ZuptConfig::default();
    assert_eq!(
        ZuptDetector::<1>::new(cfg).unwrap_err(),
        ZuptError::InvalidWindowSize
    );
}
