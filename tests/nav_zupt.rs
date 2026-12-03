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

#[test]
fn zupt_detector_transitions_from_candidate_to_confirmed() {
    let mut cfg = ZuptConfig::default();
    cfg.min_stance_samples = 3;
    let mut det = ZuptDetector::<4>::new(cfg).unwrap();

    for _ in 0..3 {
        let _ = det.update([0.0, 0.0, 9.80665], [0.0, 0.0, 0.0]).unwrap();
    }
    let is_stance = det.update([0.0, 0.0, 9.80665], [0.0, 0.0, 0.0]).unwrap();
    assert!(!is_stance);
    assert_eq!(det.metrics().phase, StancePhase::StanceCandidate);

    let _ = det.update([0.0, 0.0, 9.80665], [0.0, 0.0, 0.0]).unwrap();
    let is_stance = det.update([0.0, 0.0, 9.80665], [0.0, 0.0, 0.0]).unwrap();
    assert!(is_stance);
    assert_eq!(det.metrics().phase, StancePhase::StanceConfirmed);
}

#[test]
fn zupt_detector_detects_motion_on_high_gyro() {
    let mut cfg = ZuptConfig::default();
    cfg.min_stance_samples = 2;
    let mut det = ZuptDetector::<4>::new(cfg).unwrap();
    let _ = det.update([0.0, 0.0, 9.80665], [0.0, 0.0, 0.0]).unwrap();
    let _ = det.update([0.0, 0.0, 9.80665], [0.0, 0.0, 0.0]).unwrap();
    let is_stance = det.update([0.0, 0.0, 9.80665], [0.5, 0.0, 0.0]).unwrap();
    assert!(!is_stance);
    assert_eq!(det.metrics().phase, StancePhase::Moving);
}

#[test]
fn zupt_detector_reset_clears_stance_state() {
    let mut cfg = ZuptConfig::default();
    cfg.min_stance_samples = 2;
    let mut det = ZuptDetector::<4>::new(cfg).unwrap();
    for _ in 0..5 {
        let _ = det.update([0.0, 0.0, 9.80665], [0.0, 0.0, 0.0]).unwrap();
    }
    assert_eq!(det.metrics().phase, StancePhase::StanceConfirmed);
    det.reset();
    assert_eq!(det.metrics().phase, StancePhase::Moving);
}

#[test]
fn zupt_detector_rejects_non_finite_samples() {
    let mut det = ZuptDetector::<4>::new(ZuptConfig::default()).unwrap();
    assert_eq!(
        det.update([f32::NAN, 0.0, 9.8], [0.0, 0.0, 0.0]).unwrap_err(),
        ZuptError::NonFinite
    );
    assert_eq!(
        det.update([0.0, 0.0, 9.8], [0.0, f32::INFINITY, 0.0]).unwrap_err(),
        ZuptError::NonFinite
    );
}
