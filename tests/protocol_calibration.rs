use stm32_navcore::protocol::calibration::CalibrationBlock;
use stm32_navcore::protocol::ProtocolError;

#[test]
fn calibration_block_default_is_finite_and_valid() {
    let block = CalibrationBlock::default_calibrated();
    assert_eq!(block.version, CalibrationBlock::MAGIC_VERSION);
    assert!(block.validate_finite().is_ok());
}

#[test]
fn calibration_block_rejects_non_finite_fields() {
    let mut block = CalibrationBlock::default_calibrated();
    block.gyro_bias_rps[1] = f32::NAN;
    assert_eq!(
        block.validate_finite().unwrap_err(),
        ProtocolError::NonFiniteFloat
    );
}
