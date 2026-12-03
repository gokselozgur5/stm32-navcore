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

#[test]
fn calibration_block_serialize_deserialize_roundtrip() {
    let mut block = CalibrationBlock::default_calibrated();
    block.mag_hard_iron = [0.1, -0.2, 0.3];
    block.gyro_bias_rps = [0.001, -0.002, 0.003];
    let mut buf = [0u8; CalibrationBlock::TOTAL_SIZE];
    let written = block.serialize(&mut buf).unwrap();
    assert_eq!(written, CalibrationBlock::TOTAL_SIZE);
    let decoded = CalibrationBlock::deserialize(&buf).unwrap();
    assert_eq!(decoded, block);
}

#[test]
fn calibration_block_rejects_small_buffer_on_serialize() {
    let block = CalibrationBlock::default_calibrated();
    let mut small = [0u8; CalibrationBlock::TOTAL_SIZE - 1];
    assert_eq!(
        block.serialize(&mut small).unwrap_err(),
        ProtocolError::BufferTooSmall
    );
}

#[test]
fn calibration_block_rejects_corrupted_crc() {
    let block = CalibrationBlock::default_calibrated();
    let mut buf = [0u8; CalibrationBlock::TOTAL_SIZE];
    block.serialize(&mut buf).unwrap();
    buf[CalibrationBlock::TOTAL_SIZE - 1] ^= 0xFF;
    assert_eq!(
        CalibrationBlock::deserialize(&buf).unwrap_err(),
        ProtocolError::CrcMismatch
    );
}
