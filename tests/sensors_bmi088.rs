use stm32_navcore::sensors::bmi088::{
    AccelRange, AccelRegister, Bmi088Error, GyroRegister, BMI088_ACCEL_CHIP_ID,
    BMI088_GYRO_CHIP_ID,
};

#[test]
fn bmi088_chip_ids_match_datasheet() {
    assert_eq!(BMI088_ACCEL_CHIP_ID, 0x1E);
    assert_eq!(BMI088_GYRO_CHIP_ID, 0x0F);
}

#[test]
fn bmi088_accel_range_max_g_values() {
    assert!((AccelRange::Range3g.max_g() - 3.0).abs() < 1e-6);
    assert!((AccelRange::Range6g.max_g() - 6.0).abs() < 1e-6);
    assert!((AccelRange::Range12g.max_g() - 12.0).abs() < 1e-6);
    assert!((AccelRange::Range24g.max_g() - 24.0).abs() < 1e-6);
}

#[test]
fn bmi088_accel_register_addresses_match_spec() {
    assert_eq!(AccelRegister::ChipId as u8, 0x00);
    assert_eq!(AccelRegister::XRateL as u8, 0x12);
    assert_eq!(AccelRegister::AccelRange as u8, 0x41);
    assert_eq!(AccelRegister::Softreset as u8, 0x7E);
}

#[test]
fn bmi088_gyro_register_addresses_match_spec() {
    assert_eq!(GyroRegister::ChipId as u8, 0x00);
    assert_eq!(GyroRegister::RateXlsb as u8, 0x02);
    assert_eq!(GyroRegister::Range as u8, 0x0F);
    assert_eq!(GyroRegister::Softreset as u8, 0x14);
}

#[test]
fn bmi088_error_variants_are_distinct() {
    let e1 = Bmi088Error::InvalidChipId {
        expected: BMI088_ACCEL_CHIP_ID,
        actual: 0x00,
    };
    assert_ne!(e1, Bmi088Error::CommunicationError);
    assert_ne!(Bmi088Error::SelfTestFailed, Bmi088Error::DataNotReady);
}
