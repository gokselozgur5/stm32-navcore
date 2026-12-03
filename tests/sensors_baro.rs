use stm32_navcore::math::MathError;
use stm32_navcore::sensors::baro::{BaroMeasurement, ISA_SEA_LEVEL_HPA};

#[test]
fn baro_measurement_sea_level_is_zero() {
    let m = BaroMeasurement::from_pressure(ISA_SEA_LEVEL_HPA, ISA_SEA_LEVEL_HPA, 0.25)
        .expect("sea-level pressure should succeed");
    assert!(m.altitude_m.abs() < 1e-4);
    assert!((m.variance_m2 - 0.25).abs() < 1e-6);
}

#[test]
fn baro_measurement_rejects_nonpositive_pressure() {
    assert_eq!(
        BaroMeasurement::from_pressure(0.0, ISA_SEA_LEVEL_HPA, 0.25),
        Err(MathError::InvalidInput)
    );
    assert_eq!(
        BaroMeasurement::from_pressure(-10.0, ISA_SEA_LEVEL_HPA, 0.25),
        Err(MathError::InvalidInput)
    );
}
