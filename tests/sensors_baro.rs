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
        Err(MathError::InvalidPressure)
    );
    assert_eq!(
        BaroMeasurement::from_pressure(-10.0, ISA_SEA_LEVEL_HPA, 0.25),
        Err(MathError::InvalidPressure)
    );
}

use stm32_navcore::sensors::baro::{compensated_altitude_m, BaroError};

#[test]
fn compensated_altitude_rejects_invalid_temperature() {
    assert_eq!(
        compensated_altitude_m(900.0, ISA_SEA_LEVEL_HPA, -273.15),
        Err(BaroError::Temperature)
    );
    assert_eq!(
        compensated_altitude_m(900.0, ISA_SEA_LEVEL_HPA, f32::NAN),
        Err(BaroError::Temperature)
    );
}

#[test]
fn compensated_altitude_isa_temp_matches_uncompensated() {
    let alt = compensated_altitude_m(1013.25, ISA_SEA_LEVEL_HPA, 15.0)
        .expect("ISA sea-level should succeed");
    assert!(alt.abs() < 1e-4);
}

use stm32_navcore::sensors::baro::BaroFilter;

#[test]
fn baro_filter_initializes_and_smooths_within_gate() {
    let mut filter = BaroFilter::new(0.5, 5.0, 2);
    assert_eq!(filter.update(f32::NAN), None);
    assert_eq!(filter.update(100.0), Some(100.0));
    let next = filter.update(102.0).expect("within gate should update");
    assert!((next - 101.0).abs() < 1e-5);
}

#[test]
fn baro_filter_rejects_spike_and_accepts_sustained_jump() {
    let mut filter = BaroFilter::new(0.5, 5.0, 2);
    assert_eq!(filter.update(100.0), Some(100.0));
    assert_eq!(filter.update(120.0), None);
    assert_eq!(filter.update(120.0), None);
    assert_eq!(filter.update(120.0), Some(120.0));
}
