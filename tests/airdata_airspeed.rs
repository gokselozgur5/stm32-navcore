use stm32_navcore::airdata::airspeed::{
    air_density, speed_of_sound, STANDARD_DENSITY_KG_M3, STANDARD_PRESSURE_PA,
    STANDARD_SPEED_OF_SOUND_MPS, STANDARD_TEMP_K,
};

#[test]
fn air_density_and_speed_of_sound_match_standard_sea_level() {
    let rho = air_density(STANDARD_PRESSURE_PA, STANDARD_TEMP_K).unwrap();
    assert!((rho - STANDARD_DENSITY_KG_M3).abs() < 1e-3);
    let a = speed_of_sound(STANDARD_TEMP_K).unwrap();
    assert!((a - STANDARD_SPEED_OF_SOUND_MPS).abs() < 0.1);
}

use stm32_navcore::airdata::airspeed::{calibrated_airspeed, incompressible_ias};

#[test]
fn ias_and_cas_are_zero_at_zero_differential_pressure() {
    assert_eq!(incompressible_ias(0.0).unwrap(), 0.0);
    assert_eq!(calibrated_airspeed(0.0).unwrap(), 0.0);
}

use stm32_navcore::airdata::airspeed::{density_altitude, pressure_altitude};

#[test]
fn pressure_and_density_altitude_at_sea_level_are_zero() {
    assert!(pressure_altitude(STANDARD_PRESSURE_PA).unwrap().abs() < 1e-2);
    assert!(density_altitude(STANDARD_PRESSURE_PA, STANDARD_TEMP_K).unwrap().abs() < 1e-2);
}

use stm32_navcore::airdata::airspeed::{equivalent_airspeed, true_airspeed};

#[test]
fn tas_and_eas_reject_invalid_inputs() {
    assert!(true_airspeed(-1.0, STANDARD_PRESSURE_PA, STANDARD_TEMP_K).is_err());
    assert!(equivalent_airspeed(20.0, 0.0).is_err());
}
