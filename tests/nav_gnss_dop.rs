use stm32_navcore::nav::gnss_dop::{compute_dop, DopError, SatelliteLos};

#[test]
fn compute_dop_rejects_fewer_than_four_satellites() {
    let sats = [
        SatelliteLos::from_az_el(0.0, 0.5),
        SatelliteLos::from_az_el(1.5, 0.5),
        SatelliteLos::from_az_el(3.0, 0.5),
    ];
    assert_eq!(compute_dop(&sats), Err(DopError::InsufficientSatellites));
}

use stm32_navcore::nav::gnss_dop::compute_dop_from_az_el;

#[test]
fn compute_dop_from_az_el_well_spread_is_finite_and_positive() {
    let sats = [
        (0.0, 0.3),
        (1.57, 0.4),
        (3.14, 0.35),
        (4.71, 0.45),
        (0.8, 1.3),
    ];
    let dop = compute_dop_from_az_el(&sats).expect("well-spread 5-sat constellation should solve");
    assert!(dop.gdop.is_finite() && dop.gdop > 0.0);
    assert!(dop.pdop.is_finite() && dop.pdop > 0.0);
    assert!(dop.hdop.is_finite() && dop.hdop > 0.0);
    assert!(dop.vdop.is_finite() && dop.vdop > 0.0);
}

#[test]
fn satellite_los_rejects_zero_and_nonfinite_vectors() {
    assert_eq!(SatelliteLos::new([0.0, 0.0, 0.0]), Err(DopError::ZeroLos));
    assert_eq!(SatelliteLos::new([f32::NAN, 0.0, 1.0]), Err(DopError::NonFinite));
}

use stm32_navcore::nav::gnss_dop::DopAccumulator;

#[test]
fn dop_accumulator_empty_and_reset_rejects_solve() {
    let mut acc = DopAccumulator::new();
    assert_eq!(acc.solve(), Err(DopError::InsufficientSatellites));
    acc.push(SatelliteLos::from_az_el(0.0, 0.5));
    acc.reset();
    assert_eq!(acc.solve(), Err(DopError::InsufficientSatellites));
}
