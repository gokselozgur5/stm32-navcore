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
