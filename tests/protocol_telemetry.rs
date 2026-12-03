use stm32_navcore::protocol::{CanFrame20B, ProtocolError};

#[test]
fn can_frame_accepts_valid_ext_id_and_dlc() {
    let frame = CanFrame20B::new(CanFrame20B::MAX_EXT_ID, CanFrame20B::MAX_DLC, [1; 8])
        .expect("max valid ID and DLC should succeed");
    assert_eq!(frame.id, CanFrame20B::MAX_EXT_ID);
    assert_eq!(frame.dlc, 8);
}

#[test]
fn can_frame_rejects_out_of_range_id_and_dlc() {
    assert_eq!(
        CanFrame20B::new(CanFrame20B::MAX_EXT_ID + 1, 8, [0; 8]),
        Err(ProtocolError::InvalidCanId)
    );
    assert_eq!(
        CanFrame20B::new(0x100, 9, [0; 8]),
        Err(ProtocolError::InvalidCanDlc)
    );
}

use stm32_navcore::protocol::NavTelemetry;

#[test]
fn nav_telemetry_validate_finite_rejects_nan_and_inf() {
    let mut pkt = NavTelemetry {
        timestamp_ms: 100,
        pos_ned_m: [1.0, 2.0, 3.0],
        vel_ned_mps: [0.1, 0.2, 0.3],
        euler_rad: [0.0, 0.0, 1.5],
        status: 1,
    };
    assert!(pkt.validate_finite().is_ok());
    pkt.pos_ned_m[1] = f32::NAN;
    assert_eq!(pkt.validate_finite(), Err(ProtocolError::NonFiniteFloat));
    pkt.pos_ned_m[1] = 2.0;
    pkt.euler_rad[2] = f32::INFINITY;
    assert_eq!(pkt.validate_finite(), Err(ProtocolError::NonFiniteFloat));
}

#[test]
fn nav_telemetry_serialize_raw_encodes_timestamp_and_status() {
    let pkt = NavTelemetry {
        timestamp_ms: 0x0102_0304,
        pos_ned_m: [0.0; 3],
        vel_ned_mps: [0.0; 3],
        euler_rad: [0.0; 3],
        status: 0xAB,
    };
    let mut raw = [0u8; NavTelemetry::RAW_SIZE];
    pkt.serialize_raw(&mut raw).expect("valid telemetry should serialize");
    assert_eq!(&raw[0..4], &[0x01, 0x02, 0x03, 0x04]);
    assert_eq!(raw[40], 0xAB);
}

#[test]
fn nav_telemetry_serialize_raw_rejects_nonfinite_float() {
    let pkt = NavTelemetry {
        timestamp_ms: 42,
        pos_ned_m: [0.0, f32::NEG_INFINITY, 0.0],
        vel_ned_mps: [0.0; 3],
        euler_rad: [0.0; 3],
        status: 0,
    };
    let mut raw = [0u8; NavTelemetry::RAW_SIZE];
    assert_eq!(pkt.serialize_raw(&mut raw), Err(ProtocolError::NonFiniteFloat));
}
