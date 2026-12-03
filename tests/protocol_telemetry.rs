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
