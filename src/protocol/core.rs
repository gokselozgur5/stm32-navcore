pub use crate::protocol::ProtocolError;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CanFrame20B {
    pub id: u32,
    pub dlc: u8,
    pub data: [u8; 8],
}

impl CanFrame20B {
    pub const MAX_EXT_ID: u32 = 0x1FFF_FFFF;
    pub const MAX_DLC: u8 = 8;

    pub fn new(id: u32, dlc: u8, data: [u8; 8]) -> Result<Self, crate::protocol::ProtocolError> {
        if id > Self::MAX_EXT_ID {
            return Err(crate::protocol::ProtocolError::InvalidCanId);
        }
        if dlc > Self::MAX_DLC {
            return Err(crate::protocol::ProtocolError::InvalidCanDlc);
        }
        Ok(Self { id, dlc, data })
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavTelemetry {
    pub timestamp_ms: u32,
    pub pos_ned_m: [f32; 3],
    pub vel_ned_mps: [f32; 3],
    pub euler_rad: [f32; 3],
    pub status: u8,
}

impl NavTelemetry {
    // ... I'll copy the NavTelemetry impl ...
}
// ... and the CRC/COBS functions ...

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn can_frame_valid_construction() {
        let frame = CanFrame20B::new(0x123, 8, [1, 2, 3, 4, 5, 6, 7, 8]).unwrap();
        assert_eq!(frame.id, 0x123);
        assert_eq!(frame.dlc, 8);
        assert_eq!(frame.data[0], 1);
    }

    #[test]
    fn can_frame_rejects_invalid_id() {
        let err = CanFrame20B::new(CanFrame20B::MAX_EXT_ID + 1, 8, [0; 8]).unwrap_err();
        assert_eq!(err, ProtocolError::InvalidCanId);
    }

    #[test]
    fn can_frame_rejects_invalid_dlc() {
        let err = CanFrame20B::new(0x100, CanFrame20B::MAX_DLC + 1, [0; 8]).unwrap_err();
        assert_eq!(err, ProtocolError::InvalidCanDlc);
    }

    #[test]
    fn nav_telemetry_construction_and_equality() {
        let t1 = NavTelemetry {
            timestamp_ms: 1000,
            pos_ned_m: [1.0, 2.0, -3.0],
            vel_ned_mps: [0.5, 0.0, -0.1],
            euler_rad: [0.01, -0.02, 1.5],
            status: 1,
        };
        let t2 = t1;
        assert_eq!(t1, t2);
        assert_eq!(t1.timestamp_ms, 1000);
    }
}
