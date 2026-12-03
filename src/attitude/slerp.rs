//! Attitude interpolation delegating to canonical rotation slerp/nlerp.

pub use crate::math::rotation::slerp::{nlerp as attitude_nlerp, slerp as attitude_slerp};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quaternion;

    fn z_rot(angle: f32) -> Quaternion {
        let half = 0.5 * angle;
        Quaternion::new(libm::cosf(half), 0.0, 0.0, libm::sinf(half))
    }

    #[test]
    fn slerp_endpoints_and_clamping() {
        let a = Quaternion::new(1.0, 0.0, 0.0, 0.0);
        let b = z_rot(core::f32::consts::FRAC_PI_2);
        let r0 = attitude_slerp(&a, &b, 0.0).unwrap();
        let r_neg = attitude_slerp(&a, &b, -0.5).unwrap();
        let r1 = attitude_slerp(&a, &b, 1.0).unwrap();
        let r_over = attitude_slerp(&a, &b, 1.5).unwrap();
        assert!((r0.w - a.w).abs() < 1e-6 && (r0.z - a.z).abs() < 1e-6);
        assert!((r_neg.w - a.w).abs() < 1e-6);
        assert!((r1.w - b.w).abs() < 1e-6 && (r1.z - b.z).abs() < 1e-6);
        assert!((r_over.z - b.z).abs() < 1e-6);
    }

    #[test]
    fn slerp_midpoint_and_antipodal_shortest_path() {
        let a = Quaternion::new(1.0, 0.0, 0.0, 0.0);
        let b = z_rot(core::f32::consts::FRAC_PI_2);
        let mid = attitude_slerp(&a, &b, 0.5).unwrap();
        let expected = z_rot(core::f32::consts::FRAC_PI_4);
        assert!((mid.w - expected.w).abs() < 1e-5);
        assert!((mid.z - expected.z).abs() < 1e-5);

        let b_neg = Quaternion::new(-b.w, -b.x, -b.y, -b.z);
        let mid_anti = attitude_slerp(&a, &b_neg, 0.5).unwrap();
        assert!((mid_anti.w.abs() - expected.w.abs()).abs() < 1e-5);
    }

    #[test]
    fn nlerp_endpoints_and_midpoint() {
        let a = Quaternion::new(1.0, 0.0, 0.0, 0.0);
        let b = z_rot(core::f32::consts::FRAC_PI_2);
        let r0 = attitude_nlerp(&a, &b, 0.0).unwrap();
        let r1 = attitude_nlerp(&a, &b, 1.0).unwrap();
        let mid = attitude_nlerp(&a, &b, 0.5).unwrap();
        let expected = z_rot(core::f32::consts::FRAC_PI_4);
        assert!((r0.w - a.w).abs() < 1e-6);
        assert!((r1.z - b.z).abs() < 1e-6);
        assert!((mid.w - expected.w).abs() < 1e-5);
        assert!((mid.z - expected.z).abs() < 1e-5);
    }

    #[test]
    fn slerp_and_nlerp_reject_non_finite_t() {
        let a = Quaternion::new(1.0, 0.0, 0.0, 0.0);
        let b = Quaternion::new(1.0, 0.0, 0.0, 0.0);
        assert!(attitude_slerp(&a, &b, f32::NAN).is_err());
        assert!(attitude_slerp(&a, &b, f32::INFINITY).is_err());
        assert!(attitude_nlerp(&a, &b, f32::NAN).is_err());
        assert!(attitude_nlerp(&a, &b, f32::NEG_INFINITY).is_err());
    }
}
