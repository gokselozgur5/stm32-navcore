use stm32_navcore::math::{Mat, MathError, Quaternion};

#[test]
fn mat_zeros_and_identity_have_expected_entries() {
    let z = Mat::<3, 3>::zeros();
    assert_eq!(z.0, [[0.0; 3]; 3]);
    let id = Mat::<3, 3>::identity();
    assert_eq!(id.0[0], [1.0, 0.0, 0.0]);
    assert_eq!(id.0[1], [0.0, 1.0, 0.0]);
    assert_eq!(id.0[2], [0.0, 0.0, 1.0]);
}
