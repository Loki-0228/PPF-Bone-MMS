//! ABI-HOST OWNED: MMS 6DOF spring joint C layout mirror.
//!
//! The C header structs and their Rust `#[repr(C)]` twins live in
//! `ppf-cts-joints`; this module only re-exports them for the bridge crate.
//! ppf-bone owns the `ppf_mms_set_joints_v1` step-body wiring and validation
//! at the bridge boundary; this file deliberately does not implement it.

pub use ppf_cts_joints::abi::{
    PpfMmsAxisSpringV1, PpfMmsJointSpring6DofV1,
    AXIS_SIZE, BODY_KIND_DYNAMIC, BODY_KIND_STATIC_ROOT, BODY_KIND_WORLD,
    COORDINATE_MODEL_BULLET_EULER_XYZ, FLAG_COLLIDE_CONNECTED, FLAG_ENABLED,
    FLAG_USE_LINEAR_FRAME_A, JOINT_SIZE, JOINT_VERSION,
};

/// Validate an incoming C joint array with the shared authority. The bridge
/// step-body wiring calls this before storing the joints; it returns a stable
/// error string for `ppf_mms_last_error`/`ppf_mms_error_copy`.
pub fn validate_joints(joints: &[PpfMmsJointSpring6DofV1]) -> Result<(), String> {
    if joints.len() > 65_536 {
        return Err("JOINT_SPRING6DOF_INVALID: at most 65536 joints".into());
    }
    for (index, joint) in joints.iter().enumerate() {
        ppf_cts_joints::abi::resolve(joint, 1.0)
            .map_err(|error| format!("JOINT_SPRING6DOF_INVALID: joints[{index}]: {error}"))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_matches_the_c_header() {
        assert_eq!(core::mem::size_of::<PpfMmsAxisSpringV1>() as u32, AXIS_SIZE);
        assert_eq!(core::mem::size_of::<PpfMmsJointSpring6DofV1>() as u32, JOINT_SIZE);
        assert_eq!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, frame_a), 32);
        assert_eq!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, linear), 160);
        assert_eq!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, angular), 256);
        assert_eq!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, limit_weight_linear), 352);
    }
}
