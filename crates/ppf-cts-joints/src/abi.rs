//! C ABI mirror of the MMS 6DOF spring joint payload.
//!
//! `ppf-mms-bridge` depends on this crate so the C header, the Rust mirror and
//! the solver record are all validated from one place. Header bytes are fixed
//! by the static assertions below; the C side repeats the same assertions in
//! `crates/ppf-mms-bridge/include/ppf_mms_bridge.h`.

use crate::record;
use crate::validate::{self, AxisSpec};

pub const JOINT_VERSION: u32 = 1;
pub const JOINT_SIZE: u32 = 368;
pub const AXIS_SIZE: u32 = 32;

pub const FLAG_ENABLED: u32 = 1 << 0;
pub const FLAG_COLLIDE_CONNECTED: u32 = 1 << 1;
pub const FLAG_USE_LINEAR_FRAME_A: u32 = 1 << 2;

pub const BODY_KIND_DYNAMIC: u32 = 0;
pub const BODY_KIND_STATIC_ROOT: u32 = 1;
pub const BODY_KIND_WORLD: u32 = 2;

pub const COORDINATE_MODEL_BULLET_EULER_XYZ: u32 = 1;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PpfMmsAxisSpringV1 {
    pub mode: u32,
    pub lower: f32,
    pub upper: f32,
    pub spring_enabled: u32,
    pub stiffness: f32,
    pub damping: f32,
    pub equilibrium: f32,
    pub reserved: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PpfMmsJointSpring6DofV1 {
    pub header_size: u32,
    pub version: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub body_a_kind: u32,
    pub body_b_kind: u32,
    pub flags: u32,
    pub coordinate_model: u32,
    pub frame_a: [f32; 16],
    pub frame_b: [f32; 16],
    pub linear: [PpfMmsAxisSpringV1; 3],
    pub angular: [PpfMmsAxisSpringV1; 3],
    pub limit_weight_linear: f32,
    pub limit_weight_angular: f32,
    pub reserved: [u32; 2],
}

const _: () = assert!(core::mem::size_of::<PpfMmsAxisSpringV1>() == 32);
const _: () = assert!(core::mem::offset_of!(PpfMmsAxisSpringV1, lower) == 4);
const _: () = assert!(core::mem::offset_of!(PpfMmsAxisSpringV1, spring_enabled) == 12);
const _: () = assert!(core::mem::offset_of!(PpfMmsAxisSpringV1, stiffness) == 16);
const _: () = assert!(core::mem::offset_of!(PpfMmsAxisSpringV1, equilibrium) == 24);
const _: () = assert!(core::mem::size_of::<PpfMmsJointSpring6DofV1>() == 368);
const _: () = assert!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, body_a) == 8);
const _: () = assert!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, flags) == 24);
const _: () = assert!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, frame_a) == 32);
const _: () = assert!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, frame_b) == 96);
const _: () = assert!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, linear) == 160);
const _: () = assert!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, angular) == 256);
const _: () = assert!(core::mem::offset_of!(PpfMmsJointSpring6DofV1, limit_weight_linear) == 352);

/// ABI joint resolved into the solver record plus the endpoint anchors.
#[derive(Debug, Clone)]
pub struct ResolvedSpring6Dof {
    pub body_a: u32,
    pub body_b: u32,
    pub body_a_kind: u32,
    pub body_b_kind: u32,
    pub enabled: bool,
    pub collide_connected: bool,
    pub anchors: [[f32; 3]; 2],
    pub record: record::MmsSpringJointGpu,
}

fn axis_spec(axis: &PpfMmsAxisSpringV1, angular: bool, path: &str)
    -> Result<AxisSpec, crate::JointSpecError>
{
    if axis.reserved != 0 {
        return Err(validate::bad(format!("{path}.reserved"), "reserved must be zero"));
    }
    if axis.spring_enabled > 1 {
        return Err(validate::bad(format!("{path}.spring_enabled"), "must be 0 or 1"));
    }
    for (name, value) in [
        ("lower", axis.lower), ("upper", axis.upper), ("stiffness", axis.stiffness),
        ("damping", axis.damping), ("equilibrium", axis.equilibrium),
    ] {
        if !value.is_finite() {
            return Err(validate::bad(format!("{path}.{name}"), "nonfinite value"));
        }
    }
    Ok(AxisSpec {
        mode: axis.mode,
        lower: axis.lower as f64,
        upper: axis.upper as f64,
        spring_enabled: axis.spring_enabled == 1,
        stiffness: axis.stiffness as f64,
        damping: axis.damping as f64,
        equilibrium: axis.equilibrium as f64,
    })
}

/// Validate one ABI joint and resolve it into a record. `scale` is the scene
/// world scale; linear lengths and equilibrium multiply by it.
///
/// This preserves the historical contract: a joint without
/// `FLAG_COLLIDE_CONNECTED` is refused because the record alone cannot carry
/// the pair filter.
pub fn resolve(joint: &PpfMmsJointSpring6DofV1, scale: f64) -> Result<ResolvedSpring6Dof, crate::JointSpecError> {
    resolve_with_disabled_pairs(joint, scale, &[])
}

/// Resolve a joint whose endpoints are explicitly excluded by an owner-pair
/// filter. `disabled_pairs` are runtime body-index pairs in either order. A
/// missing `FLAG_COLLIDE_CONNECTED` is accepted only when this exact endpoint
/// pair is present; otherwise the historical
/// `JOINT_SPRING6DOF_COLLISION_UNSUPPORTED` refusal remains. The returned
/// record still has `collide_connected == false`, so the caller must install
/// the corresponding pair filter (connected_collision_native::Prepared) before
/// stepping.
pub fn resolve_with_disabled_pairs(
    joint: &PpfMmsJointSpring6DofV1,
    scale: f64,
    disabled_pairs: &[(u32, u32)],
) -> Result<ResolvedSpring6Dof, crate::JointSpecError> {
    let disabled_explicit = disabled_pairs.iter().any(|&(a, b)| {
        (a == joint.body_a && b == joint.body_b) || (a == joint.body_b && b == joint.body_a)
    });
    if joint.flags & FLAG_COLLIDE_CONNECTED == 0 && !disabled_explicit {
        return Err(crate::JointSpecError::new(
            validate::COLLISION, "flags",
            "linked-collision filtering has no explicit owner-pair entry; keep collisions on or install the pair sidecar",
        ));
    }
    if joint.header_size != JOINT_SIZE {
        return Err(validate::bad("header_size", "unexpected joint record size"));
    }
    if joint.version != JOINT_VERSION {
        return Err(validate::unsupported("version", "unexpected joint record version"));
    }
    if joint.body_a_kind > BODY_KIND_WORLD || joint.body_b_kind > BODY_KIND_WORLD {
        return Err(validate::bad("body_kind", "unknown body kind"));
    }
    if joint.body_a_kind == BODY_KIND_WORLD || joint.body_b_kind == BODY_KIND_WORLD {
        return Err(validate::unsupported("body_kind", "WORLD endpoints are not supported by the first spring6dof patch"));
    }
    if joint.body_a == joint.body_b && joint.body_a_kind == joint.body_b_kind {
        return Err(validate::bad("body_a/body_b", "distinct endpoints required"));
    }
    if joint.flags & FLAG_USE_LINEAR_FRAME_A == 0 {
        return Err(validate::unsupported("flags", "use_linear_reference_frame_a must be set"));
    }
    if joint.coordinate_model != COORDINATE_MODEL_BULLET_EULER_XYZ {
        return Err(validate::unsupported("coordinate_model", "unsupported coordinate model"));
    }
    if joint.reserved != [0, 0] {
        return Err(validate::bad("reserved", "reserved must be zero"));
    }
    let enabled = joint.flags & FLAG_ENABLED != 0;
    let quat_a = validate::quat_from_transform(&joint.frame_a, "frame_a")?;
    let quat_b = validate::quat_from_transform(&joint.frame_b, "frame_b")?;
    let anchor_a = validate::scale_anchor(validate::translation_of(&joint.frame_a), scale)?;
    let anchor_b = validate::scale_anchor(validate::translation_of(&joint.frame_b), scale)?;
    let mut specs = [AxisSpec::default(); 6];
    for (index, axis) in joint.linear.iter().enumerate() {
        specs[index] = axis_spec(axis, false, &format!("linear.{}", ["x","y","z"][index]))?;
    }
    for (index, axis) in joint.angular.iter().enumerate() {
        specs[index + 3] = axis_spec(axis, true, &format!("angular.{}", ["x","y","z"][index]))?;
    }
    let limit_weight = validate::effective_limit_weight(
        joint.limit_weight_linear as f64, joint.limit_weight_angular as f64,
    )?;
    let axes = validate::build_axes(&specs, limit_weight, scale)?;
    let record = validate::record_from_parts(enabled, axes, limit_weight, quat_a, quat_b);
    Ok(ResolvedSpring6Dof {
        body_a: joint.body_a,
        body_b: joint.body_b,
        body_a_kind: joint.body_a_kind,
        body_b_kind: joint.body_b_kind,
        enabled,
        collide_connected: joint.flags & FLAG_COLLIDE_CONNECTED != 0,
        anchors: [anchor_a, anchor_b],
        record,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn identity_translation(translation: [f32; 3]) -> [f32; 16] {
        let mut m = [0.0; 16];
        m[0] = 1.0; m[5] = 1.0; m[10] = 1.0; m[15] = 1.0;
        m[12] = translation[0]; m[13] = translation[1]; m[14] = translation[2];
        m
    }
    fn axis(mode: u32, lower: f32, upper: f32, spring: bool, stiffness: f32, damping: f32, equilibrium: f32) -> PpfMmsAxisSpringV1 {
        PpfMmsAxisSpringV1 { mode, lower, upper, spring_enabled: u32::from(spring), stiffness, damping, equilibrium, reserved: 0 }
    }
    fn joint() -> PpfMmsJointSpring6DofV1 {
        PpfMmsJointSpring6DofV1 {
            header_size: JOINT_SIZE, version: JOINT_VERSION, body_a: 0, body_b: 1,
            body_a_kind: BODY_KIND_DYNAMIC, body_b_kind: BODY_KIND_DYNAMIC,
            flags: FLAG_ENABLED | FLAG_COLLIDE_CONNECTED | FLAG_USE_LINEAR_FRAME_A,
            coordinate_model: COORDINATE_MODEL_BULLET_EULER_XYZ,
            frame_a: identity_translation([0.0, 0.2, 0.0]),
            frame_b: identity_translation([0.0, -0.2, 0.0]),
            linear: [
                axis(record::MODE_LIMITED, -0.1, 0.2, true, 50.0, 2.0, 0.05),
                axis(record::MODE_FREE, 0.0, 0.0, false, 0.0, 0.0, 0.0),
                axis(record::MODE_FREE, 0.0, 0.0, false, 0.0, 0.0, 0.0),
            ],
            angular: [
                axis(record::MODE_LIMITED, -0.3, 0.3, true, 0.5, 0.02, 0.25),
                axis(record::MODE_FREE, 0.0, 0.0, false, 0.0, 0.0, 0.0),
                axis(record::MODE_FREE, 0.0, 0.0, false, 0.0, 0.0, 0.0),
            ],
            limit_weight_linear: 200_000.0,
            limit_weight_angular: 2_000.0,
            reserved: [0, 0],
        }
    }

    #[test]
    fn resolves_the_reference_scene() {
        let resolved = resolve(&joint(), 1.0).unwrap();
        assert_eq!(resolved.body_a, 0);
        assert_eq!(resolved.body_b, 1);
        assert_eq!(resolved.anchors[0], [0.0, 0.2, 0.0]);
        assert_eq!(resolved.record.modes, [1,0,0,1,0,0]);
        assert_eq!(resolved.record.springs[0], 50.0);
        assert_eq!(resolved.record.damping[3], 0.02);
        assert_eq!(resolved.record.equilibrium[3], 0.25);
    }

    #[test]
    fn rejects_world_static_mismatch_and_unsupported_collision() {
        let mut value = joint();
        value.body_a_kind = BODY_KIND_WORLD;
        assert_eq!(resolve(&value, 1.0).unwrap_err().code, "JOINT_SPRING6DOF_UNSUPPORTED");
        let mut value = joint();
        value.flags &= !FLAG_COLLIDE_CONNECTED;
        assert_eq!(resolve(&value, 1.0).unwrap_err().code, "JOINT_SPRING6DOF_COLLISION_UNSUPPORTED");
        let mut value = joint();
        value.linear[0].lower = 0.3; value.linear[0].upper = 0.2;
        assert_eq!(resolve(&value, 1.0).unwrap_err().code, "JOINT_SPRING6DOF_INVALID");
    }

    #[test]
    fn scales_linear_axes_only() {
        let resolved = resolve(&joint(), 2.0).unwrap();
        assert_eq!(resolved.record.lower[0], -0.2);
        assert_eq!(resolved.record.upper[0], 0.4);
        assert_eq!(resolved.record.equilibrium[0], 0.1);
        assert_eq!(resolved.record.equilibrium[3], 0.25);
    }
}


#[cfg(test)]
mod disabled_pair_authoring_tests {
    use super::*;
    use crate::record;
    fn joint() -> PpfMmsJointSpring6DofV1 {
        let axis=PpfMmsAxisSpringV1 { mode:record::MODE_FREE, lower:0.0, upper:0.0, spring_enabled:0, stiffness:0.0, damping:0.0, equilibrium:0.0, reserved:0 };
        let mut m=[0.0f32;16];m[0]=1.0;m[5]=1.0;m[10]=1.0;m[15]=1.0;
        PpfMmsJointSpring6DofV1 { header_size:JOINT_SIZE, version:JOINT_VERSION, body_a:0, body_b:1, body_a_kind:BODY_KIND_DYNAMIC, body_b_kind:BODY_KIND_DYNAMIC,
            flags:FLAG_ENABLED|FLAG_COLLIDE_CONNECTED|FLAG_USE_LINEAR_FRAME_A, coordinate_model:COORDINATE_MODEL_BULLET_EULER_XYZ,
            frame_a:m, frame_b:m, linear:[axis;3], angular:[axis;3], limit_weight_linear:0.0, limit_weight_angular:0.0, reserved:[0,0] }
    }
    #[test]
    fn disabled_connected_collision_requires_an_explicit_pair() {
        let mut value=joint();
        value.flags &= !FLAG_COLLIDE_CONNECTED;
        assert_eq!(resolve(&value,1.0).unwrap_err().code,"JOINT_SPRING6DOF_COLLISION_UNSUPPORTED");
        assert!(resolve_with_disabled_pairs(&value,1.0,&[(1,0)]).unwrap().collide_connected==false);
        assert_eq!(resolve_with_disabled_pairs(&value,1.0,&[(0,2)]).unwrap_err().code,"JOINT_SPRING6DOF_COLLISION_UNSUPPORTED");
    }
}
