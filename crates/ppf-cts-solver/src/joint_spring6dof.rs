//! Strict ingest for the MMS 6DOF spring sidecar.
//!
//! The wire contract and its validation live in `ppf-cts-joints`; this module
//! only resolves the validated body UUIDs against the sealed PDRD inventory
//! and builds the solver's material-joint record. The PMX and ball-anchor
//! records are not modified.

use crate::joint::{self, JointError, ValidatedJointInput};
use crate::soft_joint_gpu::{FemEndpointGpu, FemJointGpu, FEM_PDRD};
pub use ppf_cts_joints::wire::{FEATURE, FILE, KIND};

fn bad(code: &'static str, field: &str, detail: impl Into<String>) -> JointError {
    let detail = detail.into();
    joint::err("spring6dof", code, field, None, None, &detail)
}

fn endpoint(id: u32, anchor: [f32; 3]) -> FemEndpointGpu {
    FemEndpointGpu {
        kind: FEM_PDRD,
        id,
        vertices: [0; 4],
        dm_inv: [0.0; 9],
        anchor_bary: [0.0; 4],
        center_bary: [0.0; 4],
        rest_rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        local_anchor: anchor,
    }
}

/// Build the solver's material-joint rows directly from already validated MMS
/// records. This is the in-memory counterpart of the file path in
/// [`prepare`]: no sidecar bytes, no path lookup.
/// Bind and validate MMS rows against the actual native PDRD rigid fit before
/// they reach the soft-joint installer. This is the PDRD counterpart of the
/// file path's restoring_mass_rest_states + material_endpoint binding.
pub(crate) fn rows_from_resolved_bound(
    resolved: &[ppf_cts_joints::abi::ResolvedSpring6Dof],
    data: &crate::data::DataSet,
) -> Result<Vec<FemJointGpu>, String> {
    if resolved.is_empty() {
        return Ok(Vec::new());
    }
    use std::ffi::c_void;
    extern "C" {
        fn restoring_mass_rest_states(
            vp: *const c_void, bp: *const c_void, positions: *const c_void,
            nv: u32, list: *const u32, rest: *const c_void, nm: u32, nb: u32,
            states: *mut c_void,
        ) -> i32;
    }
    let props = data.prop.vertex.as_slice();
    let body_props = data.prop.pdrd_body.as_slice();
    let xyz = data.vertex.curr.as_slice();
    let list = data.pdrd_vert_list.as_slice();
    let rest = data.pdrd_rest_centered.as_slice();
    let mut states = vec![crate::data::PdrdRigidState::default(); body_props.len()];
    if !states.is_empty() {
        let code = unsafe {
            restoring_mass_rest_states(
                props.as_ptr() as _, body_props.as_ptr() as _, xyz.as_ptr() as _,
                xyz.len().try_into().map_err(|_| "BRIDGE_JOINT_UNBOUND: vertex budget")?,
                list.as_ptr(), rest.as_ptr() as _,
                list.len().try_into().map_err(|_| "BRIDGE_JOINT_UNBOUND: list budget")?,
                states.len().try_into().map_err(|_| "BRIDGE_JOINT_UNBOUND: body budget")?,
                states.as_mut_ptr() as _,
            )
        };
        if code != 0 {
            return Err(format!("BRIDGE_JOINT_UNBOUND: native rigid fit {code}"));
        }
    }
    let mut rows = Vec::with_capacity(resolved.len());
    for (index, joint) in resolved.iter().enumerate() {
        if joint.body_a_kind > ppf_cts_joints::abi::BODY_KIND_STATIC_ROOT
            || joint.body_b_kind > ppf_cts_joints::abi::BODY_KIND_STATIC_ROOT
        {
            return Err(format!("BRIDGE_JOINT_UNBOUND: joint {index} has an unsupported body kind"));
        }
        for (side, body, anchor) in [
            ("a", joint.body_a, joint.anchors[0]),
            ("b", joint.body_b, joint.anchors[1]),
        ] {
            let state = states.get(body as usize).ok_or_else(|| {
                format!("BRIDGE_JOINT_UNBOUND: joint {index} endpoint {side} body {body} is outside {} PDRD bodies", states.len())
            })?;
            let rotation = state.rotation;
            let det = rotation[0] * (rotation[4] * rotation[8] - rotation[7] * rotation[5])
                - rotation[3] * (rotation[1] * rotation[8] - rotation[7] * rotation[2])
                + rotation[6] * (rotation[1] * rotation[5] - rotation[4] * rotation[2]);
            if !(det.is_finite() && det > 0.0) || !state.anchor.iter().all(|v| v.is_finite()) {
                return Err(format!("BRIDGE_JOINT_UNBOUND: joint {index} endpoint {side} has no bound rigid rest frame"));
            }
            if !anchor.iter().all(|v| v.is_finite()) {
                return Err(format!("BRIDGE_JOINT_UNBOUND: joint {index} endpoint {side} local anchor is not finite"));
            }
        }
        let mut row = crate::cross_links::inert_row(
            endpoint(joint.body_a, joint.anchors[0]),
            endpoint(joint.body_b, joint.anchors[1]),
        );
        row.enabled = u32::from(joint.enabled);
        row.mms = joint.record;
        rows.push(row);
    }
    Ok(rows)
}

pub(crate) fn rows_from_resolved(
    resolved: &[ppf_cts_joints::abi::ResolvedSpring6Dof],
) -> Vec<FemJointGpu> {
    resolved
        .iter()
        .map(|joint| {
            let mut row = crate::cross_links::inert_row(
                endpoint(joint.body_a, joint.anchors[0]),
                endpoint(joint.body_b, joint.anchors[1]),
            );
            row.enabled = u32::from(joint.enabled);
            row.mms = joint.record;
            row
        })
        .collect()
}

pub fn prepare(input: &ValidatedJointInput, scale: f64) -> Result<Vec<FemJointGpu>, JointError> {
    if input.contains(FILE) != input.requires_feature(FEATURE)? {
        return Err(bad(
            "JOINT_SPRING6DOF_FEATURE",
            "required_features",
            "spring6dof sidecar and feature must appear together",
        ));
    }
    if !input.contains(FILE) {
        return Ok(Vec::new());
    }
    let bytes = input.bytes(FILE)?;
    let joints = ppf_cts_joints::wire::parse_payload(bytes, &input.records().scene_uuid, scale)
        .map_err(|e| bad(e.code, &e.path, e.detail))?;
    let mut rows = Vec::with_capacity(joints.len());
    for joint in joints {
        let a = *input.records().bodies.get(&joint.body_a_uuid).ok_or_else(|| {
            bad("JOINT_SPRING6DOF_BODY", "body_a_uuid", "body UUID is not a validated PDRD body")
        })?;
        let b = *input.records().bodies.get(&joint.body_b_uuid).ok_or_else(|| {
            bad("JOINT_SPRING6DOF_BODY", "body_b_uuid", "body UUID is not a validated PDRD body")
        })?;
        if a == b {
            return Err(bad("JOINT_SPRING6DOF_BODY", "body_uuid", "distinct endpoints required"));
        }
        let mut row = crate::cross_links::inert_row(endpoint(a, joint.anchors[0]), endpoint(b, joint.anchors[1]));
        row.enabled = u32::from(joint.enabled);
        row.mms = joint.record;
        rows.push(row);
    }
    Ok(rows)
}
