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
