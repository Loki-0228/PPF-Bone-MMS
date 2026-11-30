//! Independent PMX joint graph. Row ordering has no skeletal parent semantics.
use std::collections::HashSet;

use serde::Deserialize;

use crate::{
    joint::{self, JointError, LocalFrame, ValidatedJointInput},
    joint_d6_hard_wire::{Axis, AxisMap},
    soft_joint_gpu::{FemEndpointGpu, FemJointGpu, PmxJointGpu, FEM_PDRD},
};

pub const FEATURE: &str = "pmx_joints_v1";
pub const FILE: &str = "bin/pmx_joints_v1.json";
const KIND: &str = "ppf.pmx_joints";
pub const LINEAR_LIMIT_WEIGHT: f64 = 200_000.0;
pub const ANGULAR_LIMIT_WEIGHT: f64 = 2_000.0;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Payload {
    version: u32,
    kind: String,
    scene_uuid: String,
    joints: Vec<Joint>,
    #[serde(default)]
    limit_penalty_policy_v1: Option<LimitPolicy>,
}

#[derive(Debug, Clone, serde::Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LimitPolicy {
    pub version: u32,
    pub omega_dt: f64,
    pub reference_dt_seconds: f64,
}

fn validate_policy(policy: &LimitPolicy, dt: f64, scale: f64) -> Result<(), JointError> {
    if policy.version != 1 || !policy.omega_dt.is_finite() || !(0.01..=1024.0).contains(&policy.omega_dt)
        || !policy.reference_dt_seconds.is_finite() || !(1e-6..=1.0).contains(&policy.reference_dt_seconds)
        || !dt.is_finite() || (policy.reference_dt_seconds - dt).abs() > 1e-6 * dt.abs()
        || scale != 1.0 {
        return Err(bad("limit_penalty_policy_v1", "version 1 requires omega_dt in [0.01,1024], reference_dt_seconds in [1e-6,1], matching nominal dt, and world_scaling=1"));
    }
    Ok(())
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Joint {
    joint_uuid: String,
    body_a_uuid: String,
    body_b_uuid: String,
    frame_a: LocalFrame,
    frame_b: LocalFrame,
    translation: AxisMap,
    rotation: AxisMap,
    #[serde(rename = "linear_spring_N_per_m")]
    linear_spring: [f64; 3],
    #[serde(rename = "angular_spring_Nm_per_rad")]
    angular_spring: [f64; 3],
}

fn bad(field: &str, detail: &str) -> JointError {
    joint::err("pmx-joints", "PMX_JOINT_INVALID", field, None, None, detail)
}

fn narrow(value: f64) -> Result<f32, JointError> {
    crate::soft_joint::float(value)
        .map_err(|_| bad("number", "finite representable f32 required"))
}

fn canonical(id: &str) -> bool {
    joint::canonical_uuid(id).as_deref() == Some(id)
}

pub fn prepare(input: &ValidatedJointInput, scale: f64) -> Result<Vec<FemJointGpu>, JointError> {
    if input.contains(FILE) != input.requires_feature(FEATURE)? {
        return Err(bad("required_features", "PMX sidecar and feature must appear together"));
    }
    if !input.contains(FILE) {
        return Ok(Vec::new());
    }
    if !scale.is_finite() || scale <= 0.0 {
        return Err(bad("world_scaling", "positive finite scale required"));
    }
    let bytes = input.bytes(FILE)?;
    if bytes.len() > 16 * 1024 * 1024 {
        return Err(bad("payload", "16 MiB limit exceeded"));
    }
    let strict: joint::StrictValue = serde_json::from_slice(bytes)
        .map_err(|e| bad("payload", &e.to_string()))?;
    if strict.0.get("limit_penalty_policy_v1").is_some_and(serde_json::Value::is_null) {
        return Err(bad("limit_penalty_policy_v1", "null is not a policy"));
    }
    let payload: Payload = serde_json::from_value(strict.0)
        .map_err(|e| bad("payload", &e.to_string()))?;
    if payload.version != 1 || payload.kind != KIND || payload.scene_uuid != input.records().scene_uuid
        || payload.joints.is_empty() || payload.joints.len() > 65536 {
        return Err(bad("identity", "expected a nonempty bounded PMX graph for the sealed scene"));
    }
    let bind = |id: &str, frame: &LocalFrame| -> Result<(FemEndpointGpu, [f32; 4]), JointError> {
        let runtime = input.records().bodies.get(id)
            .filter(|_| canonical(id))
            .ok_or_else(|| bad("body_uuid", "endpoint must resolve to a sealed PDRD body"))?;
        let norm = frame.quaternion_wxyz.iter().map(|q| q * q).sum::<f64>().sqrt();
        if !norm.is_finite() || (norm - 1.0).abs() > 1e-8 {
            return Err(bad("quaternion_wxyz", "finite unit frame quaternion required"));
        }
        let mut endpoint = FemEndpointGpu {
            kind: FEM_PDRD, id: *runtime, vertices: [0; 4], dm_inv: [0.; 9],
            anchor_bary: [0.; 4], center_bary: [0.; 4],
            rest_rotation: [1., 0., 0., 0., 1., 0., 0., 0., 1.],
            local_anchor: [0.; 3],
        };
        for (out, value) in endpoint.local_anchor.iter_mut().zip(frame.translation_m) {
            *out = narrow(value * scale)?;
        }
        Ok((endpoint, frame.quaternion_wxyz.map(|q| q as f32)))
    };
    let conditioning = if let Some(policy) = &payload.limit_penalty_policy_v1 {
        let params: toml::Value = toml::from_str(std::str::from_utf8(input.bytes("param.toml")?).map_err(|e| bad("param.toml", &e.to_string()))?).map_err(|e| bad("param.toml", &e.to_string()))?;
        let dt = params.get("param").and_then(|p| p.get("dt")).and_then(toml::Value::as_float).ok_or_else(|| bad("dt", "nominal dt required"))?;
        let actual_scale = params.get("param").and_then(|p| p.get("world_scaling")).and_then(toml::Value::as_float).ok_or_else(|| bad("world_scaling", "world scaling required"))?;
        validate_policy(policy, dt, actual_scale)?;
        Some((policy, conditioning_data(input, actual_scale).ok_or_else(|| bad("limit_penalty_policy_v1", "sealed mass or inertia unavailable"))?))
    } else { None };
    let mut ids: HashSet<_> = input.records().joints.iter().map(|j| j.wire.joint_uuid.as_str()).collect();
    let mut records = Vec::with_capacity(payload.joints.len());
    for row in &payload.joints {
        if !canonical(&row.joint_uuid) || !ids.insert(&row.joint_uuid) || row.body_a_uuid == row.body_b_uuid {
            return Err(bad("joint_uuid", "unique joint identity and distinct endpoints required"));
        }
        let (a, frame_a) = bind(&row.body_a_uuid, &row.frame_a)?;
        let (b, frame_b) = bind(&row.body_b_uuid, &row.frame_b)?;
        let mut pmx = PmxJointGpu {
            enabled: 1, frame_a, frame_b,
            limit_weight: [narrow(LINEAR_LIMIT_WEIGHT)?, narrow(ANGULAR_LIMIT_WEIGHT)?],
            ..Default::default()
        };
        if let Some((policy, ref bodies)) = conditioning {
            let (ma, ia) = bodies.get(a.id as usize).and_then(|v| *v).ok_or_else(|| bad("limit_penalty_policy_v1", "invalid endpoint mass or inertia"))?;
            let (mb, ib) = bodies.get(b.id as usize).and_then(|v| *v).ok_or_else(|| bad("limit_penalty_policy_v1", "invalid endpoint mass or inertia"))?;
            let factor = (policy.omega_dt / policy.reference_dt_seconds).powi(2);
            pmx.limit_weight = [narrow(LINEAR_LIMIT_WEIGHT.min(factor / (1.0 / ma + 1.0 / mb)))?, narrow(ANGULAR_LIMIT_WEIGHT.min(factor / (1.0 / ia + 1.0 / ib)))?];
        }
        let springs = row.linear_spring.into_iter().chain(row.angular_spring);
        for (i, (axis, spring)) in row.translation.ordered().into_iter()
            .chain(row.rotation.ordered()).zip(springs).enumerate() {
            let bound_scale = if i < 3 { scale } else { 1.0 };
            if spring < 0.0 {
                return Err(bad("spring", "nonnegative coefficient required"));
            }
            // World scaling changes lengths. Force/torque parameters remain
            // the authored SI values, as for other scene joint records.
            pmx.springs[i] = narrow(spring)?;
            let (mode, lower, upper) = match *axis {
                Axis::Free => (0, 0.0, 0.0),
                Axis::Locked { value } => (2, value, value),
                Axis::Limited { lower, upper } => (1, lower, upper),
            };
            pmx.modes[i] = mode;
            pmx.lower[i] = narrow(lower * bound_scale)?;
            pmx.upper[i] = narrow(upper * bound_scale)?;
            if mode == 1 && pmx.lower[i] >= pmx.upper[i] {
                return Err(bad("translation/rotation", "limited interval must remain ordered in f32"));
            }
            if i >= 3 && (lower.abs() > f64::from(std::f32::consts::PI) || upper.abs() > f64::from(std::f32::consts::PI)) {
                return Err(bad("rotation", "Euler bounds outside [-pi, pi]"));
            }
        }
        let mut record = crate::cross_links::inert_row(a, b);
        record.pmx = pmx;
        records.push(record);
    }
    Ok(records)
}

fn conditioning_data(input: &ValidatedJointInput, scale: f64) -> Option<Vec<Option<(f64, f64)>>> {
    let read = |name: &str| -> Option<Vec<f32>> {
        let bytes = input.bytes(name).ok()?;
        if bytes.len() % 4 != 0 { return None; }
        Some(bytes.chunks_exact(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect())
    };
    let rows = read("bin/pdrd_body.bin")?;
    let points = read("bin/pdrd_rest_centered.bin")?;
    if rows.len() % 23 != 0 || points.len() % 3 != 0 { return None; }
    let mut bodies = Vec::with_capacity(rows.len() / 23);
    for row in rows.chunks_exact(23) {
        let entry = (|| {
            let start = row[0] as usize; let count = row[1] as usize; let unit_mass = f64::from(row[15]);
            if row[0] != start as f32 || row[1] != count as f32 || count == 0 || !unit_mass.is_finite() || unit_mass <= 0.0 { return None; }
            let end = start.checked_add(count)?.checked_mul(3)?;
            let slice = points.get(start.checked_mul(3)?..end)?;
            let mut inertia = nalgebra::Matrix3::<f64>::zeros();
            for p in slice.chunks_exact(3) {
                let r = nalgebra::Vector3::new(f64::from(p[0]) / scale, f64::from(p[1]) / scale, f64::from(p[2]) / scale);
                if !r.iter().all(|v| v.is_finite()) { return None; }
                inertia += (nalgebra::Matrix3::identity() * r.dot(&r) - r * r.transpose()) * unit_mass;
            }
            let max_i = inertia.symmetric_eigen().eigenvalues.max();
            let mass = unit_mass * count as f64;
            if !mass.is_finite() || !max_i.is_finite() || max_i <= 0.0 { return None; }
            Some((mass, max_i))
        })();
        bodies.push(entry);
    }
    Some(bodies)
}

pub fn policy(input: &ValidatedJointInput) -> Result<Option<LimitPolicy>, JointError> {
    if !input.contains(FILE) { return Ok(None); }
    let strict: joint::StrictValue = serde_json::from_slice(input.bytes(FILE)?).map_err(|e| bad("payload", &e.to_string()))?;
    let payload: Payload = serde_json::from_value(strict.0).map_err(|e| bad("payload", &e.to_string()))?;
    Ok(payload.limit_penalty_policy_v1)
}
#[cfg(test)]
mod limit_policy_tests {
    use super::*;
    #[test]
    fn policy_bounds_and_nominal_dt_are_checked() {
        let mut p = LimitPolicy { version: 1, omega_dt: 32.0, reference_dt_seconds: 0.01 };
        assert!(validate_policy(&p, 0.01, 1.0).is_ok());
        assert!(validate_policy(&p, 0.02, 1.0).is_err());
        assert!(validate_policy(&p, 0.01, 2.0).is_err());
        p.omega_dt = f64::NAN;
        assert!(validate_policy(&p, 0.01, 1.0).is_err());
        p.omega_dt = 1025.0;
        assert!(validate_policy(&p, 0.01, 1.0).is_err());
    }
    #[test]
    fn policy_schema_rejects_unknown_and_duplicate_fields() {
        let good = r#"{"version":1,"omega_dt":32.0,"reference_dt_seconds":0.01}"#;
        assert!(serde_json::from_str::<LimitPolicy>(good).is_ok());
        assert!(serde_json::from_str::<LimitPolicy>(r#"{"version":1,"version":1,"omega_dt":32,"reference_dt_seconds":0.01}"#).is_err());
        assert!(serde_json::from_str::<LimitPolicy>(r#"{"version":1,"omega_dt":32,"reference_dt_seconds":0.01,"extra":0}"#).is_err());
    }
}
