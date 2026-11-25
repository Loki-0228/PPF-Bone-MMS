//! Strict JSON sidecar for the MMS 6DOF spring joint.
//!
//! The file is `bin/joint_spring6dof_v1.json`; it is a separate sidecar from
//! the PMX joints payload and never modifies PMX v1. The schema is the
//! MMS-facing one: per axis mode/limits/spring/damping/equilibrium, plus
//! body-local frames and optional penalty-limit weights. Validation here is
//! the single authority for both the solver ingest and the bridge fixture.
use serde::{de::{self, Visitor}, Deserialize, Deserializer};
use std::fmt;

use crate::record;
use crate::validate::{self, AxisSpec};

pub const FEATURE: &str = "pdrd_joint_spring6dof_v1";
pub const FILE: &str = "bin/joint_spring6dof_v1.json";
pub const KIND: &str = "ppf.joint_spring6dof";
pub const MODEL: &str = "parent_local_d6_bullet_euler_xyz_v1";
pub const VERSION: u32 = 1;

fn default_true() -> bool { true }

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrameWire {
    pub translation_m: [f64; 3],
    pub quaternion_wxyz: [f64; 4],
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxisWire {
    pub mode: String,
    #[serde(default, alias = "lower_m", alias = "lower_rad")]
    pub lower: Option<f64>,
    #[serde(default, alias = "upper_m", alias = "upper_rad")]
    pub upper: Option<f64>,
    #[serde(default)]
    pub spring_enabled: bool,
    #[serde(default, alias = "stiffness_N_per_m", alias = "stiffness_Nm_per_rad")]
    pub stiffness: Option<f64>,
    #[serde(default, alias = "damping_Ns_per_m", alias = "damping_Nms_per_rad")]
    pub damping: Option<f64>,
    #[serde(default, alias = "equilibrium_m", alias = "equilibrium_rad")]
    pub equilibrium: Option<f64>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxisSetWire { pub x: AxisWire, pub y: AxisWire, pub z: AxisWire }

impl AxisSetWire {
    fn ordered(&self) -> [&AxisWire; 3] { [&self.x, &self.y, &self.z] }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointWire {
    pub joint_uuid: String,
    pub body_a_uuid: String,
    pub body_b_uuid: String,
    pub frame_a: FrameWire,
    pub frame_b: FrameWire,
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default = "default_true")]
    pub collide_connected: bool,
    pub coordinate_model: String,
    #[serde(default)]
    pub limit_weight_linear_N_per_m: f64,
    #[serde(default)]
    pub limit_weight_angular_Nm_per_rad: f64,
    pub linear: AxisSetWire,
    pub angular: AxisSetWire,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Payload {
    pub version: u32,
    pub kind: String,
    pub scene_uuid: String,
    pub joints: Vec<JointWire>,
}

/// A joint resolved against the scene: runtime indices are not known here, so
/// the caller maps `body_*_uuid` through its own validated body inventory.
#[derive(Debug, Clone)]
pub struct ValidatedJoint {
    pub joint_uuid: String,
    pub body_a_uuid: String,
    pub body_b_uuid: String,
    pub enabled: bool,
    pub collide_connected: bool,
    pub anchors: [[f32; 3]; 2],
    pub record: record::MmsSpringJointGpu,
}

fn parse_mode(mode: &str, path: &str) -> Result<u32, crate::JointSpecError> {
    match mode {
        "free" => Ok(record::MODE_FREE),
        "limited" => Ok(record::MODE_LIMITED),
        "locked" => Ok(record::MODE_LOCKED),
        _ => Err(validate::bad(path, "mode must be free, limited or locked")),
    }
}

fn axis_spec(wire: &AxisWire, angular: bool, path: &str)
    -> Result<AxisSpec, crate::JointSpecError>
{
    let mode = parse_mode(&wire.mode, &format!("{path}.mode"))?;
    let lower = wire.lower.unwrap_or(0.0);
    let upper = wire.upper.unwrap_or(0.0);
    if mode != record::MODE_FREE && (wire.lower.is_none() || wire.upper.is_none()) {
        return Err(validate::bad(format!("{path}.lower/upper"), "limited/locked axes require both bounds"));
    }
    let spec = AxisSpec {
        mode, lower, upper,
        spring_enabled: wire.spring_enabled,
        stiffness: wire.stiffness.unwrap_or(0.0),
        damping: wire.damping.unwrap_or(0.0),
        equilibrium: wire.equilibrium.unwrap_or(0.0),
    };
    let _ = angular;
    let _ = path;
    Ok(spec)
}

fn validate_joint(j: &JointWire, scene_uuid: &str, scale: f64)
    -> Result<ValidatedJoint, crate::JointSpecError>
{
    if !validate::canonical_uuid(&j.joint_uuid) {
        return Err(validate::bad("joint_uuid", "canonical UUID required"));
    }
    if !validate::canonical_uuid(&j.body_a_uuid) || !validate::canonical_uuid(&j.body_b_uuid) {
        return Err(validate::bad("body_uuid", "canonical body UUIDs required"));
    }
    if j.body_a_uuid == j.body_b_uuid {
        return Err(validate::bad("body_uuid", "distinct endpoints required"));
    }
    if j.coordinate_model != MODEL {
        return Err(validate::unsupported("coordinate_model", "unknown 6DOF spring coordinate model"));
    }
    if !j.collide_connected {
        return Err(crate::JointSpecError::new(
            validate::COLLISION, "collide_connected",
            "linked-collision filtering is not carried by the first spring6dof patch; the bridge must keep collisions on or emit the pair sidecar",
        ));
    }
    if j.frame_a.translation_m.iter().chain(&j.frame_b.translation_m).any(|v| !v.is_finite()) {
        return Err(validate::bad("frame", "nonfinite frame translation"));
    }
    let frame = |wire: &FrameWire, path: &str| -> Result<([f32;3], [f32;4]), crate::JointSpecError> {
        validate::frame_from_wire(wire.translation_m, wire.quaternion_wxyz, path)
    };
    let (anchor_a, quat_a) = frame(&j.frame_a, "frame_a")?;
    let (anchor_b, quat_b) = frame(&j.frame_b, "frame_b")?;
    // Frames are authored in metres; the scene world scale applies to the
    // local anchors exactly as it does to the linear limits below.
    let anchor_a = validate::scale_anchor(anchor_a, scale)?;
    let anchor_b = validate::scale_anchor(anchor_b, scale)?;
    let mut specs = [AxisSpec::default(); 6];
    for (index, wire) in j.linear.ordered().into_iter().enumerate() {
        specs[index] = axis_spec(wire, false, &format!("linear.{}", ["x","y","z"][index]))?;
    }
    for (index, wire) in j.angular.ordered().into_iter().enumerate() {
        specs[index + 3] = axis_spec(wire, true, &format!("angular.{}", ["x","y","z"][index]))?;
    }
    let limit_weight = validate::effective_limit_weight(j.limit_weight_linear_N_per_m, j.limit_weight_angular_Nm_per_rad)?;
    let axes = validate::build_axes(&specs, limit_weight, scale)?;
    let record = validate::record_from_parts(j.enabled, axes, limit_weight, quat_a, quat_b);
    let _ = scene_uuid;
    Ok(ValidatedJoint {
        joint_uuid: j.joint_uuid.clone(),
        body_a_uuid: j.body_a_uuid.clone(),
        body_b_uuid: j.body_b_uuid.clone(),
        enabled: j.enabled,
        collide_connected: j.collide_connected,
        anchors: [anchor_a, anchor_b],
        record,
    })
}


pub fn parse_payload(bytes: &[u8], scene_uuid: &str, scale: f64)
    -> Result<Vec<ValidatedJoint>, crate::JointSpecError>
{
    let strict: StrictValue = serde_json::from_slice(bytes)
        .map_err(|e| validate::bad("payload", e.to_string()))?;
    let payload: Payload = serde_json::from_value(strict.0)
        .map_err(|e| validate::bad("payload", e.to_string()))?;
    if payload.version != VERSION {
        return Err(validate::unsupported("version", format!("expected {VERSION}")));
    }
    if payload.kind != KIND {
        return Err(validate::unsupported("kind", "unexpected payload kind"));
    }
    if payload.scene_uuid != scene_uuid {
        return Err(validate::bad("scene_uuid", "payload scene UUID does not match the scene"));
    }
    if payload.joints.is_empty() || payload.joints.len() > 65_536 {
        return Err(validate::bad("joints", "1-65536 joints required"));
    }
    let mut seen = std::collections::HashSet::new();
    let mut out = Vec::with_capacity(payload.joints.len());
    for joint in &payload.joints {
        if !seen.insert(joint.joint_uuid.clone()) {
            return Err(validate::bad("joint_uuid", "duplicate joint UUID"));
        }
        out.push(validate_joint(joint, scene_uuid, scale)?);
    }
    Ok(out)
}

/// JSON decoder with duplicate-key rejection at every level, matching the
/// solver's existing strict sidecar policy.
#[derive(Debug, Clone, PartialEq)]
pub struct StrictValue(pub serde_json::Value);

impl<'de> Deserialize<'de> for StrictValue {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct StrictVisitor;
        impl<'de> Visitor<'de> for StrictVisitor {
            type Value = StrictValue;
            fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
                f.write_str("a finite scalar, array, or map with unique string keys")
            }
            fn visit_bool<E: de::Error>(self, v: bool) -> Result<Self::Value, E> { Ok(StrictValue(serde_json::Value::Bool(v))) }
            fn visit_i64<E: de::Error>(self, v: i64) -> Result<Self::Value, E> { Ok(StrictValue(serde_json::Value::Number(v.into()))) }
            fn visit_u64<E: de::Error>(self, v: u64) -> Result<Self::Value, E> { Ok(StrictValue(serde_json::Value::Number(v.into()))) }
            fn visit_f64<E: de::Error>(self, v: f64) -> Result<Self::Value, E> {
                serde_json::Number::from_f64(v).map(serde_json::Value::Number)
                    .map(StrictValue)
                    .ok_or_else(|| E::custom("nonfinite wire number"))
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Self::Value, E> { Ok(StrictValue(serde_json::Value::String(v.to_owned()))) }
            fn visit_none<E: de::Error>(self) -> Result<Self::Value, E> { Ok(StrictValue(serde_json::Value::Null)) }
            fn visit_unit<E: de::Error>(self) -> Result<Self::Value, E> { Ok(StrictValue(serde_json::Value::Null)) }
            fn visit_some<D: Deserializer<'de>>(self, d: D) -> Result<Self::Value, D::Error> { StrictValue::deserialize(d) }
            fn visit_seq<A: de::SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
                let mut values = Vec::new();
                while let Some(StrictValue(v)) = seq.next_element::<StrictValue>()? { values.push(v); }
                Ok(StrictValue(serde_json::Value::Array(values)))
            }
            fn visit_map<A: de::MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
                let mut values = serde_json::Map::new();
                while let Some(key) = map.next_key::<String>()? {
                    let StrictValue(value) = map.next_value::<StrictValue>()?;
                    if values.insert(key.clone(), value).is_some() {
                        return Err(de::Error::custom(format!("duplicate wire key: {key}")));
                    }
                }
                Ok(StrictValue(serde_json::Value::Object(values)))
            }
        }
        deserializer.deserialize_any(StrictVisitor)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(translation: [f64;3], quat: [f64;4]) -> serde_json::Value {
        serde_json::json!({"translation_m": translation, "quaternion_wxyz": quat})
    }
    fn axis(mode: &str, enabled: bool, spring: bool, stiffness: f64, damping: f64, equilibrium: f64) -> serde_json::Value {
        let mut value = serde_json::json!({"mode": mode, "spring_enabled": spring,
            "stiffness_N_per_m": stiffness, "damping_Ns_per_m": damping, "equilibrium_m": equilibrium});
        if mode == "limited" { value["lower_m"] = serde_json::json!(-0.1); value["upper_m"] = serde_json::json!(0.2); }
        if mode == "locked" { value["lower_m"] = serde_json::json!(0.05); value["upper_m"] = serde_json::json!(0.05); }
        let _ = enabled;
        value
    }
    fn payload() -> serde_json::Value {
        serde_json::json!({
            "version": 1, "kind": KIND, "scene_uuid": "11111111-1111-1111-1111-111111111111",
            "joints": [{
                "joint_uuid": "44444444-4444-4444-4444-444444444444",
                "body_a_uuid": "22222222-2222-2222-2222-222222222222",
                "body_b_uuid": "33333333-3333-3333-3333-333333333333",
                "frame_a": frame([0.0, 0.2, 0.0], [1.0,0.0,0.0,0.0]),
                "frame_b": frame([0.0,-0.2, 0.0], [1.0,0.0,0.0,0.0]),
                "enabled": true, "collide_connected": true,
                "coordinate_model": MODEL,
                "limit_weight_linear_N_per_m": 200000.0,
                "limit_weight_angular_Nm_per_rad": 2000.0,
                "linear": {
                    "x": axis("limited", true, true, 50.0, 2.0, 0.05),
                    "y": {"mode":"free"}, "z": {"mode":"free"}
                },
                "angular": {
                    "x": axis("limited", true, true, 0.5, 0.02, 0.25),
                    "y": {"mode":"free"}, "z": {"mode":"free"}
                }
            }]
        })
    }
    fn bytes(value: &serde_json::Value) -> Vec<u8> { serde_json::to_vec(value).unwrap() }

    #[test]
    fn parses_the_authoring_shape() {
        let joints = parse_payload(&bytes(&payload()), "11111111-1111-1111-1111-111111111111", 1.0).unwrap();
        assert_eq!(joints.len(), 1);
        let record = &joints[0].record;
        assert_eq!(record.enabled, 1);
        assert_eq!(record.modes, [1,0,0,1,0,0]);
        assert_eq!(record.springs[0], 50.0);
        assert_eq!(record.damping[0], 2.0);
        assert_eq!(record.equilibrium[0], 0.05);
        assert_eq!(record.springs[3], 0.5);
        assert_eq!(record.limit_weight, [200000.0, 2000.0]);
        assert_eq!(joints[0].anchors[0], [0.0, 0.2, 0.0]);
    }

    #[test]
    fn rejects_unknown_keys_duplicates_and_bad_domains() {
        let mut value = payload();
        value["joints"][0]["unexpected"] = serde_json::json!(1);
        assert!(parse_payload(&bytes(&value), "11111111-1111-1111-1111-111111111111", 1.0).is_err());
        let mut value = payload();
        value["joints"][0]["angular"]["x"]["mode"] = serde_json::json!("limited");
        value["joints"][0]["angular"]["x"]["lower_rad"] = serde_json::json!(-4.0);
        value["joints"][0]["angular"]["x"]["upper_rad"] = serde_json::json!(0.3);
        assert!(parse_payload(&bytes(&value), "11111111-1111-1111-1111-111111111111", 1.0).is_err());
        let mut value = payload();
        value["joints"][0]["collide_connected"] = serde_json::json!(false);
        assert_eq!(parse_payload(&bytes(&value), "11111111-1111-1111-1111-111111111111", 1.0).unwrap_err().code,
            "JOINT_SPRING6DOF_COLLISION_UNSUPPORTED");
        let raw = String::from_utf8(bytes(&payload())).unwrap().replace(
            "\"mode\":\"free\"", "\"mode\":\"free\",\"mode\":\"free\"");
        assert!(parse_payload(raw.as_bytes(), "11111111-1111-1111-1111-111111111111", 1.0).is_err());
    }

    #[test]
    fn world_scale_scales_only_linear_lengths() {
        let joints = parse_payload(&bytes(&payload()), "11111111-1111-1111-1111-111111111111", 2.0).unwrap();
        let record = &joints[0].record;
        assert_eq!(record.lower[0], -0.2);
        assert_eq!(record.upper[0], 0.4);
        assert_eq!(record.equilibrium[0], 0.1);
        assert_eq!(record.equilibrium[3], 0.25);
        assert_eq!(joints[0].anchors[0], [0.0, 0.4, 0.0]);
    }
}
