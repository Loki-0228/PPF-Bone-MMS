//! Shared numeric and axis validation for the JSON sidecar and the C ABI.
use crate::{JointSpecError, record};
use crate::record::MmsSpringJointGpu;

pub(crate) const BAD: &str = "JOINT_SPRING6DOF_INVALID";
pub(crate) const UNSUPPORTED: &str = "JOINT_SPRING6DOF_UNSUPPORTED";
pub(crate) const COLLISION: &str = "JOINT_SPRING6DOF_COLLISION_UNSUPPORTED";
pub(crate) const CHART_LIMIT_RAD: f64 = (std::f32::consts::PI - 1e-3_f32) as f64;

pub(crate) fn bad(path: impl Into<String>, detail: impl Into<String>) -> JointSpecError {
    JointSpecError::new(BAD, path, detail)
}

pub(crate) fn unsupported(path: impl Into<String>, detail: impl Into<String>) -> JointSpecError {
    JointSpecError::new(UNSUPPORTED, path, detail)
}

pub(crate) fn canonical_uuid(id: &str) -> bool {
    if id.len() != 36 { return false; }
    let bytes = id.as_bytes();
    for (i, &b) in bytes.iter().enumerate() {
        let hyphen = i == 8 || i == 13 || i == 18 || i == 23;
        if hyphen {
            if b != b'-' { return false; }
        } else if !(b.is_ascii_digit() || (b'a'..=b'f').contains(&b)) {
            return false;
        }
    }
    true
}

pub(crate) fn narrow(x: f64, path: &str) -> Result<f32, JointSpecError> {
    if !x.is_finite() { return Err(bad(path, "nonfinite value")); }
    let y = x as f32;
    if !y.is_finite() || (x != 0.0 && y == 0.0) {
        return Err(bad(path, "outside the finite representable f32 domain"));
    }
    Ok(y)
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct AxisSpec {
    pub mode: u32,
    pub lower: f64,
    pub upper: f64,
    pub spring_enabled: bool,
    pub stiffness: f64,
    pub damping: f64,
    pub equilibrium: f64,
}

pub(crate) struct AxisArrays {
    pub modes: [u32; 6],
    pub lower: [f32; 6],
    pub upper: [f32; 6],
    pub springs: [f32; 6],
    pub damping: [f32; 6],
    pub equilibrium: [f32; 6],
}

fn axis_name(index: usize) -> &'static str {
    match index {
        0 => "linear.x", 1 => "linear.y", 2 => "linear.z",
        3 => "angular.x", 4 => "angular.y", 5 => "angular.z",
        _ => "axis",
    }
}

fn limit_ok(mode: u32, lower: f64, upper: f64, angular: bool, name: &str) -> Result<(), JointSpecError> {
    if !lower.is_finite() || !upper.is_finite() {
        return Err(bad(format!("{name}.lower/upper"), "nonfinite limit"));
    }
    match mode {
        record::MODE_FREE => Ok(()),
        record::MODE_LIMITED => {
            if lower >= upper {
                return Err(bad(format!("{name}.lower/upper"), "limited interval must be ordered"));
            }
            if angular && (lower <= -CHART_LIMIT_RAD || upper >= CHART_LIMIT_RAD) {
                return Err(bad(format!("{name}.lower_rad/upper_rad"), "angular limit outside the Bullet Euler chart"));
            }
            Ok(())
        }
        record::MODE_LOCKED => {
            if lower != upper {
                return Err(bad(format!("{name}.lower/upper"), "locked interval must have lower == upper"));
            }
            if angular && (lower <= -CHART_LIMIT_RAD || lower >= CHART_LIMIT_RAD) {
                return Err(bad(format!("{name}.lower_rad/upper_rad"), "angular lock outside the Bullet Euler chart"));
            }
            Ok(())
        }
        _ => Err(bad(format!("{name}.mode"), "mode must be 0 free, 1 limited or 2 locked")),
    }
}

/// Validate six axes and produce the record arrays. Linear lengths multiply by
/// `scale`; angular coordinates do not. The caller supplies effective limit
/// weights (defaults already applied).
pub(crate) fn build_axes(specs: &[AxisSpec; 6], limit_weight: [f32; 2], scale: f64)
    -> Result<AxisArrays, JointSpecError>
{
    if !scale.is_finite() || scale <= 0.0 {
        return Err(bad("world_scaling", "finite positive world scale required"));
    }
    if !limit_weight[0].is_finite() || !(limit_weight[0] > 0.0) ||
       !limit_weight[1].is_finite() || !(limit_weight[1] > 0.0) {
        return Err(bad("limit_weight", "effective limit weights must be representable positive f32"));
    }
    let mut out = AxisArrays {
        modes: [0; 6], lower: [0.0; 6], upper: [0.0; 6],
        springs: [0.0; 6], damping: [0.0; 6], equilibrium: [0.0; 6],
    };
    for (index, spec) in specs.iter().enumerate() {
        let name = axis_name(index);
        let angular = index >= 3;
        let lower = if angular { spec.lower } else { spec.lower * scale };
        let upper = if angular { spec.upper } else { spec.upper * scale };
        limit_ok(spec.mode, lower, upper, angular, name)?;
        out.modes[index] = spec.mode;
        out.lower[index] = narrow(if spec.mode == record::MODE_FREE { 0.0 } else { lower }, &format!("{name}.lower"))?;
        out.upper[index] = narrow(if spec.mode == record::MODE_FREE { 0.0 } else { upper }, &format!("{name}.upper"))?;
        if spec.spring_enabled {
            if !spec.stiffness.is_finite() || spec.stiffness < 0.0 {
                return Err(bad(format!("{name}.stiffness"), "finite nonnegative stiffness required"));
            }
            if !spec.damping.is_finite() || spec.damping < 0.0 {
                return Err(bad(format!("{name}.damping"), "finite nonnegative damping required"));
            }
            let equilibrium = if angular { spec.equilibrium } else { spec.equilibrium * scale };
            if !equilibrium.is_finite() {
                return Err(bad(format!("{name}.equilibrium"), "finite equilibrium required"));
            }
            if angular && equilibrium.abs() >= CHART_LIMIT_RAD {
                return Err(bad(format!("{name}.equilibrium_rad"), "angular equilibrium outside the Bullet Euler chart"));
            }
            out.springs[index] = narrow(spec.stiffness, &format!("{name}.stiffness"))?;
            out.damping[index] = narrow(spec.damping, &format!("{name}.damping"))?;
            out.equilibrium[index] = narrow(equilibrium, &format!("{name}.equilibrium"))?;
        } else {
            // Disabled springs are inert but any supplied values still have to be
            // representable, so a producer cannot smuggle a value the device
            // record would silently change.
            if !spec.stiffness.is_finite() || !spec.damping.is_finite() || !spec.equilibrium.is_finite() {
                return Err(bad(format!("{name}.spring"), "nonfinite spring value"));
            }
            let _ = narrow(spec.stiffness, &format!("{name}.stiffness"))?;
            let _ = narrow(spec.damping, &format!("{name}.damping"))?;
            let _ = narrow(spec.equilibrium, &format!("{name}.equilibrium"))?;
        }
    }
    Ok(out)
}

pub(crate) fn effective_limit_weight(linear: f64, angular: f64)
    -> Result<[f32; 2], JointSpecError>
{
    if !linear.is_finite() || linear < 0.0 || !angular.is_finite() || angular < 0.0 {
        return Err(bad("limit_weight", "limit weights must be finite and nonnegative"));
    }
    let linear = if linear == 0.0 { record::DEFAULT_LINEAR_LIMIT_WEIGHT as f64 } else { linear };
    let angular = if angular == 0.0 { record::DEFAULT_ANGULAR_LIMIT_WEIGHT as f64 } else { angular };
    let l = narrow(linear, "limit_weight_linear")?;
    let a = narrow(angular, "limit_weight_angular")?;
    if !(l > 0.0) || !(a > 0.0) {
        return Err(bad("limit_weight", "limit weights must be representable positive f32"));
    }
    Ok([l, a])
}

pub(crate) fn quat_from_transform(t: &[f32; 16], path: &str) -> Result<[f32; 4], JointSpecError> {
    if !t.iter().all(|v| v.is_finite()) {
        return Err(bad(path, "nonfinite frame"));
    }
    if t[3] != 0.0 || t[7] != 0.0 || t[11] != 0.0 || t[15] != 1.0 {
        return Err(bad(path, "frame must be a finite affine transform"));
    }
    // Column-major storage: element (row, column) is t[column * 4 + row].
    let r = |row: usize, column: usize| t[column * 4 + row];
    let squares = [
        r(0,0)*r(0,0) + r(1,0)*r(1,0) + r(2,0)*r(2,0),
        r(0,1)*r(0,1) + r(1,1)*r(1,1) + r(2,1)*r(2,1),
        r(0,2)*r(0,2) + r(1,2)*r(1,2) + r(2,2)*r(2,2),
    ];
    let dots = [
        r(0,0)*r(0,1) + r(1,0)*r(1,1) + r(2,0)*r(2,1),
        r(0,0)*r(0,2) + r(1,0)*r(1,2) + r(2,0)*r(2,2),
        r(0,1)*r(0,2) + r(1,1)*r(1,2) + r(2,1)*r(2,2),
    ];
    if squares.iter().chain(dots.iter()).any(|v| !v.is_finite()) ||
       (squares[0]-1.0).abs() > 2e-4 || (squares[1]-1.0).abs() > 2e-4 || (squares[2]-1.0).abs() > 2e-4 ||
       dots[0].abs() > 2e-4 || dots[1].abs() > 2e-4 || dots[2].abs() > 2e-4 {
        return Err(bad(path, "frame rotation is not orthonormal"));
    }
    let det = r(0,0)*(r(1,1)*r(2,2)-r(1,2)*r(2,1))
        - r(0,1)*(r(1,0)*r(2,2)-r(1,2)*r(2,0))
        + r(0,2)*(r(1,0)*r(2,1)-r(1,1)*r(2,0));
    if !det.is_finite() || det <= 0.0 { return Err(bad(path, "frame rotation must be proper")); }
    let trace = r(0,0) + r(1,1) + r(2,2);
    let mut q = if trace > 0.0 {
        let s = ((trace + 1.0).max(0.0)).sqrt() * 2.0;
        [0.25*s, (r(2,1) - r(1,2))/s, (r(0,2) - r(2,0))/s, (r(1,0) - r(0,1))/s]
    } else if r(0,0) >= r(1,1) && r(0,0) >= r(2,2) {
        let s = ((1.0 + r(0,0) - r(1,1) - r(2,2)).max(0.0)).sqrt() * 2.0;
        [(r(2,1) - r(1,2))/s, 0.25*s, (r(0,1) + r(1,0))/s, (r(0,2) + r(2,0))/s]
    } else if r(1,1) >= r(2,2) {
        let s = ((1.0 + r(1,1) - r(0,0) - r(2,2)).max(0.0)).sqrt() * 2.0;
        [(r(0,2) - r(2,0))/s, (r(0,1) + r(1,0))/s, 0.25*s, (r(1,2) + r(2,1))/s]
    } else {
        let s = ((1.0 + r(2,2) - r(0,0) - r(1,1)).max(0.0)).sqrt() * 2.0;
        [(r(1,0) - r(0,1))/s, (r(0,2) + r(2,0))/s, (r(1,2) + r(2,1))/s, 0.25*s]
    };
    let norm = (q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]).sqrt();
    if !norm.is_finite() || norm <= 0.0 { return Err(bad(path, "degenerate frame rotation")); }
    for v in &mut q { *v /= norm; }
    if q[0] < 0.0 { for v in &mut q { *v = -*v; } }
    if q.iter().any(|v| !v.is_finite()) { return Err(bad(path, "nonfinite quaternion")); }
    Ok(q)
}

pub(crate) fn translation_of(t: &[f32; 16]) -> [f32; 3] { [t[12], t[13], t[14]] }

/// Scale a body-local anchor by the scene world scale, with the same f32
/// representability check as every other linear length.
pub(crate) fn scale_anchor(anchor: [f32; 3], scale: f64) -> Result<[f32; 3], JointSpecError> {
    let mut out = [0f32; 3];
    for index in 0..3 {
        out[index] = narrow(anchor[index] as f64 * scale, &format!("anchor[{index}]"))?;
    }
    Ok(out)
}

/// Validate and narrow an authored body-local frame.
pub(crate) fn frame_from_wire(
    translation: [f64; 3],
    quaternion: [f64; 4],
    path: &str,
) -> Result<([f32; 3], [f32; 4]), JointSpecError> {
    if translation.iter().chain(quaternion.iter()).any(|v| !v.is_finite()) {
        return Err(bad(path, "nonfinite frame"));
    }
    let norm = quaternion.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !norm.is_finite() || (norm - 1.0).abs() > 1e-6 {
        return Err(bad(path, "normalized unit quaternion required"));
    }
    let mut q = [quaternion[0] / norm, quaternion[1] / norm, quaternion[2] / norm, quaternion[3] / norm];
    if q[0] < 0.0 { for v in &mut q { *v = -*v; } }
    let mut translation_out = [0f32; 3];
    for index in 0..3 {
        translation_out[index] = narrow(translation[index], &format!("{path}.translation_m"))?;
    }
    let mut quaternion_out = [0f32; 4];
    for index in 0..4 {
        quaternion_out[index] = narrow(q[index], &format!("{path}.quaternion_wxyz"))?;
    }
    Ok((translation_out, quaternion_out))
}

/// Build the GPU record from validated axes and body-local frames.
pub(crate) fn record_from_parts(
    enabled: bool,
    axes: AxisArrays,
    limit_weight: [f32; 2],
    frame_a: [f32; 4],
    frame_b: [f32; 4],
) -> MmsSpringJointGpu {
    MmsSpringJointGpu {
        enabled: u32::from(enabled),
        modes: axes.modes, lower: axes.lower, upper: axes.upper,
        springs: axes.springs, damping: axes.damping, equilibrium: axes.equilibrium,
        limit_weight, frame_a, frame_b,
    }
}
