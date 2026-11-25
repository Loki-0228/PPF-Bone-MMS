//! Public in-memory bridge scene for the MMS solver facade.
//!
//! Phase 1 only ingests PDRD bodies and validates the authoring path used by
//! `Scene::from_bridge`: no file I/O, no backend session. The bridge crate
//! converts its C ABI descriptors into these types and asks the solver crate
//! to build the scene.

use ppf_cts_joints::abi::PpfMmsJointSpring6DofV1;

/// How a bridge body participates in the solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BridgeBodyKind {
    /// Free PDRD rigid body.
    Dynamic,
    /// Fixed in place: every vertex is a hard fix pin.
    Static,
    /// Driven rigid body. Phase 1 has no root-motion program, so it is held in
    /// place like a static body until the root channel lands.
    Kinematic,
}

/// One rigid body authored by the bridge, in metres, body-local.
#[derive(Clone, Debug)]
pub struct BridgeBody {
    pub kind: BridgeBodyKind,
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
    pub tetrahedra: Vec<[u32; 4]>,
    pub density: f32,
    /// Contained volume in cubic metres. The bridge supplies it because a
    /// surface hull does not determine it; `Scene::from_bridge` uses it for the
    /// PDRD mass row.
    pub volume: f32,
}

/// A complete in-memory scene request. Body indices in `joints` refer to
/// `bodies`.
#[derive(Clone, Debug)]
pub struct BridgeScene {
    pub bodies: Vec<BridgeBody>,
    pub joints: Vec<PpfMmsJointSpring6DofV1>,
    pub gravity: [f32; 3],
    pub world_scaling: f32,
    pub frame_dt: f32,
    pub fps: f64,
}

impl Default for BridgeScene {
    fn default() -> Self {
        Self {
            bodies: Vec::new(),
            joints: Vec::new(),
            gravity: [0.0, -9.81, 0.0],
            world_scaling: 1.0,
            frame_dt: 1.0 / 60.0,
            fps: 60.0,
        }
    }
}

impl BridgeScene {
    /// Two unit cubes, one metre apart, both dynamic. Used by the Phase 1
    /// authoring test and by the bridge harness.
    pub fn two_box_scene() -> Self {
        fn cube(origin: [f32; 3]) -> BridgeBody {
            let mut vertices = Vec::with_capacity(8);
            for x in 0..2 {
                for y in 0..2 {
                    for z in 0..2 {
                        vertices.push([
                            origin[0] + x as f32,
                            origin[1] + y as f32,
                            origin[2] + z as f32,
                        ]);
                    }
                }
            }
            const TRIANGLES: [[u32; 3]; 12] = [
                [0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5],
                [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6],
                [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3],
            ];
            BridgeBody {
                kind: BridgeBodyKind::Dynamic,
                vertices,
                triangles: TRIANGLES.to_vec(),
                tetrahedra: Vec::new(),
                density: 1000.0,
                volume: 1.0,
            }
        }
        Self {
            bodies: vec![cube([0.0, 0.0, 0.0]), cube([2.0, 0.0, 0.0])],
            ..Self::default()
        }
    }

    /// Reject requests the Phase 1 constructor cannot represent honestly.
    pub fn validate(&self) -> Result<(), String> {
        if self.bodies.is_empty() {
            return Err("bridge scene has no bodies".into());
        }
        if !(self.world_scaling.is_finite() && self.world_scaling > 0.0) {
            return Err(format!("invalid world_scaling {}", self.world_scaling));
        }
        if !(self.frame_dt.is_finite() && self.frame_dt > 0.0) {
            return Err(format!("invalid frame_dt {}", self.frame_dt));
        }
        for (i, body) in self.bodies.iter().enumerate() {
            if body.vertices.is_empty() {
                return Err(format!("body {i} has no vertices"));
            }
            if !(body.density.is_finite() && body.density > 0.0) {
                return Err(format!("body {i} has invalid density {}", body.density));
            }
            if !(body.volume.is_finite() && body.volume > 0.0) {
                return Err(format!("body {i} has invalid volume {}", body.volume));
            }
            for t in &body.triangles {
                if t.iter().any(|&v| v as usize >= body.vertices.len()) {
                    return Err(format!("body {i} has a triangle index out of range"));
                }
            }
            for t in &body.tetrahedra {
                if t.iter().any(|&v| v as usize >= body.vertices.len()) {
                    return Err(format!("body {i} has a tetrahedron index out of range"));
                }
            }
        }
        for (i, joint) in self.joints.iter().enumerate() {
            for body in [joint.body_a, joint.body_b] {
                if body as usize >= self.bodies.len() {
                    return Err(format!("joint {i} references missing body {body}"));
                }
            }
            ppf_cts_joints::abi::resolve(joint, self.world_scaling as f64)
                .map_err(|e| format!("joint {i}: {e:?}"))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ppf_cts_joints::abi::{
        PpfMmsAxisSpringV1, PpfMmsJointSpring6DofV1, BODY_KIND_DYNAMIC,
        COORDINATE_MODEL_BULLET_EULER_XYZ, FLAG_COLLIDE_CONNECTED, FLAG_ENABLED,
        FLAG_USE_LINEAR_FRAME_A,
        JOINT_SIZE, JOINT_VERSION,
    };
    use ppf_cts_joints::record::{
        DEFAULT_ANGULAR_LIMIT_WEIGHT, DEFAULT_LINEAR_LIMIT_WEIGHT, MODE_FREE,
    };

    fn identity_frame() -> [f32; 16] {
        [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
         0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    }

    fn free_joint(body_a: u32, body_b: u32) -> PpfMmsJointSpring6DofV1 {
        let axis = PpfMmsAxisSpringV1 {
            mode: MODE_FREE,
            lower: 0.0,
            upper: 0.0,
            spring_enabled: 0,
            stiffness: 0.0,
            damping: 0.0,
            equilibrium: 0.0,
            reserved: 0,
        };
        PpfMmsJointSpring6DofV1 {
            header_size: JOINT_SIZE,
            version: JOINT_VERSION,
            body_a,
            body_b,
            body_a_kind: BODY_KIND_DYNAMIC,
            body_b_kind: BODY_KIND_DYNAMIC,
            flags: FLAG_ENABLED | FLAG_COLLIDE_CONNECTED | FLAG_USE_LINEAR_FRAME_A,
            coordinate_model: COORDINATE_MODEL_BULLET_EULER_XYZ,
            frame_a: identity_frame(),
            frame_b: identity_frame(),
            linear: [axis; 3],
            angular: [axis; 3],
            limit_weight_linear: DEFAULT_LINEAR_LIMIT_WEIGHT,
            limit_weight_angular: DEFAULT_ANGULAR_LIMIT_WEIGHT,
            reserved: [0; 2],
        }
    }

    #[test]
    fn two_box_scene_builds_the_authoring_path_without_files() {
        let mut spec = BridgeScene::two_box_scene();
        spec.joints.push(free_joint(0, 1));
        let mut scene = crate::scene::Scene::from_bridge(&spec)
            .expect("in-memory two-box scene must build");
        assert_eq!(scene.bridge_joints.len(), 1);
        assert_eq!(scene.bridge_joints[0].body_a, 0);
        assert_eq!(scene.bridge_joints[0].body_b, 1);

        let mesh = scene.make_mesh();
        assert_eq!(mesh.vertex.ncols(), 16);
        assert_eq!(mesh.mesh.mesh.face.ncols(), 24);

        let face_area = crate::triutils::face_areas(&mesh.vertex, &mesh.mesh.mesh.face);
        let tet_volume = crate::triutils::tet_volumes(&mesh.vertex, &mesh.mesh.mesh.tet);
        let props = scene.make_props(&mesh, &face_area, &tet_volume);
        assert_eq!(props.face.len(), 24);
        assert_eq!(props.face_params.len(), 1);
        assert_eq!(props.face_params[0].model, crate::data::Model::Pdrd);

        let constraint = scene.make_constraint(0.0, 0.0);
        assert_eq!(constraint.fix.size, 0);
        assert_eq!(constraint.pull.size, 0);

        let dataset = crate::cli::fresh_authority_dataset(&mut scene);
        assert_eq!(dataset.vertex.curr.size, 16);
        assert_eq!(dataset.mesh.mesh.face.size, 24);
        assert_eq!(dataset.prop.pdrd_body.size, 2);
        assert_eq!(dataset.prop.face.size, 24);
    }
}
