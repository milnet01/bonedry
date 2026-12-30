use crate::cloth::{ClothGarment3D, GroomCurves3D};
use crate::gamedev::{EquippedProp3D, Socket3D};
use crate::math::{Mat3, Quat, Transform, Vec3};
use crate::mesh::TriMesh;
use serde::{Deserialize, Serialize};
use std::collections::{HashSet, VecDeque};
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct LinkId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct JointId(pub usize);

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MassProperties {
    pub mass: f64,
    pub volume: f64,
    pub density: f64,
    /// Center of mass in the link's local frame.
    pub com_local: Vec3,
    /// Exact 3x3 symmetric inertia tensor about CoM, expressed in the link's local frame.
    pub inertia_com: Mat3,
    /// Principal moments of inertia (Ix, Iy, Iz) in principal-axis frame.
    pub diag_inertia: Vec3,
    /// Rotation from principal-axis frame to link local frame (det(R) = +1).
    pub principal_quat: Quat,
    /// Maximum vertex distance from `com_local` (used for Rotational CA swept CCD).
    pub max_radius_from_com: f64,
    pub watertight: bool,
    pub winding_inverted: bool,
}

impl Default for MassProperties {
    fn default() -> Self {
        Self {
            mass: 1.0,
            volume: 1e-3,
            density: 1000.0,
            com_local: Vec3::ZERO,
            inertia_com: Mat3::from_diagonal(Vec3::splat(1e-3)),
            diag_inertia: Vec3::splat(1e-3),
            principal_quat: Quat::IDENTITY,
            max_radius_from_com: 0.1,
            watertight: true,
            winding_inverted: false,
        }
    }
}

/// Skinning deformation mode used for software preview & evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DeformMode {
    Lbs,
    Dqs,
    Cor,
}

impl Default for DeformMode {
    fn default() -> Self {
        Self::Cor
    }
}

/// Skinned organic mesh bound to up to 4 skeletal bones per vertex (glTF 2.0 compatible)
/// with optional Le & Hodgins (2016) precomputed Centers of Rotation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SkinnedMesh {
    pub name: String,
    #[serde(skip)]
    pub mesh: Arc<TriMesh>,
    pub rest_world: Transform,
    /// Ordered skeleton bone links indexed by `joints[v][k]`.
    pub joint_links: Vec<LinkId>,
    /// Inverse bind transforms (`bone_rest_world^-1 * mesh_rest_world`) per joint in `joint_links`.
    pub inverse_bind_transforms: Vec<Transform>,
    /// Per-vertex up to 4 bone indices into `joint_links` (glTF `JOINTS_0`).
    pub joints: Vec<[u16; 4]>,
    /// Per-vertex normalized weights summing to 1.0 (glTF `WEIGHTS_0`).
    pub weights: Vec<[f32; 4]>,
    /// Optional Le & Hodgins (2016) precomputed optimal centers of rotation in mesh local space.
    pub cor_centers: Option<Vec<Vec3>>,
    pub deform_mode: DeformMode,
}

/// Clean Milestone 2 extension seam: Rigid in M1, Skinned (GVB / BoneHeat / CoR) in M2.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum SkinBinding {
    Rigid {
        link_id: LinkId,
    },
    Skinned {
        joints: Vec<[u16; 4]>,
        weights: Vec<[f32; 4]>,
        cor_centers: Option<Vec<Vec3>>,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Link {
    pub id: LinkId,
    pub name: String,
    #[serde(skip)]
    pub mesh: Option<Arc<TriMesh>>,
    /// Optional per-part convex collision hulls (e.g. `UCX_<part>_<idx>` from Hullyeah / Forma / UE).
    #[serde(skip)]
    pub collision_hulls: Vec<Arc<TriMesh>>,
    /// Optional per-part LOD meshes (e.g. `<part>_LOD1`, `<part>_LOD2` from Hullyeah).
    #[serde(skip)]
    pub lod_meshes: Vec<(u8, Arc<TriMesh>)>,
    pub rest_world: Transform,
    /// Optional bone tail offset in link local frame (for skeletal bones & GVB bone-segment rasterization).
    pub bone_tail_local: Option<Vec3>,
    pub inertial: MassProperties,
    pub is_static: bool,
    pub tags: Vec<String>,
    pub skin: SkinBinding,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum JointKind {
    Fixed,
    Hinge {
        /// Unit axis in parent local frame.
        axis: Vec3,
        /// Optional angular limits in radians `(lo, hi)`.
        range: Option<(f64, f64)>,
    },
    Slider {
        /// Unit axis in parent local frame.
        axis: Vec3,
        /// Optional stroke limits in meters `(lo, hi)`.
        range: Option<(f64, f64)>,
    },
    Ball {
        /// Maximum swing cone half-angle in radians.
        swing_limit: Option<f64>,
        /// Optional twist range around axis in radians `(lo, hi)`.
        twist_limit: Option<(f64, f64)>,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Joint {
    pub id: JointId,
    pub name: String,
    pub parent: LinkId,
    pub child: LinkId,
    pub kind: JointKind,
    /// Anchor position in parent link's local frame.
    pub anchor_parent: Vec3,
    /// Anchor position in child link's local frame.
    pub anchor_child: Vec3,
    /// Joint axis in parent local frame (for Hinge/Slider/Ball reference).
    pub axis_parent: Vec3,
    /// Joint axis in child local frame (aligned with `axis_parent` at rest).
    pub axis_child: Vec3,
    /// Reference axis perpendicular to `axis_parent` in parent local frame.
    pub ref_parent: Vec3,
    /// Reference axis perpendicular to `axis_child` in child local frame.
    pub ref_child: Vec3,
    /// Relative rest orientation `q_parent_rest^-1 * q_child_rest`.
    pub rest_rel_rot: Quat,
    pub damping: f64,
    pub armature: f64,
    pub max_torque: Option<f64>,
    pub is_loop_closure: bool,
}

impl Joint {
    /// How far a hinge is turned from rest (radians, within half a turn) or a slider is out (metres), read from the
    /// poses of its two links.
    pub fn value_at(&self, parent: &Transform, child: &Transform) -> f64 {
        let axis = parent.rot.rotate_vec3(self.axis_parent);
        if matches!(self.kind, JointKind::Slider { .. }) {
            return (child.transform_point(self.anchor_child) - parent.transform_point(self.anchor_parent)).dot(axis);
        }
        let flat = |v: Vec3| (v - axis * v.dot(axis)).normalize_or_zero();
        let (from, to) = (flat(parent.rot.rotate_vec3(self.ref_parent)), flat(child.rot.rotate_vec3(self.ref_child)));
        from.cross(to).dot(axis).atan2(from.dot(to))
    }

    /// How far a ball joint is twisted between two turns of its parts, in radians; `None` where it swung right over.
    ///
    /// It is the turn about the child's axis that is left when the swing, the shortest turn that takes one axis to the
    /// other, is taken off. The IK limit, the solver and the lint all hold a joint to this.
    pub fn ball_twist(&self, parent: Quat, child: Quat) -> Option<f64> {
        let (a, b) = (parent.rotate_vec3(self.axis_parent), child.rotate_vec3(self.axis_child));
        let near = 1.0 + a.dot(b);
        if near < 1e-9 {
            return None;
        }
        let from = parent.rotate_vec3(self.ref_parent);
        let swung = from - (a + b) * (b.dot(from) / near);
        let to = child.rotate_vec3(self.ref_child);
        Some(swung.cross(to).dot(b).atan2(swung.dot(to)))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum EqualityConstraint {
    Connect {
        name: String,
        link_a: LinkId,
        anchor_a: Vec3,
        link_b: LinkId,
        anchor_b: Vec3,
        compliance: f64,
    },
    Weld {
        name: String,
        link_a: LinkId,
        anchor_a: Vec3,
        link_b: LinkId,
        anchor_b: Vec3,
        rel_rot: Quat,
        compliance: f64,
    },
    GearCouple {
        name: String,
        master_joint: JointId,
        slave_joint: JointId,
        /// Ratio `rho` such that `(theta_slave - theta_slave0) = rho * (theta_master - theta_master0)`.
        ratio: f64,
        phase_offset: f64,
        compliance: f64,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PistonSpec {
    pub name: String,
    pub base_link: LinkId,
    pub base_anchor: Vec3,
    pub target_link: LinkId,
    pub target_anchor: Vec3,
    pub cylinder_link: LinkId,
    pub rod_link: LinkId,
    pub stroke_range: (f64, f64),
    pub compliance: f64,
}

impl PistonSpec {
    /// False for a piston that was drawn in 2D: its cylinder is its base and its rod its target.
    pub fn has_halves(&self) -> bool {
        self.cylinder_link != self.base_link && self.rod_link != self.target_link
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TendonSpec {
    pub name: String,
    pub via_sites: Vec<(LinkId, Vec3)>,
    pub stiffness: f64,
    pub damping: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ActuatorSpec {
    pub name: String,
    pub joint: JointId,
    pub gear: f64,
    pub ctrl_range: Option<(f64, f64)>,
    pub kp: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RigGraph {
    pub name: String,
    pub root: LinkId,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub equalities: Vec<EqualityConstraint>,
    pub pistons: Vec<PistonSpec>,
    pub tendons: Vec<TendonSpec>,
    pub actuators: Vec<ActuatorSpec>,
    pub contact_excludes: Vec<(LinkId, LinkId)>,
    /// Milestone 2 organic skinned meshes bound to `links` bones.
    pub skinned_meshes: Vec<SkinnedMesh>,
    /// 3D XPBD cloth garments attached to rig links.
    #[serde(default)]
    pub cloths: Vec<ClothGarment3D>,
    /// Guide-driven 3D hair/fur grooms (`UsdGeomBasisCurves`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub grooms: Vec<GroomCurves3D>,
    /// Named weapon/prop/VFX attachment sockets bound to rig links.
    #[serde(default)]
    pub sockets: Vec<Socket3D>,
    /// Visual/physical weapon & prop meshes equipped onto sockets.
    #[serde(default)]
    pub equipped_props: Vec<EquippedProp3D>,
}

impl RigGraph {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            root: LinkId(0),
            links: Vec::new(),
            joints: Vec::new(),
            equalities: Vec::new(),
            pistons: Vec::new(),
            tendons: Vec::new(),
            actuators: Vec::new(),
            contact_excludes: Vec::new(),
            skinned_meshes: Vec::new(),
            cloths: Vec::new(),
            grooms: Vec::new(),
            sockets: Vec::new(),
            equipped_props: Vec::new(),
        }
    }

    /// Add a skeletal bone defined by world-space `head` and `tail` positions and optional semantic tag.
    pub fn add_bone_world(
        &mut self,
        name: impl Into<String>,
        parent: Option<LinkId>,
        head_world: Vec3,
        tail_world: Vec3,
        tag: Option<String>,
    ) -> LinkId {
        self.bone_world(name.into(), parent, head_world, tail_world, tag)
    }

    /// `add_bone_world` for every kind of name, so that the program holds it only once.
    fn bone_world(
        &mut self,
        name: String,
        parent: Option<LinkId>,
        head_world: Vec3,
        tail_world: Vec3,
        tag: Option<String>,
    ) -> LinkId {
        let dir = tail_world - head_world;
        let len = dir.length().max(1e-4);
        let rot = if dir.length_sq() > 1e-12 {
            Quat::from_rotation_arc(Vec3::Z, dir / len)
        } else {
            Quat::IDENTITY
        };
        let id = LinkId(self.links.len());
        let is_root = parent.is_none() && self.links.is_empty();
        let mut tags = Vec::new();
        if let Some(t) = tag {
            tags.push(t);
        }
        self.links.push(Link {
            id,
            name,
            mesh: None,
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            rest_world: Transform::from_pos_rot(head_world, rot),
            bone_tail_local: Some(Vec3::new(0.0, 0.0, len)),
            inertial: MassProperties {
                mass: 1.0,
                com_local: Vec3::new(0.0, 0.0, 0.5 * len),
                max_radius_from_com: 0.5 * len,
                ..MassProperties::default()
            },
            is_static: is_root,
            tags,
            skin: SkinBinding::Rigid { link_id: id },
        });
        if is_root {
            self.root = id;
        }
        if let Some(pid) = parent {
            let jname = format!("j_{}", self.links[id.0].name);
            self.add_joint_world(
                jname,
                pid,
                id,
                JointKind::Ball { swing_limit: None, twist_limit: None },
                head_world,
                Vec3::Y,
                0.1,
            );
        }
        id
    }

    /// Return world-space `(head, tail)` segment for a skeletal bone link.
    pub fn bone_segment_world(&self, link_id: LinkId) -> (Vec3, Vec3) {
        let link = &self.links[link_id.0];
        let head = link.rest_world.pos;
        if let Some(tail_loc) = link.bone_tail_local {
            return (head, link.rest_world.transform_point(tail_loc));
        }
        // Fallback: average child joint anchors, or small Z offset
        let mut sum = Vec3::ZERO;
        let mut cnt = 0usize;
        for j in &self.joints {
            if j.parent == link_id && !j.is_loop_closure {
                sum += link.rest_world.transform_point(j.anchor_parent);
                cnt += 1;
            }
        }
        if cnt > 0 {
            let avg = sum / (cnt as f64);
            if (avg - head).length() > 1e-4 {
                return (head, avg);
            }
        }
        (head, head + link.rest_world.transform_dir(Vec3::Z) * 0.1)
    }

    /// Where on `link`, in its own frame, the joint sits that holds it to the link above. A bone starts there; a part
    /// of an assembly is placed by its middle.
    pub fn held_at(&self, link: LinkId) -> Vec3 {
        self.joints.iter().find(|j| j.child == link && !j.is_loop_closure).map_or(Vec3::ZERO, |j| j.anchor_child)
    }

    /// Where `link` ends, in its own frame: a bone at its tail, a part of an assembly as far past its middle as its
    /// joint is before it, and a node of a loaded model where the next one is held. `None` when nothing tells.
    pub fn far_end(&self, link: LinkId) -> Option<Vec3> {
        let held = self.held_at(link);
        let next = || self.joints.iter().filter(|j| j.parent == link && !j.is_loop_closure).map(|j| j.anchor_parent).find(|a| a.length_sq() > 1e-8);
        self.links[link.0].bone_tail_local.or((held.length_sq() > 1e-8).then_some(-held)).or_else(next)
    }

    /// Find all links carrying semantic `tag` (e.g. `"leg_L"`, `"foot_R"`, `"tail"`).
    pub fn links_with_tag(&self, tag: &str) -> Vec<LinkId> {
        self.links
            .iter()
            .filter(|l| l.tags.iter().any(|t| t == tag))
            .map(|l| l.id)
            .collect()
    }

    pub fn link_by_name(&self, name: &str) -> Option<&Link> {
        self.links.iter().find(|l| l.name == name)
    }

    pub fn link_id(&self, name: &str) -> Option<LinkId> {
        self.link_by_name(name).map(|l| l.id)
    }

    pub fn joint_by_name(&self, name: &str) -> Option<&Joint> {
        self.joints.iter().find(|j| j.name == name)
    }

    pub fn joint_id(&self, name: &str) -> Option<JointId> {
        self.joint_by_name(name).map(|j| j.id)
    }

    /// Add a joint defined by world-space `anchor_world` and `axis_world` at rest pose.
    #[allow(clippy::too_many_arguments)]
    pub fn add_joint_world(
        &mut self,
        name: impl Into<String>,
        parent: LinkId,
        child: LinkId,
        kind: JointKind,
        anchor_world: Vec3,
        axis_world: Vec3,
        damping: f64,
    ) -> JointId {
        self.joint_world(name.into(), parent, child, kind, anchor_world, axis_world, damping)
    }

    /// `add_joint_world` for every kind of name, so that the program holds it only once.
    #[allow(clippy::too_many_arguments)]
    fn joint_world(
        &mut self,
        name: String,
        parent: LinkId,
        child: LinkId,
        kind: JointKind,
        anchor_world: Vec3,
        axis_world: Vec3,
        damping: f64,
    ) -> JointId {
        let p_tf = self.links[parent.0].rest_world;
        let c_tf = self.links[child.0].rest_world;
        let p_inv = p_tf.inverse_rigid();
        let c_inv = c_tf.inverse_rigid();

        let anchor_parent = p_inv.transform_point(anchor_world);
        let anchor_child = c_inv.transform_point(anchor_world);
        let axis_w = axis_world.normalize_or_zero();
        let axis_w = if axis_w.length_sq() < 0.5 { Vec3::Z } else { axis_w };
        let ref_w = axis_w.any_orthogonal();

        let axis_parent = p_inv.transform_dir(axis_w).normalize_or_zero();
        let axis_child = c_inv.transform_dir(axis_w).normalize_or_zero();
        let ref_parent = p_inv.transform_dir(ref_w).normalize_or_zero();
        let ref_child = c_inv.transform_dir(ref_w).normalize_or_zero();
        let rest_rel_rot = p_tf.rot.conjugate().mul(c_tf.rot).normalize();

        // Rewrite local axis inside JointKind for consistency.
        let kind_local = match kind {
            JointKind::Fixed => JointKind::Fixed,
            JointKind::Hinge { range, .. } => JointKind::Hinge { axis: axis_parent, range },
            JointKind::Slider { range, .. } => JointKind::Slider { axis: axis_parent, range },
            JointKind::Ball { swing_limit, twist_limit } => {
                JointKind::Ball { swing_limit, twist_limit }
            }
        };

        // Joints that hold one another in a ring have no first one: whoever follows them upwards never arrives.
        let above = |l: &LinkId| self.joints.iter().find(|j| j.child == *l && !j.is_loop_closure).map(|j| j.parent);
        let holds_some = self.joints.iter().any(|j| j.parent == child);
        let closes_ring = parent == child || holds_some && std::iter::successors(Some(parent), above).any(|l| l == child);
        let is_loop_closure = closes_ring || child == self.root || self.joints.iter().any(|j| j.child == child);

        let id = JointId(self.joints.len());
        self.joints.push(Joint {
            id,
            name,
            parent,
            child,
            kind: kind_local,
            anchor_parent,
            anchor_child,
            axis_parent,
            axis_child,
            ref_parent,
            ref_child,
            rest_rel_rot,
            damping,
            armature: 0.0,
            max_torque: None,
            is_loop_closure,
        });
        self.add_contact_exclude(parent, child);
        id
    }

    pub fn add_contact_exclude(&mut self, a: LinkId, b: LinkId) {
        let pair = if a.0 <= b.0 { (a, b) } else { (b, a) };
        if !self.contact_excludes.contains(&pair) {
            self.contact_excludes.push(pair);
        }
    }

    pub fn is_contact_excluded(&self, a: LinkId, b: LinkId) -> bool {
        if a == b {
            return true;
        }
        let pair = if a.0 <= b.0 { (a, b) } else { (b, a) };
        self.contact_excludes.contains(&pair)
    }

    /// Move the whole rest pose by the rigid `by`: links, skinned meshes with their bind pose,
    /// cloth and hair. Whatever is stored in a link's own frame moves with the link.
    pub fn turn(&mut self, by: &Transform) {
        for l in &mut self.links {
            l.rest_world = by.compose(&l.rest_world);
        }
        for sm in &mut self.skinned_meshes {
            // glTF ignores a skinned mesh's own transform, so the vertices take it and the turn.
            let world = by.compose(&std::mem::take(&mut sm.rest_world));
            sm.mesh = Arc::new(sm.mesh.transformed(&world));
            for (ib, l) in sm.inverse_bind_transforms.iter_mut().zip(&sm.joint_links) {
                *ib = self.links[l.0].rest_world.inverse_rigid();
            }
            for c in sm.cor_centers.iter_mut().flatten() {
                *c = world.transform_point(*c);
            }
        }
        let cloth = self.cloths.iter_mut().map(|c| &mut c.rest_positions);
        for p in cloth.chain(self.grooms.iter_mut().flat_map(|g| &mut g.guide_rest_cvs)).flatten() {
            *p = by.transform_point(*p);
        }
    }

    /// How far apart the farthest two points are that a loop joint, connect or weld should hold together,
    /// with each link where `pose` puts it.
    pub fn loop_gap(&self, pose: impl Fn(LinkId) -> Transform) -> f64 {
        let loops = self.joints.iter().filter(|j| j.is_loop_closure && !matches!(j.kind, JointKind::Slider { .. }));
        let pins = self.equalities.iter().filter_map(|e| match e {
            EqualityConstraint::Connect { link_a, anchor_a, link_b, anchor_b, .. }
            | EqualityConstraint::Weld { link_a, anchor_a, link_b, anchor_b, .. } => Some((*link_a, *anchor_a, *link_b, *anchor_b)),
            EqualityConstraint::GearCouple { .. } => None,
        });
        loops
            .map(|j| (j.parent, j.anchor_parent, j.child, j.anchor_child))
            .chain(pins)
            .map(|(a, at_a, b, at_b)| (pose(a).transform_point(at_a) - pose(b).transform_point(at_b)).length())
            .fold(0.0, f64::max)
    }

    /// Make the rig `factor` times as large, of the same material. Joints, motors and tendons grow as strong
    /// as the new weight needs: a weight grows with the cube of the size, a turning force with its fourth power.
    pub fn scale_by(&mut self, factor: f64) {
        let resize = |mesh: &mut Arc<TriMesh>| Arc::make_mut(mesh).scale_by(factor);
        let (weight, time) = (factor.powi(3), factor.sqrt());
        for l in &mut self.links {
            l.rest_world.pos *= factor;
            if let Some(tail) = &mut l.bone_tail_local {
                *tail *= factor;
            }
            l.mesh.iter_mut().chain(&mut l.collision_hulls).chain(l.lod_meshes.iter_mut().map(|(_, m)| m)).for_each(resize);
            if let SkinBinding::Skinned { cor_centers: Some(centers), .. } = &mut l.skin {
                centers.iter_mut().for_each(|c| *c *= factor);
            }
            let body = &mut l.inertial;
            body.mass *= weight;
            body.volume *= weight;
            body.com_local *= factor;
            body.inertia_com = body.inertia_com.scale(factor.powi(5));
            body.diag_inertia *= factor.powi(5);
            body.max_radius_from_com *= factor;
        }
        // How far a softness in m/N gives under a weight that has grown.
        let give = factor / weight;
        let mut travels = Vec::with_capacity(self.joints.len());
        for j in &mut self.joints {
            j.anchor_parent *= factor;
            j.anchor_child *= factor;
            // A slider's force and travel; a turning joint's torque and angle.
            let (force, travel) = match &mut j.kind {
                JointKind::Slider { range, .. } => {
                    *range = range.map(|(lo, hi)| (lo * factor, hi * factor));
                    (weight, factor)
                }
                _ => (weight * factor, 1.0),
            };
            j.max_torque = j.max_torque.map(|t| t * force);
            j.damping *= force * time / travel;
            j.armature *= force * factor / travel;
            for a in self.actuators.iter_mut().filter(|a| a.joint == j.id) {
                a.kp *= force / travel;
                a.ctrl_range = a.ctrl_range.map(|(lo, hi)| (lo * travel, hi * travel));
            }
            travels.push(travel);
        }
        for e in &mut self.equalities {
            match e {
                EqualityConstraint::Connect { anchor_a, anchor_b, compliance, .. } | EqualityConstraint::Weld { anchor_a, anchor_b, compliance, .. } => {
                    *anchor_a *= factor;
                    *anchor_b *= factor;
                    *compliance *= give;
                }
                EqualityConstraint::GearCouple { master_joint, slave_joint, ratio, phase_offset, .. } => {
                    *ratio *= travels[slave_joint.0] / travels[master_joint.0];
                    *phase_offset *= travels[slave_joint.0];
                }
            }
        }
        for p in &mut self.pistons {
            p.base_anchor *= factor;
            p.target_anchor *= factor;
            p.stroke_range = (p.stroke_range.0 * factor, p.stroke_range.1 * factor);
            p.compliance *= give;
        }
        for t in &mut self.tendons {
            t.via_sites.iter_mut().for_each(|(_, site)| *site *= factor);
            t.stiffness *= weight / factor;
            t.damping *= weight / factor * time;
        }
        for sm in &mut self.skinned_meshes {
            sm.rest_world.pos *= factor;
            resize(&mut sm.mesh);
            sm.inverse_bind_transforms.iter_mut().for_each(|ib| ib.pos *= factor);
            sm.cor_centers.iter_mut().flatten().for_each(|c| *c *= factor);
        }
        for c in &mut self.cloths {
            c.rest_positions.iter_mut().for_each(|p| *p *= factor);
            c.pins.iter_mut().for_each(|pin| pin.local_offset *= factor);
            c.material.thickness *= factor;
        }
        for g in &mut self.grooms {
            g.guide_roots_local.iter_mut().chain(g.guide_rest_cvs.iter_mut().flatten()).for_each(|p| *p *= factor);
            g.width_root *= factor;
            g.width_tip *= factor;
            g.material.thickness *= factor;
        }
        self.sockets.iter_mut().for_each(|s| s.local_offset *= factor);
        for p in &mut self.equipped_props {
            p.local_offset *= factor;
            resize(&mut p.mesh);
            p.base_local *= factor;
            p.tip_local *= factor;
            p.offhand_grip_local.iter_mut().for_each(|g| *g *= factor);
        }
    }

    /// Which links never move: each static one, and all that fixed joints hang from it.
    #[must_use]
    pub fn held_still(&self) -> Vec<bool> {
        let mut still: Vec<bool> = self.links.iter().map(|l| l.is_static).collect();
        let mut waiting: Vec<LinkId> = self.links.iter().filter(|l| l.is_static).map(|l| l.id).collect();
        while let Some(id) = waiting.pop() {
            for j in self.joints.iter().filter(|j| j.parent == id && matches!(j.kind, JointKind::Fixed)) {
                if !std::mem::replace(&mut still[j.child.0], true) {
                    waiting.push(j.child);
                }
            }
        }
        still
    }

    pub fn total_mass(&self) -> f64 {
        self.links.iter().map(|l| l.inertial.mass).sum()
    }

    /// The joints that hold each figure together, from its root outwards (`self.root` first), and the
    /// joints left over, which close a loop.
    pub fn partition_spanning_tree(&self) -> (Vec<JointId>, Vec<JointId>) {
        let mut visited = HashSet::new();
        let mut queue = VecDeque::new();
        let mut tree_joints = Vec::new();
        let mut loop_joints = Vec::new();
        let mut used_joint = vec![false; self.joints.len()];

        // The root's tree comes first, then every figure not joined to it; a link in a ring off the root starts one last.
        let mut held = vec![false; self.links.len()];
        self.joints.iter().for_each(|j| held[j.child.0] = true);
        let ids = || self.links.iter().map(|l| l.id);
        let starts: Vec<LinkId> = ids().filter(|&l| l == self.root).chain(ids().filter(|l| !held[l.0])).chain(ids()).collect();
        for start in starts {
            if !visited.insert(start) {
                continue;
            }
            queue.push_back(start);
            while let Some(u) = queue.pop_front() {
                for j in &self.joints {
                    if !used_joint[j.id.0] && j.parent == u && visited.insert(j.child) {
                        queue.push_back(j.child);
                        used_joint[j.id.0] = true;
                        tree_joints.push(j.id);
                    }
                }
            }
        }

        for j in &self.joints {
            if !used_joint[j.id.0] {
                loop_joints.push(j.id);
            }
        }
        (tree_joints, loop_joints)
    }
}
