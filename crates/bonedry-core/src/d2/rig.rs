use crate::d2::cloth::ClothGarment2D;
use crate::d2::math::{angle_diff, Rot2, Transform2D, Vec2};
use crate::gamedev::{EquippedProp2D, Socket2D};
use crate::d2::shape::{Mesh2D, Shape2D};
use crate::rig::{JointId, LinkId};
use serde::{Deserialize, Serialize};
use std::collections::{HashSet, VecDeque};
use std::sync::Arc;

/// Exact 2D rigid-body inertial properties (areal density in kg/m², scalar polar inertia `I_z`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MassProps2D {
    pub mass: f64,
    pub area: f64,
    pub density: f64,
    /// Center of mass in link-local coordinates.
    pub com_local: Vec2,
    /// Scalar moment of inertia `I_z` about `com_local` (kg·m²).
    pub inertia_z: f64,
    /// Maximum vertex/collider distance from `com_local` (used by 2D RCA swept CCD).
    pub max_radius_from_com: f64,
}

impl Default for MassProps2D {
    fn default() -> Self {
        Self {
            mass: 1.0,
            area: 0.01,
            density: 100.0,
            com_local: Vec2::ZERO,
            inertia_z: 1e-3,
            max_radius_from_com: 0.1,
        }
    }
}

/// 2D skeletal mesh deformation mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum DeformMode2D {
    Lbs,
    DualComplex,
    #[default]
    Cor,
}

/// 2D deformable mesh bound to up to 4 skeletal bones per vertex.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SkinnedMesh2D {
    pub name: String,
    #[serde(skip)]
    pub mesh: Arc<Mesh2D>,
    pub rest_world: Transform2D,
    pub joint_links: Vec<LinkId>,
    pub inverse_bind_transforms: Vec<Transform2D>,
    pub joints: Vec<[u16; 4]>,
    pub weights: Vec<[f32; 4]>,
    /// Optional 2D Le & Hodgins (2016) optimal centers of rotation in mesh-local space.
    pub cor_centers: Option<Vec<Vec2>>,
    pub z_order: i32,
    pub deform_mode: DeformMode2D,
}

/// A 2D rigid body or skeletal bone inside a [`Rig2D`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Link2D {
    pub id: LinkId,
    pub name: String,
    #[serde(skip)]
    pub mesh: Option<Arc<Mesh2D>>,
    pub colliders: Vec<Shape2D>,
    pub rest_world: Transform2D,
    /// Optional bone length along local `+X` (Spine/Godot 2D bone convention).
    pub bone_length: Option<f64>,
    /// Painter's draw-order layer (higher draws in front).
    pub z_order: i32,
    pub inertial: MassProps2D,
    pub is_static: bool,
    pub restitution: f64,
    pub friction: f64,
    pub inherit_rotation: bool,
    pub inherit_scale: bool,
    pub tags: Vec<String>,
}

/// 2D kinematic and physics joint types.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum JointKind2D {
    Fixed,
    Revolute {
        /// Optional angular limits in radians `(lo, hi)`.
        range: Option<(f64, f64)>,
    },
    Prismatic {
        /// Unit slide axis in parent-local space.
        axis: Vec2,
        /// Optional stroke limits in meters `(lo, hi)`.
        range: Option<(f64, f64)>,
    },
    Distance {
        min: f64,
        max: f64,
        compliance: f64,
    },
    Spring {
        rest_len: f64,
        stiffness: f64,
        damping: f64,
    },
    Wheel {
        /// Unit suspension axis in parent-local space.
        axis: Vec2,
        suspension_stiffness: f64,
        suspension_damping: f64,
        range: Option<(f64, f64)>,
    },
    Weld {
        compliance: f64,
    },
}

/// A joint connecting two [`Link2D`] bodies in `SE(2)`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Joint2D {
    pub id: JointId,
    pub name: String,
    pub parent: LinkId,
    pub child: LinkId,
    pub kind: JointKind2D,
    pub anchor_parent: Vec2,
    pub anchor_child: Vec2,
    pub axis_parent: Vec2,
    pub axis_child: Vec2,
    /// Relative rest angle `wrap(child_angle - parent_angle)`.
    pub rest_rel_angle: f64,
    pub damping: f64,
    pub max_torque: Option<f64>,
    pub is_loop_closure: bool,
}

impl Joint2D {
    /// How far the joint may turn or slide.
    #[must_use]
    pub fn range(&self) -> Option<(f64, f64)> {
        match self.kind {
            JointKind2D::Revolute { range } | JointKind2D::Prismatic { range, .. } | JointKind2D::Wheel { range, .. } => range,
            _ => None,
        }
    }

    /// True for a joint that slides along its axis.
    #[must_use]
    pub fn slides(&self) -> bool {
        matches!(self.kind, JointKind2D::Prismatic { .. } | JointKind2D::Wheel { .. })
    }

    /// -1 while `parent` is turned over compared with its rest pose, as in a mirrored figure, else 1.
    /// There the joint turns the other way round.
    #[must_use]
    pub fn side(&self, rig: &Rig2D, parent: &Transform2D) -> f64 {
        if parent.is_flipped() == rig.links[self.parent.0].rest_world.is_flipped() { 1.0 } else { -1.0 }
    }

    /// The way the joint slides, in the world.
    #[must_use]
    pub fn axis_world(&self, rig: &Rig2D, parent: &Transform2D) -> Vec2 {
        let (now, rest) = (parent.scale, rig.links[self.parent.0].rest_world.scale);
        // A bone may be turned over along either of its own axes.
        let way = |now: f64, rest: f64| if now * rest < 0.0 { -1.0 } else { 1.0 };
        let axis = Vec2::new(way(now.x, rest.x) * self.axis_parent.x, way(now.y, rest.y) * self.axis_parent.y);
        parent.rot.rotate(axis).normalize_or_zero()
    }

    /// How far the joint is turned from rest (radians, whole turns not taken off) or slid along its axis (metres),
    /// read from the poses of its two links.
    #[must_use]
    pub fn value_at(&self, rig: &Rig2D, parent: &Transform2D, child: &Transform2D) -> f64 {
        if self.slides() {
            let apart = child.transform_point(self.anchor_child) - parent.transform_point(self.anchor_parent);
            return apart.dot(self.axis_world(rig, parent));
        }
        let held = &rig.links[self.child.0];
        if !held.inherit_rotation {
            // Such a bone keeps its own direction, whichever way its parent turns.
            let side = self.side(rig, parent);
            let rest = if side < 0.0 { held.rest_world.mirrored() } else { held.rest_world };
            return side * (child.rot.angle() - rest.rot.angle());
        }
        self.side(rig, parent) * (child.rot.angle() - parent.rot.angle()) - self.rest_rel_angle
    }
}

/// Closed-loop and coupled 2D mechanical constraints.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum EqualityConstraint2D {
    PinConnect {
        name: String,
        link_a: LinkId,
        anchor_a: Vec2,
        link_b: LinkId,
        anchor_b: Vec2,
        compliance: f64,
    },
    WeldConnect {
        name: String,
        link_a: LinkId,
        anchor_a: Vec2,
        link_b: LinkId,
        anchor_b: Vec2,
        rel_angle: f64,
        compliance: f64,
    },
    GearCouple {
        name: String,
        master_joint: JointId,
        slave_joint: JointId,
        ratio: f64,
        phase_offset: f64,
        compliance: f64,
    },
    Piston {
        name: String,
        base_link: LinkId,
        base_anchor: Vec2,
        target_link: LinkId,
        target_anchor: Vec2,
        cylinder_link: LinkId,
        rod_link: LinkId,
        stroke_range: (f64, f64),
        compliance: f64,
    },
}

/// Solver kind for declarative 2D IK constraints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum IkSolver2DKind {
    #[default]
    TwoBone,
    Fabrik,
    Sdls,
}

/// Declarative 2D IK constraint (exported natively to Spine/Godot2D and evaluated by solvers).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IkConstraint2D {
    pub name: String,
    pub bones: Vec<LinkId>,
    pub target_world: Vec2,
    /// `+1` for CCW bend, `-1` for CW bend.
    pub bend_dir: i8,
    /// Soft IK knee-pop smoothing distance in meters (`0.0` = crisp analytic).
    pub softness: f64,
    /// Allow bone stretch when target exceeds reach.
    pub stretch: bool,
    pub max_stretch: f64,
    pub mix: f64,
    pub solver: IkSolver2DKind,
}

/// Spacing mode along a 2D spline/path constraint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PathSpacing2D {
    #[default]
    Length,
    Percent,
}

/// 2D spline/path constraint distributing a bone chain along a polyline/cubic curve.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PathConstraint2D {
    pub name: String,
    pub bones: Vec<LinkId>,
    pub points: Vec<Vec2>,
    pub closed: bool,
    pub position_offset: f64,
    pub spacing: PathSpacing2D,
    pub mix: f64,
}

/// 2D aim / copy-transform constraint (Spine/Godot compatible).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TransformConstraint2D {
    pub name: String,
    pub bone: LinkId,
    pub target: LinkId,
    pub pos_mix: f64,
    pub rot_mix: f64,
    pub scale_mix: f64,
    pub aim: bool,
    pub offset_angle: f64,
}

/// Canonical BoneDry 2D Rig Intermediate Representation (`+X` right, `+Y` up, CCW radians).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Rig2D {
    pub name: String,
    pub root: LinkId,
    /// Pixels per meter used when exporting to pixel-space targets (Spine, Godot 2D, SVG).
    pub ppu: f64,
    pub gravity: Vec2,
    /// Optional infinite flat ground plane at `y = ground_y`.
    pub ground_y: Option<f64>,
    pub ground_friction: f64,
    pub ground_restitution: f64,
    pub links: Vec<Link2D>,
    pub joints: Vec<Joint2D>,
    pub equalities: Vec<EqualityConstraint2D>,
    pub ik_constraints: Vec<IkConstraint2D>,
    pub path_constraints: Vec<PathConstraint2D>,
    pub transform_constraints: Vec<TransformConstraint2D>,
    pub contact_excludes: Vec<(LinkId, LinkId)>,
    pub skinned_meshes: Vec<SkinnedMesh2D>,
    /// 2D XPBD cloth garments (flared capes, skirts, scarves, banners) attached to rig links.
    #[serde(default)]
    pub cloths: Vec<ClothGarment2D>,
    /// Named 2D weapon/prop/VFX attachment sockets bound to rig links.
    #[serde(default)]
    pub sockets: Vec<Socket2D>,
    /// Visual/physical 2D weapon & prop meshes equipped onto sockets.
    #[serde(default)]
    pub equipped_props: Vec<EquippedProp2D>,
}

/// One thing that a 2D figure draws.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrawItem2D {
    Link(LinkId),
    /// Index into `skinned_meshes`.
    Skinned(usize),
    /// Index into `cloths`.
    Cloth(usize),
    /// Index into `equipped_props`.
    Prop(usize),
}

impl Rig2D {
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            root: LinkId(0),
            ppu: 100.0,
            gravity: Vec2::new(0.0, -9.81),
            ground_y: None,
            ground_friction: 0.55,
            ground_restitution: 0.15,
            links: Vec::new(),
            joints: Vec::new(),
            equalities: Vec::new(),
            ik_constraints: Vec::new(),
            path_constraints: Vec::new(),
            transform_constraints: Vec::new(),
            contact_excludes: Vec::new(),
            skinned_meshes: Vec::new(),
            cloths: Vec::new(),
            sockets: Vec::new(),
            equipped_props: Vec::new(),
        }
    }

    /// Add a 2D skeletal bone defined by world-space `head` and `tail` positions.
    /// Local `+X` points from `head` toward `tail`, matching Spine and Godot `Bone2D`.
    pub fn add_bone_world(
        &mut self,
        name: impl Into<String>,
        parent: Option<LinkId>,
        head_world: Vec2,
        tail_world: Vec2,
        z_order: i32,
        tag: Option<String>,
    ) -> LinkId {
        self.bone_world(name.into(), parent, head_world, tail_world, z_order, tag)
    }

    /// `add_bone_world` for every kind of name, so that the program holds it only once.
    fn bone_world(
        &mut self,
        name: String,
        parent: Option<LinkId>,
        head_world: Vec2,
        tail_world: Vec2,
        z_order: i32,
        tag: Option<String>,
    ) -> LinkId {
        let dir = tail_world - head_world;
        let len = dir.length().max(1e-4);
        let rot = if dir.length_sq() > 1e-12 {
            Rot2::from_angle(dir.angle())
        } else {
            Rot2::IDENTITY
        };
        let id = LinkId(self.links.len());
        let is_root = parent.is_none() && self.links.is_empty();
        let mut tags = Vec::new();
        if let Some(t) = tag {
            tags.push(t);
        }
        self.links.push(Link2D {
            id,
            name,
            mesh: None,
            colliders: Vec::new(),
            rest_world: Transform2D::from_pos_rot(head_world, rot),
            bone_length: Some(len),
            z_order,
            inertial: MassProps2D {
                mass: 1.0,
                area: 0.02 * len,
                density: 50.0,
                com_local: Vec2::new(0.5 * len, 0.0),
                inertia_z: (len * len / 12.0).max(1e-4),
                max_radius_from_com: 0.5 * len,
            },
            is_static: is_root,
            restitution: 0.1,
            friction: 0.5,
            inherit_rotation: true,
            inherit_scale: true,
            tags,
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
                JointKind2D::Revolute { range: None },
                head_world,
                Vec2::X,
                0.08,
            );
        }
        id
    }

    /// World-space `(head, tail)` segment of a bone at rest pose.
    #[must_use]
    pub fn bone_segment_world(&self, link_id: LinkId) -> (Vec2, Vec2) {
        let link = &self.links[link_id.0];
        let head = link.rest_world.pos;
        if let Some(len) = link.bone_length {
            return (head, link.rest_world.transform_point(Vec2::new(len, 0.0)));
        }
        let mut sum = Vec2::ZERO;
        let mut cnt = 0usize;
        for j in &self.joints {
            if j.parent == link_id && !j.is_loop_closure {
                sum += link.rest_world.transform_point(j.anchor_parent);
                cnt += 1;
            }
        }
        if cnt > 0 {
            let avg = sum / (cnt as f64);
            if avg.distance(head) > 1e-4 {
                return (head, avg);
            }
        }
        (head, head + link.rest_world.transform_dir(Vec2::X) * 0.1)
    }

    /// Where on `link`, in its own frame, the joint sits that holds it to the link above (`RigGraph::held_at`).
    #[must_use]
    pub fn held_at(&self, link: LinkId) -> Vec2 {
        self.joints.iter().find(|j| j.child == link && !j.is_loop_closure).map_or(Vec2::ZERO, |j| j.anchor_child)
    }

    /// Where `link` ends, in its own frame (`RigGraph::far_end`).
    #[must_use]
    pub fn far_end(&self, link: LinkId) -> Option<Vec2> {
        let held = self.held_at(link);
        self.links[link.0].bone_length.map(|len| Vec2::new(len, 0.0)).or((held.length_sq() > 1e-8).then_some(-held))
    }

    #[must_use]
    pub fn links_with_tag(&self, tag: &str) -> Vec<LinkId> {
        self.links
            .iter()
            .filter(|l| l.tags.iter().any(|t| t == tag))
            .map(|l| l.id)
            .collect()
    }

    #[must_use]
    pub fn link_by_name(&self, name: &str) -> Option<&Link2D> {
        self.links.iter().find(|l| l.name == name)
    }

    #[must_use]
    pub fn link_id(&self, name: &str) -> Option<LinkId> {
        self.link_by_name(name).map(|l| l.id)
    }

    #[must_use]
    pub fn joint_by_name(&self, name: &str) -> Option<&Joint2D> {
        self.joints.iter().find(|j| j.name == name)
    }

    #[must_use]
    pub fn joint_id(&self, name: &str) -> Option<JointId> {
        self.joint_by_name(name).map(|j| j.id)
    }

    /// Add a 2D joint using world-space `anchor_world` and `axis_world` at rest pose.
    #[allow(clippy::too_many_arguments)]
    pub fn add_joint_world(
        &mut self,
        name: impl Into<String>,
        parent: LinkId,
        child: LinkId,
        kind: JointKind2D,
        anchor_world: Vec2,
        axis_world: Vec2,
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
        kind: JointKind2D,
        anchor_world: Vec2,
        axis_world: Vec2,
        damping: f64,
    ) -> JointId {
        let p_tf = self.links[parent.0].rest_world;
        let c_tf = self.links[child.0].rest_world;
        let p_inv = p_tf.inverse();
        let c_inv = c_tf.inverse();

        let anchor_parent = p_inv.transform_point(anchor_world);
        let anchor_child = c_inv.transform_point(anchor_world);
        let axis_w = axis_world.normalize_or_zero();
        let axis_w = if axis_w.length_sq() < 0.5 { Vec2::X } else { axis_w };

        let axis_parent = p_tf.rot.unrotate(axis_w).normalize_or_zero();
        let axis_child = c_tf.rot.unrotate(axis_w).normalize_or_zero();
        let rest_rel_angle = angle_diff(p_tf.rot.angle(), c_tf.rot.angle());

        let kind_local = match kind {
            JointKind2D::Prismatic { range, .. } => {
                JointKind2D::Prismatic { axis: axis_parent, range }
            }
            JointKind2D::Wheel {
                suspension_stiffness,
                suspension_damping,
                range,
                ..
            } => JointKind2D::Wheel {
                axis: axis_parent,
                suspension_stiffness,
                suspension_damping,
                range,
            },
            other => other,
        };

        // Joints that hold one another in a ring have no first one: whoever follows them upwards never arrives.
        let above = |l: &LinkId| self.joints.iter().find(|j| j.child == *l && !j.is_loop_closure).map(|j| j.parent);
        let holds_some = self.joints.iter().any(|j| j.parent == child);
        let closes_ring = parent == child || holds_some && std::iter::successors(Some(parent), above).any(|l| l == child);
        let is_loop_closure = closes_ring || child == self.root || self.joints.iter().any(|j| j.child == child);
        let id = JointId(self.joints.len());
        self.joints.push(Joint2D {
            id,
            name,
            parent,
            child,
            kind: kind_local,
            anchor_parent,
            anchor_child,
            axis_parent,
            axis_child,
            rest_rel_angle,
            damping,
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

    #[must_use]
    pub fn is_contact_excluded(&self, a: LinkId, b: LinkId) -> bool {
        if a == b {
            return true;
        }
        let pair = if a.0 <= b.0 { (a, b) } else { (b, a) };
        self.contact_excludes.contains(&pair)
    }

    /// Which links never move: each static one, and all that fixed joints hang from it.
    #[must_use]
    pub fn held_still(&self) -> Vec<bool> {
        let mut still: Vec<bool> = self.links.iter().map(|l| l.is_static).collect();
        let mut waiting: Vec<LinkId> = self.links.iter().filter(|l| l.is_static).map(|l| l.id).collect();
        while let Some(id) = waiting.pop() {
            for j in self.joints.iter().filter(|j| j.parent == id && matches!(j.kind, JointKind2D::Fixed)) {
                if !std::mem::replace(&mut still[j.child.0], true) {
                    waiting.push(j.child);
                }
            }
        }
        still
    }

    #[must_use]
    pub fn total_mass(&self) -> f64 {
        self.links
            .iter()
            .filter(|l| !l.is_static)
            .map(|l| l.inertial.mass)
            .sum()
    }

    /// The joints that hold each figure together, from its root outwards (`self.root` first), and the
    /// joints left over, which close a loop.
    #[must_use]
    pub fn partition_spanning_tree(&self) -> (Vec<JointId>, Vec<JointId>) {
        let mut visited = HashSet::new();
        let mut queue = VecDeque::new();
        let mut tree_joints = Vec::new();
        let mut loop_joints = Vec::new();
        let mut used = vec![false; self.joints.len()];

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
                    if !used[j.id.0] && j.parent == u && visited.insert(j.child) {
                        queue.push_back(j.child);
                        used[j.id.0] = true;
                        tree_joints.push(j.id);
                    }
                }
            }
        }

        for j in &self.joints {
            if !used[j.id.0] {
                loop_joints.push(j.id);
            }
        }
        (tree_joints, loop_joints)
    }

    /// Return link IDs sorted back-to-front by `z_order` (stable tie-break on `id`).
    #[must_use]
    pub fn draw_order_links(&self) -> Vec<LinkId> {
        let mut ids: Vec<LinkId> = self.links.iter().map(|l| l.id).collect();
        let place = |id: &LinkId| (self.links[id.0].z_order, id.0);
        crate::sort::sort_items(&mut ids, |a, b| place(a).cmp(&place(b)));
        ids
    }

    /// Everything the figure draws, back to front, with its links in the order `links`
    /// (see [`crate::Clip2D::draw_order_at`]): a link that changed places takes the `z_order` of its new place.
    #[must_use]
    pub fn draw_items(&self, links: &[LinkId]) -> Vec<DrawItem2D> {
        let places = self.draw_order_links();
        let mut items: Vec<(i32, DrawItem2D)> =
            links.iter().zip(&places).map(|(&l, place)| (self.links[place.0].z_order, DrawItem2D::Link(l))).collect();
        items.extend(self.skinned_meshes.iter().enumerate().map(|(k, m)| (m.z_order, DrawItem2D::Skinned(k))));
        items.extend(self.cloths.iter().enumerate().map(|(k, c)| (c.z_order, DrawItem2D::Cloth(k))));
        items.extend(self.equipped_props.iter().enumerate().map(|(k, p)| (p.z_order, DrawItem2D::Prop(k))));
        crate::sort::sort_items(&mut items, |a, b| a.0.cmp(&b.0));
        items.into_iter().map(|(_, item)| item).collect()
    }
}
