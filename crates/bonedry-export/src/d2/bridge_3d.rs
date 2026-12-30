//! Seamless 2D <-> 3D Bridge:
//! - `extrude_rig_2d_to_3d` / `extrude_clip_2d_to_3d`: lifts any `Rig2D`/`Clip2D` into a watertight
//!   3D Z-up `RigGraph`/`Clip` on the XZ plane (with thin Y layer offsets per `z_order`) for `.glb` / USD / Jolteon.
//! - `project_rig_3d_to_2d`: projects an existing 3D `RigGraph` onto the `"xz"` or `"xy"` plane as a `Rig2D`.

use bonedry_core::clip::LimpSpan;
use bonedry_core::{
    d2::math::angle_diff, gamedev::SceneFigure, Clip, Clip2D, ClothGarment3D, ClothSim2DConfig, ClothPin3D, ClothSim3DConfig, ClothTrack3D, DeformMode, DeformMode2D, EqualityConstraint,
    EqualityConstraint2D, EquippedProp3D, HitboxWindow3D, JointKind, JointTrack, PistonSpec, SkinnedMesh, SmearArc3D, Socket3D, JointKind2D, Link, Link2D, LinkId, LinkTrack, MassProperties,
    MassProps2D, MaterialPbr, Mesh2D, Quat, Rig2D, RigGraph, Rot2, Shape2D, SkinBinding,
    Transform, Transform2D, TriMesh, Vec2, Vec3,
};
use std::sync::Arc;

/// Extrude a 2D triangulated [`Mesh2D`] into a watertight 3D [`TriMesh`] lying in the XZ plane
/// with thickness `depth` along Y.
/// A shape with a line and no fill becomes a solid line.
#[must_use]
pub fn extrude_mesh2d_to_3d(mesh: &Mesh2D, depth: f64) -> TriMesh {
    extrude_with_sources(mesh, depth).0
}

/// [`extrude_mesh2d_to_3d`], and which point of `mesh` each point of the solid stands for.
fn extrude_with_sources(mesh: &Mesh2D, depth: f64) -> (TriMesh, Vec<usize>) {
    let half_d = 0.5 * depth.abs().max(0.004);
    let n = mesh.positions.len();
    if n < 3 || mesh.indices.is_empty() {
        let stub = TriMesh::make_box(&mesh.name, 0.05, depth.max(0.01), 0.05)
            .with_color(mesh.style.fill[0], mesh.style.fill[1], mesh.style.fill[2]);
        let sources = vec![0; stub.positions.len()];
        return (stub, sources);
    }
    // The point of the shape at each corner of its outline.
    let corners: Vec<u32> = mesh
        .outline
        .iter()
        .map(|&op| {
            mesh.positions
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| a.distance_sq(op).total_cmp(&b.distance_sq(op)))
                .map_or(0, |(i, _)| i as u32)
        })
        .collect();
    let (positions, indices, sources, color) = match mesh.style.stroke {
        Some((color, width)) if mesh.style.fill[3] <= 0.0 && corners.len() >= 3 => {
            let (positions, indices) = line_solid(&mesh.outline, 0.5 * width, half_d);
            (positions, indices, corners.iter().flat_map(|&c| [c as usize; 4]).collect(), color)
        }
        _ => {
            let (positions, indices) = shape_solid(mesh, &corners, half_d);
            (positions, indices, (0..n).chain(0..n).collect(), mesh.style.fill)
        }
    };
    let mut out = TriMesh::new(&mesh.name, positions, indices);
    out.material = MaterialPbr { name: mesh.style.name.clone(), base_color: color, metallic: 0.12, roughness: 0.55 };
    (out, sources)
}

/// A closed line through `outline`, `half_w` to each side of it. Each corner has four points: the outer and the inner
/// one in front, then the same behind.
fn line_solid(outline: &[Vec2], half_w: f64, half_d: f64) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let n = outline.len();
    let mut positions = Vec::with_capacity(4 * n);
    let mut indices = Vec::with_capacity(8 * n);
    for (k, &p) in outline.iter().enumerate() {
        let out_of = |from: Vec2, to: Vec2| -(to - from).normalize_or_zero().perp();
        let next = (k + 1) % n;
        let (a, b) = (out_of(outline[(k + n - 1) % n], p), out_of(p, outline[next]));
        // As far as keeps the line as wide round the corner, but no spike at a sharp one.
        let off = (a + b) * (half_w / (1.0 + a.dot(b)).max(0.25));
        for y in [-half_d, half_d] {
            positions.extend([p + off, p - off].map(|q| Vec3::new(q.x, y, q.y)));
        }
        let ([o, i, o2, i2], [u, v, u2, v2]) = ([0, 1, 2, 3].map(|c| (4 * k) as u32 + c), [0, 1, 2, 3].map(|c| (4 * next) as u32 + c));
        for [a, b, c, d] in [[o, u, v, i], [o2, i2, v2, u2], [o, o2, u2, u], [i, v, v2, i2]] {
            indices.extend([[a, b, c], [a, c, d]]);
        }
    }
    (positions, indices)
}

/// The shape as a slab, with walls along its outline `corners`.
fn shape_solid(mesh: &Mesh2D, corners: &[u32], half_d: f64) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let n = mesh.positions.len();
    let mut positions = Vec::with_capacity(n * 2);
    // Front face at y = -half_d (facing viewer in BoneDry 3D Z-up), back face at y = +half_d
    for &p in &mesh.positions {
        positions.push(Vec3::new(p.x, -half_d, p.y));
    }
    for &p in &mesh.positions {
        positions.push(Vec3::new(p.x, half_d, p.y));
    }

    let mut indices = Vec::with_capacity(mesh.indices.len() * 2 + mesh.outline.len() * 2);
    // Front cap (outward normal -Y)
    for &[a, b, c] in &mesh.indices {
        indices.push([a, b, c]);
    }
    // Back cap (outward normal +Y)
    let off = n as u32;
    for &[a, b, c] in &mesh.indices {
        indices.push([off + a, off + c, off + b]);
    }
    // Side walls along boundary outline indices (match outline points to positions)
    let no = mesh.outline.len();
    if no >= 3 {
        for k in 0..no {
            let u = corners[k];
            let v = corners[(k + 1) % no];
            if u != v {
                indices.push([u, off + u, off + v]);
                indices.push([u, off + v, v]);
            }
        }
    }

    (positions, indices)
}

/// Convert a 2D transform `(x, y, theta, sx, sy)` into a 3D Z-up XZ-plane transform
/// with a subtle `y_layer` offset from `z_order` to prevent Z-fighting in 3D viewers.
#[inline]
#[must_use]
pub fn tf2d_to_3d_xz(tf: &Transform2D, y_layer: f64) -> Transform {
    // 2D CCW rotation in (x, z) corresponds to rotation around -Y in right-handed Z-up!
    let turn = Quat::from_axis_angle(-Vec3::Y, tf.rot.angle());
    // A bone turned over in the picture is, in 3D, rolled half a turn about itself.
    let (rot, sy) = if tf.scale.y < 0.0 { (turn.mul(Quat::from_axis_angle(Vec3::X, std::f64::consts::PI)), -tf.scale.y) } else { (turn, tf.scale.y) };
    Transform { pos: Vec3::new(tf.pos.x, y_layer, tf.pos.y), rot, scale: Vec3::new(tf.scale.x, 1.0, sy) }
}

/// Lift any [`Rig2D`] into a 3D Z-up [`RigGraph`] on the XZ plane with extrusion thickness `depth`.
#[must_use]
pub fn extrude_rig_2d_to_3d(rig_2d: &Rig2D, depth: f64) -> RigGraph {
    let depth = depth.abs().max(0.01);
    let layer_step = depth * 0.25;
    let lift = Lift { rig: rig_2d, layer_step };
    let mut rig = RigGraph::new(&rig_2d.name);
    rig.root = rig_2d.root;

    for l in &rig_2d.links {
        // Higher z_order moves slightly toward -Y (closer to 3D front viewer)
        let y_layer = -(l.z_order as f64) * layer_step;
        let mesh_3d = l.mesh.as_ref().map(|m| Arc::new(extrude_mesh2d_to_3d(m, depth)));
        let tf3 = tf2d_to_3d_xz(&l.rest_world, y_layer);
        let bone_tail = l.bone_length.map(|len| Vec3::new(len, 0.0, 0.0));
        rig.links.push(Link {
            id: l.id,
            name: l.name.clone(),
            mesh: mesh_3d,
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            rest_world: tf3,
            bone_tail_local: bone_tail,
            inertial: MassProperties {
                mass: l.inertial.mass,
                volume: l.inertial.area * depth,
                density: l.inertial.density / depth,
                com_local: Vec3::new(l.inertial.com_local.x, 0.0, l.inertial.com_local.y),
                diag_inertia: Vec3::new(l.inertial.inertia_z, l.inertial.inertia_z, l.inertial.inertia_z),
                max_radius_from_com: l.inertial.max_radius_from_com,
                ..MassProperties::default()
            },
            is_static: l.is_static,
            tags: l.tags.clone(),
            skin: SkinBinding::Rigid { link_id: l.id },
        });
    }

    for j in &rig_2d.joints {
        let p_tf = rig_2d.links[j.parent.0].rest_world;
        let anchor_w2 = p_tf.transform_point(j.anchor_parent);
        let y_layer = -(rig_2d.links[j.child.0].z_order as f64) * layer_step;
        let anchor_w3 = Vec3::new(anchor_w2.x, y_layer, anchor_w2.y);
        let (kind3, axis3) = match j.kind {
            JointKind2D::Fixed | JointKind2D::Weld { .. } => (JointKind::Fixed, -Vec3::Y),
            JointKind2D::Revolute { range } => (JointKind::Hinge { axis: -Vec3::Y, range }, -Vec3::Y),
            JointKind2D::Prismatic { axis, range } | JointKind2D::Wheel { axis, range, .. } => {
                let aw = p_tf.rot.rotate(axis);
                let ax3 = Vec3::new(aw.x, 0.0, aw.y).normalize_or_zero();
                (JointKind::Slider { axis: ax3, range }, ax3)
            }
            JointKind2D::Distance { .. } | JointKind2D::Spring { .. } => {
                (JointKind::Hinge { axis: -Vec3::Y, range: None }, -Vec3::Y)
            }
        };
        rig.add_joint_world(&j.name, j.parent, j.child, kind3, anchor_w3, axis3, j.damping);
    }

    for e in &rig_2d.equalities {
        // Both ends of a pin lie in the layer of its first link.
        let pin = |l: LinkId, p: Vec2, of: LinkId| lift.on_link(l, p, lift.link_layer(of));
        match e.clone() {
            EqualityConstraint2D::PinConnect { name, link_a, anchor_a, link_b, anchor_b, compliance } => {
                rig.equalities.push(EqualityConstraint::Connect {
                    name, link_a, anchor_a: pin(link_a, anchor_a, link_a), link_b, anchor_b: pin(link_b, anchor_b, link_a), compliance,
                });
            }
            EqualityConstraint2D::WeldConnect { name, link_a, anchor_a, link_b, anchor_b, compliance, .. } => {
                rig.equalities.push(EqualityConstraint::Weld {
                    name,
                    link_a,
                    anchor_a: pin(link_a, anchor_a, link_a),
                    link_b,
                    anchor_b: pin(link_b, anchor_b, link_a),
                    rel_rot: rig.links[link_a.0].rest_world.rot.conjugate().mul(rig.links[link_b.0].rest_world.rot).normalize(),
                    compliance,
                });
            }
            EqualityConstraint2D::GearCouple { name, master_joint, slave_joint, ratio, phase_offset, compliance } => {
                rig.equalities.push(EqualityConstraint::GearCouple { name, master_joint, slave_joint, ratio, phase_offset, compliance });
            }
            EqualityConstraint2D::Piston { name, base_link, base_anchor, target_link, target_anchor, cylinder_link, rod_link, stroke_range, compliance } => {
                rig.pistons.push(PistonSpec {
                    name,
                    base_link,
                    base_anchor: pin(base_link, base_anchor, base_link),
                    target_link,
                    target_anchor: pin(target_link, target_anchor, base_link),
                    cylinder_link,
                    rod_link,
                    stroke_range,
                    compliance,
                });
            }
        }
    }
    rig.contact_excludes = rig_2d.contact_excludes.clone();

    for sm in &rig_2d.skinned_meshes {
        let rest_world = tf2d_to_3d_xz(&sm.rest_world, lift.layer(sm.z_order));
        let (solid, sources) = extrude_with_sources(&sm.mesh, depth);
        rig.skinned_meshes.push(SkinnedMesh {
            name: sm.name.clone(),
            rest_world,
            joint_links: sm.joint_links.clone(),
            inverse_bind_transforms: sm.joint_links.iter().map(|l| rig.links[l.0].rest_world.inverse_rigid().compose(&rest_world)).collect(),
            joints: sources.iter().map(|&i| sm.joints[i]).collect(),
            weights: sources.iter().map(|&i| sm.weights[i]).collect(),
            cor_centers: sm.cor_centers.as_ref().map(|c| {
                sources.iter().zip(&solid.positions).map(|(&i, p)| Vec3::new(c[i].x, p.y, c[i].y)).collect()
            }),
            mesh: Arc::new(solid),
            deform_mode: match sm.deform_mode {
                DeformMode2D::Lbs => DeformMode::Lbs,
                DeformMode2D::DualComplex => DeformMode::Dqs,
                DeformMode2D::Cor => DeformMode::Cor,
            },
        });
    }

    for c in &rig_2d.cloths {
        let y = lift.layer(c.z_order);
        rig.cloths.push(ClothGarment3D {
            name: c.name.clone(),
            rest_positions: c.rest_positions.iter().map(|p| Vec3::new(p.x, y, p.y)).collect(),
            triangles: c.triangles.clone(),
            uvs: c.uvs.clone(),
            color: c.color,
            pins: c.pins.iter().map(|p| ClothPin3D { vertex: p.vertex, link: p.link, local_offset: lift.on_link(p.link, p.local_offset, y) }).collect(),
            material: c.material.clone(),
        });
    }

    for s in &rig_2d.sockets {
        rig.sockets.push(Socket3D {
            name: s.name.clone(),
            parent: s.parent,
            local_offset: lift.on_link(s.parent, s.local_offset, lift.link_layer(s.parent)),
            local_rot: Quat::from_axis_angle(-Vec3::Y, s.local_angle),
            scale: Vec3::new(s.scale.x, 1.0, s.scale.y),
        });
    }

    for p in &rig_2d.equipped_props {
        let flat = |v: Vec2| Vec3::new(v.x, 0.0, v.y);
        rig.equipped_props.push(EquippedProp3D {
            name: p.name.clone(),
            socket_name: p.socket_name.clone(),
            parent: p.parent,
            local_offset: lift.on_link(p.parent, p.local_offset, lift.layer(p.z_order)),
            local_rot: Quat::from_axis_angle(-Vec3::Y, p.local_angle),
            mesh: Arc::new(extrude_mesh2d_to_3d(&p.mesh, depth)),
            base_local: flat(p.base_local),
            tip_local: flat(p.tip_local),
            offhand_grip_local: p.offhand_grip_local.map(flat),
        });
    }

    rig
}

/// Puts what stands in the 2D picture into the layers of its 3D copy.
struct Lift<'a> {
    rig: &'a Rig2D,
    layer_step: f64,
}

impl Lift<'_> {
    /// A higher `z_order` stands nearer the viewer, at -Y.
    fn layer(&self, z_order: i32) -> f64 {
        -f64::from(z_order) * self.layer_step
    }

    fn link_layer(&self, link: LinkId) -> f64 {
        self.layer(self.rig.links[link.0].z_order)
    }

    /// The point `p` of a 2D link, in the layer at `y`, as the 3D link sees it.
    fn on_link(&self, link: LinkId, p: Vec2, y: f64) -> Vec3 {
        let flat = &self.rig.links[link.0].rest_world;
        let at = flat.transform_point(p);
        let solid = tf2d_to_3d_xz(flat, self.link_layer(link));
        let back = solid.rot.conjugate().rotate_vec3(Vec3::new(at.x, y, at.y) - solid.pos);
        let part = |v: f64, s: f64| if s.abs() > 1e-12 { v / s } else { v };
        Vec3::new(part(back.x, solid.scale.x), part(back.y, solid.scale.y), part(back.z, solid.scale.z))
    }
}

/// Lift a [`Clip2D`], and the clips packed in it, into a 3D Z-up [`Clip`] matching [`extrude_rig_2d_to_3d`].
/// Slot swaps and changes of drawing order have no 3D counterpart and stay behind.
#[must_use]
pub fn extrude_clip_2d_to_3d(rig_2d: &Rig2D, clip_2d: &Clip2D, depth: f64) -> Clip {
    let layer_step = depth.abs().max(0.01) * 0.25;
    let lift = Lift { rig: rig_2d, layer_step };
    let mut clip = Clip::new(&clip_2d.name, clip_2d.duration, clip_2d.fps, clip_2d.looped);
    clip.times = clip_2d.times.clone();
    clip.declared_speed_mps = clip_2d.declared_speed_mps;
    clip.root_motion_mode = clip_2d.root_motion_mode;
    clip.max_loop_residual_m = clip_2d.max_loop_residual_m;
    clip.peak_joint_torques = clip_2d.peak_joint_torques.clone();

    for tr in &clip_2d.link_tracks {
        let y_layer = -(rig_2d.links[tr.link_id.0].z_order as f64) * layer_step;
        let mut positions = Vec::with_capacity(tr.positions.len());
        let mut rotations = Vec::with_capacity(tr.angles.len());
        let mut scales = Vec::with_capacity(tr.scales.len());
        let mut prev_q: Option<Quat> = None;
        for i in 0..tr.positions.len() {
            let flat = Transform2D { pos: tr.positions[i], rot: Rot2::from_angle(tr.angles[i]), scale: tr.scales[i], shear: Vec2::ZERO };
            let pose = tf2d_to_3d_xz(&flat, y_layer);
            positions.push(pose.pos);
            let mut q = pose.rot.normalize();
            if let Some(pq) = prev_q {
                q = q.align_hemisphere(pq);
            }
            prev_q = Some(q);
            rotations.push(q);
            scales.push(pose.scale);
        }
        clip.link_tracks.push(LinkTrack {
            link_id: tr.link_id,
            link_name: tr.link_name.clone(),
            positions,
            rotations,
            scales,
        });
    }

    let on_bone = |bone: LinkId, p: Vec2| lift.on_link(bone, p, lift.link_layer(bone));
    clip.cloth_tracks = clip_2d
        .cloth_tracks
        .iter()
        .map(|t| {
            let y = rig_2d.cloths.iter().find(|c| c.name == t.garment_name).map_or(0.0, |c| lift.layer(c.z_order));
            let frames = t.frames.iter().map(|f| f.iter().map(|p| Vec3::new(p.x, y, p.y)).collect()).collect();
            ClothTrack3D { garment_name: t.garment_name.clone(), frames }
        })
        .collect();
    clip.holds = clip_2d.holds.clone();
    clip.motors = clip_2d.motors.clone();
    let solid_sim = |s: &ClothSim2DConfig| ClothSim3DConfig {
        gravity: Vec3::new(s.gravity.x, 0.0, s.gravity.y),
        wind: Vec3::new(s.wind.x, 0.0, s.wind.y),
        gust_amp: s.gust_amp,
        gust_hz: s.gust_hz,
        substeps: s.substeps,
        iterations: s.iterations,
        collide_body: s.collide_body,
        ..ClothSim3DConfig::default()
    };
    clip.cloth_sim = clip_2d.cloth_sim.as_ref().map(solid_sim);
    let figure = |f: &SceneFigure<ClothSim2DConfig>| SceneFigure {
        first_link: f.first_link,
        cloth_sim: f.cloth_sim.as_ref().map(solid_sim),
        facial: f.facial.clone(),
    };
    clip.figures = clip_2d.figures.iter().map(figure).collect();
    if clip_2d.is_physics_sim {
        clip.limp = rig_2d.links.iter().map(|l| LimpSpan { link: l.id, start: 0.0, end: clip_2d.duration }).collect();
    }
    clip.joint_tracks = clip_2d
        .joint_tracks
        .iter()
        .map(|t| JointTrack { joint_id: t.joint_id, joint_name: t.joint_name.clone(), values: t.values.clone() })
        .collect();
    clip.hitboxes = clip_2d
        .hitboxes
        .iter()
        .map(|h| HitboxWindow3D {
            name: h.name.clone(),
            bone: h.bone,
            start_time: h.start_time,
            end_time: h.end_time,
            local_offset: on_bone(h.bone, h.local_offset),
            radius: h.radius,
            damage: h.damage,
            kind: h.kind,
        })
        .collect();
    clip.smear_arcs = clip_2d
        .smear_arcs
        .iter()
        .map(|s| SmearArc3D {
            name: s.name.clone(),
            bone: s.bone,
            start_time: s.start_time,
            end_time: s.end_time,
            base_local: on_bone(s.bone, s.base_local),
            tip_local: on_bone(s.bone, s.tip_local),
            color: s.color,
        })
        .collect();
    clip.events = clip_2d.events.clone();
    clip.state_machine = clip_2d.state_machine.clone();
    clip.facial = clip_2d.facial.clone();
    clip.is_stylized_stepped = clip_2d.is_stylized_stepped;
    clip.packed_clips = clip_2d.packed_clips.iter().map(|c| extrude_clip_2d_to_3d(rig_2d, c, depth)).collect();

    clip
}

/// Project a 3D [`RigGraph`] onto the `"xz"` (side-view) or `"xy"` (top-down) plane as a [`Rig2D`], and say what the
/// picture had to leave out.
#[must_use]
pub fn project_rig_3d_to_2d(rig_3d: &RigGraph, plane: &str) -> (Rig2D, Vec<String>) {
    let use_xy = plane.eq_ignore_ascii_case("xy");
    let proj_pt = |v: Vec3| -> Vec2 {
        if use_xy { Vec2::new(v.x, v.y) } else { Vec2::new(v.x, v.z) }
    };

    let mut rig = Rig2D::new(format!("{}_2d", rig_3d.name));
    rig.root = rig_3d.root;
    rig.gravity = if use_xy { Vec2::ZERO } else { Vec2::new(0.0, -9.81) };

    // The way the picture turns counter-clockwise: about -Y seen from the front, about +Z seen from above.
    let eye = if use_xy { Vec3::Z } else { -Vec3::Y };

    for l in &rig_3d.links {
        let pos2 = proj_pt(l.rest_world.pos);
        let tail = l.bone_tail_local.map(|t| proj_pt(l.rest_world.transform_point(t)) - pos2);
        // A 2D bone runs along its own X. A part, or a bone that points at the eye, turns with its X or Z axis,
        // whichever the picture shows.
        let x_dir = proj_pt(l.rest_world.rot.rotate_vec3(Vec3::X));
        let z_dir = proj_pt(l.rest_world.rot.rotate_vec3(Vec3::Z));
        let angle = match tail {
            Some(t) if t.length() > 0.02 => t.angle(),
            _ if x_dir.length() > 0.5 => x_dir.angle(),
            _ if z_dir.length() > 0.5 => z_dir.angle() - std::f64::consts::FRAC_PI_2,
            _ => 0.0,
        };
        let rest2 = Transform2D::from_pos_rot(pos2, Rot2::from_angle(angle));
        let to_flat = rest2.inverse();
        let local = |p: Vec3| to_flat.transform_point(proj_pt(l.rest_world.transform_point(p)));

        let (mesh2, colliders) = if let Some(ref m3) = l.mesh {
            let mut lo = Vec2::splat(f64::INFINITY);
            let mut hi = Vec2::splat(f64::NEG_INFINITY);
            for p in m3.positions.iter().map(|&p| local(p)) {
                (lo, hi) = (lo.min(p), hi.max(p));
            }
            if m3.positions.is_empty() {
                (lo, hi) = (Vec2::ZERO, Vec2::ZERO);
            }
            let sz = (hi - lo).max(Vec2::splat(0.01));
            let center = (lo + hi) * 0.5;
            let c = m3.material.base_color;
            let m2 = Mesh2D::make_rect(&l.name, sz.x, sz.y)
                .with_rgba(c[0], c[1], c[2], c[3])
                .transformed(&Transform2D::from_pos(center));
            let col = Shape2D::Rect { center, half_extents: sz * 0.5 };
            (Some(Arc::new(m2)), vec![col])
        } else {
            (None, Vec::new())
        };

        let bone_len = tail.map(|t| t.length().max(0.02));
        rig.links.push(Link2D {
            id: l.id,
            name: l.name.clone(),
            mesh: mesh2,
            colliders,
            rest_world: rest2,
            bone_length: bone_len,
            z_order: l.id.0 as i32,
            inertial: MassProps2D {
                mass: l.inertial.mass,
                area: l.inertial.volume.powf(2.0 / 3.0).max(1e-4),
                density: 100.0,
                com_local: local(l.inertial.com_local),
                inertia_z: l.inertial.diag_inertia.y.max(1e-4),
                max_radius_from_com: l.inertial.max_radius_from_com,
            },
            is_static: l.is_static,
            restitution: 0.2,
            friction: 0.5,
            inherit_rotation: true,
            inherit_scale: true,
            tags: l.tags.clone(),
        });
    }

    // +1 for a joint that turns the picture's way, -1 for the other.
    let mut turns = Vec::with_capacity(rig_3d.joints.len());
    for j in &rig_3d.joints {
        let parent = rig_3d.links[j.parent.0].rest_world;
        let anchor_w2 = proj_pt(parent.transform_point(j.anchor_parent));
        let mut turn = 1.0;
        let (kind2, axis2) = match j.kind {
            JointKind::Fixed => (JointKind2D::Fixed, Vec2::X),
            JointKind::Hinge { axis, range } => {
                let facing = parent.rot.rotate_vec3(axis).normalize_or_zero().dot(eye);
                turn = facing.signum();
                let range = range.map(|(lo, hi)| if turn < 0.0 { (-hi, -lo) } else { (lo, hi) });
                // A hinge seen edge-on swings toward the eye, which the picture cannot show.
                (if facing.abs() < 0.5 { JointKind2D::Fixed } else { JointKind2D::Revolute { range } }, Vec2::X)
            }
            JointKind::Slider { axis, range } => {
                let along = proj_pt(parent.rot.rotate_vec3(axis).normalize_or_zero());
                let kind = if along.length() < 0.5 { JointKind2D::Fixed } else {
                    // A slide that leans towards the eye looks shorter.
                    let range = range.map(|(lo, hi)| (lo * along.length(), hi * along.length()));
                    JointKind2D::Prismatic { axis: along, range }
                };
                (kind, along)
            }
            JointKind::Ball { swing_limit, .. } => {
                let range = swing_limit.map(|s| (-s, s));
                (JointKind2D::Revolute { range }, Vec2::X)
            }
        };
        turns.push(turn);
        rig.add_joint_world(&j.name, j.parent, j.child, kind2, anchor_w2, axis2, j.damping);
    }

    let flat: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
    let pin = |l: LinkId, p: Vec3| flat[l.0].inverse().transform_point(proj_pt(rig_3d.links[l.0].rest_world.transform_point(p)));
    let mut left_out = Vec::new();
    for e in &rig_3d.equalities {
        if let EqualityConstraint::GearCouple { name, master_joint, slave_joint, .. } = e {
            // Geared to a joint that stands still, the other one could not move either.
            let still = [master_joint, slave_joint].into_iter().find(|j| matches!(rig.joints[j.0].kind, JointKind2D::Fixed));
            if let Some(j) = still {
                left_out.push(format!("project_2d(): gear '{name}' is left out, as joint '{}' does not move in this view", rig.joints[j.0].name));
                continue;
            }
        }
        rig.equalities.push(match e.clone() {
            EqualityConstraint::Connect { name, link_a, anchor_a, link_b, anchor_b, compliance } => EqualityConstraint2D::PinConnect {
                name, link_a, anchor_a: pin(link_a, anchor_a), link_b, anchor_b: pin(link_b, anchor_b), compliance,
            },
            EqualityConstraint::Weld { name, link_a, anchor_a, link_b, anchor_b, compliance, .. } => EqualityConstraint2D::WeldConnect {
                name,
                link_a,
                anchor_a: pin(link_a, anchor_a),
                link_b,
                anchor_b: pin(link_b, anchor_b),
                rel_angle: angle_diff(flat[link_a.0].rot.angle(), flat[link_b.0].rot.angle()),
                compliance,
            },
            EqualityConstraint::GearCouple { name, master_joint, slave_joint, ratio, phase_offset, compliance } => EqualityConstraint2D::GearCouple {
                name,
                master_joint,
                slave_joint,
                ratio: ratio * turns[master_joint.0] * turns[slave_joint.0],
                phase_offset: phase_offset * turns[slave_joint.0],
                compliance,
            },
        });
    }
    for p in &rig_3d.pistons {
        let at = |l: LinkId, anchor: Vec3| rig_3d.links[l.0].rest_world.transform_point(anchor);
        let (from, to) = (at(p.base_link, p.base_anchor), at(p.target_link, p.target_anchor));
        // A piston that leans towards the eye looks shorter.
        let shorter = proj_pt(from).distance(proj_pt(to)) / (to - from).length().max(1e-9);
        if shorter < 0.1 {
            // As short as this, its stroke would pin the two ends together in the picture.
            left_out.push(format!("project_2d(): piston '{}' is left out, as it points at the eye in this view", p.name));
            continue;
        }
        rig.equalities.push(EqualityConstraint2D::Piston {
            name: p.name.clone(),
            base_link: p.base_link,
            base_anchor: pin(p.base_link, p.base_anchor),
            target_link: p.target_link,
            target_anchor: pin(p.target_link, p.target_anchor),
            cylinder_link: p.cylinder_link,
            rod_link: p.rod_link,
            stroke_range: (p.stroke_range.0 * shorter, p.stroke_range.1 * shorter),
            compliance: p.compliance,
        });
    }
    (rig, left_out)
}
