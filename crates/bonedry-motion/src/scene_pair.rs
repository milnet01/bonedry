//! Multi-Character Synced Choreography (`pair_scene`) for 3D & 2D:
//! Composes two rigs + clips (including skinned meshes, cloth garments, equipped weapons, sockets,
//! hitboxes, smear arcs, and events) into one unified `(Rig, Clip)`, automatically syncing
//! Character B's reaction/collapse to Character A's first active attack hitbox timestamp!

use bonedry_core::{
    AnimEvent, Clip, Clip2D, ClothGarment2D, ClothGarment3D, ClothPin2D, ClothPin3D, ClothTrack2D,
    ClothTrack3D, EquippedProp2D, EquippedProp3D, GroomCurves3D, GroomTrack3D, HitboxKind, HitboxWindow2D, HitboxWindow3D,
    Joint2D, JointId, JointKind2D, Link2D, LinkId, LinkTrack, LinkTrack2D, Mesh2D, Quat, Rig2D, RigGraph, SkinBinding, SkinnedMesh,
    SkinnedMesh2D, SlotSwap2D, SmearArc2D, SmearArc3D, Socket2D, Socket3D, Transform, Transform2D,
    Vec2, Vec3,
};
use bonedry_core::d2::angle_diff;
use std::sync::Arc;

/// Compose two 3D characters `(rig_a, clip_a)` and `(rig_b, clip_b)` into a single synchronized
/// multi-character 3D scene `(RigGraph, Clip)`. When `sync_b_at_hitbox` is true, `clip_b` holds its
/// initial pose until `clip_a`'s first `HitboxKind::Hitbox` `start_time`, then plays cleanly!
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn compose_pair_scene_3d(
    rig_a: &RigGraph,
    clip_a: &Clip,
    offset_a: Vec3,
    yaw_a_deg: f64,
    rig_b: &RigGraph,
    clip_b: &Clip,
    offset_b: Vec3,
    yaw_b_deg: f64,
    sync_b_at_hitbox: bool,
    name: impl Into<String>,
) -> (RigGraph, Clip) {
    let scene_name = name.into();
    let tf_a = Transform::from_pos_rot(offset_a, Quat::from_axis_angle(Vec3::Z, yaw_a_deg.to_radians()));
    let tf_b = Transform::from_pos_rot(offset_b, Quat::from_axis_angle(Vec3::Z, yaw_b_deg.to_radians()));

    let b_delay = if sync_b_at_hitbox {
        clip_a
            .hitboxes
            .iter()
            .find(|h| h.kind == HitboxKind::Hitbox)
            .map(|h| h.start_time)
            .unwrap_or(0.0)
    } else {
        0.0
    };

    let fps = clip_a.fps.max(clip_b.fps).max(24.0);
    let dur = clip_a.duration.max(b_delay + clip_b.duration).max(0.5);

    let mut rig = RigGraph::new(scene_name.clone());
    let mut clip = Clip::new(scene_name, dur, fps, false);
    let nf = clip.num_frames();

    let mut append_actor = |prefix: &str, src_rig: &RigGraph, src_clip: &Clip, root_tf: Transform, delay: f64| {
        let link_off = rig.links.len();
        let joint_off = rig.joints.len();

        for l in &src_rig.links {
            let mut nl = l.clone();
            nl.id = LinkId(l.id.0 + link_off);
            nl.name = format!("{prefix}_{}", l.name);
            nl.rest_world = root_tf.compose(&l.rest_world);
            if let SkinBinding::Rigid { link_id } = &mut nl.skin {
                *link_id = nl.id;
            }
            rig.links.push(nl);
        }
        for j in &src_rig.joints {
            let mut nj = j.clone();
            nj.id = JointId(j.id.0 + joint_off);
            nj.name = format!("{prefix}_{}", j.name);
            nj.parent = LinkId(j.parent.0 + link_off);
            nj.child = LinkId(j.child.0 + link_off);
            rig.joints.push(nj);
        }
        for sm in &src_rig.skinned_meshes {
            let mut nsm = SkinnedMesh {
                name: format!("{prefix}_{}", sm.name),
                mesh: sm.mesh.clone(),
                rest_world: root_tf.compose(&sm.rest_world),
                joint_links: sm.joint_links.iter().map(|id| LinkId(id.0 + link_off)).collect(),
                inverse_bind_transforms: sm.inverse_bind_transforms.clone(),
                joints: sm.joints.clone(),
                weights: sm.weights.clone(),
                cor_centers: sm.cor_centers.clone(),
                deform_mode: sm.deform_mode,
            };
            // Keep inverse_bind_transforms consistent with transformed rest pose:
            // (root_tf * bone_rest)^-1 * (root_tf * mesh_rest) == bone_rest^-1 * mesh_rest!
            let _ = &mut nsm;
            rig.skinned_meshes.push(nsm);
        }
        for sock in &src_rig.sockets {
            rig.sockets.push(Socket3D {
                name: format!("{prefix}_{}", sock.name),
                parent: LinkId(sock.parent.0 + link_off),
                local_offset: sock.local_offset,
                local_rot: sock.local_rot,
                scale: sock.scale,
            });
        }
        for ep in &src_rig.equipped_props {
            rig.equipped_props.push(EquippedProp3D {
                name: format!("{prefix}_{}", ep.name),
                socket_name: format!("{prefix}_{}", ep.socket_name),
                parent: LinkId(ep.parent.0 + link_off),
                local_offset: ep.local_offset,
                local_rot: ep.local_rot,
                mesh: ep.mesh.clone(),
                base_local: ep.base_local,
                tip_local: ep.tip_local,
                offhand_grip_local: ep.offhand_grip_local,
            });
        }
        for cl in &src_rig.cloths {
            let cname = format!("{prefix}_{}", cl.name);
            let rest_positions: Vec<Vec3> = cl
                .rest_positions
                .iter()
                .map(|&p| root_tf.transform_point(p))
                .collect();
            let pins: Vec<ClothPin3D> = cl
                .pins
                .iter()
                .map(|p| ClothPin3D {
                    vertex: p.vertex,
                    link: LinkId(p.link.0 + link_off),
                    local_offset: p.local_offset,
                })
                .collect();
            rig.cloths.push(ClothGarment3D {
                name: cname.clone(),
                rest_positions,
                triangles: cl.triangles.clone(),
                uvs: cl.uvs.clone(),
                color: cl.color,
                pins,
                material: cl.material,
            });
            // Resample cloth track onto unified timeline
            let mut frames = Vec::with_capacity(nf);
            for &t in &clip.times {
                let lt = (t - delay).clamp(0.0, src_clip.duration);
                let verts = src_clip
                    .sample_cloth_positions(&cl.name, lt)
                    .unwrap_or_else(|| cl.rest_positions.clone());
                frames.push(verts.into_iter().map(|p| root_tf.transform_point(p)).collect());
            }
            clip.cloth_tracks.push(ClothTrack3D {
                garment_name: cname,
                frames,
            });
        }
        for hair in &src_rig.grooms {
            let groom_name = format!("{prefix}_{}", hair.name);
            let placed = |points: &[Vec3]| -> Vec<Vec3> { points.iter().map(|&p| root_tf.transform_point(p)).collect() };
            rig.grooms.push(GroomCurves3D {
                name: groom_name.clone(),
                attach_link: LinkId(hair.attach_link.0 + link_off),
                guide_rest_cvs: hair.guide_rest_cvs.iter().map(|strand| placed(strand)).collect(),
                ..hair.clone()
            });
            // Hair that has not moved yet is left to the engine, which simulates it.
            let frames: Option<Vec<Vec<Vec3>>> = clip
                .times
                .iter()
                .map(|t| src_clip.sample_groom_positions(&hair.name, (t - delay).clamp(0.0, src_clip.duration)))
                .map(|points| Some(placed(&points?)))
                .collect();
            clip.groom_tracks.extend(frames.map(|frames| GroomTrack3D {
                groom_name,
                num_strands: hair.num_strands,
                cvs_per_strand: hair.cvs_per_strand,
                frames,
            }));
        }

        // Resample link tracks onto unified timeline
        for l in &src_rig.links {
            let mut positions = Vec::with_capacity(nf);
            let mut rotations = Vec::with_capacity(nf);
            let mut scales = Vec::with_capacity(nf);
            for &t in &clip.times {
                let lt = (t - delay).clamp(0.0, src_clip.duration);
                let pose = src_clip.sample_link_pose(l.id, lt).unwrap_or(l.rest_world);
                let w = root_tf.compose(&pose);
                let q = if let Some(&prev_q) = rotations.last() {
                    if w.rot.dot(prev_q) < 0.0 {
                        Quat::from_xyzw(-w.rot.x, -w.rot.y, -w.rot.z, -w.rot.w)
                    } else {
                        w.rot
                    }
                } else {
                    w.rot
                };
                positions.push(w.pos);
                rotations.push(q);
                scales.push(w.scale);
            }
            clip.link_tracks.push(LinkTrack {
                link_id: LinkId(l.id.0 + link_off),
                link_name: format!("{prefix}_{}", l.name),
                positions,
                rotations,
                scales,
            });
        }
        for ev in &src_clip.events {
            clip.events.push(AnimEvent {
                time: ev.time + delay,
                name: format!("{prefix}_{}", ev.name),
                value: ev.value.clone(),
            });
        }
        for hb in &src_clip.hitboxes {
            clip.hitboxes.push(HitboxWindow3D {
                name: format!("{prefix}_{}", hb.name),
                bone: LinkId(hb.bone.0 + link_off),
                start_time: hb.start_time + delay,
                end_time: hb.end_time + delay,
                local_offset: hb.local_offset,
                radius: hb.radius,
                damage: hb.damage,
                kind: hb.kind,
            });
        }
        for sm in &src_clip.smear_arcs {
            clip.smear_arcs.push(SmearArc3D {
                name: format!("{prefix}_{}", sm.name),
                bone: LinkId(sm.bone.0 + link_off),
                start_time: sm.start_time + delay,
                end_time: sm.end_time + delay,
                base_local: sm.base_local,
                tip_local: sm.tip_local,
                color: sm.color,
            });
        }
    };

    append_actor("a", rig_a, clip_a, tf_a, 0.0);
    append_actor("b", rig_b, clip_b, tf_b, b_delay);
    (rig, clip)
}

/// Compose two 2D characters `(rig_a, clip_a)` and `(rig_b, clip_b)` into a single synchronized
/// multi-character 2D duel/interaction scene `(Rig2D, Clip2D)`. Supports `flip_b = true` to mirror
/// Character B horizontally so the two characters face each other!
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn compose_pair_scene_2d(
    rig_a: &Rig2D,
    clip_a: &Clip2D,
    offset_a: Vec2,
    flip_a: bool,
    rig_b: &Rig2D,
    clip_b: &Clip2D,
    offset_b: Vec2,
    flip_b: bool,
    sync_b_at_hitbox: bool,
    name: impl Into<String>,
) -> (Rig2D, Clip2D) {
    let scene_name = name.into();
    let b_delay = if sync_b_at_hitbox {
        clip_a
            .hitboxes
            .iter()
            .find(|h| h.kind == HitboxKind::Hitbox)
            .map(|h| h.start_time)
            .unwrap_or(0.0)
    } else {
        0.0
    };

    let fps = clip_a.fps.max(clip_b.fps).max(24.0);
    let dur = clip_a.duration.max(b_delay + clip_b.duration).max(0.5);

    let mut rig = Rig2D::new(scene_name.clone());
    rig.ppu = rig_a.ppu;
    rig.ground_y = rig_a.ground_y.or(rig_b.ground_y);
    let mut clip = Clip2D::new(scene_name, dur, fps, false);
    clip.is_physics_sim = clip_a.is_physics_sim || clip_b.is_physics_sim;
    let nf = clip.num_frames();

    let mut append_actor = |prefix: &str, src_rig: &Rig2D, src_clip: &Clip2D, off: Vec2, delay: f64| {
        let link_off = rig.links.len();
        let joint_off = rig.joints.len();
        let named = |name: &str| format!("{prefix}_{name}");
        let moved = |id: LinkId| LinkId(id.0 + link_off);
        let placed = |tf: Transform2D| Transform2D { pos: tf.pos + off, ..tf };

        rig.links.extend(src_rig.links.iter().map(|l| Link2D {
            id: moved(l.id),
            name: named(&l.name),
            rest_world: placed(l.rest_world),
            ..l.clone()
        }));
        rig.joints.extend(src_rig.joints.iter().map(|j| Joint2D {
            id: JointId(j.id.0 + joint_off),
            name: named(&j.name),
            parent: moved(j.parent),
            child: moved(j.child),
            ..j.clone()
        }));
        rig.contact_excludes.extend(src_rig.contact_excludes.iter().map(|&(a, b)| (moved(a), moved(b))));
        rig.skinned_meshes.extend(src_rig.skinned_meshes.iter().map(|sm| SkinnedMesh2D {
            name: named(&sm.name),
            rest_world: placed(sm.rest_world),
            joint_links: sm.joint_links.iter().map(|&id| moved(id)).collect(),
            ..sm.clone()
        }));
        rig.sockets.extend(src_rig.sockets.iter().map(|sock| Socket2D {
            name: named(&sock.name),
            parent: moved(sock.parent),
            ..sock.clone()
        }));
        rig.equipped_props.extend(src_rig.equipped_props.iter().map(|ep| EquippedProp2D {
            name: named(&ep.name),
            socket_name: named(&ep.socket_name),
            parent: moved(ep.parent),
            ..ep.clone()
        }));
        for cl in &src_rig.cloths {
            let garment_name = named(&cl.name);
            rig.cloths.push(ClothGarment2D {
                name: garment_name.clone(),
                rest_positions: cl.rest_positions.iter().map(|&p| p + off).collect(),
                pins: cl.pins.iter().map(|p| ClothPin2D { link: moved(p.link), ..p.clone() }).collect(),
                ..cl.clone()
            });
            let mut frames = Vec::with_capacity(nf);
            for &t in &clip.times {
                let lt = (t - delay).clamp(0.0, src_clip.duration);
                let verts = src_clip.sample_cloth_positions(&cl.name, lt).unwrap_or_else(|| cl.rest_positions.clone());
                frames.push(verts.into_iter().map(|p| p + off).collect());
            }
            clip.cloth_tracks.push(ClothTrack2D { garment_name, frames });
        }

        for l in &src_rig.links {
            let mut track = LinkTrack2D {
                link_id: moved(l.id),
                link_name: named(&l.name),
                positions: Vec::with_capacity(nf),
                angles: Vec::with_capacity(nf),
                scales: Vec::with_capacity(nf),
                shears: Vec::with_capacity(nf),
            };
            for &t in &clip.times {
                let lt = (t - delay).clamp(0.0, src_clip.duration);
                let pose = src_clip.sample_link_pose(l.id, lt).unwrap_or(l.rest_world);
                let raw = pose.rot.angle();
                track.positions.push(pose.pos + off);
                track.angles.push(track.angles.last().map_or(raw, |&prev| prev + angle_diff(prev, raw)));
                track.scales.push(pose.scale);
                track.shears.push(pose.shear);
            }
            clip.link_tracks.push(track);
        }
        for ev in &src_clip.events {
            clip.events.push(AnimEvent {
                time: ev.time + delay,
                name: format!("{prefix}_{}", ev.name),
                value: ev.value.clone(),
            });
        }
        clip.hitboxes.extend(src_clip.hitboxes.iter().map(|hb| HitboxWindow2D {
            name: named(&hb.name),
            bone: moved(hb.bone),
            start_time: hb.start_time + delay,
            end_time: hb.end_time + delay,
            ..hb.clone()
        }));
        clip.smear_arcs.extend(src_clip.smear_arcs.iter().map(|arc| SmearArc2D {
            name: named(&arc.name),
            bone: moved(arc.bone),
            start_time: arc.start_time + delay,
            end_time: arc.end_time + delay,
            ..arc.clone()
        }));
        clip.slot_swaps.extend(src_clip.slot_swaps.iter().map(|swap| SlotSwap2D {
            time: swap.time + delay,
            slot: named(&swap.slot),
            attachment: swap.attachment.clone(),
        }));
    };

    let actors = [("a", rig_a, clip_a, offset_a, flip_a, 0.0), ("b", rig_b, clip_b, offset_b, flip_b, b_delay)];
    for (prefix, src_rig, src_clip, off, flip, delay) in actors {
        if flip {
            append_actor(prefix, &turned_rig_2d(src_rig), &turned_clip_2d(src_clip), off, delay);
        } else {
            append_actor(prefix, src_rig, src_clip, off, delay);
        }
    }
    (rig, clip)
}

/// `p` on a bone that is turned over.
fn over(p: Vec2) -> Vec2 {
    Vec2::new(p.x, -p.y)
}

/// `p` in a mirror that swaps left and right.
fn across(p: Vec2) -> Vec2 {
    Vec2::new(-p.x, p.y)
}

/// A bone in that mirror, when everything on the bone is turned over too, so that no scale turns negative.
fn turned(tf: &Transform2D) -> Transform2D {
    Transform2D { scale: tf.scale, ..tf.mirrored() }
}

fn turned_mesh_2d(mesh: &Mesh2D) -> Mesh2D {
    let mut mesh = mesh.clone();
    mesh.positions.iter_mut().chain(&mut mesh.outline).for_each(|p| *p = over(*p));
    mesh.outline.reverse();
    mesh.indices.iter_mut().for_each(|tri| tri.swap(1, 2));
    mesh
}

/// The figure facing the other way: the mirror image of `rig`, with the same names.
fn turned_rig_2d(rig: &Rig2D) -> Rig2D {
    let mut out = rig.clone();
    for l in &mut out.links {
        l.rest_world = turned(&l.rest_world);
        l.mesh = l.mesh.as_deref().map(|m| Arc::new(turned_mesh_2d(m)));
        l.colliders = l.colliders.iter().map(|c| c.scaled(over(Vec2::ONE))).collect();
        l.inertial.com_local = over(l.inertial.com_local);
    }
    for j in &mut out.joints {
        for p in [&mut j.anchor_parent, &mut j.anchor_child, &mut j.axis_parent, &mut j.axis_child] {
            *p = over(*p);
        }
        j.rest_rel_angle = -j.rest_rel_angle;
        match &mut j.kind {
            JointKind2D::Revolute { range } => *range = range.map(|(lo, hi)| (-hi, -lo)),
            JointKind2D::Prismatic { axis, .. } | JointKind2D::Wheel { axis, .. } => *axis = over(*axis),
            _ => {}
        }
    }
    for sm in &mut out.skinned_meshes {
        sm.mesh = Arc::new(turned_mesh_2d(&sm.mesh));
        sm.rest_world = turned(&sm.rest_world);
        for bind in &mut sm.inverse_bind_transforms {
            *bind = Transform2D { pos: over(bind.pos), rot: bind.rot.inverse(), scale: bind.scale, shear: -bind.shear };
        }
        sm.cor_centers.iter_mut().flatten().for_each(|p| *p = over(*p));
    }
    for sock in &mut out.sockets {
        sock.local_offset = over(sock.local_offset);
        sock.local_angle = -sock.local_angle;
    }
    for ep in &mut out.equipped_props {
        ep.mesh = Arc::new(turned_mesh_2d(&ep.mesh));
        ep.local_angle = -ep.local_angle;
        for p in [&mut ep.local_offset, &mut ep.base_local, &mut ep.tip_local].into_iter().chain(&mut ep.offhand_grip_local) {
            *p = over(*p);
        }
    }
    for cl in &mut out.cloths {
        cl.rest_positions.iter_mut().for_each(|p| *p = across(*p));
        cl.pins.iter_mut().for_each(|p| p.local_offset = over(p.local_offset));
        cl.triangles.iter_mut().for_each(|tri| tri.swap(1, 2));
    }
    out
}

/// `clip` on the figure that [`turned_rig_2d`] makes.
fn turned_clip_2d(clip: &Clip2D) -> Clip2D {
    let mut out = clip.clone();
    for tr in &mut out.link_tracks {
        tr.positions.iter_mut().for_each(|p| *p = across(*p));
        tr.angles.iter_mut().for_each(|a| *a = std::f64::consts::PI - *a);
        tr.shears.iter_mut().for_each(|s| *s = -*s);
    }
    for frame in out.cloth_tracks.iter_mut().flat_map(|tr| &mut tr.frames) {
        frame.iter_mut().for_each(|p| *p = across(*p));
    }
    out.hitboxes.iter_mut().for_each(|hb| hb.local_offset = over(hb.local_offset));
    for arc in &mut out.smear_arcs {
        arc.base_local = over(arc.base_local);
        arc.tip_local = over(arc.tip_local);
    }
    out
}
