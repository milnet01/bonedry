//! Seamless Velocity-Matched Animated → Articulated XPBD Ragdoll Collapse (`ragdoll_death`)
//! for both 3D (`RigGraph`/`Clip`) and 2D (`Rig2D`/`Clip2D`).

use crate::d2::procedural::{init_link_tracks_2d, push_frame_poses_2d};
use bonedry_bind::limp_range_2d;
use bonedry_core::d2::angle_diff;
use bonedry_core::{
    AnimEvent, Clip, Clip2D, JointKind2D, LinkId, LinkTrack, Quat, Rig2D, RigGraph, Rot2, Shape2D, Transform2D, Vec2, Vec3,
};
use bonedry_solve::{XpbdConfig2D, XpbdSolver2D};
use std::collections::HashMap;

/// Transition an animated 3D clip seamlessly into live articulated XPBD ragdoll collapse at `trigger_time`,
/// preserving incoming bone velocities, applying knockback `impulse`, and resolving joint + ground constraints.
#[must_use]
pub fn generate_ragdoll_death_3d(
    rig: &RigGraph,
    src_clip: &Clip,
    trigger_time: f64,
    extra_duration: f64,
    impulse: Vec3,
    name: impl Into<String>,
) -> Clip {
    let fps = src_clip.fps.max(24.0);
    let dt_frame = 1.0 / fps;
    let trig = trigger_time.clamp(0.0, src_clip.duration);
    let total_dur = (trig + extra_duration.max(0.5)).max(0.6);
    let mut out = Clip::new(name, total_dur, fps, false);
    out.cloth_sim = src_clip.cloth_sim.clone();
    out.motors = src_clip.motors.clone();
    let nf = out.num_frames();
    let n_links = rig.links.len();

    let mut tracks: Vec<LinkTrack> = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(nf),
            rotations: Vec::with_capacity(nf),
            scales: Vec::with_capacity(nf),
        })
        .collect();

    // Precompute rest bone segment lengths & local directions for XPBD distance/orientation projection
    let mut bone_edges: Vec<(usize, usize, f64, Vec3, Quat)> = Vec::new();
    for j in &rig.joints {
        if !j.is_loop_closure {
            let p = j.parent.0;
            let c = j.child.0;
            let rest_d = rig.links[c].rest_world.pos - rig.links[p].rest_world.pos;
            let len = rest_d.length().max(0.05);
            bone_edges.push((p, c, len, rest_d / len, rig.links[p].rest_world.rot));
        }
    }

    // Dynamic particle state initialized at trigger frame
    let mut pos: Vec<Vec3> = vec![Vec3::ZERO; n_links];
    let mut vel: Vec<Vec3> = vec![Vec3::ZERO; n_links];
    let mut rot: Vec<Quat> = vec![Quat::IDENTITY; n_links];
    let mut sim_started = false;
    let mut thud_emitted = false;
    let gravity = Vec3::new(0.0, 0.0, -9.81);
    let floor_z = 0.06;
    let impulse_dur = 0.10_f64;

    for (fi, &t) in out.times.iter().enumerate() {
        if t <= trig + 1e-6 {
            for (li, l) in rig.links.iter().enumerate() {
                let tf = src_clip.sample_link_pose(l.id, t).unwrap_or(l.rest_world);
                pos[li] = tf.pos;
                rot[li] = if let Some(&prev_q) = tracks[li].rotations.last() {
                    if tf.rot.dot(prev_q) < 0.0 {
                        Quat::from_xyzw(-tf.rot.x, -tf.rot.y, -tf.rot.z, -tf.rot.w)
                    } else {
                        tf.rot
                    }
                } else {
                    tf.rot
                };
                tracks[li].positions.push(tf.pos);
                tracks[li].rotations.push(rot[li]);
                tracks[li].scales.push(tf.scale);
            }
            continue;
        }

        if !sim_started {
            sim_started = true;
            // Extract exact incoming finite-difference linear velocities at `trig`
            let t_prev = (trig - dt_frame).max(0.0);
            let h = (trig - t_prev).max(1e-3);
            for (li, l) in rig.links.iter().enumerate() {
                let p_cur = src_clip.sample_link_pose(l.id, trig).unwrap_or(l.rest_world).pos;
                let p_prv = src_clip.sample_link_pose(l.id, t_prev).unwrap_or(l.rest_world).pos;
                vel[li] = (p_cur - p_prv) / h;
            }
            out.events.push(AnimEvent {
                time: t,
                name: "sfx_ragdoll_collapse".into(),
                value: None,
            });
        }

        // Substepped XPBD articulated particle dynamics with C^2 bell-shaped knockback force
        let substeps = 10usize;
        let frame_dt = (t - out.times[fi - 1]).max(1e-4);
        let dt = frame_dt / (substeps as f64);
        let t_base = out.times[fi - 1];
        for step_i in 0..substeps {
            let t_sub = t_base + (step_i as f64 + 0.5) * dt;
            let elapsed = t_sub - trig;
            let force_scale = if elapsed > 0.0 && elapsed < impulse_dur {
                // Smooth raised-cosine pulse whose integral over [0, impulse_dur] equals 1.0
                let s = elapsed / impulse_dur;
                (1.0 - (2.0 * std::f64::consts::PI * s).cos()) / impulse_dur
            } else {
                0.0
            };
            let prev = pos.clone();
            for (li, l) in rig.links.iter().enumerate() {
                let w_imp = if l.name.contains("chest") || l.name.contains("head") || l.name.contains("spine") {
                    1.25
                } else if l.name.contains("foot") {
                    0.18
                } else {
                    0.80
                };
                vel[li] += (gravity + impulse * (w_imp * force_scale)) * dt;
                vel[li] *= (1.0 - 0.95 * dt).max(0.0);
                pos[li] += vel[li] * dt;
            }
            // Project joint bone-length constraints (5 Gauss-Seidel iterations)
            for _ in 0..5 {
                for &(p, c, len, _, _) in &bone_edges {
                    let delta = pos[c] - pos[p];
                    let d = delta.length().max(1e-6);
                    let corr = delta * ((d - len) / d) * 0.5;
                    pos[p] += corr;
                    pos[c] -= corr;
                }
                // Ground plane contact with realistic Coulomb friction (prevents post-collapse skating)
                for (li, l) in rig.links.iter().enumerate() {
                    if pos[li].z < floor_z {
                        pos[li].z = floor_z;
                        let keep = if l.name.contains("foot") { 0.05 } else { 0.45 };
                        let dx = pos[li].x - prev[li].x;
                        let dy = pos[li].y - prev[li].y;
                        pos[li].x = prev[li].x + dx * keep;
                        pos[li].y = prev[li].y + dy * keep;
                    }
                }
            }
            for li in 0..n_links {
                vel[li] = (pos[li] - prev[li]) / dt;
                if pos[li].z <= floor_z + 1e-3 && vel[li].z < 0.0 {
                    vel[li].z = -vel[li].z * 0.05;
                }
            }
        }

        // Reconstruct bone orientations smoothly from solved child segment directions
        for &(p, c, _, rest_dir, rest_rot) in &bone_edges {
            let cur_dir = (pos[c] - pos[p]).normalize_or_zero();
            if cur_dir.length_sq() > 1e-4 {
                rot[p] = Quat::from_rotation_arc(rest_dir, cur_dir).mul(rest_rot).normalize();
            }
        }
        // Propagate parent orientation to leaf links
        for &(p, c, _, _, _) in &bone_edges {
            if !bone_edges.iter().any(|&(pp, _, _, _, _)| pp == c) {
                let p_dq = rot[p].mul(rig.links[p].rest_world.rot.conjugate()).normalize();
                rot[c] = p_dq.mul(rig.links[c].rest_world.rot).normalize();
            }
        }
        // Enforce continuous quaternion hemisphere across frames (prevents QUAT_HEMISPHERE_FLIP)
        for li in 0..n_links {
            if let Some(&prev_q) = tracks[li].rotations.last() {
                if rot[li].dot(prev_q) < 0.0 {
                    rot[li] = Quat::from_xyzw(-rot[li].x, -rot[li].y, -rot[li].z, -rot[li].w);
                }
            }
        }

        if !thud_emitted {
            if let Some(ch) = rig.link_id("chest").or_else(|| rig.link_id("pelvis")) {
                if pos[ch.0].z <= floor_z + 0.10 {
                    thud_emitted = true;
                    out.events.push(AnimEvent {
                        time: t,
                        name: "sfx_body_thud".into(),
                        value: None,
                    });
                }
            }
        }

        for li in 0..n_links {
            tracks[li].positions.push(pos[li]);
            tracks[li].rotations.push(rot[li]);
            tracks[li].scales.push(Vec3::ONE);
        }
    }

    // Preserve pre-trigger events from source clip
    for ev in &src_clip.events {
        if ev.time <= trig {
            out.events.push(ev.clone());
        }
    }
    out.link_tracks = tracks;
    crate::polish::apply_motion_polish_3d(rig, &mut out, 2);
    out
}

/// How thick a bone is for the ground when the rig gives it no shape, in metres.
const BARE_BONE_RADIUS: f64 = 0.02;

/// `rig` as it stands in `poses`, for the solver, which knows no bone scale: a stretched or mirrored bone becomes a
/// bone of that shape. Every link is free to fall, as far as the ground, or to height 0 without one. A figure on two
/// legs bends its joints only as far as a body does.
fn limp_rig_2d(rig: &Rig2D, poses: &[Transform2D]) -> Rig2D {
    let mut limp = rig.clone();
    let shape_of = |l: LinkId| Transform2D { pos: Vec2::ZERO, rot: Rot2::IDENTITY, ..poses[l.0] };
    let flipped = |l: LinkId| poses[l.0].is_flipped() != rig.links[l.0].rest_world.is_flipped();
    for link in &mut limp.links {
        let shape = shape_of(link.id);
        link.rest_world = Transform2D::from_pos_rot(poses[link.id.0].pos, poses[link.id.0].rot);
        link.inertial.com_local = shape.transform_point(link.inertial.com_local);
        link.colliders = link.colliders.iter().map(|c| c.scaled(shape.scale)).collect();
        link.is_static = false;
        if link.colliders.is_empty() && link.mesh.is_none() {
            // A bare bone is a thin rod, and only for the ground: it passed through other parts before.
            let end = shape.transform_point(Vec2::new(link.bone_length.unwrap_or(0.0), 0.0));
            link.colliders.push(Shape2D::Capsule { a: Vec2::ZERO, b: end, radius: BARE_BONE_RADIUS });
            limp.contact_excludes.extend(rig.links.iter().map(|other| (link.id.min(other.id), link.id.max(other.id))));
        }
    }
    limp.ground_y.get_or_insert(0.0);
    // In a scene of two figures each name has its figure's letter in front.
    let two_legged: Vec<&str> = rig.links.iter().filter_map(|l| l.name.strip_suffix("shin_L")).collect();
    let body_range = |name: &str| two_legged.iter().find_map(|figure| name.strip_prefix(figure)).and_then(limp_range_2d);
    for j in &mut limp.joints {
        j.axis_parent = poses[j.parent.0].rot.unrotate(j.axis_world(rig, &poses[j.parent.0]));
        j.anchor_parent = shape_of(j.parent).transform_point(j.anchor_parent);
        j.anchor_child = shape_of(j.child).transform_point(j.anchor_child);
        let side = if flipped(j.child) { -1.0 } else { 1.0 };
        j.rest_rel_angle *= side;
        if let JointKind2D::Revolute { range } = &mut j.kind {
            let own = range.or_else(|| body_range(&rig.links[j.child.0].name));
            // The clip may have bent it farther already.
            let turn = poses[j.child.0].rot.angle() - poses[j.parent.0].rot.angle() - j.rest_rel_angle;
            let start = angle_diff(0.0, turn);
            *range = own.map(|(lo, hi)| {
                let (a, b) = (lo * side, hi * side);
                (a.min(b).min(start), a.max(b).max(start))
            });
        }
    }
    limp
}

/// Let the figure of an animated 2D clip fall limp at `trigger_time`: it goes on from the pose and speed that it has
/// then, pushed by `impulse` (m/s).
#[must_use]
pub fn generate_ragdoll_death_2d(
    rig: &Rig2D,
    src_clip: &Clip2D,
    trigger_time: f64,
    extra_duration: f64,
    impulse: Vec2,
    name: impl Into<String>,
) -> Clip2D {
    let fps = src_clip.fps.max(24.0);
    let trig = trigger_time.clamp(0.0, src_clip.duration);
    let total_dur = (trig + extra_duration.max(0.5)).max(0.6);
    let mut out = Clip2D::new(name, total_dur, fps, false);
    out.cloth_sim = src_clip.cloth_sim.clone();
    out.motors = src_clip.motors.clone();
    out.is_physics_sim = true;
    let mut tracks = init_link_tracks_2d(rig, out.num_frames());

    let start = src_clip.sample_all_links(rig, trig);
    let limp = limp_rig_2d(rig, &start);
    let cfg = XpbdConfig2D { gravity: rig.gravity, velocity_damping: 0.4, angular_damping: 1.0, substeps: 24, ..XpbdConfig2D::default() };
    let mut solver = XpbdSolver2D::from_rig(&limp, cfg);
    let t_prev = (trig - 1.0 / fps).max(0.0);
    let before = src_clip.sample_all_links(rig, t_prev);
    let h = (trig - t_prev).max(1e-3);
    for (link, l) in rig.links.iter().zip(&limp.links) {
        let (now, then) = (&start[l.id.0], &before[l.id.0]);
        let com = link.inertial.com_local;
        let push = if l.name.contains("torso") || l.name.contains("head") {
            1.25
        } else if l.name.contains("foot") {
            0.25
        } else {
            0.80
        };
        let vel = (now.transform_point(com) - then.transform_point(com)) / h + impulse * push;
        solver.set_link_velocity(l.id, vel, angle_diff(then.rot.angle(), now.rot.angle()) / h);
    }

    let floor_y = limp.ground_y.unwrap_or(0.0);
    let trunk = rig.link_id("torso").unwrap_or(rig.root);
    let mut thud = None;
    let mut fell_at = None;
    let mut now = trig;
    for &t in &out.times {
        if t <= trig + 1e-6 {
            push_frame_poses_2d(&mut tracks, &src_clip.sample_all_links(rig, t));
            continue;
        }
        fell_at.get_or_insert(t);
        solver.step(&limp, t - now, &HashMap::new());
        now = t;
        let mut poses = solver.link_transforms();
        for (pose, first) in poses.iter_mut().zip(&start) {
            (pose.scale, pose.shear) = (first.scale, first.shear);
        }
        if thud.is_none() && poses[trunk.0].pos.y <= floor_y + 0.17 {
            thud = Some(t);
        }
        push_frame_poses_2d(&mut tracks, &poses);
    }

    for (time, name) in [(fell_at, "sfx_ragdoll_collapse"), (thud, "sfx_body_thud")] {
        out.events.extend(time.map(|time| AnimEvent { time, name: name.into(), value: None }));
    }
    out.events.extend(src_clip.events.iter().filter(|ev| ev.time <= trig).cloned());
    out.link_tracks = tracks;
    out
}
