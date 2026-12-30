//! Seamless Velocity-Matched Animated → Articulated XPBD Ragdoll Collapse (`ragdoll_death`)
//! for both 3D (`RigGraph`/`Clip`) and 2D (`Rig2D`/`Clip2D`).

use crate::d2::procedural::{init_link_tracks_2d, push_frame_poses_2d};
use crate::procedural::{init_link_tracks, push_frame_poses};
use bonedry_bind::limp_range_2d;
use bonedry_core::clip::LimpSpan;
use bonedry_core::d2::angle_diff;
use bonedry_core::{
    AnimEvent, Clip, Clip2D, JointKind, JointKind2D, Link, LinkId, Rig2D, RigGraph, Rot2, Shape2D, Transform,
    Transform2D, Vec2, Vec3,
};
use bonedry_solve::{XpbdConfig, XpbdConfig2D, XpbdSolver, XpbdSolver2D};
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
    let trig = trigger_time.clamp(0.0, src_clip.duration);
    let total_dur = (trig + extra_duration.max(0.5)).max(0.6);
    let mut out = Clip::new(name, total_dur, fps, false);
    out.blow_as(&[src_clip]);
    out.limp = rig.links.iter().map(|l| LimpSpan { link: l.id, start: trig, end: total_dur }).collect();
    out.motors = src_clip.motors.clone();
    let pose_at = |t: f64| -> Vec<Transform> { rig.links.iter().map(|l| src_clip.sample_link_pose(l.id, t).unwrap_or(l.rest_world)).collect() };
    let mut tracks = init_link_tracks(rig, out.num_frames());

    // All that the solver starts from is rounded, as its state is.
    let rounded = |poses: Vec<Transform>| -> Vec<Transform> {
        poses.iter().map(|p| Transform { pos: p.pos.rounded(1e7), rot: p.rot.rounded(1e7), scale: p.scale.rounded(1e7) }).collect()
    };
    let start = rounded(pose_at(trig));
    let (mut limp, own_kinds) = limp_rig_3d(rig, &start);
    let first_kinds: Vec<_> = limp.joints.iter().map(|j| j.kind.clone()).collect();
    let cfg = XpbdConfig { gravity: Vec3::new(0.0, 0.0, -9.81), velocity_damping: 0.002, substeps: 1, iterations_per_substep: 8, ..XpbdConfig::default() };
    let mut solver = XpbdSolver::from_rig(&limp, cfg);
    solver.set_link_poses(&limp, &start.iter().map(|p| Transform::from_pos_rot(p.pos, p.rot)).collect::<Vec<_>>());
    let floor: Vec<_> = rig.links.iter().flat_map(|l| ground_points(l, start[l.id.0].scale)).collect();
    solver.stand_on(0.0, &floor);
    let t_prev = (trig - 1.0 / fps).max(0.0);
    let before = rounded(pose_at(t_prev));
    let h = (trig - t_prev).max(1e-3);
    for l in &rig.links {
        let (now, then, com) = (&start[l.id.0], &before[l.id.0], l.inertial.com_local);
        let push = if l.name.contains("chest") || l.name.contains("head") || l.name.contains("spine") {
            1.25
        } else if l.name.contains("foot") {
            0.18
        } else {
            0.80
        };
        let vel = (now.transform_point(com) - then.transform_point(com)) / h + impulse * push;
        solver.set_link_velocity(l.id, vel, now.rot.mul(then.rot.conjugate()).log_so3() / h);
    }

    solver.round_state();

    let trunk = rig.link_id("chest").or_else(|| rig.link_id("pelvis")).unwrap_or(rig.root);
    let mut thud = None;
    let mut fell_at = None;
    let mut now = trig;
    for &t in &out.times {
        if t <= trig + 1e-6 {
            push_frame_poses(&mut tracks, &pose_at(t));
            continue;
        }
        fell_at.get_or_insert(t);
        for k in 1..=STEPS {
            let back = ((now + (t - now) * f64::from(k) / f64::from(STEPS) - trig) / COME_BACK).min(1.0);
            for (j, (first, own)) in limp.joints.iter_mut().zip(first_kinds.iter().zip(&own_kinds)) {
                j.kind = coming_back(first, own, back);
            }
            solver.step(&limp, (t - now) / f64::from(STEPS), &HashMap::new());
            solver.round_state();
        }
        now = t;
        let mut poses = solver.link_world_transforms();
        for (pose, first) in poses.iter_mut().zip(&start) {
            pose.scale = first.scale;
        }
        if thud.is_none() && poses[trunk.0].pos.z <= 0.2 {
            thud = Some(t);
        }
        push_frame_poses(&mut tracks, &poses);
    }

    for (time, name) in [(fell_at, "sfx_ragdoll_collapse"), (thud, "sfx_body_thud")] {
        out.events.extend(time.map(|time| AnimEvent { time, name: name.into(), value: None }));
    }
    // Preserve pre-trigger events from source clip
    out.events.extend(src_clip.events.iter().filter(|ev| ev.time <= trig).cloned());
    out.link_tracks = tracks;
    out
}

/// How long a joint that the clip had bent too far takes to come back to its limit, in seconds.
const COME_BACK: f64 = 0.25;

/// How many times the solver moves the parts between two frames. The limits come back as often: the solver makes speed of
/// a jump, so one jump a frame would throw the limb.
const STEPS: u32 = 24;

/// The range `back` of the way from `first` to `own`.
fn range_coming_back(first: (f64, f64), own: (f64, f64), back: f64) -> (f64, f64) {
    (first.0 + (own.0 - first.0) * back, first.1 + (own.1 - first.1) * back)
}

/// A joint with its limits `back` of the way from `first` to `own`.
fn coming_back(first: &JointKind, own: &JointKind, back: f64) -> JointKind {
    let ease = |a: Option<(f64, f64)>, b: Option<(f64, f64)>| Some(range_coming_back(a?, b?, back));
    let mut now = first.clone();
    match (&mut now, own) {
        (JointKind::Hinge { range, .. }, JointKind::Hinge { range: own, .. })
        | (JointKind::Slider { range, .. }, JointKind::Slider { range: own, .. }) => *range = ease(*range, *own),
        (JointKind::Ball { swing_limit, twist_limit }, JointKind::Ball { swing_limit: swing, twist_limit: twist }) => {
            *swing_limit = swing_limit.zip(*swing).map(|(a, b)| a + (b - a) * back);
            *twist_limit = ease(*twist_limit, *twist);
        }
        _ => {}
    }
    now
}

/// How thick a bone of a figure is for the ground when the rig gives it no shape, in metres.
const LIMB_RADIUS: f64 = 0.06;

/// The places on a link that cannot go through the floor: the outermost ones of its shape, or the ends of a bone.
fn ground_points(link: &Link, scale: Vec3) -> Vec<(LinkId, Vec3, f64)> {
    let Some(mesh) = &link.mesh else {
        let tail = link.bone_tail_local.unwrap_or(Vec3::ZERO);
        return [Vec3::ZERO, tail].map(|p| (link.id, p.comp_mul(scale), LIMB_RADIUS)).to_vec();
    };
    let mut outer: Vec<usize> = Vec::new();
    let side = |k: i32| f64::from(k % 3 - 1);
    for way in (0..27).map(|k| Vec3::new(side(k), side(k / 3), side(k / 9))) {
        let along = |k: &usize| mesh.positions[*k].dot(way);
        outer.extend((0..mesh.positions.len()).max_by(|a, b| along(a).total_cmp(&along(b))));
    }
    (0..mesh.positions.len()).filter(|k| outer.contains(k)).map(|k| (link.id, mesh.positions[k].comp_mul(scale), 0.0)).collect()
}

/// How far a joint of a figure on two legs lets a bone swing when the rig does not say, in radians.
fn limp_swing_3d(bone: &str) -> Option<f64> {
    let limits = [("thigh", 1.6), ("foot", 0.6), ("upper_arm", 2.4), ("forearm", 2.4), ("head", 0.7), ("neck", 0.7), ("chest", 0.7), ("spine", 0.7)];
    limits.into_iter().find(|(part, _)| bone.contains(part)).map(|(_, most)| most)
}

/// `rig` for a solver that knows no bone scale: each bone has the size it has in `poses`, and every link is free to
/// fall. A figure on two legs bends its joints only as far as a body does, or as far as the clip had bent them.
///
/// Also the limits that each joint comes back to, where the clip had bent it farther.
fn limp_rig_3d(rig: &RigGraph, poses: &[Transform]) -> (RigGraph, Vec<JointKind>) {
    let mut limp = rig.clone();
    for link in &mut limp.links {
        let scale = poses[link.id.0].scale;
        link.is_static = false;
        link.inertial.com_local = link.inertial.com_local.comp_mul(scale);
        if link.mesh.is_none() {
            // A bare bone is a rod of a kilogram for each decimetre.
            let length = link.bone_tail_local.map_or(0.0, |t| t.comp_mul(scale).length()).max(0.05);
            link.inertial.mass = 10.0 * length;
            let turn = link.inertial.mass * (length * length / 12.0 + LIMB_RADIUS * LIMB_RADIUS / 4.0);
            link.inertial.diag_inertia = Vec3::new(turn, turn, turn);
        }
    }
    // In a scene of two figures each name has its figure's letter in front.
    let two_legged: Vec<&str> = rig.links.iter().filter_map(|l| l.name.strip_suffix("shin_L")).collect();
    let mut own_kinds = Vec::with_capacity(limp.joints.len());
    for j in &mut limp.joints {
        let value = j.value_at(&poses[j.parent.0], &poses[j.child.0]);
        let [parent, child] = [j.parent, j.child].map(|l| poses[l.0]);
        j.anchor_parent = j.anchor_parent.comp_mul(parent.scale);
        j.anchor_child = j.anchor_child.comp_mul(child.scale);
        let twist = j.ball_twist(parent.rot, child.rot).unwrap_or(0.0);
        let swing = parent.rot.rotate_vec3(j.axis_parent).angle_to(child.rot.rotate_vec3(j.axis_child));
        let name = &rig.links[j.child.0].name;
        if let JointKind::Ball { swing_limit, twist_limit } = &mut j.kind {
            let body = two_legged.iter().find_map(|figure| name.strip_prefix(figure)).and_then(limp_swing_3d);
            *swing_limit = swing_limit.or(body);
            *twist_limit = twist_limit.or(body.map(|_| (-0.7, 0.7)));
        }
        own_kinds.push(j.kind.clone());
        let widened = |range: Option<(f64, f64)>, to: f64| range.map(|(lo, hi)| (lo.min(to), hi.max(to)));
        match &mut j.kind {
            JointKind::Ball { swing_limit, twist_limit } => {
                *swing_limit = swing_limit.map(|most| most.max(swing));
                *twist_limit = widened(*twist_limit, twist);
            }
            JointKind::Hinge { range, .. } | JointKind::Slider { range, .. } => *range = widened(*range, value),
            _ => {}
        }
    }
    (limp, own_kinds)
}

/// How thick a bone is for the ground when the rig gives it no shape, in metres.
const BARE_BONE_RADIUS: f64 = 0.02;

/// `rig` as it stands in `poses`, for the solver, which knows no bone scale: a stretched or mirrored bone becomes a
/// bone of that shape. Every link is free to fall, as far as the ground, or to height 0 without one. A figure on two
/// legs bends its joints only as far as a body does.
///
/// Also the range that each joint comes back to, where the clip had bent it farther.
fn limp_rig_2d(rig: &Rig2D, poses: &[Transform2D]) -> (Rig2D, Vec<Option<(f64, f64)>>) {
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
    let mut own_ranges = vec![None; limp.joints.len()];
    for (j, own_range) in limp.joints.iter_mut().zip(&mut own_ranges) {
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
            *own_range = own.map(|(lo, hi)| ((lo * side).min(hi * side), (lo * side).max(hi * side)));
            *range = own_range.map(|(lo, hi)| (lo.min(start), hi.max(start)));
        }
    }
    (limp, own_ranges)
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
    out.blow_as(&[src_clip]);
    out.motors = src_clip.motors.clone();
    out.is_physics_sim = true;
    let mut tracks = init_link_tracks_2d(rig, out.num_frames());

    let start = src_clip.sample_all_links(rig, trig);
    let (mut limp, own_ranges) = limp_rig_2d(rig, &start);
    let first_ranges: Vec<_> = limp.joints.iter().map(|j| j.range()).collect();
    let cfg = XpbdConfig2D { gravity: rig.gravity, velocity_damping: 0.4, angular_damping: 1.0, substeps: 1, ..XpbdConfig2D::default() };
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
        for k in 1..=STEPS {
            let back = ((now + (t - now) * f64::from(k) / f64::from(STEPS) - trig) / COME_BACK).min(1.0);
            for (j, (first, own)) in limp.joints.iter_mut().zip(first_ranges.iter().zip(&own_ranges)) {
                if let (JointKind2D::Revolute { range }, Some(a), Some(b)) = (&mut j.kind, first, own) {
                    *range = Some(range_coming_back(*a, *b, back));
                }
            }
            solver.step(&limp, (t - now) / f64::from(STEPS), &HashMap::new());
        }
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
