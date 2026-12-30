use crate::spring::{spring_follow_quat, spring_follow_vec3};
use bonedry_core::d2::wrap_angle_pi;
use bonedry_core::{Axis, Clip, EqualityConstraint, JointId, JointKind, JointTrack, LinkId, LinkTrack, Quat, RigGraph, Transform, Vec3};
use bonedry_solve::{
    fabrik_pose, piston_halves, solve_sdls_ik_with_balls, EffectorTarget, JointDrive, SdlsConfig, SecondaryTask, XpbdConfig, XpbdSolver,
};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EaseMode {
    Linear,
    Cubic,
    Smoothstep,
    Sine,
}

impl EaseMode {
    pub fn eval(self, u: f64) -> f64 {
        let u = u.clamp(0.0, 1.0);
        match self {
            EaseMode::Linear => u,
            EaseMode::Cubic => {
                if u < 0.5 {
                    4.0 * u * u * u
                } else {
                    1.0 - (-2.0 * u + 2.0).powi(3) * 0.5
                }
            }
            EaseMode::Smoothstep => u * u * (3.0 - 2.0 * u),
            EaseMode::Sine => 0.5 * (1.0 - (PI * u).cos()),
        }
    }

    pub fn parse(s: &str) -> Self {
        match s {
            "linear" => EaseMode::Linear,
            "cubic" => EaseMode::Cubic,
            "sine" => EaseMode::Sine,
            _ => EaseMode::Smoothstep,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExplodeAxis {
    Auto,
    Axis(Axis),
}

pub(crate) fn init_link_tracks(rig: &RigGraph, num_frames: usize) -> Vec<LinkTrack> {
    rig.links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(num_frames),
            rotations: Vec::with_capacity(num_frames),
            scales: Vec::with_capacity(num_frames),
        })
        .collect()
}

pub(crate) fn push_frame_poses(tracks: &mut [LinkTrack], poses: &[Transform]) {
    for (tr, tf) in tracks.iter_mut().zip(poses.iter()) {
        let rot = if let Some(&prev) = tr.rotations.last() {
            tf.rot.normalize().align_hemisphere(prev)
        } else {
            tf.rot.normalize()
        };
        tr.positions.push(tf.pos);
        tr.rotations.push(rot);
        tr.scales.push(tf.scale);
    }
}

/// Deterministic exploded assembly clip along parent->child or explicit axis.
/// When `looped == true`, expands out and returns smoothly with zero velocity seam jump.
pub fn generate_explode(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    axis: ExplodeAxis,
    factor: f64,
    ease: EaseMode,
) -> Clip {
    let mut clip = Clip::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);

    let root_pos = rig
        .links
        .get(rig.root.0)
        .map(|l| l.rest_world.pos)
        .unwrap_or(Vec3::ZERO);

    let dirs: Vec<Vec3> = rig
        .links
        .iter()
        .enumerate()
        .map(|(i, l)| {
            if l.id == rig.root {
                return Vec3::ZERO;
            }
            match axis {
                ExplodeAxis::Axis(a) => a.unit() * ((i as f64) * 0.15 * factor),
                ExplodeAxis::Auto => {
                    let delta = l.rest_world.pos - root_pos;
                    if delta.length() > 1e-5 {
                        delta * (factor - 1.0).max(0.2)
                    } else {
                        Vec3::Z * (0.12 * (i as f64) * factor)
                    }
                }
            }
        })
        .collect();

    for &t in &clip.times {
        let u = (t / clip.duration).clamp(0.0, 1.0);
        let phase = if looped {
            // C^1 smooth out-and-back: 0.5 * (1 - cos(2*pi*u)) has zero vel at u=0 and u=1!
            0.5 * (1.0 - (2.0 * PI * u).cos())
        } else {
            ease.eval(u)
        };
        let poses: Vec<Transform> = rig
            .links
            .iter()
            .enumerate()
            .map(|(i, l)| Transform {
                pos: l.rest_world.pos + dirs[i] * phase,
                rot: l.rest_world.rot,
                scale: l.rest_world.scale,
            })
            .collect();
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Smooth orbital turntable rotation of the entire assembly around `axis` centered on assembly CoM.
pub fn generate_turntable(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    turns: f64,
    axis: Axis,
) -> Clip {
    let looped = (turns - turns.round()).abs() < 1e-6 && turns.abs() >= 1.0;
    let mut clip = Clip::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);

    let mut pivot = Vec3::ZERO;
    if !rig.links.is_empty() {
        for l in &rig.links {
            pivot += l.rest_world.pos;
        }
        pivot = pivot / (rig.links.len() as f64);
    }
    let ax = axis.unit();

    for &t in &clip.times {
        let u = (t / clip.duration).clamp(0.0, 1.0);
        let angle = 2.0 * PI * turns * u;
        let q_turn = Quat::from_axis_angle(ax, angle);
        let poses: Vec<Transform> = rig
            .links
            .iter()
            .map(|l| {
                let rel = l.rest_world.pos - pivot;
                Transform {
                    pos: pivot + q_turn.rotate_vec3(rel),
                    rot: q_turn.mul(l.rest_world.rot).normalize(),
                    scale: l.rest_world.scale,
                }
            })
            .collect();
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

#[derive(Debug, Clone)]
pub struct ActuateTarget {
    pub joint_id: JointId,
    pub from: f64,
    pub to: f64,
    pub ease: EaseMode,
    /// If true, smoothly cycles `from -> to -> from` (or continuous ramp if `continuous == true`).
    pub cyclic: bool,
    pub continuous: bool,
}

/// Drive one or more joints/pistons through the Müller XPBD solver so closed-loop 4-bar linkages,
/// pistons, and gear-coupled slaves follow with `< 1e-5 m` residual.
pub fn generate_actuate(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    targets: &[ActuateTarget],
    xpbd_config: XpbdConfig,
) -> Clip {
    drive_joints(rig, Clip::new(name, duration, fps, looped), targets, &[], xpbd_config)
}

/// `generate_actuate` into an empty `clip`, with the joints of `held` at the values given for each frame.
fn drive_joints(rig: &RigGraph, mut clip: Clip, targets: &[ActuateTarget], held: &[(JointId, Vec<f64>)], xpbd_config: XpbdConfig) -> Clip {
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);
    let mut joint_tracks: Vec<JointTrack> = rig
        .joints
        .iter()
        .map(|j| JointTrack {
            joint_id: j.id,
            joint_name: j.name.clone(),
            values: Vec::with_capacity(n),
        })
        .collect();

    let mut solver = XpbdSolver::from_rig(rig, xpbd_config);
    let dt = if n > 1 { clip.duration / ((n - 1) as f64) } else { 1.0 / 60.0 };

    let mut max_loop_res = 0.0f64;
    let mut peak_torques = vec![0.0f64; rig.joints.len()];

    let values_at = |frame: usize| -> Vec<(JointId, f64)> {
        let u = (clip.times[frame] / clip.duration).clamp(0.0, 1.0);
        let driven = targets.iter().map(|tgt| {
            let val = if tgt.continuous {
                tgt.from + (tgt.to - tgt.from) * u
            } else if tgt.cyclic {
                // C^infinity smooth cyclic sine wave: from -> to -> from
                let s = 0.5 * (1.0 - (2.0 * PI * u).cos());
                tgt.from + (tgt.to - tgt.from) * s
            } else {
                let s = tgt.ease.eval(u);
                tgt.from + (tgt.to - tgt.from) * s
            };
            (tgt.joint_id, val)
        });
        held.iter().map(|(id, values)| (*id, values[frame])).chain(driven).collect()
    };
    let drives = |values: &[(JointId, f64)], part: f64| -> HashMap<JointId, JointDrive> {
        values.iter().map(|&(id, value)| (id, JointDrive::Position { target: value * part, compliance: 0.0 })).collect()
    };

    // Settle initial frame cleanly before recording
    let init = values_at(0);
    let turned = init.iter().filter(|v| !matches!(rig.joints[v.0.0].kind, JointKind::Slider { .. }));
    for part in parts_of_start(turned.map(|v| v.1)) {
        solver.step(rig, dt, &drives(&init, part));
    }
    let init_drives = drives(&init, 1.0);
    for _ in 0..4 {
        solver.step(rig, dt, &init_drives);
    }

    for frame in 0..n {
        let rep = solver.step(rig, dt, &drives(&values_at(frame), 1.0));
        max_loop_res = max_loop_res.max(rep.max_loop_residual_m);
        for (jid, tau) in rep.joint_torques_nm {
            if tau > peak_torques[jid.0] {
                peak_torques[jid.0] = tau;
            }
        }
        for (j_idx, &ang) in rep.joint_angles.iter().enumerate() {
            joint_tracks[j_idx].values.push(ang);
        }
        let poses = solver.link_world_transforms();
        push_frame_poses(&mut tracks, &poses);
    }

    clip.motors = targets.iter().map(|t| t.joint_id).collect();
    clip.link_tracks = tracks;
    clip.joint_tracks = joint_tracks;
    clip.max_loop_residual_m = max_loop_res;
    clip.peak_joint_torques = rig
        .joints
        .iter()
        .enumerate()
        .map(|(i, j)| (j.name.clone(), peak_torques[i]))
        .collect();
    clip
}

/// Each link after the one that carries it, with the joint between them. A part that no joint holds goes with the
/// first part it is pinned or welded to.
fn outwards(rig: &RigGraph, tree: &[JointId]) -> Vec<(usize, usize, Option<JointId>)> {
    let mut ways = Vec::new();
    let mut jointed = vec![false; rig.links.len()];
    for &j in tree {
        let (up, link) = (rig.joints[j.0].parent.0, rig.joints[j.0].child.0);
        ways.push((up, link, Some(j)));
        jointed[link] = true;
    }
    for eq in &rig.equalities {
        if let EqualityConstraint::Connect { link_a, link_b, .. } | EqualityConstraint::Weld { link_a, link_b, .. } = eq {
            for (up, link) in [(link_a.0, link_b.0), (link_b.0, link_a.0)] {
                if !jointed[link] {
                    ways.push((up, link, None));
                }
            }
        }
    }
    let mut out = Vec::new();
    let mut reached = vec![false; rig.links.len()];
    reached[rig.root.0] = true;
    loop {
        if let Some(&way) = ways.iter().find(|w| reached[w.0] && !reached[w.1]) {
            reached[way.1] = true;
            out.push(way);
        } else if let Some(loose) = (0..reached.len()).find(|&l| !reached[l] && !jointed[l]) {
            reached[loose] = true;
        } else {
            return out;
        }
    }
}

/// The link that a joint moves: its child, or its parent where the joint closes a ring back to a link above.
/// `up` is the link that carries each link.
pub(crate) fn moved_end(up: &[Option<usize>], parent: usize, child: usize) -> usize {
    if line_up(up, parent).contains(&child) { parent } else { child }
}

/// `link` and all that carries it.
fn line_up(up: &[Option<usize>], link: usize) -> Vec<usize> {
    std::iter::successors(Some(link), |&l| up[l]).collect()
}

/// Whether each link is part of a closed machine with one of `moved`. The links from one end of a ring to the other
/// move together, and so do the two that a gear joins.
pub(crate) fn same_machine(up: &[Option<usize>], rings: &[(usize, usize)], gears: &[(usize, usize)], moved: &[usize]) -> Vec<bool> {
    let mut of: Vec<usize> = (0..up.len()).collect();
    let mut join = |a: usize, b: usize| {
        let (old, new) = (of[a], of[b]);
        of.iter_mut().filter(|m| **m == old).for_each(|m| *m = new);
    };
    for &(a, b) in rings {
        let mut first = None;
        for (from, to) in [(a, b), (b, a)] {
            let other = line_up(up, to);
            // What nothing carries stands still.
            for link in line_up(up, from).into_iter().take_while(|l| !other.contains(l) && up[*l].is_some()) {
                join(*first.get_or_insert(link), link);
            }
        }
    }
    gears.iter().for_each(|&(a, b)| join(a, b));
    of.iter().map(|m| moved.iter().any(|&l| of[l] == *m)).collect()
}

/// The most whole turns from rest at which a motor that a clip holds is looked for.
const MAX_START_TURNS: i32 = 16;

/// The parts of the way from rest at which joints that start turned by `turns` stop, so that none goes half a turn in
/// one step: a half turn looks the same both ways round.
pub(crate) fn parts_of_start(turns: impl Iterator<Item = f64>) -> impl Iterator<Item = f64> {
    let quarters = (turns.map(f64::abs).fold(0.0, f64::max) / FRAC_PI_2 - 1e-9).ceil().clamp(1.0, 64.0) as usize;
    (1..quarters).map(move |k| k as f64 / quarters as f64)
}

/// The value of each of the `motors` at each time, as `read` finds it. What `turns` may go round more than once.
/// `gears` are (master, slave, ratio, phase).
pub(crate) fn held_motors(
    motors: Vec<JointId>,
    times: &[f64],
    gears: &[(JointId, JointId, f64, f64)],
    turns: &dyn Fn(JointId) -> bool,
    read: &dyn Fn(JointId, f64) -> f64,
) -> Vec<(JointId, Vec<f64>)> {
    let mut held = Vec::new();
    for id in motors {
        // The poses show no whole turns, nor half a turn one way from the other. What the motor drives itself does,
        // unless that comes round to the same place: then the fewest turns count.
        let seen = read(id, 0.0);
        let mut start = (f64::INFINITY, seen);
        for k in (0..=MAX_START_TURNS).flat_map(|k| [-seen.signum() * k as f64, seen.signum() * k as f64]) {
            let value = seen + k * TAU;
            let off = |g: &&(JointId, JointId, f64, f64)| wrap_angle_pi(g.2 * value + g.3 - read(g.1, 0.0)).abs();
            let off = gears.iter().filter(|g| g.0 == id && turns(g.1)).map(|g| off(&g)).fold(0.0, f64::max);
            if off < start.0 - 1e-3 {
                start = (off, value);
            }
        }
        let mut all: Vec<f64> = Vec::new();
        for &t in times {
            let (value, last) = (read(id, t), all.last().copied().unwrap_or(start.1));
            // The solver counts whole turns.
            all.push(if turns(id) { last + wrap_angle_pi(value - last) } else { value });
        }
        held.push((id, all));
    }
    held
}

/// Drive joints of a clip that moves already: what hangs on them moves as `generate_actuate` moves it, held where
/// the clip has the rest of the figure. The motors that the clip has stay where they are.
pub fn apply_actuate(rig: &RigGraph, clip: &mut Clip, targets: &[ActuateTarget]) {
    let (tree, loops) = rig.partition_spanning_tree();
    let ways = outwards(rig, &tree);
    let mut above = vec![None; rig.links.len()];
    ways.iter().for_each(|&(up, link, _)| above[link] = Some(up));
    let end = |j: JointId| moved_end(&above, rig.joints[j.0].parent.0, rig.joints[j.0].child.0);
    let mut rings: Vec<(usize, usize)> = loops.iter().map(|j| (rig.joints[j.0].parent.0, rig.joints[j.0].child.0)).collect();
    rings.extend(rig.pistons.iter().map(|p| (p.base_link.0, p.target_link.0)));
    let (mut gears, mut ratios) = (Vec::new(), Vec::new());
    for eq in &rig.equalities {
        match eq {
            EqualityConstraint::Connect { link_a, link_b, .. } | EqualityConstraint::Weld { link_a, link_b, .. } => rings.push((link_a.0, link_b.0)),
            EqualityConstraint::GearCouple { master_joint, slave_joint, ratio, phase_offset, .. } => {
                gears.push((end(*master_joint), end(*slave_joint)));
                ratios.push((*master_joint, *slave_joint, *ratio, *phase_offset));
            }
        }
    }
    let moved: Vec<usize> = targets.iter().map(|t| end(t.joint_id)).collect();
    let moving = same_machine(&above, &rings, &gears, &moved);
    // The motors that share a machine with a new one stay where the clip has them.
    let old = clip.motors.iter().copied().filter(|&m| moving[end(m)] && targets.iter().all(|t| t.joint_id != m));
    let empty = Clip::new("", clip.duration, clip.fps, clip.looped);
    let held = held_motors(old.collect(), &empty.times, &ratios, &|id| !matches!(rig.joints[id.0].kind, JointKind::Slider { .. }), &|id, t| {
        let j = &rig.joints[id.0];
        let pose = |l: LinkId| clip.sample_link_pose(l, t).unwrap_or(rig.links[l.0].rest_world);
        j.value_at(&pose(j.parent), &pose(j.child))
    });
    let drive = drive_joints(rig, empty, targets, &held, XpbdConfig::default());
    let poses: Vec<Vec<Transform>> = clip.times.iter().map(|&t| drive.sample_all_links(rig, t)).collect();
    let mut driven = vec![false; rig.links.len()];
    // For each driven link, the nearest link above it that is not driven.
    let mut holder = vec![None; rig.links.len()];
    for (up, link, joint) in ways {
        let held = |at: &Transform, to: &Transform| (at.rot.conjugate().rotate_vec3(to.pos - at.pos), at.rot.conjugate().mul(to.rot));
        // In a machine a driven joint moves others too, through its rings and gears.
        let turned = || {
            let still = held(&rig.links[up].rest_world, &rig.links[link].rest_world);
            poses.iter().map(|p| held(&p[up], &p[link])).any(|(pos, rot)| (pos - still.0).length() > 1e-4 || rot.angle_between(still.1) > 1e-3)
        };
        driven[link] = driven[up] || targets.iter().any(|t| Some(t.joint_id) == joint) || (moving[link] && turned());
        holder[link] = if driven[up] { holder[up] } else { Some(up) };
    }
    let before = clip.link_tracks.clone();
    for tr in clip.link_tracks.iter_mut().filter(|t| driven[t.link_id.0]) {
        let link = tr.link_id.0;
        let Some((up, hold)) = holder[link].and_then(|h| Some((h, before.iter().find(|t| t.link_id.0 == h)?))) else { continue };
        for (k, p) in poses.iter().enumerate() {
            let turn = hold.rotations[k].mul(p[up].rot.conjugate());
            let arm = p[up].rot.conjugate().rotate_vec3(p[link].pos - p[up].pos);
            tr.positions[k] = hold.positions[k] + hold.rotations[k].rotate_vec3(arm.comp_mul(hold.scales.get(k).copied().unwrap_or(Vec3::ONE)));
            let last = tr.rotations[k.saturating_sub(1)];
            tr.rotations[k] = turn.mul(p[link].rot).normalize().align_hemisphere(last);
        }
    }
    // The halves of a piston have no joint: they lie between its two ends, wherever those are now.
    for piston in rig.pistons.iter().filter(|p| driven[p.base_link.0] || driven[p.target_link.0]) {
        for (k, &t) in clip.times.iter().enumerate() {
            let [base, target] = [piston.base_link, piston.target_link].map(|l| clip.sample_link_pose(l, t).unwrap_or(rig.links[l.0].rest_world));
            for (half, pose) in piston_halves(rig, piston, &base, &target) {
                if let Some(tr) = clip.link_tracks.iter_mut().find(|t| t.link_id == half) {
                    let last = tr.rotations[k.saturating_sub(1)];
                    (tr.positions[k], tr.rotations[k]) = (pose.pos, pose.rot.align_hemisphere(last));
                }
            }
        }
    }
    // The garments and hair hung from the poses that changed, and a joint curve tells of its old movement.
    clip.cloth_tracks.clear();
    clip.groom_tracks.clear();
    clip.joint_tracks.clear();
    clip.motors.extend(drive.motors);
    clip.max_loop_residual_m = clip.max_loop_residual_m.max(drive.max_loop_residual_m);
    clip.peak_joint_torques.extend(drive.peak_joint_torques);
}

/// How `ik_track` finds each pose of a 3D figure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IkSolver3DKind {
    /// Every joint between the root and the link takes part.
    #[default]
    Sdls,
    /// Only the last two joints that can move take part.
    TwoBone,
    /// FABRIK places the joints, and SDLS closes the gap that hinges and joint limits leave.
    Fabrik,
}

#[derive(Debug, Clone)]
pub struct IkTrackSpec {
    pub solver: IkSolver3DKind,
    pub link_id: LinkId,
    pub local_tip: Vec3,
    pub waypoints: Vec<Vec3>,
    pub posture_weight: f64,
    pub sdls_config: SdlsConfig,
}

fn sample_polyline(pts: &[Vec3], u: f64) -> Vec3 {
    if pts.is_empty() {
        return Vec3::ZERO;
    }
    if pts.len() == 1 {
        return pts[0];
    }
    let segs = pts.len() - 1;
    let scaled = u.clamp(0.0, 1.0) * (segs as f64);
    let idx = (scaled.floor() as usize).min(segs - 1);
    let local_u = (scaled - (idx as f64)).clamp(0.0, 1.0);
    // Smoothstep per segment to avoid velocity corners
    let s = local_u * local_u * (3.0 - 2.0 * local_u);
    pts[idx].lerp(pts[idx + 1], s)
}

/// The farthest the link that `spec` moves is from its path in `clip`, in metres, and when.
#[must_use]
pub fn ik_track_miss(clip: &Clip, spec: &IkTrackSpec) -> (f64, f64) {
    let gap = |&t: &f64| {
        let tip = clip.sample_link_pose(spec.link_id, t)?.transform_point(spec.local_tip);
        Some((tip.distance(sample_polyline(&spec.waypoints, t / clip.duration)), t))
    };
    clip.times.iter().filter_map(gap).fold((0.0, 0.0), |a, b| if b.0 > a.0 { b } else { a })
}

/// Generate an IK path-tracking clip solved via Buss & Kim SDLS (+ null-space posture regularization),
/// followed by XPBD projection if closed-loop constraints exist in `rig`.
pub fn generate_ik_track(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    spec: &IkTrackSpec,
) -> Clip {
    let mut clip = Clip::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);
    let mut joint_tracks: Vec<JointTrack> = rig
        .joints
        .iter()
        .map(|j| JointTrack {
            joint_id: j.id,
            joint_name: j.name.clone(),
            values: Vec::with_capacity(n),
        })
        .collect();

    let mut q_prev = vec![0.0; rig.joints.len()];
    let mut balls_prev = vec![Quat::IDENTITY; rig.joints.len()];
    let mut sdls_config = spec.sdls_config.clone();
    if spec.solver == IkSolver3DKind::TwoBone {
        sdls_config.last_joints = Some(2);
    }
    let rest_angles = vec![0.0; rig.joints.len()];
    let secondary = if spec.posture_weight > 0.0 {
        Some(SecondaryTask { rest_angles, gain: spec.posture_weight })
    } else {
        None
    };

    let has_loops = !rig.equalities.is_empty()
        || !rig.pistons.is_empty()
        || rig.joints.iter().any(|j| j.is_loop_closure);
    let mut xpbd = if has_loops {
        Some(XpbdSolver::from_rig(rig, XpbdConfig::default()))
    } else {
        None
    };
    let dt = if n > 1 { clip.duration / ((n - 1) as f64) } else { 1.0 / 60.0 };
    let mut max_loop_res = 0.0f64;

    for &t in &clip.times {
        let u = (t / clip.duration).clamp(0.0, 1.0);
        let tgt_pos = sample_polyline(&spec.waypoints, u);
        let targets = vec![EffectorTarget {
            link_id: spec.link_id,
            local_tip: spec.local_tip,
            target_world: tgt_pos,
            weight: 1.0,
        }];
        if spec.solver == IkSolver3DKind::Fabrik {
            fabrik_pose(rig, &mut q_prev, &mut balls_prev, &targets[0]);
        }
        let res = solve_sdls_ik_with_balls(rig, &q_prev, &balls_prev, &targets, secondary.as_ref(), &sdls_config);
        q_prev = res.joint_values.clone();
        balls_prev = res.ball_turns.clone();

        let poses = if let Some(ref mut solver) = xpbd {
            solver.set_link_poses(rig, &res.link_transforms);
            let mut drives = HashMap::new();
            for (ji, &val) in q_prev.iter().enumerate() {
                if !rig.joints[ji].is_loop_closure {
                    drives.insert(
                        JointId(ji),
                        JointDrive::Position { target: val, compliance: 1e-6 },
                    );
                }
            }
            let rep = solver.step(rig, dt, &drives);
            max_loop_res = max_loop_res.max(rep.max_loop_residual_m);
            solver.link_world_transforms()
        } else {
            res.link_transforms
        };

        for (ji, &v) in q_prev.iter().enumerate() {
            joint_tracks[ji].values.push(v);
        }
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip.joint_tracks = joint_tracks;
    clip.max_loop_residual_m = max_loop_res;
    clip
}

/// Apply Holden (2021) exact R^3 + SO(3) critically damped spring smoothing to every track in `clip`.
/// For looped clips, runs a 1-cycle warm-up pass so the seam stays C^1 smooth.
pub fn smooth_clip_spring(clip: &Clip, halflife: f64) -> Clip {
    let mut out = clip.clone();
    let n = clip.times.len();
    if n < 2 || halflife <= 1e-6 {
        return out;
    }
    out.holds.clear();

    for tr in &mut out.link_tracks {
        let orig_pos = tr.positions.clone();
        let orig_rot = tr.rotations.clone();
        if orig_pos.len() != n {
            continue;
        }
        let mut p = orig_pos[0];
        let mut v = Vec3::ZERO;
        let mut q = orig_rot[0];
        let mut w = Vec3::ZERO;

        // Warm-up pass for looped clips so start state matches steady-state cyclic trajectory
        if clip.looped {
            for i in 1..n {
                let dt = (clip.times[i] - clip.times[i - 1]).max(1e-6);
                let (pn, vn) = spring_follow_vec3(p, v, orig_pos[i], halflife, dt);
                let (qn, wn) = spring_follow_quat(q, w, orig_rot[i], halflife, dt);
                p = pn;
                v = vn;
                q = qn;
                w = wn;
            }
        }

        let mut new_pos = Vec::with_capacity(n);
        let mut new_rot = Vec::with_capacity(n);
        new_pos.push(p);
        new_rot.push(q);
        for i in 1..n {
            let dt = (clip.times[i] - clip.times[i - 1]).max(1e-6);
            let (pn, vn) = spring_follow_vec3(p, v, orig_pos[i], halflife, dt);
            let (qn, wn) = spring_follow_quat(q, w, orig_rot[i], halflife, dt);
            p = pn;
            v = vn;
            q = qn;
            w = wn;
            new_pos.push(p);
            new_rot.push(q);
        }
        if clip.looped && n >= 2 {
            new_pos[n - 1] = new_pos[0];
            new_rot[n - 1] = new_rot[0].align_hemisphere(new_rot[n - 2]);
        }
        tr.positions = new_pos;
        tr.rotations = new_rot;
    }
    out
}
