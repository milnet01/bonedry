//! 2D Procedural Motion & Physics Rollouts:
//! - `generate_simulate_2d`: Full forward-dynamics `SE(2)` XPBD simulation
//! - `generate_actuate_2d`: Keyed motor actuation with closed-loop XPBD
//! - `generate_ik_track_2d`: 2-Bone Soft/Stretchy IK, Planar FABRIK, and SDLS IK path tracking
//! - `apply_squash_stretch_2d`: Area-preserving (`sx * sy = 1`) velocity/accel squash & stretch
//! - `apply_secondary_chain_2d`: 2D angular spring / Verlet follow-through (capes, hair, tails)
//! - `apply_keyframe_2d`: Explicit pose & draw-order keyframing

use bonedry_core::sort::sort_items;
use crate::d2::spring::spring_follow_angle;
use crate::procedural::{held_motors, moved_end, parts_of_start, same_machine, EaseMode};
use bonedry_core::d2::{angle_diff, wrap_angle_pi};
use bonedry_core::{
    Clip2D, DrawOrderEvent2D, EqualityConstraint2D, IkSolver2DKind, JointId, JointTrack2D, LinkId,
    LinkTrack2D, Rig2D, Rot2, Transform2D, Vec2,
};
use bonedry_solve::{
    active_chain_dofs_2d, apply_path_constraint_2d, apply_transform_constraints_2d,
    evaluate_fk_2d, solve_fabrik_2d, solve_sdls_ik_2d, solve_two_bone_ik_2d, EffectorTarget2D,
    Fabrik2DConfig, JointDrive2D, Sdls2DConfig, TwoBone2DConfig, XpbdConfig2D, XpbdSolver2D,
};
use std::collections::HashMap;

/// Motor actuation target for a 2D joint.
#[derive(Debug, Clone)]
pub struct ActuateTarget2D {
    pub joint_id: JointId,
    pub from: f64,
    pub to: f64,
    pub ease: EaseMode,
    pub cyclic: bool,
    pub continuous: bool,
}

/// 2D IK path tracking specification.
#[derive(Debug, Clone)]
pub struct IkTrack2DSpec {
    pub link: LinkId,
    pub tip_local: Vec2,
    pub path: Vec<Vec2>,
    pub solver: IkSolver2DKind,
    pub bend_dir: i8,
    pub softness: f64,
    pub stretch: bool,
    pub max_stretch: f64,
    pub posture_weight: f64,
}

/// Optional explicit keyframe override for a single link at time `time`.
#[derive(Debug, Clone)]
pub struct Keyframe2DSpec {
    pub time: f64,
    pub link: LinkId,
    pub pos: Option<Vec2>,
    pub angle: Option<f64>,
    pub scale: Option<Vec2>,
    pub shear: Option<Vec2>,
    pub ease: EaseMode,
}

pub(crate) fn init_link_tracks_2d(rig: &Rig2D, num_frames: usize) -> Vec<LinkTrack2D> {
    rig.links
        .iter()
        .map(|l| LinkTrack2D {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(num_frames),
            angles: Vec::with_capacity(num_frames),
            scales: Vec::with_capacity(num_frames),
            shears: Vec::with_capacity(num_frames),
        })
        .collect()
}

pub(crate) fn push_frame_poses_2d(tracks: &mut [LinkTrack2D], poses: &[Transform2D]) {
    for (tr, tf) in tracks.iter_mut().zip(poses.iter()) {
        let raw_a = tf.rot.angle();
        let unwrapped = if let Some(&prev) = tr.angles.last() {
            prev + angle_diff(prev, raw_a)
        } else {
            raw_a
        };
        tr.positions.push(tf.pos);
        tr.angles.push(unwrapped);
        tr.scales.push(tf.scale);
        tr.shears.push(tf.shear);
    }
}

/// Full forward-dynamics 2D XPBD physics rollout (gravity, contacts, friction, restitution,
/// wheel motors, springs, ragdolls, closed loops).
#[must_use]
pub fn generate_simulate_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    cfg: XpbdConfig2D,
    initial_vels: &HashMap<LinkId, (Vec2, f64)>,
    motor_drives: &HashMap<JointId, JointDrive2D>,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, false);
    clip.is_physics_sim = true;
    let n = clip.num_frames();
    let dt = duration / ((n - 1).max(1) as f64);

    let mut solver = XpbdSolver2D::from_rig(rig, cfg);
    for (&lid, &(v, w)) in initial_vels {
        solver.set_link_velocity(lid, v, w);
    }

    let mut tracks = init_link_tracks_2d(rig, n);
    let mut jtracks: Vec<JointTrack2D> = rig
        .joints
        .iter()
        .map(|j| JointTrack2D {
            joint_id: j.id,
            joint_name: j.name.clone(),
            values: Vec::with_capacity(n),
        })
        .collect();
    let mut peak_torques = vec![0.0f64; rig.joints.len()];
    let mut max_loop_res = 0.0f64;

    // Frame 0 = rest pose
    let rest_poses = solver.link_transforms();
    let rest_angles = solver.link_angles();
    for (tr, (tf, &ang)) in tracks.iter_mut().zip(rest_poses.iter().zip(rest_angles.iter())) {
        tr.positions.push(tf.pos);
        tr.angles.push(ang);
        tr.scales.push(tf.scale);
        tr.shears.push(tf.shear);
    }
    for jt in &mut jtracks {
        jt.values.push(0.0);
    }

    for _ in 1..n {
        let rep = solver.step(rig, dt, motor_drives);
        max_loop_res = max_loop_res.max(rep.max_loop_residual_m);
        for (jid, tau) in rep.joint_torques_nm {
            peak_torques[jid.0] = peak_torques[jid.0].max(tau);
        }
        let poses = solver.link_transforms();
        let angles = solver.link_angles();
        for (tr, (tf, &ang)) in tracks.iter_mut().zip(poses.iter().zip(angles.iter())) {
            tr.positions.push(tf.pos);
            tr.angles.push(ang);
            tr.scales.push(tf.scale);
            tr.shears.push(tf.shear);
        }
        for (ji, jt) in jtracks.iter_mut().enumerate() {
            jt.values.push(rep.joint_values.get(ji).copied().unwrap_or(0.0));
        }
    }

    clip.link_tracks = tracks;
    clip.joint_tracks = jtracks;
    clip.max_loop_residual_m = max_loop_res;
    clip.peak_joint_torques = rig
        .joints
        .iter()
        .enumerate()
        .filter(|&(i, _)| peak_torques[i] > 0.0)
        .map(|(i, j)| (j.name.clone(), peak_torques[i]))
        .collect();
    clip
}

/// Actuate one or more 2D joints through closed-loop `SE(2)` XPBD (supports continuous spins,
/// cyclic ping-pong, gears, pistons, and 4-bar linkages).
#[must_use]
pub fn generate_actuate_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    targets: &[ActuateTarget2D],
    xpbd_cfg: XpbdConfig2D,
) -> Clip2D {
    drive_joints_2d(rig, Clip2D::new(name, duration, fps, looped), targets, &[], xpbd_cfg)
}

/// `generate_actuate_2d` into an empty `clip`, with the joints of `held` at the values given for each frame.
fn drive_joints_2d(rig: &Rig2D, mut clip: Clip2D, targets: &[ActuateTarget2D], held: &[(JointId, Vec<f64>)], mut xpbd_cfg: XpbdConfig2D) -> Clip2D {
    let n = clip.num_frames();
    let dt = clip.duration / ((n - 1).max(1) as f64);

    // Kinematic mechanism actuation disables gravity & rigid contacts unless explicitly requested
    xpbd_cfg.gravity = Vec2::ZERO;
    xpbd_cfg.enable_contacts = false;
    xpbd_cfg.velocity_damping = 0.35;
    xpbd_cfg.angular_damping = 0.35;
    xpbd_cfg.substeps = xpbd_cfg.substeps.max(20);
    xpbd_cfg.iterations_per_substep = xpbd_cfg.iterations_per_substep.max(10);

    let mut solver = XpbdSolver2D::from_rig(rig, xpbd_cfg);
    let mut tracks = init_link_tracks_2d(rig, n);
    let mut jtracks: Vec<JointTrack2D> = rig
        .joints
        .iter()
        .map(|j| JointTrack2D {
            joint_id: j.id,
            joint_name: j.name.clone(),
            values: Vec::with_capacity(n),
        })
        .collect();

    let eval_target = |tgt: &ActuateTarget2D, u: f64| -> f64 {
        if tgt.continuous {
            tgt.from + (tgt.to - tgt.from) * u
        } else if tgt.cyclic {
            let phase = if u <= 0.5 {
                tgt.ease.eval(2.0 * u)
            } else {
                tgt.ease.eval(2.0 * (1.0 - u))
            };
            tgt.from + (tgt.to - tgt.from) * phase
        } else {
            let s = tgt.ease.eval(u);
            tgt.from + (tgt.to - tgt.from) * s
        }
    };

    let values_at = |fi: usize| -> Vec<(JointId, f64)> {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        held.iter().map(|(id, values)| (*id, values[fi])).chain(targets.iter().map(|t| (t.joint_id, eval_target(t, u)))).collect()
    };
    let drives = |values: &[(JointId, f64)], part: f64| -> HashMap<JointId, JointDrive2D> {
        values.iter().map(|&(id, value)| (id, JointDrive2D::Position { target: value * part, compliance: 0.0 })).collect()
    };
    clip.motors = targets.iter().map(|t| t.joint_id).collect();

    // Settle initial frame at u=0
    let init = values_at(0);
    for part in parts_of_start(init.iter().filter(|v| !rig.joints[v.0.0].slides()).map(|v| v.1)) {
        let _ = solver.step(rig, dt, &drives(&init, part));
    }
    let _ = solver.step(rig, dt, &drives(&init, 1.0));

    let mut max_loop_res = 0.0f64;
    let mut peak_torques = vec![0.0f64; rig.joints.len()];

    for fi in 0..n {
        let rep = solver.step(rig, dt, &drives(&values_at(fi), 1.0));
        max_loop_res = max_loop_res.max(rep.max_loop_residual_m);
        for (jid, tau) in rep.joint_torques_nm {
            peak_torques[jid.0] = peak_torques[jid.0].max(tau);
        }
        let mut poses = solver.link_transforms();
        for pc in &rig.path_constraints {
            apply_path_constraint_2d(rig, pc, &mut poses);
        }
        apply_transform_constraints_2d(&rig.transform_constraints, &mut poses);

        let angles = solver.link_angles();
        for (tr, (tf, &ang)) in tracks.iter_mut().zip(poses.iter().zip(angles.iter())) {
            tr.positions.push(tf.pos);
            // The path and aim constraints above may have turned the bone; the solver counts whole turns.
            tr.angles.push(ang + angle_diff(ang, tf.rot.angle()));
            tr.scales.push(tf.scale);
            tr.shears.push(tf.shear);
        }
        for (ji, jt) in jtracks.iter_mut().enumerate() {
            jt.values.push(rep.joint_values.get(ji).copied().unwrap_or(0.0));
        }
    }

    clip.link_tracks = tracks;
    clip.joint_tracks = jtracks;
    clip.max_loop_residual_m = max_loop_res;
    clip.peak_joint_torques = rig
        .joints
        .iter()
        .enumerate()
        .filter(|&(i, _)| peak_torques[i] > 0.0)
        .map(|(i, j)| (j.name.clone(), peak_torques[i]))
        .collect();
    clip
}

fn sample_path_2d(path: &[Vec2], u: f64, looped: bool) -> Vec2 {
    if path.is_empty() {
        return Vec2::ZERO;
    }
    if path.len() == 1 {
        return path[0];
    }
    let pts: Vec<Vec2> = if looped && path[0].distance(path[path.len() - 1]) > 1e-6 {
        let mut p = path.to_vec();
        p.push(path[0]);
        p
    } else {
        path.to_vec()
    };
    let segs = pts.len() - 1;
    let scaled = u.clamp(0.0, 1.0) * (segs as f64);
    let i0 = (scaled.floor() as usize).min(segs - 1);
    let frac = scaled - (i0 as f64);
    pts[i0].lerp(pts[i0 + 1], frac)
}

/// The farthest the link that `spec` moves is from its path in `clip`, in metres, and when.
#[must_use]
pub fn ik_track_miss_2d(clip: &Clip2D, spec: &IkTrack2DSpec) -> (f64, f64) {
    let gap = |&t: &f64| {
        let tip = clip.sample_link_pose(spec.link, t)?.transform_point(spec.tip_local);
        Some((tip.distance(sample_path_2d(&spec.path, t / clip.duration, clip.looped)), t))
    };
    clip.times.iter().filter_map(gap).fold((0.0, 0.0), |a, b| if b.0 > a.0 { b } else { a })
}

/// Track a 2D end-effector trajectory using Analytic 2-Bone (with soft/stretchy IK),
/// Planar FABRIK, or Buss & Kim SDLS Jacobian IK.
#[must_use]
pub fn generate_ik_track_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    spec: &IkTrack2DSpec,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);

    let dofs = active_chain_dofs_2d(rig, spec.link);
    let mut in_chain = vec![false; rig.links.len()];
    dofs.iter().for_each(|d| in_chain[d.child.0] = true);
    let holder = holders_2d(rig, &in_chain);
    // Two-bone and FABRIK pose the chain alone; what hangs on it goes with it.
    let bring_the_rest = |base: &[Transform2D], out: &mut [Transform2D]| {
        for (l, h) in holder.iter().enumerate() {
            if let (Some(h), false) = (*h, in_chain[l]) {
                out[l] = carried_2d(&base[h], &out[h], &base[l]);
            }
        }
    };
    let mut q_map: HashMap<JointId, f64> = HashMap::new();

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let target = sample_path_2d(&spec.path, u, looped);

        let mut poses = match spec.solver {
            IkSolver2DKind::TwoBone if dofs.len() >= 2 => {
                // Analytic 2-bone IK on the last 2 revolute joints of the chain
                let d0 = dofs[dofs.len() - 2];
                let d1 = dofs[dofs.len() - 1];
                let base_poses = evaluate_fk_2d(rig, None, &q_map);
                let j0 = &rig.joints[d0.joint_id.0];
                let j1 = &rig.joints[d1.joint_id.0];
                let root_p = base_poses[j0.parent.0].transform_point(j0.anchor_parent);
                let mid_rest = base_poses[j1.parent.0].transform_point(j1.anchor_parent);
                let tip_rest = base_poses[spec.link.0].transform_point(spec.tip_local);
                let l1 = root_p.distance(mid_rest).max(1e-4);
                let l2 = mid_rest.distance(tip_rest).max(1e-4);

                let sol = solve_two_bone_ik_2d(
                    root_p,
                    l1,
                    l2,
                    target,
                    &TwoBone2DConfig {
                        bend_dir: spec.bend_dir,
                        softness: spec.softness,
                        stretch: spec.stretch,
                        max_stretch: spec.max_stretch,
                    },
                );

                let mut out_poses = base_poses.clone();
                // Align link d0.child from root_p -> sol.mid and link d1.child from sol.mid -> sol.end
                let c0 = d0.child;
                let c1 = d1.child;
                let dir0_rest = (mid_rest - root_p).angle();
                let delta0 = angle_diff(dir0_rest, sol.angle1);
                let new_rot0 = out_poses[c0.0].rot.mul(Rot2::from_angle(delta0)).normalize();
                let new_scale0 = Vec2::new(out_poses[c0.0].scale.x * sol.stretch_scale, out_poses[c0.0].scale.y);
                let new_pos0 = root_p - new_rot0.rotate(j0.anchor_child.comp_mul(new_scale0));
                out_poses[c0.0] = Transform2D {
                    pos: new_pos0,
                    rot: new_rot0,
                    scale: new_scale0,
                    shear: Vec2::ZERO,
                };

                let dir1_rest = (tip_rest - mid_rest).angle();
                let delta1 = angle_diff(dir1_rest, sol.angle2);
                let new_rot1 = out_poses[c1.0].rot.mul(Rot2::from_angle(delta1)).normalize();
                let new_scale1 = Vec2::new(out_poses[c1.0].scale.x * sol.stretch_scale, out_poses[c1.0].scale.y);
                let new_pos1 = sol.mid - new_rot1.rotate(j1.anchor_child.comp_mul(new_scale1));
                out_poses[c1.0] = Transform2D {
                    pos: new_pos1,
                    rot: new_rot1,
                    scale: new_scale1,
                    shear: Vec2::ZERO,
                };
                bring_the_rest(&base_poses, &mut out_poses);
                out_poses
            }
            IkSolver2DKind::Fabrik if !dofs.is_empty() => {
                let base_poses = evaluate_fk_2d(rig, None, &q_map);
                let mut pts = Vec::with_capacity(dofs.len() + 1);
                let mut limits = Vec::with_capacity(dofs.len());
                let mut any_limit = false;
                for d in &dofs {
                    let j = &rig.joints[d.joint_id.0];
                    pts.push(base_poses[j.parent.0].transform_point(j.anchor_parent));
                    if let Some(r) = d.range {
                        limits.push(r);
                        any_limit = true;
                    } else {
                        limits.push((-std::f64::consts::PI, std::f64::consts::PI));
                    }
                }
                pts.push(base_poses[spec.link.0].transform_point(spec.tip_local));
                let res = solve_fabrik_2d(
                    &pts,
                    target,
                    &Fabrik2DConfig {
                        max_iterations: 36,
                        tolerance_m: 1e-5,
                        angle_limits_rad: if any_limit { Some(limits) } else { None },
                    },
                );
                let mut out_poses = base_poses.clone();
                for (k, d) in dofs.iter().enumerate() {
                    let j = &rig.joints[d.joint_id.0];
                    let old_dir = (pts[k + 1] - pts[k]).angle();
                    let new_dir = (res.positions[k + 1] - res.positions[k]).angle();
                    let delta = angle_diff(old_dir, new_dir);
                    let new_rot = out_poses[d.child.0].rot.mul(Rot2::from_angle(delta)).normalize();
                    let new_pos = res.positions[k] - new_rot.rotate(j.anchor_child);
                    out_poses[d.child.0] = Transform2D {
                        pos: new_pos,
                        rot: new_rot,
                        scale: out_poses[d.child.0].scale,
                        shear: Vec2::ZERO,
                    };
                }
                bring_the_rest(&base_poses, &mut out_poses);
                out_poses
            }
            _ => {
                let eff = EffectorTarget2D {
                    link: spec.link,
                    tip_local: spec.tip_local,
                    target_world: target,
                    weight: 1.0,
                };
                let res = solve_sdls_ik_2d(
                    rig,
                    None,
                    &q_map,
                    &[eff],
                    &Sdls2DConfig {
                        posture_weight: spec.posture_weight,
                        ..Sdls2DConfig::default()
                    },
                );
                q_map = res.joint_values;
                res.poses
            }
        };

        for pc in &rig.path_constraints {
            apply_path_constraint_2d(rig, pc, &mut poses);
        }
        apply_transform_constraints_2d(&rig.transform_constraints, &mut poses);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Solve multiple simultaneous 2D end-effector trajectories on the same rig in a single clip
/// via multi-target Buss & Kim SDLS Jacobian IK (falls back to `generate_ik_track_2d` when `specs.len() == 1`).
#[must_use]
pub fn generate_ik_track_multi_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    specs: &[IkTrack2DSpec],
) -> Clip2D {
    if specs.len() == 1 {
        return generate_ik_track_2d(rig, name, duration, fps, looped, &specs[0]);
    }
    let mut clip = Clip2D::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);
    let mut q_map: HashMap<JointId, f64> = HashMap::new();
    let posture_weight = specs.first().map(|s| s.posture_weight).unwrap_or(0.04);

    let sdls_cfg = Sdls2DConfig {
        posture_weight,
        ..Sdls2DConfig::default()
    };

    // For looped clips, warm up one full cycle so redundant null-space DOFs settle onto the periodic orbit
    if looped && n >= 2 {
        for fi in 0..(n - 1) {
            let u = (fi as f64) / ((n - 1) as f64);
            let targets: Vec<EffectorTarget2D> = specs
                .iter()
                .map(|sp| EffectorTarget2D {
                    link: sp.link,
                    tip_local: sp.tip_local,
                    target_world: sample_path_2d(&sp.path, u, true),
                    weight: 1.0,
                })
                .collect();
            let res = solve_sdls_ik_2d(rig, None, &q_map, &targets, &sdls_cfg);
            q_map = res.joint_values;
        }
    }

    let mut q_frames: Vec<HashMap<JointId, f64>> = Vec::with_capacity(n);
    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let targets: Vec<EffectorTarget2D> = specs
            .iter()
            .map(|sp| EffectorTarget2D {
                link: sp.link,
                tip_local: sp.tip_local,
                target_world: sample_path_2d(&sp.path, u, looped),
                weight: 1.0,
            })
            .collect();
        let res = solve_sdls_ik_2d(rig, None, &q_map, &targets, &sdls_cfg);
        q_map = res.joint_values;
        q_frames.push(q_map.clone());
    }

    // Eliminate any tiny remaining redundant-DOF seam drift on looped clips
    if looped && n >= 2 {
        let q0 = q_frames[0].clone();
        let q_end = q_frames[n - 1].clone();
        for (fi, qf) in q_frames.iter_mut().enumerate() {
            let u = (fi as f64) / ((n - 1) as f64);
            for (jid, val) in qf.iter_mut() {
                let d = q_end.get(jid).copied().unwrap_or(0.0) - q0.get(jid).copied().unwrap_or(0.0);
                *val -= u * d;
            }
        }
    }

    for qf in &q_frames {
        let mut poses = evaluate_fk_2d(rig, None, qf);
        for pc in &rig.path_constraints {
            apply_path_constraint_2d(rig, pc, &mut poses);
        }
        apply_transform_constraints_2d(&rig.transform_constraints, &mut poses);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Apply area-preserving (`sx * sy = 1`) velocity/acceleration-driven squash & stretch on selected bones.
pub fn apply_squash_stretch_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    bone_ids: &[LinkId],
    amount: f64,
) {
    let n = clip.num_frames();
    if n < 3 || amount.abs() < 1e-6 {
        return;
    }
    let dt = clip.duration / ((n - 1) as f64);
    let targets: Vec<LinkId> = if bone_ids.is_empty() {
        rig.links.iter().filter(|l| !l.is_static).map(|l| l.id).collect()
    } else {
        bone_ids.to_vec()
    };

    for tr in &mut clip.link_tracks {
        if !targets.contains(&tr.link_id) {
            continue;
        }
        let pos = tr.positions.clone();
        for i in 0..n {
            let p_prev = pos[i.saturating_sub(1)];
            let p_next = pos[(i + 1).min(n - 1)];
            let vel = (p_next - p_prev) / (2.0 * dt);
            let p_cur = pos[i];
            let acc = if i > 0 && i + 1 < n {
                (pos[i + 1] - p_cur * 2.0 + pos[i - 1]) / (dt * dt)
            } else {
                Vec2::ZERO
            };
            // Stretch along velocity magnitude, squash on sharp upward/downward deceleration
            let stretch_raw = (vel.length() * 0.12 - acc.y * 0.015) * amount;
            let sx = (1.0 + stretch_raw).clamp(0.72, 1.38);
            let sy = 1.0 / sx; // exact 2D area conservation
            tr.scales[i] = Vec2::new(tr.scales[i].x * sx, tr.scales[i].y * sy);
        }
    }
}

/// Apply 2D critically-damped angular secondary dynamics (capes, hair, tails, scarves)
/// strictly one-way from parent animation without feeding back into the parent bone.
pub fn apply_secondary_chain_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    chain: &[LinkId],
    halflife: f64,
    gravity: Vec2,
    wind: Vec2,
) {
    let n = clip.num_frames();
    if chain.is_empty() || n < 2 {
        return;
    }
    let dt = clip.duration / ((n - 1) as f64);
    let hl = halflife.max(0.01);

    for (ci, &bid) in chain.iter().enumerate() {
        // Find parent joint driving this bone's root anchor
        let Some(j) = rig.joints.iter().find(|j| j.child == bid && !j.is_loop_closure) else {
            continue;
        };
        let parent_id = j.parent;
        let Some(p_idx) = clip.link_tracks.iter().position(|t| t.link_id == parent_id) else {
            continue;
        };
        let Some(c_idx) = clip.link_tracks.iter().position(|t| t.link_id == bid) else {
            continue;
        };

        let p_positions = clip.link_tracks[p_idx].positions.clone();
        let p_angles = clip.link_tracks[p_idx].angles.clone();
        let p_scales = clip.link_tracks[p_idx].scales.clone();
        let arms: Vec<Vec2> = clip.link_tracks[c_idx].scales.iter().map(|&s| j.anchor_child.comp_mul(s)).collect();
        // Turned over along its length, a bone points against its own angle.
        let way = clip.link_tracks[c_idx].scales[0].x.signum();

        let len = rig.links[bid.0].bone_length.unwrap_or(0.2);
        let rest_ang = rig.links[bid.0].rest_world.rot.angle();
        // Gravity drapes capes/hair downward naturally while wind & parent velocity billow them
        let force_dir = gravity * 0.20 + wind * 0.45;
        let flutter_omega = if clip.looped {
            2.0 * std::f64::consts::PI * (1.5 * clip.duration).round().max(1.0) / clip.duration.max(1e-4)
        } else {
            7.5
        };

        let side = j.side(rig, &pose_at(&clip.link_tracks[p_idx], 0));
        let mut ang = clip.link_tracks[c_idx].angles[0];
        let mut omega = 0.0;

        let compute_target_angle =
            |fi: usize, cur_ang: f64, p_pos: &[Vec2], p_ang: &[f64]| -> f64 {
                let v_parent = if fi > 0 {
                    (p_pos[fi] - p_pos[fi - 1]) / dt
                } else if clip.looped && n > 1 {
                    (p_pos[n - 1] - p_pos[n - 2]) / dt
                } else if n > 1 {
                    (p_pos[1] - p_pos[0]) / dt
                } else {
                    Vec2::ZERO
                };
                let rest_dir = Rot2::from_angle(p_ang[fi] + side * j.rest_rel_angle).rotate(Vec2::X);
                let t = clip.times[fi];
                let flutter = Vec2::new(
                    0.0,
                    (t * flutter_omega + (ci as f64) * 1.1).sin() * 0.16 * (1.0 + wind.length()),
                );
                let combined =
                    rest_dir * (0.35 * way) - v_parent * (0.22 + 0.08 * ci as f64) + force_dir + flutter;
                let raw = if combined.length_sq() > 1e-8 {
                    (combined * way).angle()
                } else {
                    rest_ang
                };
                cur_ang + angle_diff(cur_ang, raw)
            };

        if clip.looped {
            // Warm up 3 full periods for exact periodic steady-state across frame 0 <-> N-1
            for _ in 0..3 {
                for fi in 0..(n - 1) {
                    let target_a = compute_target_angle(fi, ang, &p_positions, &p_angles);
                    let (na, nw) = spring_follow_angle(ang, omega, target_a, hl, dt);
                    ang = na;
                    omega = nw;
                }
            }
        }

        let mut out_pos = Vec::with_capacity(n);
        let mut out_ang = Vec::with_capacity(n);
        for fi in 0..n {
            if fi > 0 || !clip.looped {
                let target_a = compute_target_angle(fi, ang, &p_positions, &p_angles);
                let (na, nw) = spring_follow_angle(ang, omega, target_a, hl, dt);
                ang = na;
                omega = nw;
            }
            let p_tf = Transform2D {
                pos: p_positions[fi],
                rot: Rot2::from_angle(p_angles[fi]),
                scale: p_scales[fi],
                shear: Vec2::ZERO,
            };
            let anchor_w = p_tf.transform_point(j.anchor_parent);
            let rot = Rot2::from_angle(ang);
            let pos = anchor_w - rot.rotate(arms[fi]);
            out_pos.push(pos);
            out_ang.push(ang);
        }

        if clip.looped {
            let err_a = out_ang[0] - out_ang[n - 1];
            for fi in 0..n {
                let u = (fi as f64) / ((n - 1) as f64);
                let w = u * u * (3.0 - 2.0 * u);
                out_ang[fi] += err_a * w;
                let p_tf = Transform2D {
                    pos: p_positions[fi],
                    rot: Rot2::from_angle(p_angles[fi]),
                    scale: p_scales[fi],
                    shear: Vec2::ZERO,
                };
                let anchor_w = p_tf.transform_point(j.anchor_parent);
                out_pos[fi] = anchor_w - Rot2::from_angle(out_ang[fi]).rotate(arms[fi]);
            }
        }

        let _ = len;
        clip.link_tracks[c_idx].positions = out_pos;
        clip.link_tracks[c_idx].angles = out_ang;
    }
}

/// For each link, the nearest link above it that `moved` says has moved.
fn holders_2d(rig: &Rig2D, moved: &[bool]) -> Vec<Option<usize>> {
    let mut holder = vec![None; rig.links.len()];
    // The tree lists a parent's joint before its children's.
    for jid in rig.partition_spanning_tree().0 {
        let j = &rig.joints[jid.0];
        holder[j.child.0] = if moved[j.parent.0] { Some(j.parent.0) } else { holder[j.parent.0] };
    }
    holder
}

/// Where `pose` goes when what holds it moves from `was` to `now`.
fn carried_2d(was: &Transform2D, now: &Transform2D, pose: &Transform2D) -> Transform2D {
    let pos = now.transform_point(was.inverse().transform_point(pose.pos));
    let held = was.rot.inverse().mul(pose.rot);
    if was.is_flipped() != now.is_flipped() {
        // Its holder was turned over, and so is it.
        let scale = Vec2::new(pose.scale.x, -pose.scale.y);
        return Transform2D { pos, rot: now.rot.mul(held.inverse()).normalize(), scale, shear: -pose.shear };
    }
    Transform2D { pos, rot: now.rot.mul(held).normalize(), ..*pose }
}

fn pose_at(tr: &LinkTrack2D, fi: usize) -> Transform2D {
    Transform2D { pos: tr.positions[fi], rot: Rot2::from_angle(tr.angles[fi]), scale: tr.scales[fi], shear: tr.shears[fi] }
}

/// Drive joints of a clip that moves already: what hangs on them moves as `generate_actuate_2d` moves it, held
/// where the clip has the rest of the figure. The motors that the clip has stay where they are.
/// Says for each link whether it was posed anew.
pub fn apply_actuate_2d(rig: &Rig2D, clip: &mut Clip2D, targets: &[ActuateTarget2D]) -> Vec<bool> {
    let (tree, loops) = rig.partition_spanning_tree();
    let mut above = vec![None; rig.links.len()];
    tree.iter().map(|j| &rig.joints[j.0]).for_each(|j| above[j.child.0] = Some(j.parent.0));
    let end = |j: JointId| moved_end(&above, rig.joints[j.0].parent.0, rig.joints[j.0].child.0);
    let mut rings: Vec<(usize, usize)> = loops.iter().map(|j| (rig.joints[j.0].parent.0, rig.joints[j.0].child.0)).collect();
    let (mut gears, mut ratios) = (Vec::new(), Vec::new());
    for eq in &rig.equalities {
        match eq {
            EqualityConstraint2D::PinConnect { link_a: a, link_b: b, .. }
            | EqualityConstraint2D::WeldConnect { link_a: a, link_b: b, .. }
            | EqualityConstraint2D::Piston { base_link: a, target_link: b, .. } => rings.push((a.0, b.0)),
            EqualityConstraint2D::GearCouple { master_joint, slave_joint, ratio, phase_offset, .. } => {
                gears.push((end(*master_joint), end(*slave_joint)));
                ratios.push((*master_joint, *slave_joint, *ratio, *phase_offset));
            }
        }
    }
    let moved: Vec<usize> = targets.iter().map(|t| end(t.joint_id)).collect();
    let moving = same_machine(&above, &rings, &gears, &moved);
    // The motors that share a machine with a new one stay where the clip has them.
    let old = clip.motors.iter().copied().filter(|&m| moving[end(m)] && targets.iter().all(|t| t.joint_id != m));
    let empty = Clip2D::new("", clip.duration, clip.fps, clip.looped);
    let held = held_motors(old.collect(), &empty.times, &ratios, &|id| !rig.joints[id.0].slides(), &|id, t| {
        let j = &rig.joints[id.0];
        let pose = |l: LinkId| clip.sample_link_pose(l, t).unwrap_or(rig.links[l.0].rest_world);
        j.value_at(rig, &pose(j.parent), &pose(j.child))
    });
    let drive = drive_joints_2d(rig, empty, targets, &held, XpbdConfig2D::default());
    let poses: Vec<Vec<Transform2D>> = clip.times.iter().map(|&t| drive.sample_all_links(rig, t)).collect();
    let mut driven = vec![false; rig.links.len()];
    for jid in tree {
        let j = &rig.joints[jid.0];
        // In a machine a driven joint moves others too, through its rings and gears.
        let turned = || {
            let held = |p: &[Transform2D]| p[j.parent.0].local_of(&p[j.child.0]);
            let rest: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
            let still = held(&rest);
            poses.iter().map(|p| held(p)).any(|p| p.pos.distance(still.pos) > 1e-4 || angle_diff(p.rot.angle(), still.rot.angle()).abs() > 1e-3)
        };
        driven[j.child.0] = driven[j.parent.0] || targets.iter().any(|t| t.joint_id == jid) || (moving[j.child.0] && turned());
    }
    let still: Vec<bool> = driven.iter().map(|d| !d).collect();
    let holder = holders_2d(rig, &still);
    let before = clip.link_tracks.clone();
    for tr in clip.link_tracks.iter_mut().filter(|t| driven[t.link_id.0]) {
        let l = tr.link_id.0;
        let from = holder[l].and_then(|h| Some((h, before.iter().find(|t| t.link_id.0 == h)?)));
        for (fi, p) in poses.iter().enumerate() {
            let pose = from.map_or(p[l], |(h, hold)| carried_2d(&p[h], &pose_at(hold, fi), &p[l]));
            let last = if fi == 0 { tr.angles[0] } else { tr.angles[fi - 1] };
            tr.positions[fi] = pose.pos;
            tr.angles[fi] = last + angle_diff(last, pose.rot.angle());
        }
    }
    clip.motors.extend(drive.motors);
    clip.max_loop_residual_m = clip.max_loop_residual_m.max(drive.max_loop_residual_m);
    clip.peak_joint_torques.extend(drive.peak_joint_torques);
    driven
}

/// Lay pose keyframes over a [`Clip2D`], easing from one to the next, and record draw-order swaps.
/// What a keyframe leaves out stays as the clip has it, and what hangs on a keyed link goes with it.
/// A clip with no movement yet starts from the rest pose.
pub fn apply_keyframes_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    keyframes: &[Keyframe2DSpec],
    draw_orders: &[DrawOrderEvent2D],
) {
    let n = clip.num_frames();
    if clip.link_tracks.is_empty() {
        let mut tracks = init_link_tracks_2d(rig, n);
        let rest: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
        for _ in 0..n {
            push_frame_poses_2d(&mut tracks, &rest);
        }
        clip.link_tracks = tracks;
    }
    if !keyframes.is_empty() {
        lay_keyframes_2d(rig, clip, keyframes);
    }
    clip.draw_order_events.extend(draw_orders.iter().cloned());
    sort_items(&mut clip.draw_order_events, |a, b| a.time.total_cmp(&b.time));
}

fn lay_keyframes_2d(rig: &Rig2D, clip: &mut Clip2D, keyframes: &[Keyframe2DSpec]) {
    let mut keys: Vec<&Keyframe2DSpec> = keyframes.iter().collect();
    sort_items(&mut keys, |a, b| a.time.total_cmp(&b.time));
    let mut parent = vec![None; rig.links.len()];
    let mut order = Vec::new();
    for jid in rig.partition_spanning_tree().0 {
        let j = &rig.joints[jid.0];
        parent[j.child.0] = Some(j.parent.0);
        order.push(j.child.0);
    }
    // Parents first, so a link is moved after what holds it.
    let order: Vec<usize> = (0..rig.links.len()).filter(|&l| parent[l].is_none()).chain(order).collect();
    let track_of: Vec<Option<usize>> = (0..rig.links.len()).map(|l| clip.link_tracks.iter().position(|t| t.link_id.0 == l)).collect();
    let before = clip.link_tracks.clone();
    let mut moved = vec![false; rig.links.len()];
    for l in order {
        let Some(ti) = track_of[l] else { continue };
        if let Some(pt) = parent[l].filter(|&p| moved[p]).and_then(|p| track_of[p]) {
            moved[l] = true;
            for fi in 0..clip.times.len() {
                let (was, now) = (&before[pt], &clip.link_tracks[pt]);
                let grow = |now: f64, was: f64| if rig.links[l].inherit_scale && was.abs() > 1e-9 { now / was } else { 1.0 };
                let (s, w) = (now.scales[fi], was.scales[fi]);
                let grown = Vec2::new(grow(s.x, w.x), grow(s.y, w.y));
                let (holder, held) = (pose_at(was, fi), pose_at(now, fi));
                let pos = carried_2d(&holder, &held, &pose_at(&before[ti], fi)).pos;
                let (from, to) = (was.angles[fi], now.angles[fi]);
                let turned_over = holder.is_flipped() != held.is_flipped();
                let tr = &mut clip.link_tracks[ti];
                tr.positions[fi] = pos;
                if rig.links[l].inherit_rotation {
                    tr.angles[fi] = if turned_over { to + from - tr.angles[fi] } else { tr.angles[fi] + (to - from) };
                }
                tr.scales[fi] = tr.scales[fi].comp_mul(grown);
            }
        }
        let own: Vec<&Keyframe2DSpec> = keys.iter().copied().filter(|k| k.link.0 == l).collect();
        if own.is_empty() {
            continue;
        }
        moved[l] = true;
        let tr = &mut clip.link_tracks[ti];
        // Where the clip has turned the bone right round, as in a roll, a keyframe's angle counts from the turn it is in.
        let moves = tr.angles.windows(2).any(|w| (w[1] - w[0]).abs() > 1e-9);
        let turns = own.iter().filter(|_| moves).find_map(|k| {
            let at = clip.times.partition_point(|&t| t < k.time - 1e-9).min(tr.angles.len() - 1);
            Some(((tr.angles[at] - wrap_angle_pi(k.angle?)) / std::f64::consts::TAU).round() * std::f64::consts::TAU)
        });
        let angle_of = |k: &Keyframe2DSpec| k.angle.map(|a| a + turns.unwrap_or(0.0));
        for (fi, &t) in clip.times.iter().enumerate() {
            // Before its first keyframe, a value comes from the clip itself.
            let mut prev = (tr.positions[fi], tr.angles[fi], tr.scales[fi], tr.shears[fi]);
            let past = own.partition_point(|k| k.time <= t + 1e-9);
            for k in &own[..past] {
                prev = (k.pos.unwrap_or(prev.0), angle_of(k).unwrap_or(prev.1), k.scale.unwrap_or(prev.2), k.shear.unwrap_or(prev.3));
            }
            let (mut next, mut alpha) = (prev, 0.0);
            if let Some(k) = own.get(past) {
                let from = if past == 0 { 0.0 } else { own[past - 1].time };
                next = (k.pos.unwrap_or(prev.0), angle_of(k).unwrap_or(prev.1), k.scale.unwrap_or(prev.2), k.shear.unwrap_or(prev.3));
                alpha = k.ease.eval(((t - from) / (k.time - from).max(1e-9)).clamp(0.0, 1.0));
            }
            tr.positions[fi] = prev.0.lerp(next.0, alpha);
            tr.angles[fi] = prev.1 + (next.1 - prev.1) * alpha;
            tr.scales[fi] = prev.2.lerp(next.2, alpha);
            tr.shears[fi] = prev.3.lerp(next.3, alpha);
        }
    }
}
