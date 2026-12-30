use crate::collision::ColliderSet;
use crate::fk::evaluate_fk_with_balls;
use bonedry_core::{DMat, JointId, JointKind, LinkId, Quat, RigGraph, Transform, Vec3};
use bonedry_core::d2::wrap_angle_pi;
use std::collections::HashSet;
use std::f64::consts::FRAC_PI_4;

#[derive(Debug, Clone)]
pub struct EffectorTarget {
    pub link_id: LinkId,
    /// Effector point in `link_id`'s local coordinates.
    pub local_tip: Vec3,
    pub target_world: Vec3,
    pub weight: f64,
}

#[derive(Debug, Clone)]
pub struct SecondaryTask {
    /// Preferred joint rest configuration `theta_rest` (same length as `rig.joints`).
    pub rest_angles: Vec<f64>,
    pub gain: f64,
}

#[derive(Debug, Clone)]
pub struct SdlsConfig {
    pub max_iterations: usize,
    pub tolerance_m: f64,
    /// Per-mode & total max angular step in radians (Buss & Kim default: pi/4).
    pub gamma_max: f64,
    /// Enable active GJK/EPA self-collision & obstacle barrier avoidance during IK solves.
    pub avoid_collisions: bool,
    /// Minimum surface clearance in meters when `avoid_collisions` is enabled.
    pub collision_margin: f64,
    /// Move only this many joints for each effector, those nearest to it. Every joint above it moves when absent.
    pub last_joints: Option<usize>,
}

impl Default for SdlsConfig {
    fn default() -> Self {
        Self {
            max_iterations: 60,
            tolerance_m: 1e-5,
            gamma_max: FRAC_PI_4,
            avoid_collisions: false,
            collision_margin: 0.004,
            last_joints: None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct SdlsResult {
    pub joint_values: Vec<f64>,
    /// How far each ball joint is turned from rest, in its parent's space; by joint id, identity for other joints.
    pub ball_turns: Vec<Quat>,
    pub link_transforms: Vec<Transform>,
    pub final_error_m: f64,
    pub iterations: usize,
    pub converged: bool,
}

/// The joints that can move `link`, from the nearest up.
pub fn movable_joints_above(rig: &RigGraph, link: LinkId) -> Vec<JointId> {
    let mut above = joints_above(rig, link);
    above.retain(|jid| !matches!(rig.joints[jid.0].kind, JointKind::Fixed));
    above
}

fn ancestor_joints_of_link(rig: &RigGraph, target_link: LinkId) -> HashSet<JointId> {
    joints_above(rig, target_link).into_iter().collect()
}

fn joints_above(rig: &RigGraph, target_link: LinkId) -> Vec<JointId> {
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_edge = vec![None; rig.links.len()];
    for jid in tree_joints {
        let j = &rig.joints[jid.0];
        parent_edge[j.child.0] = Some((j.parent, jid));
    }
    let mut above = Vec::new();
    let mut cur = target_link;
    let mut guard = 0;
    while let Some((p, jid)) = parent_edge[cur.0] {
        above.push(jid);
        cur = p;
        guard += 1;
        if guard > rig.links.len() {
            break;
        }
    }
    above
}

/// The turn nearest to `turn` that a ball joint about `axis` allows.
pub(crate) fn limit_ball_turn(turn: Quat, axis: Vec3, swing_limit: Option<f64>, twist_limit: Option<(f64, f64)>) -> Quat {
    let axis = axis.normalize_or_zero();
    if (swing_limit.is_none() && twist_limit.is_none()) || axis.length_sq() < 0.5 {
        return turn;
    }
    let (mut swing, mut twist) = turn.swing_twist(axis);
    if let Some(widest) = swing_limit {
        let by = swing.log_so3();
        if by.length() > widest {
            swing = Quat::exp_so3(by * (widest / by.length()));
        }
    }
    if let Some((lo, hi)) = twist_limit {
        let middle = 0.5 * (lo + hi);
        let angle = middle + wrap_angle_pi(twist.log_so3().dot(axis) - middle);
        twist = Quat::from_axis_angle(axis, angle.clamp(lo, hi));
    }
    swing.mul(twist).normalize()
}

/// One way in which a joint can move.
#[derive(Clone, Copy)]
struct Dof {
    joint: JointId,
    /// Unit axis in the parent's space.
    axis: Vec3,
    /// The axis is one of the three of a ball joint.
    ball: bool,
    slides: bool,
}

impl Dof {
    /// How fast `point` moves as this moves.
    fn pull(&self, rig: &RigGraph, transforms: &[Transform], point: Vec3) -> Vec3 {
        let j = &rig.joints[self.joint.0];
        let parent = &transforms[j.parent.0];
        let axis = parent.transform_dir(self.axis).normalize_or_zero();
        if self.slides { axis } else { axis.cross(point - parent.transform_point(j.anchor_parent)) }
    }
}

/// Hinges and sliders in tree order, then the ball joints above a target.
fn movable_dofs(rig: &RigGraph, targets: &[EffectorTarget], last_joints: Option<usize>) -> Vec<Dof> {
    let mut above: Vec<JointId> = Vec::new();
    for t in targets {
        above.extend(movable_joints_above(rig, t.link_id).into_iter().take(last_joints.unwrap_or(usize::MAX)));
    }
    let (tree_joints, _) = rig.partition_spanning_tree();
    let (mut singles, mut balls) = (Vec::new(), Vec::new());
    for joint in tree_joints {
        let j = &rig.joints[joint.0];
        let near = above.contains(&joint);
        match j.kind {
            JointKind::Hinge { .. } | JointKind::Slider { .. } if near || last_joints.is_none() => {
                let slides = matches!(j.kind, JointKind::Slider { .. });
                singles.push(Dof { joint, axis: j.axis_parent, ball: false, slides });
            }
            JointKind::Ball { .. } if near => {
                balls.extend([Vec3::X, Vec3::Y, Vec3::Z].map(|axis| Dof { joint, axis, ball: true, slides: false }));
            }
            _ => {}
        }
    }
    singles.append(&mut balls);
    singles
}

fn clamp_max_abs_rot(v: &mut [f64], is_rotational: &[bool], limit: f64) {
    let mut max_abs = 0.0f64;
    for (i, &val) in v.iter().enumerate() {
        if is_rotational[i] {
            max_abs = max_abs.max(val.abs());
        }
    }
    if max_abs > limit && max_abs > 1e-15 {
        let scale = limit / max_abs;
        for (i, val) in v.iter_mut().enumerate() {
            if is_rotational[i] {
                *val *= scale;
            }
        }
    }
}

/// Buss & Kim (2005) Selectively Damped Least Squares (SDLS) Jacobian IK with
/// Nakamura & Hanafusa (1986) multi-priority null-space task stacking.
pub fn solve_sdls_ik(
    rig: &RigGraph,
    initial_joint_values: &[f64],
    targets: &[EffectorTarget],
    secondary: Option<&SecondaryTask>,
    config: &SdlsConfig,
) -> SdlsResult {
    solve_sdls_ik_with_balls(rig, initial_joint_values, &[], targets, secondary, config)
}

/// [`solve_sdls_ik`] from a pose in which the ball joints are turned too, as in [`SdlsResult::ball_turns`].
pub fn solve_sdls_ik_with_balls(
    rig: &RigGraph,
    initial_joint_values: &[f64],
    initial_ball_turns: &[Quat],
    targets: &[EffectorTarget],
    secondary: Option<&SecondaryTask>,
    config: &SdlsConfig,
) -> SdlsResult {
    let dofs = movable_dofs(rig, targets, config.last_joints);
    let mut balls = vec![Quat::IDENTITY; rig.joints.len()];
    for (turn, &from) in balls.iter_mut().zip(initial_ball_turns) {
        *turn = from;
    }
    let farthest = |transforms: &[Transform]| {
        let miss = |t: &EffectorTarget| (t.target_world - transforms[t.link_id.0].transform_point(t.local_tip)).length();
        targets.iter().map(miss).fold(0.0f64, f64::max)
    };

    let mut q = vec![0.0; rig.joints.len()];
    for (i, &v) in initial_joint_values.iter().enumerate().take(q.len()) {
        q[i] = v;
    }

    if dofs.is_empty() || targets.is_empty() {
        let transforms = evaluate_fk_with_balls(rig, &q, &balls);
        let final_error_m = farthest(&transforms);
        return SdlsResult {
            joint_values: q,
            ball_turns: balls,
            link_transforms: transforms,
            final_error_m,
            iterations: 0,
            converged: final_error_m <= config.tolerance_m,
        };
    }

    let n = dofs.len();
    let k = targets.len();
    let m = 3 * k;

    let (colliders, mut col_scratch, all_link_ancestors) = if config.avoid_collisions {
        let cs = ColliderSet::from_rig(rig);
        let sc = cs.make_scratch();
        let anc: Vec<HashSet<JointId>> = (0..rig.links.len())
            .map(|li| ancestor_joints_of_link(rig, LinkId(li)))
            .collect();
        (Some(cs), Some(sc), Some(anc))
    } else {
        (None, None, None)
    };

    let is_rotational: Vec<bool> = dofs.iter().map(|d| !d.slides).collect();
    let ancestors: Vec<HashSet<JointId>> = targets
        .iter()
        .map(|t| ancestor_joints_of_link(rig, t.link_id))
        .collect();

    let mut iters_done = 0;

    for iter in 0..config.max_iterations {
        iters_done = iter + 1;
        let transforms = evaluate_fk_with_balls(rig, &q, &balls);

        // 1. Compute task error vector e (3k) and geometric Jacobian J (3k x n).
        let mut e = vec![0.0; m];
        let mut max_err = 0.0f64;
        let mut j_mat = DMat::zeros(m, n);

        for (ell, target) in targets.iter().enumerate() {
            let s_ell = transforms[target.link_id.0].transform_point(target.local_tip);
            let err_v = target.target_world - s_ell;
            let dist = err_v.length();
            max_err = max_err.max(dist);

            // Clamp step error per effector to keep linear approximation well-behaved.
            let w = target.weight.max(1e-6);
            let clamped = if dist > 0.5 { err_v * (0.5 / dist) } else { err_v } * w;
            e[3 * ell] = clamped.x;
            e[3 * ell + 1] = clamped.y;
            e[3 * ell + 2] = clamped.z;

            for (col, dof) in dofs.iter().enumerate() {
                if !ancestors[ell].contains(&dof.joint) {
                    continue;
                }
                let col_vec = dof.pull(rig, &transforms, s_ell) * w;
                j_mat.set(3 * ell, col, col_vec.x);
                j_mat.set(3 * ell + 1, col, col_vec.y);
                j_mat.set(3 * ell + 2, col, col_vec.z);
            }
        }

        let final_err = max_err;
        if max_err <= config.tolerance_m {
            // If a secondary task is active and we converged primary, still allow one nullspace step.
            if secondary.is_none() || iter > 4 {
                return SdlsResult {
                    joint_values: q,
                    ball_turns: balls,
                    link_transforms: transforms,
                    final_error_m: final_err,
                    iterations: iters_done,
                    converged: true,
                };
            }
        }

        // 2-4. Active-set SDLS + exact SVD orthogonal null-space stacking:
        // If a joint is already at a box limit and the step pushes further into the wall,
        // deactivate its Jacobian column and re-solve so remaining free DOFs absorb the error.
        let mut active_mask = vec![true; n];
        // A ball joint at a limit keeps its turns along the limit: only the way into it is closed.
        let mut walls: Vec<(usize, [f64; 3])> = Vec::new();
        let mut dq_total = vec![0.0; n];

        for _active_pass in 0..=n {
            let mut j_eff = j_mat.clone();
            for &(col, wall) in &walls {
                for row in 0..m {
                    let along = (0..3).map(|a| j_eff.get(row, col + a) * wall[a]).sum::<f64>();
                    (0..3).for_each(|a| j_eff.set(row, col + a, j_eff.get(row, col + a) - along * wall[a]));
                }
            }
            for col in 0..n {
                if !active_mask[col] {
                    for row in 0..m {
                        j_eff.set(row, col, 0.0);
                    }
                }
            }

            let svd = j_eff.svd_thin();
            let r = svd.s.len();

            let mut dq_primary = vec![0.0; n];
            for i in 0..r {
                let sigma_i = svd.s[i];
                if sigma_i < 1e-8 {
                    continue;
                }
                let mut alpha_i = 0.0;
                for row in 0..m {
                    alpha_i += svd.u.get(row, i) * e[row];
                }
                let mut n_i = 0.0;
                for ell in 0..k {
                    let ux = svd.u.get(3 * ell, i);
                    let uy = svd.u.get(3 * ell + 1, i);
                    let uz = svd.u.get(3 * ell + 2, i);
                    n_i += (ux * ux + uy * uy + uz * uz).sqrt();
                }
                let mut m_i = 0.0;
                for ell in 0..k {
                    for j_col in 0..n {
                        let vji = svd.v.get(j_col, i).abs();
                        if vji < 1e-14 {
                            continue;
                        }
                        let jx = j_eff.get(3 * ell, j_col);
                        let jy = j_eff.get(3 * ell + 1, j_col);
                        let jz = j_eff.get(3 * ell + 2, j_col);
                        m_i += vji * (jx * jx + jy * jy + jz * jz).sqrt();
                    }
                }
                m_i /= sigma_i;

                let ratio = if m_i > 1e-12 { (n_i / m_i).min(1.0) } else { 1.0 };
                let gamma_i = ratio * config.gamma_max;

                let mut phi_i = vec![0.0; n];
                let coeff = alpha_i / sigma_i;
                for j_col in 0..n {
                    phi_i[j_col] = coeff * svd.v.get(j_col, i);
                }
                clamp_max_abs_rot(&mut phi_i, &is_rotational, gamma_i);
                for j_col in 0..n {
                    dq_primary[j_col] += phi_i[j_col];
                }
            }
            clamp_max_abs_rot(&mut dq_primary, &is_rotational, config.gamma_max);
            // Soft linear step cap for prismatic DOFs to preserve linear Jacobian validity
            for col in 0..n {
                if !is_rotational[col] {
                    dq_primary[col] = dq_primary[col].clamp(-0.25, 0.25);
                }
            }

            dq_total = dq_primary.clone();
            if let Some(sec) = secondary {
                let s_max = svd.s.first().copied().unwrap_or(0.0);
                let s_thresh = (1e-4 * s_max).max(1e-8);
                let mut p1 = DMat::identity(n);
                for col in 0..n {
                    if !active_mask[col] {
                        p1.set(col, col, 0.0);
                    }
                }
                for &(at, wall) in &walls {
                    for (a, b) in (0..9).map(|c| (c / 3, c % 3)) {
                        p1.set(at + a, at + b, p1.get(at + a, at + b) - wall[a] * wall[b]);
                    }
                }
                for i in 0..r {
                    if svd.s[i] > s_thresh {
                        for row in 0..n {
                            let vr = svd.v.get(row, i);
                            for col in 0..n {
                                let cur = p1.get(row, col);
                                p1.set(row, col, cur - vr * svd.v.get(col, i));
                            }
                        }
                    }
                }
                let mut e2 = vec![0.0; n];
                for (col, dof) in dofs.iter().enumerate() {
                    if active_mask[col] {
                        // A ball joint goes back to rest; the others to the angle asked for.
                        let away = if dof.ball {
                            -balls[dof.joint.0].log_so3().dot(dof.axis)
                        } else {
                            sec.rest_angles.get(dof.joint.0).copied().unwrap_or(0.0) - q[dof.joint.0]
                        };
                        e2[col] = sec.gain * away - dq_primary[col];
                    }
                }
                let mut dq_null = p1.mul_vec(&e2);
                let null_cap = if max_err < 1e-3 {
                    0.02 * config.gamma_max
                } else {
                    0.15 * config.gamma_max
                };
                clamp_max_abs_rot(&mut dq_null, &is_rotational, null_cap);
                for col in 0..n {
                    if active_mask[col] {
                        dq_total[col] += dq_null[col];
                    }
                }
            }

            // Check if any currently active joint is pushing strictly into an already-hit box wall
            let mut newly_blocked = false;
            for (col, dof) in dofs.iter().enumerate() {
                let jid = dof.joint;
                if !active_mask[col] {
                    continue;
                }
                match rig.joints[jid.0].kind {
                    JointKind::Hinge { range: Some((lo, hi)), .. }
                    | JointKind::Slider { range: Some((lo, hi)), .. } => {
                        if (q[jid.0] <= lo + 1e-7 && dq_total[col] < -1e-9)
                            || (q[jid.0] >= hi - 1e-7 && dq_total[col] > 1e-9)
                        {
                            active_mask[col] = false;
                            newly_blocked = true;
                        }
                    }
                    JointKind::Ball { swing_limit, twist_limit } if dof.axis == Vec3::X => {
                        let way = Vec3::new(dq_total[col], dq_total[col + 1], dq_total[col + 2]);
                        // A small step that way shows whether the joint stands at a limit, and which way that is.
                        let small = way.normalize_or_zero() * 1e-4;
                        let held = limit_ball_turn(balls[jid.0], rig.joints[jid.0].axis_parent, swing_limit, twist_limit);
                        let turned = Quat::exp_so3(small).mul(held).normalize();
                        let lost = turned.mul(limit_ball_turn(turned, rig.joints[jid.0].axis_parent, swing_limit, twist_limit).conjugate()).log_so3();
                        // Square to the walls it has already.
                        let known = walls.iter().filter(|w| w.0 == col);
                        let wall = known.fold(lost, |v, w| v - Vec3::new(w.1[0], w.1[1], w.1[2]) * v.dot(Vec3::new(w.1[0], w.1[1], w.1[2])));
                        if way.length() > 1e-9 && wall.length() > 1e-6 {
                            let wall = wall.normalize_or_zero();
                            walls.push((col, [wall.x, wall.y, wall.z]));
                            newly_blocked = true;
                        }
                    }
                    _ => {}
                }
            }
            if !newly_blocked {
                break;
            }
        }

        // Exact collinear straight-arm singularity escape: if primary error is still large
        // but all free DOFs produced ~0 motion, apply a tiny symmetry-breaking bend.
        let step_norm_sq: f64 = dq_total.iter().map(|v| v * v).sum();
        if max_err > 1e-3 && step_norm_sq < 1e-10 {
            for col in 0..n {
                if is_rotational[col] {
                    dq_total[col] = if col % 2 == 0 { 0.08 } else { -0.08 };
                }
            }
        }

        // 4b. Active GJK/EPA self-collision & obstacle repulsive projection inside SDLS IK
        if let (Some(ref cs), Some(ref mut sc), Some(ref link_anc)) =
            (&colliders, &mut col_scratch, &all_link_ancestors)
        {
            cs.detect_contacts_into(&transforms, config.collision_margin, sc);
            for c in &sc.contacts {
                let viol = config.collision_margin - c.signed_dist;
                if viol <= 1e-7 {
                    continue;
                }
                let mut g = vec![0.0f64; n];
                let mut g_norm2 = 0.0f64;
                for (col, dof) in dofs.iter().enumerate() {
                    let moves_a = link_anc[c.link_a.0].contains(&dof.joint);
                    let moves_b = link_anc[c.link_b.0].contains(&dof.joint);
                    if moves_a == moves_b {
                        continue;
                    }
                    let dp_dq = if moves_b {
                        dof.pull(rig, &transforms, c.point_b)
                    } else {
                        -dof.pull(rig, &transforms, c.point_a)
                    };
                    let grad = dp_dq.dot(c.normal);
                    g[col] = grad;
                    g_norm2 += grad * grad;
                }
                if g_norm2 > 1e-12 {
                    // Cancel any inward-penetrating velocity component along the contact normal
                    let proj_in: f64 = (0..n).map(|i| dq_total[i] * g[i]).sum();
                    if proj_in < 0.0 {
                        let cancel = -proj_in / (g_norm2 + 1e-6);
                        for i in 0..n {
                            dq_total[i] += cancel * g[i];
                        }
                    }
                    // Add smooth repulsive clearance push
                    let push = (viol * 0.85) / (g_norm2 + 1e-4);
                    for i in 0..n {
                        dq_total[i] += push * g[i];
                    }
                }
            }
        }

        // 5. Apply joint updates and clamp to box limits
        for (col, dof) in dofs.iter().enumerate() {
            let jid = dof.joint;
            if dof.ball {
                // The three axes of a ball joint come one after the other; they turn it together.
                if dof.axis == Vec3::X {
                    let step = Quat::exp_so3(Vec3::new(dq_total[col], dq_total[col + 1], dq_total[col + 2]));
                    balls[jid.0] = step.mul(balls[jid.0]).normalize();
                }
                if let JointKind::Ball { swing_limit, twist_limit } = rig.joints[jid.0].kind {
                    balls[jid.0] = limit_ball_turn(balls[jid.0], rig.joints[jid.0].axis_parent, swing_limit, twist_limit);
                }
                continue;
            }
            q[jid.0] += dq_total[col];
            match rig.joints[jid.0].kind {
                JointKind::Hinge { range: Some((lo, hi)), .. }
                | JointKind::Slider { range: Some((lo, hi)), .. } => {
                    q[jid.0] = q[jid.0].clamp(lo, hi);
                }
                _ => {}
            }
        }
    }

    let transforms = evaluate_fk_with_balls(rig, &q, &balls);
    let final_err = farthest(&transforms);

    SdlsResult {
        joint_values: q,
        ball_turns: balls,
        link_transforms: transforms,
        final_error_m: final_err,
        iterations: iters_done,
        converged: final_err <= config.tolerance_m,
    }
}
