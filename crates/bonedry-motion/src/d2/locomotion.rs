//! 2D Procedural Locomotion & Botanical Sway:
//! - `generate_walk_cycle_2d`: Stride-wheel zero-foot-slide 2D walk/run for bipeds & quadrupeds
//! - `generate_jump_cycle_2d`: Anticipation crouch -> launch stretch -> apex -> landing squash
//! - `generate_wind_sway_2d`: Multi-harmonic 2D cantilever foliage/banner sway

use crate::d2::procedural::{apply_secondary_chain_2d, init_link_tracks_2d, push_frame_poses_2d};
use crate::locomotion::{stance_beta, MAX_HIP_DROP};
use bonedry_core::d2::angle_diff;
use bonedry_core::{Clip2D, LinkId, Rig2D, Rot2, Transform2D, Vec2};
use bonedry_solve::{solve_two_bone_ik_2d, TwoBone2DConfig};
use std::f64::consts::PI;

/// Farthest a planted ankle may sit from the hip, as a fraction of thigh + shin length. Above the
/// 3D walk's limit because the soft 2D IK does not snap the knee near full extension.
const MAX_LEG_REACH_2D: f64 = 0.975;

/// How much of the pelvis's lean the spine takes.
const SPINE_TURN: f64 = 0.8;

/// Farthest a body on four legs tips forward.
const MAX_QUADRUPED_LEAN: f64 = 0.08;

/// Parameters for [`generate_walk_cycle_2d`].
#[derive(Debug, Clone)]
pub struct WalkCycle2DConfig {
    pub stride_m: f64,
    pub speed_mps: f64,
    pub step_height_m: f64,
    pub bounce_m: f64,
    /// Tips the body towards +X, the way the figure walks; below zero leans it back. A body on
    /// four legs tips forward by 0.08 at most: further than that, a crouch puts `quadruped_2d`'s
    /// front elbows on the ground.
    pub forward_lean_rad: f64,
    pub arm_swing_rad: f64,
    pub softness: f64,
    /// Fraction of the cycle each foot is on the ground, clamped to 0.2-0.8 (NaN reads as 0.5).
    /// Below 0.5 both feet leave the ground mid-stride, as in a run.
    pub stance_fraction: f64,
}

impl Default for WalkCycle2DConfig {
    fn default() -> Self {
        Self {
            stride_m: 0.72,
            speed_mps: 1.4,
            step_height_m: 0.11,
            bounce_m: 0.032,
            forward_lean_rad: 0.08,
            arm_swing_rad: 0.45,
            softness: 0.02,
            stance_fraction: 0.5,
        }
    }
}

/// Generate a stride-synced, zero-foot-slide 2D walk/run cycle driven by semantic bone tags
/// (`pelvis`, `spine`, `head`, `leg_L/R`, `shin_L/R`, `foot_L/R`, `arm_L/R`, `forearm_L/R`, `cape`/`tail`).
/// Arms that reach the ground at rest walk as front legs instead of swinging.
#[must_use]
pub fn generate_walk_cycle_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    cfg: &WalkCycle2DConfig,
) -> Clip2D {
    generate_step_cycle_2d(rig, name.into(), duration, fps, looped, cfg, 0.0).0
}

/// Pose link `i`, unless it is posed already, so it keeps its rest offset from its parent, which
/// is posed first. A link with no parent stays at rest.
fn follow_parent_2d(
    i: usize,
    rig: &Rig2D,
    parent_of: &[Option<LinkId>],
    posed: &mut [bool],
    poses: &mut [Transform2D],
) {
    if posed[i] {
        return;
    }
    posed[i] = true;
    if let Some(p) = parent_of[i] {
        follow_parent_2d(p.0, rig, parent_of, posed, poses);
        let rest_local = rig.links[p.0].rest_world.inverse().compose(&rig.links[i].rest_world);
        poses[i] = poses[p.0].compose(&rest_local);
    }
}

/// Index of the frame a foot lands on, from its height on each frame of a loop whose last
/// frame repeats the first. `None` for a foot that never leaves the ground.
fn landing_frame(heights: &[f64]) -> Option<usize> {
    let n = heights.len().saturating_sub(1);
    let lowest = (0..n).min_by(|&a, &b| heights[a].total_cmp(&heights[b]))?;
    let highest = heights.iter().copied().fold(f64::MIN, f64::max);
    // Down: within 2% of the foot's own rise and fall, so rig size does not matter.
    let down = heights[lowest] + 0.02 * (highest - heights[lowest]);
    // Step back from the lowest frame to the first one on the ground.
    (0..n).map(|back| (lowest + n - back) % n).find(|&k| heights[(k + n - 1) % n] > down)
}

/// [`generate_walk_cycle_2d`] plus the time each foot lands, as (`footstep_L` / `footstep_R`, seconds)
/// in time order. Read from the finished steps, not the stance phase: at a stride too long for
/// the legs, the foot reaches the ground well after stance begins. Front legs report no landing.
/// The hips ride up to `crouch_m` lower than the stride needs.
pub(crate) fn generate_step_cycle_2d(
    rig: &Rig2D,
    name: String,
    duration: f64,
    fps: f64,
    looped: bool,
    cfg: &WalkCycle2DConfig,
    crouch_m: f64,
) -> (Clip2D, Vec<(&'static str, f64)>) {
    let mut clip = Clip2D::new(name, duration, fps, looped);
    clip.declared_speed_mps = Some(cfg.speed_mps);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);

    let pelvis_id = rig
        .links_with_tag("pelvis")
        .first()
        .copied()
        .unwrap_or(rig.root);
    let pelvis_rest = rig.links[pelvis_id.0].rest_world;
    let ground_y = rig.ground_y.unwrap_or(0.0);

    // Discover left/right legs and arms by semantic tags or conventional names
    let find_link = |tag: &str, fallback: &str| -> Option<LinkId> {
        rig.links_with_tag(tag)
            .first()
            .copied()
            .or_else(|| rig.link_id(fallback))
    };

    // (upper, lower, foot, phase, bend, footstep event)
    let mut legs: Vec<(LinkId, LinkId, Option<LinkId>, f64, i8, Option<&'static str>)> = [
        ("leg_L", "thigh_L", "shin_L", "shin_L", "foot_L", 0.25, 1i8, "footstep_L"),
        ("leg_R", "thigh_R", "shin_R", "shin_R", "foot_R", 0.75, 1i8, "footstep_R"),
    ]
    .iter()
    .filter_map(|&(ut, un, lt, ln, ft, phase, bend, step)| {
        let u = find_link(ut, un)?;
        let l = find_link(lt, ln).or_else(|| {
            rig.joints
                .iter()
                .find(|j| j.parent == u && !j.is_loop_closure)
                .map(|j| j.child)
        })?;
        // A leg with no foot bone may carry the foot tag on its shin, as `build_quadruped_2d` does.
        let f = find_link(ft, ft).filter(|&f| f != l);
        Some((u, l, f, phase, bend, Some(step)))
    })
    .collect();

    let mut arms: Vec<(LinkId, Option<LinkId>, f64)> = [
        ("arm_L", "upper_arm_L", "forearm_L", 0.5),
        ("arm_R", "upper_arm_R", "forearm_R", 0.0),
    ]
    .iter()
    .filter_map(|&(ut, un, ln, phase)| {
        let u = find_link(ut, un)?;
        let l = find_link(ln, ln).or_else(|| {
            rig.joints
                .iter()
                .find(|j| j.parent == u && !j.is_loop_closure)
                .map(|j| j.child)
        });
        Some((u, l, phase))
    })
    .collect();

    let spine_ids = rig.links_with_tag("spine");
    let head_ids = rig.links_with_tag("head");

    let foot_rest_y = legs
        .first()
        .map(|&(_, l, ..)| rig.bone_segment_world(l).1.y)
        .unwrap_or(ground_y + 0.05);

    // Arms that reach the ground at rest are front legs: they step with the opposite hind leg, and
    // their elbows bend backwards.
    let mut lean = cfg.forward_lean_rad;
    if !legs.is_empty() {
        for (upper, lower, arm_phase) in std::mem::take(&mut arms) {
            let paw = lower.filter(|&l| {
                let (elbow, hand) = rig.bone_segment_world(l);
                hand.y - foot_rest_y < 0.1 * (elbow.y - hand.y)
            });
            if let Some(lower) = paw {
                let foot = rig.joints.iter().find(|j| j.parent == lower && !j.is_loop_closure).map(|j| j.child);
                legs.push((upper, lower, foot, arm_phase + 0.25, -1, None));
                lean = lean.min(MAX_QUADRUPED_LEAN);
            } else {
                arms.push((upper, lower, arm_phase));
            }
        }
    }

    let mut parent_of: Vec<Option<LinkId>> = vec![None; rig.links.len()];
    for j in rig.joints.iter().filter(|j| !j.is_loop_closure) {
        parent_of[j.child.0] = Some(j.parent);
    }

    let phase = |fi: usize| (fi as f64) / ((n - 1).max(1) as f64);

    // The body covers two strides a cycle, so a planted foot moves back that fast.
    let beta = stance_beta(cfg.stance_fraction);
    let half_stance = beta * cfg.stride_m;
    let swing_slope = -2.0 * cfg.stride_m * (1.0 - beta);
    // Ankle target, foot pitch and whether the foot is planted, at leg phase `p`; stance is centred
    // on 0.25 whatever its length.
    let foot_target = |thigh: LinkId, p: f64| -> (Vec2, f64, bool) {
        let v = (p - (0.25 - 0.5 * beta)).rem_euclid(1.0);
        let (x, lift, pitch) = if v < beta {
            // Stance: constant-speed ground contact (zero foot slide in world frame)
            (half_stance * (1.0 - 2.0 * v / beta), 0.0, 0.0)
        } else {
            // Swing: the foot leaves and lands at the ground's speed. The septic holds back its forward
            // motion and sin^2 lifts it early (sin^3 is too slow), so it is clear of the ground before
            // it moves forward; otherwise it slides.
            let s = (v - beta) / (1.0 - beta);
            let ease = s.powi(4) * (35.0 + s * (-84.0 + s * (70.0 - 20.0 * s)));
            let x = -half_stance + swing_slope * s + (2.0 * half_stance - swing_slope) * ease;
            let sin_s = (PI * s).sin();
            (x, cfg.step_height_m * sin_s.powi(2), 0.18 * sin_s.powi(3) * (PI * s).cos())
        };
        (Vec2::new(rig.links[thigh.0].rest_world.pos.x + x, foot_rest_y + lift), pitch, v < beta)
    };
    // Pelvis position (vertical double-frequency bob) and rotation from rest (slight pitch lean).
    let pelvis_pose = |u: f64, drop: f64| -> (Vec2, f64) {
        let theta = 2.0 * PI * u;
        let bob = -cfg.bounce_m * (2.0 * theta).cos();
        (
            pelvis_rest.pos + Vec2::new(0.0, bob - drop),
            -lean + 0.03 * (2.0 * theta).sin(),
        )
    };
    // Where the leg joins the body. A front leg hangs from the spine, which turns less than the pelvis.
    let hip_at = |thigh: LinkId, (pos, rot): (Vec2, f64)| {
        let hip = rig.links[thigh.0].rest_world.pos;
        let spine = parent_of[thigh.0].filter(|p| spine_ids.contains(p));
        let joint = spine.map_or(hip, |s| rig.links[s.0].rest_world.pos);
        pos + Rot2::from_angle(rot).rotate(joint - pelvis_rest.pos)
            + Rot2::from_angle(rot * SPINE_TURN).rotate(hip - joint)
    };
    let leg_lengths = |thigh: LinkId, shin: LinkId| {
        (rig.links[thigh.0].bone_length.unwrap_or(0.4), rig.links[shin.0].bone_length.unwrap_or(0.38))
    };

    // Lower the hips for the whole clip by the least amount that keeps every planted ankle in
    // reach; otherwise the foot lifts off the ground (BONEDRY-0036). Past MAX_HIP_DROP, on a stride
    // too long for the legs, it still lifts at the stride ends. A swinging
    // foot overshoots the stance, so keeping that in reach too would crouch the whole clip; the
    // soft IK shortens its step instead.
    let mut hip_drop = 0.0f64;
    // Hands may not sink below the feet; with no legs, no drop.
    let mut hip_drop_cap = if legs.is_empty() { 0.0 } else { f64::INFINITY };
    for &(upper, lower, _) in &arms {
        let hand_y = rig.bone_segment_world(lower.unwrap_or(upper)).1.y;
        hip_drop_cap = hip_drop_cap.min((hand_y - foot_rest_y).max(0.0));
    }
    for fi in 0..n {
        let u = phase(fi);
        for &(thigh, shin, _, phase_off, ..) in &legs {
            let (l1, l2) = leg_lengths(thigh, shin);
            hip_drop_cap = hip_drop_cap.min(MAX_HIP_DROP * (l1 + l2));
            let leg_len = l1 + l2;
            // The IK shortens the leg inside its softness band, which it limits to half the leg.
            let reach = (MAX_LEG_REACH_2D * leg_len).min(leg_len - cfg.softness.clamp(0.0, 0.5 * leg_len));
            let (ankle, _, planted) = foot_target(thigh, u + phase_off);
            let d = hip_at(thigh, pelvis_pose(u, 0.0)) - ankle;
            // A target out of reach horizontally cannot be fixed by lowering the hips; IK clamps it.
            if planted && d.x.abs() < reach {
                hip_drop = hip_drop.max(d.y - (reach * reach - d.x * d.x).sqrt());
            }
        }
    }
    let hip_drop = (hip_drop + crouch_m).min(hip_drop_cap);

    let mut foot_heights = vec![Vec::with_capacity(n); legs.len()];
    for fi in 0..n {
        let u = phase(fi);
        let mut poses: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
        // Links a step below sets; the rest follow their parent (step 5).
        let mut posed = vec![false; rig.links.len()];

        // 1. Pelvis
        let pelvis_now = pelvis_pose(u, hip_drop);
        let pelvis_rot_delta = pelvis_now.1;
        posed[pelvis_id.0] = true;
        poses[pelvis_id.0] = Transform2D {
            pos: pelvis_now.0,
            rot: pelvis_rest.rot.mul(Rot2::from_angle(pelvis_rot_delta)).normalize(),
            scale: pelvis_rest.scale,
            shear: Vec2::ZERO,
        };

        // 2. Spine & Head follow pelvis
        for &sid in &spine_ids {
            let rel_pos = rig.links[sid.0].rest_world.pos - pelvis_rest.pos;
            let world_p = poses[pelvis_id.0].pos + Rot2::from_angle(pelvis_rot_delta).rotate(rel_pos);
            let rot = rig.links[sid.0]
                .rest_world
                .rot
                .mul(Rot2::from_angle(pelvis_rot_delta * SPINE_TURN))
                .normalize();
            poses[sid.0] = Transform2D::from_pos_rot(world_p, rot);
            posed[sid.0] = true;
        }
        for &hid in &head_ids {
            let rel_pos = rig.links[hid.0].rest_world.pos - pelvis_rest.pos;
            let world_p = poses[pelvis_id.0].pos + Rot2::from_angle(pelvis_rot_delta).rotate(rel_pos);
            // Head stays level (counter-rotates lean)
            poses[hid.0] = Transform2D::from_pos_rot(world_p, rig.links[hid.0].rest_world.rot);
            posed[hid.0] = true;
        }

        // 3. Stride-wheel legs solved via Analytic 2D Soft 2-Bone IK
        for (&(thigh, shin, foot_opt, phase_off, bend_dir, _), heights) in
            legs.iter().zip(&mut foot_heights)
        {
            let hip_w = hip_at(thigh, pelvis_now);
            let (l1, l2) = leg_lengths(thigh, shin);
            let (ankle, foot_pitch, _) = foot_target(thigh, u + phase_off);
            let sol = solve_two_bone_ik_2d(
                hip_w,
                l1,
                l2,
                ankle,
                &TwoBone2DConfig {
                    bend_dir,
                    softness: cfg.softness,
                    stretch: false,
                    max_stretch: 1.0,
                },
            );
            heights.push(sol.end.y);
            poses[thigh.0] = Transform2D::from_pos_rot(hip_w, Rot2::from_angle(sol.angle1));
            poses[shin.0] = Transform2D::from_pos_rot(sol.mid, Rot2::from_angle(sol.angle2));
            posed[thigh.0] = true;
            posed[shin.0] = true;
            if let Some(foot_id) = foot_opt {
                let rest_f_ang = rig.links[foot_id.0].rest_world.rot.angle();
                poses[foot_id.0] =
                    Transform2D::from_pos_rot(sol.end, Rot2::from_angle(rest_f_ang + foot_pitch));
                posed[foot_id.0] = true;
            }
        }

        // 4. Counter-swinging arms
        let shoulder_parent = spine_ids.first().copied().unwrap_or(pelvis_id);
        let sp_rest = rig.links[shoulder_parent.0].rest_world;
        let sp_cur = poses[shoulder_parent.0];
        let sp_drot = angle_diff(sp_rest.rot.angle(), sp_cur.rot.angle());
        for &(upper, lower_opt, phase_off) in &arms {
            let p = (u + phase_off).rem_euclid(1.0);
            let swing = cfg.arm_swing_rad * (2.0 * PI * p).sin();
            let sh_rel = rig.links[upper.0].rest_world.pos - sp_rest.pos;
            let sh_w = sp_cur.pos + Rot2::from_angle(sp_drot).rotate(sh_rel);
            let u_ang = rig.links[upper.0].rest_world.rot.angle() + swing;
            let u_len = rig.links[upper.0].bone_length.unwrap_or(0.30);
            poses[upper.0] = Transform2D::from_pos_rot(sh_w, Rot2::from_angle(u_ang));
            posed[upper.0] = true;
            if let Some(lower) = lower_opt {
                let elbow_w = sh_w + Rot2::from_angle(u_ang).rotate(Vec2::new(u_len, 0.0));
                let bend = 0.25 + 0.28 * (0.5 + 0.5 * (2.0 * PI * p).sin());
                let l_ang = u_ang + bend;
                poses[lower.0] = Transform2D::from_pos_rot(elbow_w, Rot2::from_angle(l_ang));
                posed[lower.0] = true;
            }
        }

        // 5. Everything else, such as a held weapon, keeps its rest offset from its parent
        for i in 0..poses.len() {
            follow_parent_2d(i, rig, &parent_of, &mut posed, &mut poses);
        }

        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;

    // 6. Automatically drive secondary cape or tail chains if present on the rig!
    let mut secondary = rig.links_with_tag("cape");
    secondary.extend(rig.links_with_tag("tail"));
    if !secondary.is_empty() {
        apply_secondary_chain_2d(
            rig,
            &mut clip,
            &secondary,
            0.08,
            rig.gravity,
            Vec2::new(-cfg.speed_mps * 0.6, 0.0),
        );
    }

    let mut landings: Vec<(&'static str, f64)> = legs
        .iter()
        .zip(&foot_heights)
        .filter_map(|(&(.., step), heights)| Some((step?, clip.times[landing_frame(heights)?])))
        .collect();
    landings.sort_by(|a, b| a.1.total_cmp(&b.1));
    (clip, landings)
}

/// Generate a 2D jump cycle (anticipation crouch -> launch stretch -> airborne tuck -> landing squash).
#[must_use]
pub fn generate_jump_cycle_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    jump_height_m: f64,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);
    let pelvis_id = rig.links_with_tag("pelvis").first().copied().unwrap_or(rig.root);
    let pelvis_rest = rig.links[pelvis_id.0].rest_world;

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let (dy, sx, sy) = if u < 0.20 {
            // Anticipation crouch
            let s = (u / 0.20 * PI).sin();
            (-0.14 * s, 1.0 + 0.14 * s, 1.0 / (1.0 + 0.14 * s))
        } else if u < 0.80 {
            // Parabolic flight arc
            let s = (u - 0.20) / 0.60;
            let arc = 4.0 * s * (1.0 - s);
            let stretch = (1.0 - (2.0 * s - 1.0).abs()).max(0.0);
            let sy_f = 1.0 + 0.15 * (1.0 - stretch);
            (jump_height_m * arc, 1.0 / sy_f, sy_f)
        } else {
            // Landing squash & recovery
            let s = ((u - 0.80) / 0.20 * PI).sin();
            (-0.12 * s, 1.0 + 0.16 * s, 1.0 / (1.0 + 0.16 * s))
        };

        let poses: Vec<Transform2D> = rig
            .links
            .iter()
            .map(|l| {
                let mut tf = l.rest_world;
                tf.pos.y += dy;
                if l.id == pelvis_id || l.tags.iter().any(|t| t == "spine") {
                    tf.scale = Vec2::new(tf.scale.x * sx, tf.scale.y * sy);
                }
                tf
            })
            .collect();
        let _ = pelvis_rest;
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Generate periodic multi-harmonic 2D cantilever wind sway for plants, trees, banners, or hair.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn generate_wind_sway_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    wind_speed: f64,
    gust_hz: f64,
    stiffness: f64,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration, fps, looped);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);

    // Compute topological depth from root so tips sway more than trunk base
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut depth = vec![0usize; rig.links.len()];
    for _ in 0..rig.links.len() {
        for &jid in &tree_joints {
            let j = &rig.joints[jid.0];
            depth[j.child.0] = depth[j.child.0].max(depth[j.parent.0] + 1);
        }
    }

    let base_freq = if looped {
        (gust_hz * duration).round().max(1.0) / duration
    } else {
        gust_hz.max(0.1)
    };
    let amp_base = (0.04 * wind_speed / stiffness.max(0.1)).clamp(0.01, 0.55);

    for fi in 0..n {
        let t = clip.times[fi];
        let mut q_map = std::collections::HashMap::new();
        for &jid in &tree_joints {
            let j = &rig.joints[jid.0];
            let d = (depth[j.child.0] as f64).max(1.0);
            let phase = d * 0.7 + (j.id.0 as f64) * 0.45;
            let w1 = (2.0 * PI * base_freq * t - phase).sin();
            let w2 = 0.35 * (4.0 * PI * base_freq * t - 1.4 * phase).sin();
            let sway = -amp_base * (0.45 + 0.35 * d) * (0.3 + w1 + w2);
            q_map.insert(jid, sway);
        }
        let poses = bonedry_solve::evaluate_fk_2d(rig, None, &q_map);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}
