//! 2D Procedural Locomotion & Botanical Sway:
//! - `generate_walk_cycle_2d`: Stride-wheel zero-foot-slide 2D walk/run for bipeds & quadrupeds
//! - `generate_jump_cycle_2d`: Anticipation crouch -> launch stretch -> apex -> landing squash
//! - `generate_wind_sway_2d`: Multi-harmonic 2D cantilever foliage/banner sway

use bonedry_core::sort::sort_items;
use crate::d2::procedural::{apply_secondary_chain_2d, init_link_tracks_2d, push_frame_poses_2d};
use crate::locomotion::{stance_beta, MAX_HIP_DROP};
use bonedry_core::{Clip2D, LinkId, Mat2, Rig2D, Rot2, Transform2D, Vec2};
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
    /// The stride wanted. The clip holds a whole number of cycles of two strides and travels at `speed_mps`, so the
    /// strides taken are shorter than this, or up to 15% longer.
    pub stride_m: f64,
    /// Travel along +X; below zero the figure walks backwards.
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

/// How a gait differs from a walk upright on two legs.
#[derive(Debug, Clone, Default)]
pub(crate) struct Gait2D {
    /// The hips ride up to this much lower than the stride needs.
    pub crouch_m: f64,
    /// How far the body rocks to and fro, once a cycle, in radians.
    pub rock_rad: f64,
    /// When the hind left, hind right, front left and front right legs step, in parts of a cycle. When absent, each
    /// front leg steps with the opposite hind leg.
    pub leg_phases: Option<[f64; 4]>,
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
    generate_step_cycle_2d(rig, name.into(), duration, fps, looped, cfg, &Gait2D::default()).0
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
        let rest_local = rig.links[p.0].rest_world.local_of(&rig.links[i].rest_world);
        poses[i] = poses[p.0].compose(&rest_local);
    }
}

/// The frames a foot lands on, from its height on each frame of a loop whose last frame repeats
/// the first. None for a foot that never leaves the ground.
fn landing_frames(heights: &[f64]) -> Vec<usize> {
    let n = heights.len().saturating_sub(1);
    let lowest = heights.iter().copied().fold(f64::MAX, f64::min);
    let highest = heights.iter().copied().fold(f64::MIN, f64::max);
    // Down: within 2% of the foot's own rise and fall, so rig size does not matter.
    let down = lowest + 0.02 * (highest - lowest);
    (0..n).filter(|&k| heights[k] <= down && heights[(k + n - 1) % n] > down).collect()
}

/// [`generate_walk_cycle_2d`] plus the time each foot lands, as (`footstep_L` / `footstep_R`, seconds)
/// in time order. Read from the finished steps, not the stance phase: at a stride too long for
/// the legs, the foot reaches the ground well after stance begins. Front legs report no landing.
pub(crate) fn generate_step_cycle_2d(
    rig: &Rig2D,
    name: String,
    duration: f64,
    fps: f64,
    looped: bool,
    cfg: &WalkCycle2DConfig,
    gait: &Gait2D,
) -> (Clip2D, Vec<(&'static str, f64)>) {
    let mut clip = Clip2D::new(name, duration, fps, looped);
    // The body covers two strides a cycle. Length and speed are kept as asked; the stride gives way: it
    // is at most 15% longer than asked, or as long as four frames to a cycle allow.
    let wanted = cfg.stride_m.abs().max(1e-3);
    let speed = if cfg.speed_mps.is_finite() { cfg.speed_mps } else { 0.0 };
    let travel = speed * clip.duration;
    let most = clip.num_frames() as f64 / 4.0;
    let cycles = (travel.abs() / (2.0 * wanted * 1.15)).ceil().clamp(1.0, most.max(1.0)).floor();
    let cfg = &WalkCycle2DConfig { stride_m: travel / (2.0 * cycles), speed_mps: speed, ..cfg.clone() };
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
    let find_link = |tag: &str, names: &[&str]| -> Option<LinkId> {
        let tagged = rig.links_with_tag(tag).first().copied();
        tagged.or_else(|| names.iter().find_map(|name| rig.link_id(name)))
    };

    // (upper, lower, foot, phase, bend, footstep event)
    let mut legs: Vec<(LinkId, LinkId, Option<LinkId>, f64, i8, Option<&'static str>)> = [
        ("leg_L", ["thigh_L", "thigh_BL"], "shin_L", "shin_BL", "foot_L", 0.25, "footstep_L"),
        ("leg_R", ["thigh_R", "thigh_BR"], "shin_R", "shin_BR", "foot_R", 0.75, "footstep_R"),
    ]
    .iter()
    .enumerate()
    .filter_map(|(i, &(ut, un, lt, ln, ft, phase, step))| {
        let u = find_link(ut, &un)?;
        let l = find_link(lt, &[lt, ln]).or_else(|| {
            rig.joints
                .iter()
                .find(|j| j.parent == u && !j.is_loop_closure)
                .map(|j| j.child)
        })?;
        // A leg with no foot bone may carry the foot tag on its shin, as `build_quadruped_2d` does.
        let f = find_link(ft, &[ft]).filter(|&f| f != l);
        Some((u, l, f, gait.leg_phases.map_or(phase, |p| p[i]), 1, Some(step)))
    })
    .collect();

    let mut arms: Vec<(LinkId, Option<LinkId>, f64)> = [
        ("arm_L", ["upper_arm_L", "thigh_FL"], ["forearm_L", "shin_FL"], 0.5),
        ("arm_R", ["upper_arm_R", "thigh_FR"], ["forearm_R", "shin_FR"], 0.0),
    ]
    .iter()
    .filter_map(|&(ut, un, ln, phase)| {
        let u = find_link(ut, &un)?;
        let l = find_link(ln[0], &ln).or_else(|| {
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
                let side = usize::from(arm_phase < 0.25);
                let phase = gait.leg_phases.map_or(arm_phase + 0.25, |p| p[2 + side]);
                legs.push((upper, lower, foot, phase, -1, None));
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

    let phase = |fi: usize| cycles * (fi as f64) / ((n - 1).max(1) as f64);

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
    // Two legs that walk vault over the foot that stands: the hips are highest as the legs pass. In a run, and on four
    // legs, they are lowest there.
    let vaults = beta >= 0.5 && legs.len() <= 2;
    // Pelvis position (vertical double-frequency bob) and rotation from rest (slight pitch lean).
    let pelvis_pose = |u: f64, drop: f64| -> (Vec2, f64) {
        let theta = 2.0 * PI * u;
        let bob = cfg.bounce_m * (2.0 * theta).cos() * if vaults { 1.0 } else { -1.0 };
        (
            pelvis_rest.pos + Vec2::new(0.0, bob - drop),
            -lean + 0.03 * (2.0 * theta).sin() + gait.rock_rad * theta.sin(),
        )
    };
    // Where the leg joins the body. A front leg hangs from the spine, all of which turns by the same amount, less
    // than the pelvis.
    let hip_at = |thigh: LinkId, (pos, rot): (Vec2, f64)| {
        let hip = rig.links[thigh.0].rest_world.pos;
        let spine_above = |l: LinkId| parent_of[l.0].filter(|p| spine_ids.contains(p));
        let lowest = std::iter::successors(spine_above(thigh), |&s| spine_above(s)).take(spine_ids.len()).last();
        let joint = lowest.map_or(hip, |s| rig.links[s.0].rest_world.pos);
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
            // A foot that has only just left the ground still shows when it slides.
            let near = vaults && ankle.y < foot_rest_y + 0.015;
            if (planted || near) && d.x.abs() < reach {
                hip_drop = hip_drop.max(d.y - (reach * reach - d.x * d.x).sqrt());
            }
        }
    }
    let hip_drop = (hip_drop + gait.crouch_m).min(hip_drop_cap);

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
            let rest = rig.links[sid.0].rest_world;
            let rot = rest.rot.mul(Rot2::from_angle(pelvis_rot_delta * SPINE_TURN)).normalize();
            poses[sid.0] = Transform2D { pos: hip_at(sid, pelvis_now), rot, ..rest };
            posed[sid.0] = true;
        }
        for &hid in &head_ids {
            follow_parent_2d(hid.0, rig, &parent_of, &mut posed, &mut poses);
            // Head stays level (counter-rotates lean)
            poses[hid.0].rot = rig.links[hid.0].rest_world.rot;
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
        for &(upper, lower_opt, phase_off) in &arms {
            let p = (u + phase_off).rem_euclid(1.0);
            let swing = cfg.arm_swing_rad * (2.0 * PI * p).sin();
            let u_ang = rig.links[upper.0].rest_world.rot.angle() + swing;
            follow_parent_2d(upper.0, rig, &parent_of, &mut posed, &mut poses);
            poses[upper.0].rot = Rot2::from_angle(u_ang);
            if let Some(lower) = lower_opt {
                let bend = 0.25 + 0.28 * (0.5 + 0.5 * (2.0 * PI * p).sin());
                follow_parent_2d(lower.0, rig, &parent_of, &mut posed, &mut poses);
                poses[lower.0].rot = Rot2::from_angle(u_ang + bend);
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

    let mut landings: Vec<(&'static str, f64)> = Vec::new();
    for (&(.., step), heights) in legs.iter().zip(&foot_heights) {
        let Some(step) = step else { continue };
        landings.extend(landing_frames(heights).into_iter().map(|k| (step, clip.times[k])));
    }
    sort_items(&mut landings, |a, b| a.1.total_cmp(&b.1));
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
    let middle = Vec2::new(rig.links[pelvis_id.0].rest_world.pos.x, rig.ground_y.unwrap_or(0.0));

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        // Height of the feet, and how much taller the figure is than at rest.
        let (dy, tall) = if u < 0.20 {
            // Anticipation crouch
            (0.0, 1.0 / (1.0 + 0.14 * (u / 0.20 * PI).sin()))
        } else if u < 0.80 {
            // Parabolic flight arc
            let s = (u - 0.20) / 0.60;
            // Stretched on the way up and down, not at the top.
            (jump_height_m * 4.0 * s * (1.0 - s), 1.0 + 0.15 * (2.0 * PI * s).sin().powi(2))
        } else {
            // Landing squash & recovery
            (0.0, 1.0 / (1.0 + 0.16 * ((u - 0.80) / 0.20 * PI).sin()))
        };
        // The whole figure as one, about the ground below the hips, so nothing comes apart and the feet stay down.
        let squash = |p: Vec2| Vec2::new(p.x / tall, p.y * tall);

        let poses: Vec<Transform2D> = rig
            .links
            .iter()
            .map(|l| {
                let [x, y] = l.rest_world.linear_mat2().cols;
                let pos = middle + squash(l.rest_world.pos - middle) + Vec2::new(0.0, dy);
                Transform2D::from_pos_mat2(pos, Mat2::from_cols(squash(x), squash(y)))
            })
            .collect();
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

    let omega = bonedry_core::cloth::gust_omega(gust_hz, duration, looped);
    let amp_base = (0.04 * wind_speed / stiffness.max(0.1)).clamp(0.01, 0.55);

    for fi in 0..n {
        let t = clip.times[fi];
        let mut q_map = std::collections::HashMap::new();
        for &jid in &tree_joints {
            let j = &rig.joints[jid.0];
            let d = (depth[j.child.0] as f64).max(1.0);
            let phase = d * 0.7 + (j.id.0 as f64) * 0.45;
            let w1 = (omega * t - phase).sin();
            let w2 = 0.35 * (2.0 * omega * t - 1.4 * phase).sin();
            let sway = -amp_base * (0.45 + 0.35 * d) * (0.3 + w1 + w2);
            q_map.insert(jid, sway);
        }
        let poses = bonedry_solve::evaluate_fk_2d(rig, None, &q_map);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}
