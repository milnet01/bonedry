use crate::spring::spring_follow_quat;
use bonedry_core::{AnimEvent, Clip, Joint, JointKind, LinkId, LinkTrack, Quat, RigGraph, Transform, Vec3};
use bonedry_solve::solve_two_bone_ik;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Bollo (2017) quintic polynomial inertialization config.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InertializerConfig {
    pub duration_s: f64,
}

impl Default for InertializerConfig {
    fn default() -> Self {
        Self { duration_s: 0.25 }
    }
}

/// Overgrowth (Rosen, GDC 2014) surveyor-wheel stride-synced locomotion config.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StrideWheelConfig {
    pub stride_length_m: f64,
    pub speed_mps: f64,
    pub step_height_m: f64,
    pub lean_gain: f64,
    pub bounce_m: f64,
    pub arm_swing_rad: f64,
    /// Optional Rain World one-way secondary spring halflife for `tail`-tagged chains.
    pub secondary_halflife: f64,
    /// Horizontal direction the character faces and walks toward; +X unless the rig faces elsewhere.
    #[serde(default = "default_forward")]
    pub forward: Vec3,
    /// Fraction of the cycle each foot is on the ground (duty factor), clamped to 0.2-0.8 (NaN
    /// reads as 0.5). Below 0.5 both feet leave the ground mid-stride, as in a run.
    #[serde(default = "default_stance_fraction")]
    pub stance_fraction: f64,
}

/// Farthest an ankle target may sit from the hip, as a fraction of thigh + shin length.
const MAX_LEG_REACH: f64 = 0.95;
/// Most the hips may drop to keep targets in reach, as a fraction of thigh + shin length;
/// past it the leg straightens at the stride ends instead of the hips sinking to the ground.
pub(crate) const MAX_HIP_DROP: f64 = 0.35;
/// How far a pure sidestep moves each foot off the hip line, one ahead and one behind, as a fraction
/// of the stride: the feet cross over, and this lets the legs pass each other.
const SIDESTEP_STAGGER: f64 = 0.18;

/// Farthest a swinging foot turns to spare its ankle (radians); more would put the toe through the ground.
const MAX_FOOT_DROOP: f64 = 0.35;
/// Farthest a foot turns on its toe (radians), even if the ankle still bends too far.
const MAX_HEEL_UP: f64 = 1.0;

/// Thigh and shin, foot, phase offset, and 1 for the left side or -1 for the right.
type LegGroup<'a> = (&'a [LinkId], Option<LinkId>, f64, f64);

/// The hinge between `shin` and `foot`, with its limits.
fn ankle_range(rig: &RigGraph, shin: LinkId, foot: LinkId) -> Option<(&Joint, (f64, f64))> {
    let ankle = rig.joints.iter().find(|j| j.parent == shin && j.child == foot && !j.is_loop_closure)?;
    match ankle.kind {
        JointKind::Hinge { range: Some((lo, hi)), .. } => Some((ankle, (lo.min(hi), lo.max(hi)))),
        _ => None,
    }
}

fn default_forward() -> Vec3 {
    Vec3::X
}

fn default_stance_fraction() -> f64 {
    0.5
}

/// Leg phase at clip phase 0, left then right: a leg's phase is the clip's plus its offset, so
/// the legs run half a cycle apart. Each foot's stance is centred on leg phase 0.25.
const LEG_PHASE_OFFSET: [f64; 2] = [0.25, 0.75];

/// `stance_fraction` as the generator uses it.
pub(crate) fn stance_beta(stance_fraction: f64) -> f64 {
    if stance_fraction.is_nan() {
        0.5
    } else {
        stance_fraction.clamp(0.2, 0.8)
    }
}

/// Clip phase in [0, 1) at which the left and the right foot land.
fn touchdown_phases(stance_fraction: f64) -> [f64; 2] {
    let beta = stance_beta(stance_fraction);
    LEG_PHASE_OFFSET.map(|off| (0.25 - 0.5 * beta - off).rem_euclid(1.0))
}

impl Default for StrideWheelConfig {
    fn default() -> Self {
        Self {
            stride_length_m: 0.90,
            speed_mps: 1.20,
            step_height_m: 0.11,
            lean_gain: 0.10,
            bounce_m: 0.032,
            arm_swing_rad: 0.42,
            secondary_halflife: 0.09,
            forward: Vec3::X,
            stance_fraction: 0.5,
        }
    }
}

/// Exact C^2 quintic Hermite interpolation on `s in [0, 1]` matching endpoint positions & slopes
/// with zero second derivatives (`p''(0) = p''(1) = 0`) for jerk-free stance/swing transitions.
#[inline]
fn quintic_hermite(p0: f64, m0: f64, p1: f64, m1: f64, s: f64) -> f64 {
    let s2 = s * s;
    let s3 = s2 * s;
    let s4 = s3 * s;
    let s5 = s4 * s;
    let h00 = 1.0 - 10.0 * s3 + 15.0 * s4 - 6.0 * s5;
    let h10 = s - 6.0 * s3 + 8.0 * s4 - 3.0 * s5;
    let h01 = 10.0 * s3 - 15.0 * s4 + 6.0 * s5;
    let h11 = -4.0 * s3 + 7.0 * s4 - 3.0 * s5;
    h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1
}

/// Compute bone world orientation aligning its local rest direction `(tail - head)` to `new_dir`.
fn align_bone_rot(rest_rot: Quat, rest_dir_world: Vec3, new_dir_world: Vec3) -> Quat {
    let dq = Quat::from_rotation_arc(rest_dir_world, new_dir_world);
    dq.mul(rest_rot).normalize()
}

/// Overgrowth-style surveyor-wheel stride-synced locomotion generator driven by Spore semantic bone
/// tags (`pelvis`, `spine`, `chest`, `head`, `leg_L`/`leg_R`, `foot_L`/`foot_R`, `arm_L`/`arm_R`, `tail`).
///
/// During stance (`stance_fraction` of the cycle, centred on leg phase 0.25; see `LEG_PHASE_OFFSET`), the toe of each planted foot moves backward at **exact `-speed_mps`**
/// relative to the character frame — guaranteeing **zero travel-cancelled foot sliding** at any velocity!
///
/// A `footstep_L` / `footstep_R` event (value `walk`) marks each foot landing.
pub fn generate_walk_cycle(
    rig: &RigGraph,
    name: impl Into<String>,
    fps: f64,
    cfg: &StrideWheelConfig,
) -> Clip {
    generate_step_cycle(rig, name.into(), fps, cfg, cfg.forward, 0.0)
}

/// `generate_walk_cycle` stepping along the horizontal direction `travel` while the body faces `cfg.forward`.
pub(crate) fn generate_step_cycle(rig: &RigGraph, name: String, fps: f64, cfg: &StrideWheelConfig, travel: Vec3, crouch: f64) -> Clip {
    let speed = cfg.speed_mps.max(0.1);
    // Character frame: `fwd` is the horizontal facing direction, `left` = up x fwd.
    let fwd = {
        let f = Vec3::new(cfg.forward.x, cfg.forward.y, 0.0).normalize_or_zero();
        if f.length_sq() > 0.5 { f } else { Vec3::X }
    };
    let left = Vec3::Z.cross(fwd);
    let step_dir = {
        let d = Vec3::new(travel.x, travel.y, 0.0).normalize_or_zero();
        if d.length_sq() > 0.5 { d } else { fwd }
    };
    // 1 walking forward, -1 backward, 0 sideways: scales the motions that belong to a forward step.
    let ahead = step_dir.dot(fwd);
    let stride = cfg.stride_length_m.max(0.2);
    // Surveyor-wheel exact cycle period: T = stride_length / speed
    let duration = stride / speed;
    let mut clip = Clip::new(name, duration, fps, true);
    clip.declared_speed_mps = Some(speed);
    clip.declared_travel_dir = Some(step_dir);
    clip.declared_facing = (step_dir != fwd).then_some(fwd);

    let n = clip.num_frames();
    let mut tracks: Vec<LinkTrack> = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(n),
            rotations: Vec::with_capacity(n),
            scales: Vec::with_capacity(n),
        })
        .collect();

    // Identify semantic skeletal links (Spore morphology-independent discovery)
    let pelvis_id = rig.links_with_tag("pelvis").first().copied().unwrap_or(rig.root);
    let leg_l = rig.links_with_tag("leg_L");
    let leg_r = rig.links_with_tag("leg_R");
    let foot_l = rig.links_with_tag("foot_L").first().copied();
    let foot_r = rig.links_with_tag("foot_R").first().copied();
    let arm_l = rig.links_with_tag("arm_L");
    let arm_r = rig.links_with_tag("arm_R");
    let spine_ids = rig.links_with_tag("spine");
    let chest_ids = rig.links_with_tag("chest");
    let head_ids = rig.links_with_tag("head");
    let tail_ids = rig.links_with_tag("tail");

    let mut parent_of: Vec<Option<LinkId>> = vec![None; rig.links.len()];
    // Rest segment of each link, from the joint that holds it to its far end. A bone starts at its joint, but a part
    // of an assembly is placed by its middle.
    let mut rest_segs: Vec<(Vec3, Vec3)> = rig.links.iter().map(|l| (l.rest_world.pos, rig.bone_segment_world(l.id).1)).collect();
    for j in rig.joints.iter().filter(|j| !j.is_loop_closure) {
        parent_of[j.child.0] = Some(j.parent);
        rest_segs[j.child.0].0 = rig.links[j.child.0].rest_world.transform_point(j.anchor_child);
    }
    // A limb bends where the next part of it is held, whatever else hangs from it. The last part of an assembly
    // reaches as far past its middle as its joint is before it.
    for limb in [&leg_l, &leg_r, &arm_l, &arm_r] {
        let foot = if limb == &leg_l { foot_l } else if limb == &leg_r { foot_r } else { None };
        let parts: Vec<LinkId> = limb.iter().take(2).copied().chain(foot).collect();
        for (k, &part) in parts.iter().enumerate() {
            let (joint, middle) = (rest_segs[part.0].0, rig.links[part.0].rest_world.pos);
            if let Some(next) = parts.get(k + 1).filter(|n| parent_of[n.0] == Some(part)) {
                rest_segs[part.0].1 = rest_segs[next.0].0;
            } else if rig.links[part.0].bone_tail_local.is_none() && !parent_of.contains(&Some(part)) && (middle - joint).length() > 1e-4 {
                rest_segs[part.0].1 = middle * 2.0 - joint;
            }
        }
    }
    // Link `l` turned to `rot`, with its joint at `at`.
    let hung = |l: LinkId, at: Vec3, rot: Quat| -> Transform {
        let rest = rig.links[l.0].rest_world;
        let from_joint = rest.rot.conjugate().rotate_vec3(rest.pos - rest_segs[l.0].0);
        Transform::from_pos_rot(at + rot.rotate_vec3(from_joint), rot)
    };
    // From ankle to toe in the foot's frame, and the toes that are a link of their own. A separate toe bends at its joint. A solid foot rolls on its front edge.
    let toe_offset = |fid: LinkId| {
        let foot = &rig.links[fid.0];
        let toe = rig.links.iter().find(|l| {
            parent_of[l.id.0] == Some(fid) && (l.name.starts_with("toe") || l.tags.iter().any(|t| t.starts_with("toe")))
        });
        let point = toe.map(|l| rest_segs[l.id.0].0).or_else(|| {
            let points = || foot.mesh.iter().flat_map(|m| &m.positions).map(|&p| foot.rest_world.transform_point(p));
            let (low, high) = points().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p.z), hi.max(p.z)));
            // A sole need not be flat: its front edge is the foremost of what lies near the ground.
            points().filter(|p| p.z <= low + 0.1 * (high - low)).max_by(|a, b| a.dot(fwd).total_cmp(&b.dot(fwd)))
        }).unwrap_or(rest_segs[fid.0].1);
        (foot.rest_world.rot.conjugate().rotate_vec3(point - rest_segs[fid.0].0), toe.map(|l| l.id))
    };

    // Duty factor beta: each foot is down for beta of the cycle and covers beta * stride.
    let beta = stance_beta(cfg.stance_fraction);
    let stance_dist = beta * stride;
    let stance_dur = beta * duration;
    let swing_dur = (1.0 - beta) * duration;
    // Leg phase -> (in stance, progress s in [0, 1] through that stance or swing). Stance is
    // centred on leg phase 0.25 whatever beta is, so mid-stance, the seam and the pelvis bounce
    // stay where a beta = 0.5 walk puts them.
    let leg_phase = |phase_u: f64| -> (bool, f64) {
        let v = (phase_u - (0.25 - 0.5 * beta)).rem_euclid(1.0);
        if v < beta {
            (true, v / beta)
        } else {
            (false, (v - beta) / (1.0 - beta))
        }
    };
    // Derivative wrt normalized swing phase `s in [0, 1]` at liftoff & touchdown: dx/ds = -speed * swing_dur
    let end_slope = -speed * swing_dur;

    let foot_target = |rest_ankle: Vec3, phase_u: f64| -> Vec3 {
        let (stance, s) = leg_phase(phase_u);
        if stance {
            // Stance phase: constant ground Z, exact constant backward velocity `-speed`
            let along = 0.5 * stance_dist - speed * (stance_dur * s);
            rest_ankle + step_dir * along
        } else {
            // Swing phase: C^2 quintic Hermite horizontal arc + smooth low-harmonic sin^2 lift
            let along = quintic_hermite(-0.5 * stance_dist, end_slope, 0.5 * stance_dist, end_slope, s);
            let lift = cfg.step_height_m * (PI * s).sin().powi(2);
            rest_ankle + step_dir * along + Vec3::Z * lift
        }
    };

    let pelvis_rest = rig.links[pelvis_id.0].rest_world;
    let pelvis_yaw = |u: f64| 0.06 * ahead * (2.0 * PI * u).cos();
    // Pelvis bounce (double frequency, lowest at each foot's mid-stance) + forward lean + hip sway
    let pelvis_pose = |u: f64, drop: f64| -> Transform {
        let bounce = -cfg.bounce_m * (4.0 * PI * u).cos();
        let sway_y = 0.018 * (2.0 * PI * u).sin();
        let yaw_pelvis = pelvis_yaw(u);
        let pitch_lean = cfg.lean_gain * speed.min(2.5);
        let q_pelvis_delta = Quat::from_axis_angle(Vec3::Z, yaw_pelvis)
            .mul(Quat::from_axis_angle(left, pitch_lean))
            .normalize();
        Transform {
            pos: pelvis_rest.pos + left * sway_y + Vec3::Z * (bounce - drop),
            rot: q_pelvis_delta.mul(pelvis_rest.rot).normalize(),
            scale: pelvis_rest.scale,
        }
    };

    // Shift phase by +0.25 so u=0 / u=1 seam lies cleanly at mid-stance / mid-swing (zero discontinuity!).
    let leg_groups: [LegGroup; 2] =
        [(&leg_l, foot_l, LEG_PHASE_OFFSET[0], 1.0), (&leg_r, foot_r, LEG_PHASE_OFFSET[1], -1.0)];
    // Moves the left foot this way and the right foot the other, across the step, to keep the legs
    // apart as they pass. A walk needs none, as the hips already hold them apart; in a pure sidestep
    // it puts the trailing foot in front.
    let across = if ahead < 0.0 { step_dir.cross(Vec3::Z) } else { Vec3::Z.cross(step_dir) };
    let stagger = across * (SIDESTEP_STAGGER * stride * (1.0 - ahead.abs()));

    // Lower the hips for the whole clip by `crouch` and the least amount (at most MAX_HIP_DROP in all) that
    // keeps every ankle target within MAX_LEG_REACH of its leg's length: near full extension two-bone
    // IK swings the knee through tens of degrees per frame, a visible knee snap (BONEDRY-0017).
    let mut hip_drop = 0.0f64;
    let mut hip_drop_cap = f64::INFINITY;
    for &t in &clip.times {
        let u = (t / duration).clamp(0.0, 1.0);
        let delta = pelvis_pose(u, 0.0).compose(&pelvis_rest.inverse_rigid());
        for (leg_bones, _, phase_off, side) in leg_groups {
            if leg_bones.len() >= 2 {
                let (h0, h1) = rest_segs[leg_bones[0].0];
                let (s0, s1) = rest_segs[leg_bones[1].0];
                let leg_len = (h1 - h0).length() + (s1 - s0).length();
                hip_drop_cap = hip_drop_cap.min(MAX_HIP_DROP * leg_len);
                let reach = MAX_LEG_REACH * leg_len;
                let d = delta.transform_point(h0) - foot_target(s1 + stagger * side, u + phase_off);
                let horiz_sq = d.x * d.x + d.y * d.y;
                // A target out of reach horizontally cannot be fixed by lowering the hips; IK clamps it.
                if horiz_sq < reach * reach {
                    hip_drop = hip_drop.max(d.z - (reach * reach - horiz_sq).sqrt());
                }
            }
        }
    }
    // A figure with no leg_L or leg_R bones has nothing to bend.
    let hip_drop = if hip_drop_cap.is_finite() { (hip_drop + crouch).min(hip_drop_cap) } else { 0.0 };

    // Each 2-bone leg (`thigh`, `shin`) + `foot` with exact Analytic 2-Bone IK. `droop` is how far the foot has
    // turned further on its ankle when it is highest.
    let leg_pose = |u: f64, pelvis_delta: &Transform, &(leg_bones, foot, phase_off, side): &LegGroup, droop: f64, toe: Option<(Vec3, Option<LinkId>)>| -> Vec<(LinkId, Transform)> {
        let &[thigh, shin, ..] = leg_bones else { return Vec::new() };
        let (h0_rest, h1_rest) = rest_segs[thigh.0];
        let (s0_rest, s1_rest) = rest_segs[shin.0];
        let l1 = (h1_rest - h0_rest).length();
        let l2 = (s1_rest - s0_rest).length();

        let hip_world = pelvis_delta.transform_point(h0_rest);
        let ankle_target = foot_target(s1_rest + stagger * side, u + phase_off);
        let knee_pole = hip_world + fwd * 0.6 - Vec3::Z * 0.1;
        let solve = |target| {
            let ik = solve_two_bone_ik(hip_world, l1, l2, target, knee_pole);
            let rot = align_bone_rot(rig.links[shin.0].rest_world.rot, (s1_rest - s0_rest).normalize_or_zero(), (ik.end - ik.mid).normalize_or_zero());
            (ik, hung(shin, ik.mid, rot))
        };
        let (mut ik, mut shin_tf) = solve(ankle_target);
        let mut toes = None;
        let foot_pose = foot.map(|fid| {
            let (in_stance, s) = leg_phase(u + phase_off);
            let env = if in_stance { 0.0 } else { (PI * s).sin().powi(2) };
            let foot_pitch = 0.16 * ahead * env * (2.0 * PI * s).sin();
            let mut f_rot = Quat::from_axis_angle(left, foot_pitch).mul(rig.links[fid.0].rest_world.rot);
            let hinge = ankle_range(rig, shin, fid);
            if let Some((ankle, _)) = hinge {
                f_rot = Quat::from_axis_angle(shin_tf.rot.rotate_vec3(ankle.axis_parent), droop * env).mul(f_rot);
            }
            let mut pose = hung(fid, ik.end, f_rot.normalize());
            if let (Some((toe, _)), Some((ankle, (lo, hi)))) = (toe, hinge) {
                // Raising the heel about the toe changes the shin's lean, so measure the bend again.
                let base = pose.rot;
                let pivot = base.rotate_vec3(toe);
                let mut heel_up = 0.0;
                for _ in 0..16 {
                    let bend = ankle.value_at(&shin_tf, &pose);
                    let excess = (bend.clamp(lo, hi) - bend) * shin_tf.rot.rotate_vec3(ankle.axis_parent).dot(left);
                    if excess <= f64::EPSILON || heel_up >= MAX_HEEL_UP {
                        break;
                    }
                    // Aim just inside the limit so rounding cannot leave the ankle bent past it.
                    heel_up = (heel_up + excess + 1e-9).min(MAX_HEEL_UP);
                    let turn = Quat::from_axis_angle(left, heel_up);
                    (ik, shin_tf) = solve(ankle_target + (pivot - turn.rotate_vec3(pivot)));
                    pose = hung(fid, ik.end, turn.mul(base).normalize());
                }
            }
            // Toes of their own stay as flat as the foot would have been, and bend at their joint.
            if let Some((_, Some(link))) = toe {
                let flat = f_rot.mul(rig.links[fid.0].rest_world.rot.conjugate()).mul(rig.links[link.0].rest_world.rot);
                let held = rig.links[fid.0].rest_world.inverse_rigid().transform_point(rest_segs[link.0].0);
                toes = Some((link, hung(link, pose.transform_point(held), flat.normalize())));
            }
            (fid, pose)
        });
        let thigh_rot = align_bone_rot(rig.links[thigh.0].rest_world.rot, (h1_rest - h0_rest).normalize_or_zero(), (ik.mid - hip_world).normalize_or_zero());
        let mut leg = vec![(thigh, hung(thigh, hip_world, thigh_rot)), (shin, shin_tf)];
        leg.extend(foot_pose.into_iter().chain(toes));
        leg
    };

    // A level foot can bend its ankle too far while the shin lies back in the swing: let it turn along, just enough.
    let foot_motion = leg_groups.each_ref().map(|leg| {
        let hinge = leg.1.and_then(|foot| ankle_range(rig, *leg.0.get(1)?, foot));
        let Some((ankle, (lo, hi))) = hinge else { return (0.0, None) };
        let mut most = 0.0f64;
        for &t in &clip.times {
            let u = (t / duration).clamp(0.0, 1.0);
            let (in_stance, s) = leg_phase(u + leg.2);
            let env = (PI * s).sin().powi(2);
            // Close to the ground there is no room to turn.
            if in_stance || env < 0.2 {
                continue;
            }
            let delta = pelvis_pose(u, hip_drop).compose(&pelvis_rest.inverse_rigid());
            if let [_, (_, shin_tf), (_, foot_tf)] = leg_pose(u, &delta, leg, 0.0, None)[..] {
                let bend = ankle.value_at(&shin_tf, &foot_tf);
                let need = (bend.clamp(lo, hi) - bend) / env;
                if need.abs() > most.abs() {
                    most = need;
                }
            }
        }
        // A foot that is hardly lifted can hardly turn: its toe is about a quarter of the leg away.
        let room = leg.0.iter().take(2).map(|l| (rest_segs[l.0].1 - rest_segs[l.0].0).length()).sum::<f64>() * 0.25;
        let most_room = MAX_FOOT_DROOP.min(cfg.step_height_m.max(0.0) / room.max(1e-6));
        (most.clamp(-most_room, most_room), Some(toe_offset(ankle.child)))
    });

    // Where `link` has carried a point that it holds at `rest`.
    let carried = |link: LinkId, rest: Vec3, posed: &mut [bool], poses: &mut [Transform]| -> Vec3 {
        follow_parent(link.0, rig, &parent_of, posed, poses);
        poses[link.0].compose(&rig.links[link.0].rest_world.inverse_rigid()).transform_point(rest)
    };

    for &t in &clip.times {
        let u = (t / duration).clamp(0.0, 1.0);
        let mut poses: Vec<Transform> = rig.links.iter().map(|l| l.rest_world).collect();
        // Links a step below sets; the rest follow their parent (step 6).
        let mut posed = vec![false; rig.links.len()];

        // 1. Pelvis
        let yaw_pelvis = pelvis_yaw(u);
        let pelvis_tf = pelvis_pose(u, hip_drop);
        poses[pelvis_id.0] = pelvis_tf;
        posed[pelvis_id.0] = true;
        let pelvis_delta_tf = pelvis_tf.compose(&pelvis_rest.inverse_rigid());

        // 2. Spine -> Chest -> Head follow pelvis with counter-yaw stabilization
        let q_counter_yaw = Quat::from_axis_angle(Vec3::Z, -0.7 * yaw_pelvis);
        for &sid in spine_ids.iter().chain(chest_ids.iter()).chain(head_ids.iter()).filter(|&&s| s != pelvis_id) {
            let rest = rig.links[sid.0].rest_world;
            let base = pelvis_delta_tf.compose(&rest);
            let carrier = parent_of[sid.0].unwrap_or(pelvis_id);
            let joint_w = carried(carrier, rest_segs[sid.0].0, &mut posed, &mut poses);
            poses[sid.0] = Transform { scale: base.scale, ..hung(sid, joint_w, q_counter_yaw.mul(base.rot).normalize()) };
            posed[sid.0] = true;
        }

        // 3. Legs
        for (leg, (droop, toe)) in leg_groups.iter().zip(foot_motion) {
            for (link, pose) in leg_pose(u, &pelvis_delta_tf, leg, droop, toe) {
                poses[link.0] = pose;
                posed[link.0] = true;
            }
        }

        // 4. Counter-swinging arms (opposite phase to ipsilateral legs)
        let chest_ref = chest_ids.first().copied().unwrap_or(pelvis_id);
        for (arm_bones, sign) in [(&arm_l, 1.0f64), (&arm_r, -1.0f64)] {
            let swing_ang = sign * ahead * cfg.arm_swing_rad * (2.0 * PI * u).sin();
            if let Some(&uarm) = arm_bones.first() {
                // The shoulder rides on the arm's own parent, so it stays where that bone holds it.
                let carrier = parent_of[uarm.0].unwrap_or(chest_ref);
                let (a0_rest, a1_rest) = rest_segs[uarm.0];
                let shoulder_w = carried(carrier, a0_rest, &mut posed, &mut poses);
                let q_swing = Quat::from_axis_angle(left, swing_ang);
                let u_rot = q_swing.mul(rig.links[uarm.0].rest_world.rot).normalize();
                poses[uarm.0] = hung(uarm, shoulder_w, u_rot);
                posed[uarm.0] = true;

                if let Some(&farm) = arm_bones.get(1) {
                    let elbow_w = shoulder_w
                        + q_swing.rotate_vec3(a1_rest - a0_rest);
                    // Slight natural elbow bend forward (-Y rotation bends downward arm toward +X),
                    // using C^inf smooth-ReLU so elbow angular velocity has zero seam discontinuity.
                    let smooth_pos = 0.5 * (swing_ang + (swing_ang * swing_ang + 0.04).sqrt());
                    let elbow_bend = -0.25 - 0.15 * smooth_pos;
                    let f_rot = Quat::from_axis_angle(left, swing_ang + elbow_bend)
                        .mul(rig.links[farm.0].rest_world.rot)
                        .normalize();
                    poses[farm.0] = hung(farm, elbow_w, f_rot);
                    posed[farm.0] = true;
                }
            }
        }

        // 5. Base placement of tail bones before Rain World secondary spring pass
        for &tid in &tail_ids {
            let rest = rig.links[tid.0].rest_world;
            poses[tid.0] = pelvis_delta_tf.compose(&rest);
            posed[tid.0] = true;
        }

        // 6. Links no step drives (hands, toes, a foot not tagged foot_L/foot_R) keep their rest offset from their parent
        follow_parents(rig, &parent_of, &mut posed, &mut poses);

        // Push frame with hemisphere alignment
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

    clip.link_tracks = tracks;

    // The right foot lands first at every stance fraction, so this is time order.
    // Only a leg with a thigh and a shin steps (step 3), so only it gets an event.
    let [left_lands, right_lands] = touchdown_phases(beta);
    for (name, lands, leg) in [("footstep_R", right_lands, &leg_r), ("footstep_L", left_lands, &leg_l)] {
        if leg.len() >= 2 {
            clip.events.push(AnimEvent { time: duration * lands, name: name.into(), value: Some("walk".into()) });
        }
    }

    // 7. Rain World strict one-way cosmetic secondary chain pass on `tail` bones
    if !tail_ids.is_empty() && cfg.secondary_halflife > 1e-4 {
        apply_secondary_chain(rig, &mut clip, &tail_ids, cfg.secondary_halflife);
    }

    clip
}

/// Pose each link not yet posed so it keeps its rest offset from its parent; a parent is posed first.
/// A link with no parent stays at rest.
fn follow_parents(rig: &RigGraph, parent_of: &[Option<LinkId>], posed: &mut [bool], poses: &mut [Transform]) {
    for i in 0..poses.len() {
        follow_parent(i, rig, parent_of, posed, poses);
    }
}

/// `follow_parents` for link `i` and the unposed links above it.
fn follow_parent(i: usize, rig: &RigGraph, parent_of: &[Option<LinkId>], posed: &mut [bool], poses: &mut [Transform]) {
    if posed[i] {
        return;
    }
    posed[i] = true;
    if let Some(p) = parent_of[i] {
        follow_parent(p.0, rig, parent_of, posed, poses);
        let rest_local = rig.links[p.0].rest_world.inverse_rigid().compose(&rig.links[i].rest_world);
        poses[i] = poses[p.0].compose(&rest_local);
    }
}

/// Rain World strict one-way secondary spring lag down a chain of cosmetic bones (e.g. tail/ears/cape).
/// Uses Holden's exact SO(3) critically damped spring with a warm-up cycle on looped clips so seams stay C^1.
pub fn apply_secondary_chain(
    rig: &RigGraph,
    clip: &mut Clip,
    chain_bones: &[LinkId],
    halflife: f64,
) {
    let n = clip.num_frames();
    if n < 2 || chain_bones.is_empty() || halflife <= 1e-5 {
        return;
    }

    for (ci, &bid) in chain_bones.iter().enumerate() {
        // The parent, and the place on the bone where the joint between them holds it
        let (parent_id, held) = rig
            .joints
            .iter()
            .find(|j| j.child == bid && !j.is_loop_closure)
            .map_or((rig.root, Vec3::ZERO), |j| (j.parent, j.anchor_child));
        let p_rest = rig.links[parent_id.0].rest_world;
        let b_rest = rig.links[bid.0].rest_world;
        let joint_local = p_rest.inverse_rigid().transform_point(b_rest.transform_point(held));
        let place = |parent: &Transform, rot: Quat| parent.transform_point(joint_local) - rot.rotate_vec3(held);
        let rel_rot_local = p_rest.rot.conjugate().mul(b_rest.rot).normalize();

        // Gather parent poses across all frames
        let parent_poses: Vec<Transform> = (0..n)
            .map(|fi| {
                clip.link_tracks
                    .iter()
                    .find(|tr| tr.link_id == parent_id)
                    .map(|tr| Transform {
                        pos: tr.positions[fi],
                        rot: tr.rotations[fi],
                        scale: tr.scales[fi],
                    })
                    .unwrap_or(p_rest)
            })
            .collect();

        // Slight progressively softer lag further down the tail
        let hl = halflife * (1.0 + 0.35 * (ci as f64));
        let target_rots: Vec<Quat> = parent_poses
            .iter()
            .map(|ptf| ptf.rot.mul(rel_rot_local).normalize())
            .collect();

        let mut q = target_rots[0];
        let mut w = Vec3::ZERO;
        if clip.looped {
            for fi in 1..n {
                let dt = (clip.times[fi] - clip.times[fi - 1]).max(1e-6);
                let (qn, wn) = spring_follow_quat(q, w, target_rots[fi], hl, dt);
                q = qn;
                w = wn;
            }
        }

        let mut solved_pos = Vec::with_capacity(n);
        let mut solved_rot = Vec::with_capacity(n);
        solved_pos.push(place(&parent_poses[0], q));
        solved_rot.push(q);
        for fi in 1..n {
            let dt = (clip.times[fi] - clip.times[fi - 1]).max(1e-6);
            let (qn, wn) = spring_follow_quat(q, w, target_rots[fi], hl, dt);
            q = qn;
            w = wn;
            solved_pos.push(place(&parent_poses[fi], q));
            solved_rot.push(q.align_hemisphere(solved_rot[fi - 1]));
        }
        if clip.looped && n >= 2 {
            solved_pos[n - 1] = solved_pos[0];
            solved_rot[n - 1] = solved_rot[0].align_hemisphere(solved_rot[n - 2]);
        }

        if let Some(tr) = clip.link_tracks.iter_mut().find(|tr| tr.link_id == bid) {
            tr.positions = solved_pos;
            tr.rotations = solved_rot;
        }
    }
}
