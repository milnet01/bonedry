//! 2D Action-Game Traversal & Quadruped Locomotion Suite:
//! `jump_arc`, `dodge_roll`, `crouch_walk`, `strafe_pack`, and `quadruped_gait`.

use crate::polish::plant_feet_2d;
use crate::traversal::smooth_ride;
use crate::d2::locomotion::{generate_step_cycle_2d, generate_walk_cycle_2d, Gait2D, WalkCycle2DConfig};
use crate::d2::procedural::push_frame_poses_2d;
use bonedry_core::{
    AnimEvent, Clip2D, HitboxKind, HitboxWindow2D, LinkId, LinkTrack2D, Rig2D, Transform2D, Vec2,
};
use std::collections::HashMap;
use std::f64::consts::PI;

#[inline]
fn smoothstep5(t: f64) -> f64 {
    let x = t.clamp(0.0, 1.0);
    x * x * x * (x * (x * 6.0 - 15.0) + 10.0)
}

fn eval_tree_world_2d(rig: &Rig2D, deltas: &HashMap<LinkId, (Vec2, f64)>) -> Vec<Transform2D> {
    let n = rig.links.len();
    let mut parent_of: Vec<Option<LinkId>> = vec![None; n];
    for j in &rig.joints {
        if !j.is_loop_closure {
            parent_of[j.child.0] = Some(j.parent);
        }
    }
    let mut world = vec![Transform2D::IDENTITY; n];
    let mut done = vec![false; n];
    fn solve(
        id: LinkId,
        rig: &Rig2D,
        parent_of: &[Option<LinkId>],
        deltas: &HashMap<LinkId, (Vec2, f64)>,
        world: &mut [Transform2D],
        done: &mut [bool],
    ) {
        if done[id.0] {
            return;
        }
        let (dp, da) = deltas.get(&id).copied().unwrap_or((Vec2::ZERO, 0.0));
        let rest = rig.links[id.0].rest_world;
        let tf = if let Some(pid) = parent_of[id.0] {
            solve(pid, rig, parent_of, deltas, world, done);
            let p_rest = rig.links[pid.0].rest_world;
            let rel_rest = p_rest.local_of(&rest);
            let rel = Transform2D::from_pos_angle(rel_rest.pos + dp, rel_rest.rot.angle() + da);
            world[pid.0].compose(&rel)
        } else {
            Transform2D::from_pos_angle(rest.pos + dp, rest.rot.angle() + da)
        };
        world[id.0] = tf;
        done[id.0] = true;
    }
    for i in 0..n {
        solve(LinkId(i), rig, &parent_of, deltas, &mut world, &mut done);
    }
    world
}

fn ground_clamp_2d(rig: &Rig2D, poses: &mut [Transform2D]) {
    let gy = rig.ground_y.unwrap_or(0.0);
    let mut lift = 0.0_f64;
    for l in &rig.links {
        if l.name.contains("foot") || l.name.contains("shin") || l.tags.iter().any(|t| t.contains("foot")) {
            // A leg with no foot bone stands on the far end of its shin.
            let holds_more = rig.joints.iter().any(|j| j.parent == l.id && !j.is_loop_closure);
            let sole = Vec2::new(if l.name.contains("shin") && !holds_more { l.bone_length.unwrap_or(0.0) } else { 0.0 }, 0.0);
            let min_y = poses[l.id.0].transform_point(sole).y;
            let floor_ref = l.rest_world.transform_point(sole).y.min(gy + 0.04);
            if min_y < floor_ref {
                lift = lift.max(floor_ref - min_y);
            }
        }
    }
    if lift > 0.0 {
        for p in poses.iter_mut() {
            p.pos.y += lift;
        }
    }
}

fn init_tracks_2d(rig: &Rig2D, n: usize) -> Vec<LinkTrack2D> {
    rig.links
        .iter()
        .map(|l| LinkTrack2D {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(n),
            angles: Vec::with_capacity(n),
            scales: Vec::with_capacity(n),
            shears: Vec::with_capacity(n),
        })
        .collect()
}

/// 4-phase 2D Jump Arc: crouch anticipation → takeoff → parabolic apex tuck → landing absorption.
#[must_use]
pub fn generate_jump_arc_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    height: f64,
    forward_dist: f64,
) -> Clip2D {
    let dur = duration.max(0.55);
    let h = height.clamp(0.15, 2.5);
    let mut clip = Clip2D::new(name, dur, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_tracks_2d(rig, n);

    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);
    let torso = rig.link_id("torso");
    let thigh_l = rig.link_id("thigh_L");
    let shin_l = rig.link_id("shin_L");
    let thigh_r = rig.link_id("thigh_R");
    let shin_r = rig.link_id("shin_R");
    let arm_l = rig.link_id("upper_arm_L");
    let arm_r = rig.link_id("upper_arm_R");

    let t_takeoff = 0.22;
    let t_land = 0.76;

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let (dy, dx, crouch, tuck, arm_raise) = if u < t_takeoff {
            let k = smoothstep5(u / t_takeoff);
            let dip = (PI * k).sin();
            (-0.12 * dip, 0.04 * k * forward_dist, dip, 0.0, -0.45 * dip)
        } else if u < t_land {
            let s = (u - t_takeoff) / (t_land - t_takeoff);
            let parab = 4.0 * s * (1.0 - s);
            (h * parab, forward_dist * (0.04 + 0.90 * s), 0.0, parab, 1.1 * parab + 0.25)
        } else {
            let s = (u - t_land) / (1.0 - t_land);
            let absorb = (PI * s).sin();
            (-0.14 * absorb, forward_dist * (0.94 + 0.06 * smoothstep5(s)), absorb, 0.0, 0.2 * (1.0 - s))
        };

        let mut d: HashMap<LinkId, (Vec2, f64)> = HashMap::new();
        d.insert(pelvis, (Vec2::new(dx, dy), -0.14 * crouch + 0.08 * tuck));
        if let Some(t) = torso {
            d.insert(t, (Vec2::ZERO, -0.16 * crouch));
        }
        let bend = 0.85 * crouch + 0.95 * tuck;
        if let Some(tl) = thigh_l {
            d.insert(tl, (Vec2::ZERO, 0.58 * bend));
        }
        if let Some(sl) = shin_l {
            d.insert(sl, (Vec2::ZERO, -0.95 * bend));
        }
        if let Some(tr) = thigh_r {
            d.insert(tr, (Vec2::ZERO, 0.45 * bend + 0.16 * tuck));
        }
        if let Some(sr) = shin_r {
            d.insert(sr, (Vec2::ZERO, -0.82 * bend - 0.18 * tuck));
        }
        if let Some(al) = arm_l {
            d.insert(al, (Vec2::ZERO, arm_raise));
        }
        if let Some(ar) = arm_r {
            d.insert(ar, (Vec2::ZERO, arm_raise));
        }

        let mut poses = eval_tree_world_2d(rig, &d);
        if u < t_takeoff || u >= t_land {
            ground_clamp_2d(rig, &mut poses);
        }
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    plant_feet_2d(rig, &mut clip, t_takeoff, t_land, forward_dist);
    clip.events.push(AnimEvent {
        time: dur * t_takeoff,
        name: "sfx_jump".into(),
        value: None,
    });
    clip.events.push(AnimEvent {
        time: dur * t_land,
        name: "sfx_land".into(),
        value: None,
    });
    clip
}

/// 2D Combat Dodge Roll with 360° tuck roll and automatic i-frame window.
#[must_use]
pub fn generate_dodge_roll_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    dir_x: f64,
    distance: f64,
) -> Clip2D {
    let dur = duration.max(0.45);
    let sgn = if dir_x >= 0.0 { 1.0 } else { -1.0 };
    let dist = distance.clamp(0.4, 3.5);
    let mut clip = Clip2D::new(name, dur, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_tracks_2d(rig, n);

    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);
    let torso = rig.link_id("torso");
    let thigh_l = rig.link_id("thigh_L");
    let shin_l = rig.link_id("shin_L");
    let thigh_r = rig.link_id("thigh_R");
    let shin_r = rig.link_id("shin_R");

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let travel = sgn * smoothstep5(u) * dist;
        // Eased at both ends, or the straight knees snap.
        let tuck = smoothstep5((PI * u).sin());
        let roll = -sgn * 2.0 * PI * smoothstep5((u - 0.05) / 0.90);
        // The figure faces right, so it curls up the same way whichever way it rolls.
        let mut d: HashMap<LinkId, (Vec2, f64)> = HashMap::new();
        d.insert(pelvis, (Vec2::new(travel, -0.32 * tuck), roll));
        if let Some(t) = torso {
            d.insert(t, (Vec2::ZERO, -0.55 * tuck));
        }
        for tid in [thigh_l, thigh_r].into_iter().flatten() {
            d.insert(tid, (Vec2::ZERO, 1.1 * tuck));
        }
        for sid in [shin_l, shin_r].into_iter().flatten() {
            d.insert(sid, (Vec2::ZERO, -1.5 * tuck));
        }
        let mut poses = eval_tree_world_2d(rig, &d);
        ground_clamp_2d(rig, &mut poses);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    let hips: Vec<f64> = clip.link_tracks[pelvis.0].positions.iter().map(|p| p.y).collect();
    let ride = smooth_ride(&hips, fps);
    for tr in &mut clip.link_tracks {
        tr.positions.iter_mut().zip(&ride).for_each(|(p, dy)| p.y += dy);
    }
    plant_feet_2d(rig, &mut clip, 0.24, 0.76, sgn * dist);
    clip.events.push(AnimEvent {
        time: dur * 0.12,
        name: "sfx_roll".into(),
        value: None,
    });
    clip.hitboxes.push(HitboxWindow2D {
        name: "dodge_iframes".into(),
        bone: pelvis,
        start_time: dur * 0.12,
        end_time: dur * 0.78,
        local_offset: Vec2::ZERO,
        radius: 0.32,
        damage: 0.0,
        kind: HitboxKind::IFrame,
    });
    clip
}

/// 2D Stealth Crouch-Walk Cycle.
#[must_use]
pub fn generate_crouch_walk_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    speed: f64,
    stride: f64,
) -> Clip2D {
    generate_step_cycle_2d(
        rig,
        name.into(),
        duration.max(0.8),
        fps,
        true,
        &WalkCycle2DConfig {
            speed_mps: speed.clamp(0.4, 1.4),
            stride_m: stride.clamp(0.35, 0.75),
            step_height_m: 0.07,
            bounce_m: 0.015,
            forward_lean_rad: 0.26,
            arm_swing_rad: 0.28,
            ..WalkCycle2DConfig::default()
        },
        &Gait2D { crouch_m: 0.15, ..Gait2D::default() },
    )
    .0
}

/// 2D Locomotion Strafe / Side-Scroller Pack (`walk_fwd`, `walk_back`, `crouch_walk`).
#[must_use]
pub fn generate_strafe_pack_2d(
    rig: &Rig2D,
    base_name: impl Into<String>,
    duration: f64,
    fps: f64,
    speed: f64,
    stride: f64,
) -> Clip2D {
    let base = base_name.into();
    let mut fwd = generate_walk_cycle_2d(
        rig,
        format!("{base}_fwd"),
        duration.max(0.8),
        fps,
        true,
        &WalkCycle2DConfig {
            speed_mps: speed.clamp(0.8, 2.4),
            stride_m: stride.clamp(0.5, 1.0),
            ..WalkCycle2DConfig::default()
        },
    );
    // Reverse frame order cleanly for backpedal walk
    let mut back = fwd.clone();
    back.name = format!("{base}_back");
    back.declared_speed_mps = back.declared_speed_mps.map(|v| -v);
    for tr in &mut back.link_tracks {
        tr.positions.reverse();
        tr.angles.reverse();
        tr.scales.reverse();
        tr.shears.reverse();
    }
    let crouch = generate_crouch_walk_2d(
        rig,
        format!("{base}_crouch"),
        duration.max(0.9),
        fps,
        speed * 0.65,
        stride * 0.7,
    );
    fwd.packed_clips.push(back);
    fwd.packed_clips.push(crouch);
    fwd
}

/// 2D Quadruped `trot` or `gallop` gait for `quadruped_2d`: every paw is planted while it is down.
#[must_use]
pub fn generate_quadruped_gait_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    gait: &str,
    speed: f64,
) -> Clip2D {
    let is_gallop = gait.eq_ignore_ascii_case("gallop") || gait.eq_ignore_ascii_case("run");
    let hip = rig.links_with_tag("leg_L").first().copied().or_else(|| rig.link_id("thigh_BL")).unwrap_or(rig.root);
    let leg = (rig.links[hip.0].rest_world.pos.y - rig.ground_y.unwrap_or(0.0)).max(0.05);
    let base = WalkCycle2DConfig { forward_lean_rad: 0.02, softness: 0.04 * leg, ..WalkCycle2DConfig::default() };
    let (min_dur, cfg, gait) = if is_gallop {
        let cfg = WalkCycle2DConfig {
            speed_mps: speed.max(3.8),
            stride_m: 1.7 * leg,
            step_height_m: 0.24 * leg,
            bounce_m: 0.03 * leg,
            stance_fraction: 0.25,
            ..base
        };
        // Hind legs, then front legs, each pair a little apart.
        (0.45, cfg, Gait2D { rock_rad: 0.08, leg_phases: Some([0.0, 0.18, 0.52, 0.70]), ..Gait2D::default() })
    } else {
        let cfg = WalkCycle2DConfig {
            speed_mps: speed.max(1.8),
            stride_m: 0.9 * leg,
            step_height_m: 0.18 * leg,
            bounce_m: 0.04 * leg,
            ..base
        };
        (0.65, cfg, Gait2D::default())
    };
    generate_step_cycle_2d(rig, name.into(), duration.max(min_dur), fps, true, &cfg, &gait).0
}
