//! 2D Gamedev Action, Combat, Pose-Mirroring, Upper-Body Layering & Root-Motion Generators.

use crate::d2::locomotion::{generate_step_cycle_2d, Gait2D, WalkCycle2DConfig};
use crate::d2::procedural::{init_link_tracks_2d, push_frame_poses_2d, Keyframe2DSpec};
use crate::polish::hangers;
use crate::pose::pose_figure_2d;
use crate::gamedev::{grips_right, layer_events, other_side, RUN_STANCE};
use bonedry_core::d2::angle_diff;
use bonedry_core::{
    AnimEvent, Clip2D, HitboxKind, HitboxWindow2D, Joint2D, LinkId, Rig2D, RootMotionMode, Rot2,
    SmearArc2D, Transform2D, Vec2,
};
use std::collections::{HashMap, HashSet, VecDeque};
use std::f64::consts::PI;

fn smoothstep5(s: f64) -> f64 {
    let x = s.clamp(0.0, 1.0);
    x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)
}

/// Generate a seamless looping 2D breathing idle animation.
#[must_use]
pub fn generate_idle_breathe_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    amplitude: f64,
) -> Clip2D {
    let mut clip = Clip2D::new(name, duration.max(0.5), fps, true);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);
    let amp = amplitude.clamp(0.1, 3.0);

    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);
    let torso = rig.link_id("torso");
    let head = rig.link_id("head");
    let arm_l = rig.link_id("upper_arm_L");
    let arm_r = rig.link_id("upper_arm_R");

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let th = 2.0 * PI * u;
        let breath = th.sin();
        let mut d: HashMap<LinkId, (Vec2, f64)> = HashMap::new();
        d.insert(pelvis, (Vec2::new(0.0, 0.012 * amp * breath), 0.015 * amp * breath));
        if let Some(t) = torso {
            d.insert(t, (Vec2::ZERO, 0.032 * amp * breath));
        }
        if let Some(h) = head {
            d.insert(h, (Vec2::ZERO, -0.045 * amp * breath));
        }
        if let Some(al) = arm_l {
            d.insert(al, (Vec2::ZERO, -0.06 * amp * breath));
        }
        if let Some(ar) = arm_r {
            d.insert(ar, (Vec2::ZERO, 0.07 * amp * breath));
        }
        let poses = pose_figure_2d(rig, &d);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    clip
}

/// Generate a high-energy 2D run cycle with forward torso lean and a `footstep_L` / `footstep_R`
/// event (value `run`) as each foot lands.
#[must_use]
pub fn generate_run_cycle_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    speed: f64,
    stride: f64,
) -> Clip2D {
    let (mut clip, landings) = generate_step_cycle_2d(
        rig,
        name.into(),
        duration.max(0.45),
        fps,
        true,
        &WalkCycle2DConfig {
            speed_mps: speed.max(2.0),
            stride_m: stride.max(0.85),
            step_height_m: 0.16,
            bounce_m: 0.06,
            arm_swing_rad: 0.85,
            forward_lean_rad: 0.22,
            stance_fraction: RUN_STANCE,
            ..WalkCycle2DConfig::default()
        },
        &Gait2D::default(),
    );
    for (name, time) in landings {
        clip.events.push(AnimEvent { time, name: name.into(), value: Some("run".into()) });
    }
    clip
}

/// Generate a 4-beat 2D melee swing attack (anticipation -> active strike -> hitstop -> recovery)
/// with automatic gameplay events, active hitbox window, and swoop smear ribbon.
#[must_use]
pub fn generate_swing_attack_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    arm: &str,
    damage: f64,
    reach_radius: f64,
) -> Clip2D {
    let dur = duration.max(0.35);
    let mut clip = Clip2D::new(name, dur, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);

    let is_left = arm.eq_ignore_ascii_case("left") || arm.eq_ignore_ascii_case("l");
    let strike_uarm = rig.link_id(if is_left { "upper_arm_L" } else { "upper_arm_R" });
    let strike_farm = rig.link_id(if is_left { "forearm_L" } else { "forearm_R" });
    let off_uarm = rig.link_id(if is_left { "upper_arm_R" } else { "upper_arm_L" });
    let torso = rig.link_id("torso");
    let head = rig.link_id("head");
    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);

    let t_wind = 0.28;
    let t_strike = 0.46;
    let t_hitstop = 0.56;

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        // The arm hangs at rest; `raise` and `elbow` turn it up from there and bend it.
        let (swing, lunge, raise, elbow) = if u < t_wind {
            let k = smoothstep5(u / t_wind);
            (-k, -0.35 * k, 2.0 * k, 0.85 * k)
        } else if u < t_strike {
            let k = smoothstep5((u - t_wind) / (t_strike - t_wind));
            (-1.0 + 2.15 * k, -0.35 + 1.35 * k, 2.0 - 1.78 * k, 0.85 * (1.0 - k))
        } else if u < t_hitstop {
            let k = smoothstep5((u - t_strike) / (t_hitstop - t_strike));
            (1.15 + 0.04 * k, 1.0 - 0.05 * k, 0.22 - 0.06 * k, 0.0)
        } else {
            let k = smoothstep5((u - t_hitstop) / (1.0 - t_hitstop));
            (1.19 * (1.0 - k), 0.95 * (1.0 - k), 0.16 * (1.0 - k), 0.0)
        };

        let mut d: HashMap<LinkId, (Vec2, f64)> = HashMap::new();
        let lunge_mag = (lunge * lunge + 0.02).sqrt() - (0.02_f64).sqrt();
        d.insert(pelvis, (Vec2::new(0.08 * lunge, -0.03 * lunge_mag), -0.06 * lunge));
        if let Some(t) = torso {
            d.insert(t, (Vec2::ZERO, -0.24 * lunge + 0.12 * swing.min(0.0)));
        }
        if let Some(h) = head {
            d.insert(h, (Vec2::ZERO, 0.16 * lunge));
        }
        if let Some(ua) = strike_uarm {
            d.insert(ua, (Vec2::ZERO, raise));
        }
        if let Some(fa) = strike_farm {
            d.insert(fa, (Vec2::ZERO, elbow));
        }
        if let Some(oa) = off_uarm {
            d.insert(oa, (Vec2::ZERO, -0.55 * swing));
        }
        let poses = pose_figure_2d(rig, &d);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    crate::polish::apply_foot_lock_2d(rig, &mut clip, 0.12);
    clip.events.push(AnimEvent {
        time: dur * t_wind,
        name: "sfx_swing".into(),
        value: Some(arm.to_string()),
    });
    clip.events.push(AnimEvent {
        time: dur * t_strike,
        name: "vfx_slash".into(),
        value: Some("impact".into()),
    });
    clip.events.push(AnimEvent {
        time: dur * 0.72,
        name: "cancel_window".into(),
        value: None,
    });
    if let Some(fa) = strike_farm {
        let (hb_off, hb_rad, sm_base, sm_tip) = if let Some(prop) =
            rig.equipped_props.iter().find(|p| p.parent == fa)
        {
            let p_tf = Transform2D::from_pos_angle(prop.local_offset, prop.local_angle);
            let b = p_tf.transform_point(prop.base_local);
            let tip = p_tf.transform_point(prop.tip_local);
            let mid = (b + tip) * 0.5;
            let rad = ((tip - b).length() * 0.30).max(reach_radius).max(0.14);
            (mid, rad, b, tip)
        } else {
            let elbow = rig.held_at(fa);
            let tip = rig.far_end(fa).unwrap_or(Vec2::new(0.24, 0.0)) - elbow;
            (elbow + tip * 1.45, reach_radius.max(0.10), elbow + tip * 0.45, elbow + tip * 2.15)
        };
        clip.hitboxes.push(HitboxWindow2D {
            name: "weapon_slash".into(),
            bone: fa,
            start_time: dur * t_wind,
            end_time: dur * t_hitstop,
            local_offset: hb_off,
            radius: hb_rad,
            damage: damage.max(1.0),
            kind: HitboxKind::Hitbox,
        });
        clip.smear_arcs.push(SmearArc2D {
            name: "slash_smear".into(),
            bone: fa,
            start_time: dur * t_wind,
            end_time: dur * t_strike,
            base_local: sm_base,
            tip_local: sm_tip,
            color: [1.0, 0.76, 0.24, 0.58],
        });
    }
    clip
}

/// Generate a 2D directional hit-reaction stagger with damped recovery and i-frame window.
#[must_use]
pub fn generate_hit_react_2d(
    rig: &Rig2D,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    dir_x: f64,
    strength: f64,
) -> Clip2D {
    let dur = duration.max(0.30);
    let mut clip = Clip2D::new(name, dur, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks_2d(rig, n);
    let sgn = if dir_x >= 0.0 { 1.0 } else { -1.0 };
    let str_c = strength.clamp(0.1, 2.5);

    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);
    let torso = rig.link_id("torso");
    let head = rig.link_id("head");
    let arm_l = rig.link_id("upper_arm_L");
    let arm_r = rig.link_id("upper_arm_R");

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let env = if u < 0.22 {
            smoothstep5(u / 0.22)
        } else {
            let r = (u - 0.22) / 0.78;
            (1.0 - smoothstep5(r)) * (1.0 + 0.12 * (r * 2.0 * PI).sin())
        };
        let mag = env * str_c;
        let mut d: HashMap<LinkId, (Vec2, f64)> = HashMap::new();
        d.insert(pelvis, (Vec2::new(sgn * 0.14 * mag, -0.04 * mag), -sgn * 0.14 * mag));
        if let Some(t) = torso {
            d.insert(t, (Vec2::ZERO, -sgn * 0.32 * mag));
        }
        if let Some(h) = head {
            d.insert(h, (Vec2::ZERO, -sgn * 0.42 * mag));
        }
        if let Some(al) = arm_l {
            d.insert(al, (Vec2::ZERO, sgn * 0.65 * mag));
        }
        if let Some(ar) = arm_r {
            d.insert(ar, (Vec2::ZERO, sgn * 0.50 * mag));
        }
        let poses = pose_figure_2d(rig, &d);
        push_frame_poses_2d(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    crate::polish::apply_foot_lock_2d(rig, &mut clip, 0.12);
    clip.events.push(AnimEvent {
        time: 0.0,
        name: "sfx_hit".into(),
        value: None,
    });
    clip.hitboxes.push(HitboxWindow2D {
        name: "hit_iframes".into(),
        bone: pelvis,
        start_time: 0.0,
        end_time: dur * 0.55,
        local_offset: Vec2::ZERO,
        radius: 0.25,
        damage: 0.0,
        kind: HitboxKind::IFrame,
    });
    clip
}

/// Mirror a 2D clip across the Y axis (`+X` <-> `-X`) and swap `*_L` <-> `*_R` tracks and event names.
#[must_use]
pub fn mirror_clip_2d(rig: &Rig2D, clip: &Clip2D, name: impl Into<String>) -> Clip2D {
    let mut out = clip.clone();
    out.name = name.into();
    out.packed_clips = clip.packed_clips.iter().map(|c| mirror_clip_2d(rig, c, c.name.as_str())).collect();
    let src_by_id: HashMap<LinkId, usize> = clip
        .link_tracks
        .iter()
        .enumerate()
        .map(|(i, t)| (t.link_id, i))
        .collect();

    for tr in &mut out.link_tracks {
        let src_id = rig.link_id(&other_side(&tr.link_name)).unwrap_or(tr.link_id);
        if let Some(&si) = src_by_id.get(&src_id) {
            let src = &clip.link_tracks[si];
            tr.positions = src.positions.iter().map(|&p| Vec2::new(-p.x, p.y)).collect();
            tr.angles = src.angles.iter().map(|&a| PI - a).collect();
            // Turned over, so that art facing one way faces the other and stays upright.
            tr.scales = src.scales.iter().map(|&s| Vec2::new(s.x, -s.y)).collect();
            tr.shears = src.shears.iter().map(|&s| -s).collect();
        }
    }
    // Events named for a side trade sides too, as in the 3D mirror.
    for ev in &mut out.events {
        ev.name = other_side(&ev.name);
    }
    out.declared_speed_mps = clip.declared_speed_mps.map(|v| -v);
    for sim in out.cloth_sim.iter_mut().chain(out.figures.iter_mut().filter_map(|f| f.cloth_sim.as_mut())) {
        (sim.wind.x, sim.gravity.x) = (-sim.wind.x, -sim.gravity.x);
    }
    let twin = |l: LinkId| rig.links.get(l.0).and_then(|link| rig.link_id(&other_side(&link.name))).unwrap_or(l);
    // A place on a bone stays where it is on the bone, as the bone itself is turned over.
    for hit in &mut out.hitboxes {
        hit.name = other_side(&hit.name);
        hit.bone = twin(hit.bone);
    }
    for arc in &mut out.smear_arcs {
        arc.name = other_side(&arc.name);
        arc.bone = twin(arc.bone);
    }
    for swap in &mut out.slot_swaps {
        swap.slot = other_side(&swap.slot);
        swap.attachment = other_side(&swap.attachment);
    }
    for ev in &mut out.draw_order_events {
        ev.order.iter_mut().for_each(|l| *l = twin(*l));
    }
    // The joint on the other side that holds the other bone of the pair.
    let twin_joint = |j: &Joint2D| {
        let pair = (twin(j.parent), twin(j.child));
        if pair == (j.parent, j.child) { j.id } else { rig.joints.iter().find(|k| (k.parent, k.child) == pair).map_or(j.id, |k| k.id) }
    };
    for tr in &mut out.joint_tracks {
        let src_id = rig.joints.get(tr.joint_id.0).map(twin_joint);
        if let Some(src) = clip.joint_tracks.iter().find(|t| Some(t.joint_id) == src_id) {
            tr.values = src.values.clone();
        }
    }
    out.motors.iter_mut().for_each(|id| *id = twin_joint(&rig.joints[id.0]));
    for (name, _) in &mut out.peak_joint_torques {
        if let Some(joint) = rig.joints.iter().find(|j| j.name == *name) {
            *name = rig.joints[twin_joint(joint).0].name.clone();
        }
    }
    // Garments hang from the new poses; the engine simulates them again.
    out.cloth_tracks.clear();
    out
}

/// Keyframes laid on a clip, as [`mirror_clip_2d`] moves what they set.
#[must_use]
pub fn mirror_keyframes_2d(rig: &Rig2D, keys: &[Keyframe2DSpec]) -> Vec<Keyframe2DSpec> {
    let mirrored = |k: &Keyframe2DSpec| Keyframe2DSpec {
        link: rig.link_id(&other_side(&rig.links[k.link.0].name)).unwrap_or(k.link),
        pos: k.pos.map(|p| Vec2::new(-p.x, p.y)),
        angle: k.angle.map(|a| PI - a),
        scale: k.scale.map(|s| Vec2::new(s.x, -s.y)),
        shear: k.shear.map(|s| -s),
        ..k.clone()
    };
    keys.iter().map(mirrored).collect()
}

/// `rig` with its sockets, and what it holds in them, on the other side: a clip from [`mirror_clip_2d`] moves them as
/// the clip itself moves those of `rig`. The clip turns the bones over, so each place on a bone stays.
#[must_use]
pub fn mirror_gear_2d(rig: &Rig2D) -> Rig2D {
    let mut out = rig.clone();
    let twin = |l: LinkId| rig.link_id(&other_side(&rig.links[l.0].name)).unwrap_or(l);
    out.sockets.iter_mut().map(|s| &mut s.parent).chain(out.equipped_props.iter_mut().map(|p| &mut p.parent)).for_each(|l| *l = twin(*l));
    out
}

/// Layer a 2D `overlay` clip (e.g. attack/aim) onto a `base` clip (e.g. run) on `mask_links`.
#[must_use]
pub fn apply_additive_layer_2d(
    rig: &Rig2D,
    base: &Clip2D,
    overlay: &Clip2D,
    mask_links: &[LinkId],
    weight: f64,
    name: impl Into<String>,
) -> Clip2D {
    let w = weight.clamp(0.0, 1.0);
    let mask: HashSet<LinkId> = mask_links.iter().copied().collect();
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_of: HashMap<LinkId, LinkId> = HashMap::new();
    let mut children_of: HashMap<LinkId, Vec<LinkId>> = HashMap::new();
    for jid in tree_joints {
        let j = &rig.joints[jid.0];
        parent_of.insert(j.child, j.parent);
        children_of.entry(j.parent).or_default().push(j.child);
    }

    let mut out = base.clone();
    out.name = name.into();
    out.motors.extend(&overlay.motors);
    let n = out.num_frames();
    let mut new_tracks = init_link_tracks_2d(rig, n);

    for fi in 0..n {
        let t = out.times[fi];
        let u = if out.duration > 1e-9 { t / out.duration } else { 0.0 };
        let t_ov = u * overlay.duration;
        let base_poses = base.sample_all_links(rig, t);
        let ov_poses = overlay.sample_all_links(rig, t_ov);

        let mut blended = base_poses.clone();
        let mut moved = vec![false; rig.links.len()];
        let mut q = VecDeque::new();
        let mut vis = vec![false; rig.links.len()];
        if !rig.links.is_empty() {
            q.push_back(rig.root);
            vis[rig.root.0] = true;
        }
        while let Some(lid) = q.pop_front() {
            let parent = parent_of.get(&lid).map(|p| p.0);
            let layered = mask.contains(&lid);
            // What hangs from a layered bone goes along with it.
            if layered || parent.is_some_and(|p| moved[p]) {
                let w = if layered { w } else { 0.0 };
                // Where a bone sits on its parent. A squashed bone's scale is not its children's, so it stays out.
                let on_parent = |poses: &[Transform2D]| {
                    let place = |i: usize| Transform2D::from_pos_rot(poses[i].pos, poses[i].rot);
                    parent.map_or(place(lid.0), |p| place(p).local_of(&place(lid.0)))
                };
                let (b, o) = (on_parent(&base_poses), on_parent(&ov_poses));
                let angle = b.rot.angle() + angle_diff(b.rot.angle(), o.rot.angle()) * w;
                let place = Transform2D::from_pos_angle(b.pos.lerp(o.pos, w), angle);
                let held = parent.map_or(place, |p| Transform2D::from_pos_rot(blended[p].pos, blended[p].rot).compose(&place));
                blended[lid.0] = Transform2D {
                    scale: base_poses[lid.0].scale.lerp(ov_poses[lid.0].scale, w),
                    shear: base_poses[lid.0].shear.lerp(ov_poses[lid.0].shear, w),
                    ..held
                };
                moved[lid.0] = true;
            }
            if let Some(ch) = children_of.get(&lid) {
                for &c in ch {
                    if !vis[c.0] {
                        vis[c.0] = true;
                        q.push_back(c);
                    }
                }
            }
        }
        push_frame_poses_2d(&mut new_tracks, &blended);
    }

    out.link_tracks = new_tracks;
    // Garments hang from the new poses; the engine simulates them again.
    out.cloth_tracks.clear();
    let mut over = overlay.clone();
    let stretch = out.duration / overlay.duration.max(1e-9);
    over.move_marks(&|t| t * stretch);
    let taken = mask.iter().map(|l| &rig.links[l.0]).map(|l| (l.name.as_str(), l.tags.as_slice()));
    layer_events(&mut out.events, over.events, taken, w);
    out.hitboxes.extend(over.hitboxes);
    out.smear_arcs.extend(over.smear_arcs);
    out.slot_swaps.extend(over.slot_swaps);
    out
}

/// Apply 2D root-motion extraction (`Extract` bakes `+X` travel; `InPlace` locks X drift).
pub fn apply_root_motion_2d(rig: &Rig2D, clip: &mut Clip2D, mode: RootMotionMode) {
    for c in &mut clip.packed_clips {
        apply_root_motion_2d(rig, c, mode);
    }
    // A clip already extracted has no travel left to add.
    let extracted = clip.root_motion_mode == RootMotionMode::Extract;
    clip.root_motion_mode = mode;
    let n = clip.num_frames();
    if n == 0 || clip.link_tracks.is_empty() {
        return;
    }
    match mode {
        RootMotionMode::None => {}
        RootMotionMode::Extract => {
            let speed = clip.declared_speed_mps.unwrap_or(0.0);
            if speed.abs() > 1e-6 && !extracted {
                for tr in &mut clip.link_tracks {
                    for (fi, pos) in tr.positions.iter_mut().enumerate() {
                        pos.x += speed * clip.times[fi];
                    }
                }
                for ct in &mut clip.cloth_tracks {
                    for (fi, frame) in ct.frames.iter_mut().enumerate() {
                        let dx = speed * clip.times[fi];
                        for p in frame {
                            p.x += dx;
                        }
                    }
                }
                clip.looped = false;
            }
        }
        RootMotionMode::InPlace => {
            let Some(root_tr) = clip.link_tracks.iter().find(|t| t.link_id == rig.root) else {
                return;
            };
            let x0 = root_tr.positions[0].x;
            let dx_list: Vec<f64> = root_tr.positions.iter().map(|p| p.x - x0).collect();
            for tr in &mut clip.link_tracks {
                for (fi, pos) in tr.positions.iter_mut().enumerate() {
                    pos.x -= dx_list[fi];
                }
            }
            for ct in &mut clip.cloth_tracks {
                for (fi, frame) in ct.frames.iter_mut().enumerate() {
                    let dx = dx_list[fi];
                    for p in frame {
                        p.x -= dx;
                    }
                }
            }
        }
    }
}

/// Apply 2D weighted torso/head Look-At rotation toward `target_world` across every frame.
pub fn apply_look_at_2d(rig: &Rig2D, clip: &mut Clip2D, target_world: Vec2, weight: f64) {
    let w = weight.clamp(0.0, 1.0);
    if w < 1e-4 || clip.times.is_empty() {
        return;
    }
    let Some(head_id) = rig.link_id("head") else { return };
    let Some(hi) = clip.link_tracks.iter().position(|t| t.link_id == head_id) else { return };
    let n = clip.num_frames();
    for fi in 0..n {
        let pos = clip.link_tracks[hi].positions[fi];
        let to_t = target_world - pos;
        if to_t.length_sq() < 1e-6 {
            continue;
        }
        // Head bone points +Y at rest (angle = +PI/2) and faces right (+X), or left once a mirror has turned it over.
        let side = if clip.link_tracks[hi].scales[fi].y < 0.0 { -1.0 } else { 1.0 };
        let aim_ang = to_t.y.atan2(side * to_t.x);
        clip.link_tracks[hi].angles[fi] += side * aim_ang.clamp(-0.75, 0.75) * w;
    }
}

/// Lock the off-hand 2D 2-bone arm (`upper_arm_L`/`forearm_L` or `_R`) onto an equipped 2D weapon's
/// `offhand_grip_local` via analytic 2D 2-bone IK on every frame.
pub fn apply_two_hand_grip_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    prop_name: Option<&str>,
    offhand_arm: &str,
) {
    let prop = match prop_name {
        Some(nm) => rig.equipped_props.iter().find(|p| p.name == nm),
        None => rig.equipped_props.iter().find(|p| p.offhand_grip_local.is_some()),
    };
    let Some(prop) = prop else { return };
    let Some(grip_local) = prop.offhand_grip_local else { return };

    let is_right = grips_right(offhand_arm, &rig.links[prop.parent.0].name);
    let Some(ua_id) = rig.link_id(if is_right { "upper_arm_R" } else { "upper_arm_L" }) else {
        return;
    };
    let Some(fa_id) = rig.link_id(if is_right { "forearm_R" } else { "forearm_L" }) else {
        return;
    };
    let Some(ua_ti) = clip.link_tracks.iter().position(|t| t.link_id == ua_id) else { return };
    let Some(fa_ti) = clip.link_tracks.iter().position(|t| t.link_id == fa_id) else { return };
    let Some(wp_ti) = clip.link_tracks.iter().position(|t| t.link_id == prop.parent) else { return };

    let held = [ua_id, fa_id].map(|l| rig.held_at(l));
    let elbow_on = rig.joints.iter().find(|j| (j.parent, j.child) == (ua_id, fa_id) && !j.is_loop_closure).map(|j| j.anchor_parent);
    let ends = [
        elbow_on.or(rig.far_end(ua_id)).unwrap_or(held[0] + Vec2::new(0.28, 0.0)),
        rig.far_end(fa_id).unwrap_or(held[1] + Vec2::new(0.24, 0.0)),
    ];
    // The hand, and whatever else hangs from the arm, goes with it.
    let ids: Vec<LinkId> = clip.link_tracks.iter().map(|t| t.link_id).collect();
    let joints: Vec<_> = rig.joints.iter().filter(|j| !j.is_loop_closure).map(|j| (j.child, j.parent)).collect();
    let hanging = hangers(&joints, &ids, [ua_id, fa_id, fa_id]);
    let prop_tf = Transform2D::from_pos_angle(prop.local_offset, prop.local_angle);
    let n = clip.num_frames();
    for fi in 0..n {
        let holder = &clip.link_tracks[wp_ti];
        let wp_tf = Transform2D {
            scale: holder.scales[fi],
            shear: holder.shears[fi],
            ..Transform2D::from_pos_angle(holder.positions[fi], holder.angles[fi])
        };
        let target = wp_tf.compose(&prop_tf).transform_point(grip_local);
        // Each bone's joint from its place, and its far end from its joint, before it turns.
        let scales = [ua_ti, fa_ti].map(|ti| clip.link_tracks[ti].scales[fi]);
        let to_joint = [0, 1].map(|i| held[i].comp_mul(scales[i]));
        let reach = [0, 1].map(|i| (ends[i] - held[i]).comp_mul(scales[i]));
        let [l1, l2] = reach.map(|r| r.length().max(1e-6));
        let was = [ua_ti, fa_ti].map(|ti| clip.link_tracks[ti].angles[fi]);
        let from = [0, 1].map(|i| clip.link_tracks[[ua_ti, fa_ti][i]].positions[fi] + Rot2::from_angle(was[i]).rotate(to_joint[i]));
        let shoulder = from[0];
        let d_vec = target - shoulder;
        let dist = d_vec.length().min((l1 + l2) * 0.995).max((l1 - l2).abs() + 1e-3);
        let base_ang = d_vec.y.atan2(d_vec.x);
        let cos_a = ((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist)).clamp(-1.0, 1.0);
        let a = cos_a.acos();
        // The elbow bends down in side view, on a figure that a mirror has turned over too.
        let u_ang = if scales[0].y < 0.0 { base_ang + a } else { base_ang - a };
        let elbow = shoulder + Vec2::from_angle(u_ang) * l1;
        let f_ang = (target - elbow).y.atan2((target - elbow).x);
        let joints = [shoulder, elbow];
        let turns = [u_ang - reach[0].angle() - was[0], f_ang - reach[1].angle() - was[1]];
        // The nearest equal angle to the frame before, so that nothing spins between two frames.
        let mut put = |ti: usize, bone: usize| {
            let track = &mut clip.link_tracks[ti];
            let angle = track.angles[fi] + turns[bone];
            let near = if fi > 0 { track.angles[fi - 1] } else { track.angles[fi] };
            track.positions[fi] = joints[bone] + Rot2::from_angle(turns[bone]).rotate(track.positions[fi] - from[bone]);
            track.angles[fi] = near + angle_diff(near, angle);
        };
        hanging.iter().for_each(|&(ti, bone)| put(ti, bone));
        put(ua_ti, 0);
        put(fa_ti, 1);
    }
}
