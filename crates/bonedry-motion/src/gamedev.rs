//! 3D Gamedev Action, Combat, Pose-Mirroring, Upper-Body Layering & Root-Motion Generators.

use crate::locomotion::{generate_walk_cycle, StrideWheelConfig};
use crate::polish::{hangers, pose_at, set_pose};
use crate::pose::{pose_figure_3d, TurnAxes};
use crate::procedural::{init_link_tracks, push_frame_poses};
use bonedry_core::{
    AnimEvent, Clip, HitboxKind, HitboxWindow3D, Joint, JointKind, LinkId, LinkTrack, Quat, RigGraph,
    RootMotionMode, SmearArc3D, Transform, Vec3,
};
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

fn smoothstep5(s: f64) -> f64 {
    let x = s.clamp(0.0, 1.0);
    x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)
}

/// Generate a seamless looping 3D organic breathing & micro-sway idle clip.
#[must_use]
pub fn generate_idle_breathe_3d(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    amplitude: f64,
) -> Clip {
    let mut clip = Clip::new(name, duration.max(0.5), fps, true);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);
    let amp = amplitude.clamp(0.1, 3.0);

    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);
    let spine = rig.link_id("spine");
    let chest = rig.link_id("chest");
    let head = rig.link_id("head");
    let arm_l = rig.link_id("upper_arm_L");
    let arm_r = rig.link_id("upper_arm_R");

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        let th = 2.0 * PI * u;
        let breath = th.sin();
        let sway = (th * 0.5).sin();
        let mut d: HashMap<LinkId, (Vec3, Quat)> = HashMap::new();
        d.insert(
            pelvis,
            (
                Vec3::new(0.0, 0.008 * amp * sway, 0.010 * amp * breath),
                Quat::from_axis_angle(Vec3::X, 0.018 * amp * sway),
            ),
        );
        if let Some(s) = spine {
            d.insert(s, (Vec3::ZERO, Quat::from_axis_angle(Vec3::Y, -0.028 * amp * breath)));
        }
        if let Some(c) = chest {
            d.insert(
                c,
                (
                    Vec3::new(0.0, 0.0, 0.006 * amp * breath),
                    Quat::from_axis_angle(Vec3::Y, -0.032 * amp * breath),
                ),
            );
        }
        if let Some(h) = head {
            d.insert(h, (Vec3::ZERO, Quat::from_axis_angle(Vec3::Y, 0.045 * amp * breath)));
        }
        if let Some(al) = arm_l {
            d.insert(al, (Vec3::ZERO, Quat::from_axis_angle(Vec3::X, -0.04 * amp * breath)));
        }
        if let Some(ar) = arm_r {
            d.insert(ar, (Vec3::ZERO, Quat::from_axis_angle(Vec3::X, 0.04 * amp * breath)));
        }
        let poses = pose_figure_3d(rig, &d, TurnAxes::Bone);
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    crate::polish::apply_foot_lock_3d(rig, &mut clip, 0.12);
    crate::polish::apply_motion_polish_3d(rig, &mut clip, 2);
    crate::polish::apply_foot_lock_3d(rig, &mut clip, 0.12);
    clip
}

/// Fraction of a run stride each foot is on the ground.
pub(crate) const RUN_STANCE: f64 = 0.25;

/// Generate an athletic 3D run cycle with forward lean and automatic footstep gameplay events.
#[must_use]
pub fn generate_run_cycle_3d(
    rig: &RigGraph,
    name: impl Into<String>,
    fps: f64,
    speed: f64,
    stride: f64,
    forward: Vec3,
) -> Clip {
    let mut clip = generate_walk_cycle(
        rig,
        name,
        fps,
        &StrideWheelConfig {
            speed_mps: speed.max(1.5),
            stride_length_m: stride.max(0.8),
            // Higher lift makes the knee jerk mid-swing (LDLJ lint).
            step_height_m: 0.11,
            // A higher bounce lifts the hips in flight while the leading foot reaches forward,
            // and the hip drop that keeps that leg bent then crouches the whole run (BONEDRY-0018).
            bounce_m: 0.025,
            lean_gain: 0.14,
            arm_swing_rad: 0.78,
            forward,
            // Each foot down 25% of the stride, so both feet are off the ground twice per cycle;
            // a longer stance shortens the swing and the knee jerks (BONEDRY-0018).
            stance_fraction: RUN_STANCE,
            ..StrideWheelConfig::default()
        },
    );
    for footstep in &mut clip.events {
        footstep.value = Some("run".into());
    }
    clip
}

/// Generate a 4-beat 3D melee swing attack (anticipation -> active strike -> hitstop -> recovery)
/// with automatic gameplay events, active weapon hitbox window, and weapon smear ribbon.
#[must_use]
pub fn generate_swing_attack_3d(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    arm: &str,
    damage: f64,
    reach_radius: f64,
) -> Clip {
    let dur = duration.max(0.35);
    let mut clip = Clip::new(name, dur, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);

    let is_left = arm.eq_ignore_ascii_case("left") || arm.eq_ignore_ascii_case("l");
    let sign = if is_left { -1.0 } else { 1.0 };
    let strike_uarm = rig.link_id(if is_left { "upper_arm_L" } else { "upper_arm_R" });
    let strike_farm = rig.link_id(if is_left { "forearm_L" } else { "forearm_R" });
    let off_uarm = rig.link_id(if is_left { "upper_arm_R" } else { "upper_arm_L" });
    let spine = rig.link_id("spine");
    let chest = rig.link_id("chest");
    let head = rig.link_id("head");
    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);

    let t_wind = 0.28;
    let t_strike = 0.46;
    let t_hitstop = 0.56;

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        // Swing scalar s in [-1.0 (full windup), +1.15 (full strike follow-through), 0.0 (ready)]
        let (swing, lunge) = if u < t_wind {
            let k = smoothstep5(u / t_wind);
            (-k, -0.35 * k)
        } else if u < t_strike {
            let k = smoothstep5((u - t_wind) / (t_strike - t_wind));
            (-1.0 + 2.15 * k, -0.35 + 1.35 * k)
        } else if u < t_hitstop {
            let k = smoothstep5((u - t_strike) / (t_hitstop - t_strike));
            (1.15 + 0.04 * k, 1.0 - 0.05 * k)
        } else {
            let k = smoothstep5((u - t_hitstop) / (1.0 - t_hitstop));
            (1.19 * (1.0 - k), 0.95 * (1.0 - k))
        };

        let mut d: HashMap<LinkId, (Vec3, Quat)> = HashMap::new();
        let lunge_mag = (lunge * lunge + 0.02).sqrt() - (0.02_f64).sqrt();
        d.insert(
            pelvis,
            (
                Vec3::new(0.08 * lunge, 0.0, -0.04 * lunge_mag),
                Quat::from_axis_angle(Vec3::Z, sign * 0.24 * swing),
            ),
        );
        if let Some(s) = spine {
            d.insert(
                s,
                (
                    Vec3::ZERO,
                    Quat::from_axis_angle(Vec3::Z, sign * 0.28 * swing)
                        .mul(Quat::from_axis_angle(Vec3::Y, 0.14 * lunge)),
                ),
            );
        }
        if let Some(c) = chest {
            d.insert(
                c,
                (
                    Vec3::ZERO,
                    Quat::from_axis_angle(Vec3::Z, sign * 0.34 * swing)
                        .mul(Quat::from_axis_angle(Vec3::Y, 0.12 * lunge)),
                ),
            );
        }
        if let Some(h) = head {
            d.insert(h, (Vec3::ZERO, Quat::from_axis_angle(Vec3::Z, -sign * 0.52 * swing)));
        }
        if let Some(ua) = strike_uarm {
            let pitch = -1.35 * swing - 0.35;
            let yaw = sign * (0.65 * swing);
            d.insert(
                ua,
                (
                    Vec3::ZERO,
                    Quat::from_axis_angle(Vec3::Y, pitch)
                        .mul(Quat::from_axis_angle(Vec3::Z, yaw)),
                ),
            );
        }
        if let Some(fa) = strike_farm {
            let elbow = -0.75 * (1.0 - swing.clamp(0.0, 1.0)) - 0.20;
            d.insert(fa, (Vec3::ZERO, Quat::from_axis_angle(Vec3::Y, elbow)));
        }
        if let Some(oa) = off_uarm {
            d.insert(
                oa,
                (Vec3::ZERO, Quat::from_axis_angle(Vec3::Y, 0.45 * swing)),
            );
        }
        let poses = pose_figure_3d(rig, &d, TurnAxes::Bone);
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    crate::polish::apply_foot_lock_3d(rig, &mut clip, 0.12);
    crate::polish::apply_motion_polish_3d(rig, &mut clip, 2);
    crate::polish::apply_foot_lock_3d(rig, &mut clip, 0.12);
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
            let p_tf = Transform::from_pos_rot(prop.local_offset, prop.local_rot);
            let b = p_tf.transform_point(prop.base_local);
            let tip = p_tf.transform_point(prop.tip_local);
            let mid = (b + tip) * 0.5;
            let rad = ((tip - b).length() * 0.32).max(reach_radius).max(0.14);
            (mid, rad, b, tip)
        } else {
            let elbow = rig.held_at(fa);
            let tip = rig.far_end(fa).unwrap_or(Vec3::new(0.0, 0.0, 0.25)) - elbow;
            (elbow + tip * 1.4, reach_radius.max(0.10), elbow + tip * 0.4, elbow + tip * 2.2)
        };
        clip.hitboxes.push(HitboxWindow3D {
            name: "weapon_slash".into(),
            bone: fa,
            start_time: dur * t_wind,
            end_time: dur * t_hitstop,
            local_offset: hb_off,
            radius: hb_rad,
            damage: damage.max(1.0),
            kind: HitboxKind::Hitbox,
        });
        clip.smear_arcs.push(SmearArc3D {
            name: "slash_smear".into(),
            bone: fa,
            start_time: dur * t_wind,
            end_time: dur * t_strike,
            base_local: sm_base,
            tip_local: sm_tip,
            color: [1.0, 0.72, 0.24, 0.65],
        });
    }
    clip
}

/// Generate a directional 3D hit-reaction stagger with damped recovery and i-frame metadata.
#[must_use]
pub fn generate_hit_react_3d(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    dir: Vec3,
    strength: f64,
) -> Clip {
    let dur = duration.max(0.30);
    let mut clip = Clip::new(name, dur, fps, false);
    let n = clip.num_frames();
    let mut tracks = init_link_tracks(rig, n);
    let d_xy = Vec3::new(dir.x, dir.y, 0.0).normalize_or_zero();
    let dir_u = if d_xy.length_sq() > 1e-6 { d_xy } else { Vec3::new(-1.0, 0.0, 0.0) };
    let str_clamped = strength.clamp(0.1, 2.5);

    let pelvis = rig.link_id("pelvis").unwrap_or(rig.root);
    let spine = rig.link_id("spine");
    let chest = rig.link_id("chest");
    let head = rig.link_id("head");
    let arm_l = rig.link_id("upper_arm_L");
    let arm_r = rig.link_id("upper_arm_R");

    for fi in 0..n {
        let u = (fi as f64) / ((n - 1).max(1) as f64);
        // Fast recoil peaking at u=0.22 then damped recovery
        let env = if u < 0.22 {
            smoothstep5(u / 0.22)
        } else {
            let r = (u - 0.22) / 0.78;
            (1.0 - smoothstep5(r)) * (1.0 + 0.12 * (r * 2.0 * PI).sin())
        };
        let mag = env * str_clamped;
        let tilt_axis = Vec3::Z.cross(dir_u).normalize_or_zero();
        let axis = if tilt_axis.length_sq() > 1e-6 { tilt_axis } else { Vec3::Y };

        let mut d: HashMap<LinkId, (Vec3, Quat)> = HashMap::new();
        d.insert(
            pelvis,
            (
                dir_u * (0.14 * mag) + Vec3::new(0.0, 0.0, -0.05 * mag),
                Quat::from_axis_angle(axis, 0.18 * mag),
            ),
        );
        if let Some(s) = spine {
            d.insert(s, (Vec3::ZERO, Quat::from_axis_angle(axis, 0.26 * mag)));
        }
        if let Some(c) = chest {
            d.insert(c, (Vec3::ZERO, Quat::from_axis_angle(axis, 0.30 * mag)));
        }
        if let Some(h) = head {
            d.insert(h, (Vec3::ZERO, Quat::from_axis_angle(axis, 0.42 * mag)));
        }
        if let Some(al) = arm_l {
            d.insert(al, (Vec3::ZERO, Quat::from_axis_angle(Vec3::X, -0.55 * mag)));
        }
        if let Some(ar) = arm_r {
            d.insert(ar, (Vec3::ZERO, Quat::from_axis_angle(Vec3::X, 0.55 * mag)));
        }
        let poses = pose_figure_3d(rig, &d, TurnAxes::Bone);
        push_frame_poses(&mut tracks, &poses);
    }

    clip.link_tracks = tracks;
    crate::polish::apply_foot_lock_3d(rig, &mut clip, 0.12);
    crate::polish::apply_motion_polish_3d(rig, &mut clip, 2);
    crate::polish::apply_foot_lock_3d(rig, &mut clip, 0.12);
    clip.events.push(AnimEvent {
        time: 0.0,
        name: "sfx_hit".into(),
        value: None,
    });
    clip.hitboxes.push(HitboxWindow3D {
        name: "hit_iframes".into(),
        bone: pelvis,
        start_time: 0.0,
        end_time: dur * 0.55,
        local_offset: Vec3::ZERO,
        radius: 0.25,
        damage: 0.0,
        kind: HitboxKind::IFrame,
    });
    clip
}

/// Mirror a 3D clip laterally across the XZ plane (`+Y` <-> `-Y`), swapping `*_L` <-> `*_R` tracks.
#[must_use]
pub fn mirror_clip_3d(rig: &RigGraph, clip: &Clip, name: impl Into<String>) -> Clip {
    let mut out = clip.clone();
    out.name = name.into();
    out.packed_clips = clip.packed_clips.iter().map(|c| mirror_clip_3d(rig, c, c.name.as_str())).collect();
    let mirror_pos = |p: Vec3| Vec3::new(p.x, -p.y, p.z);
    let mirror_quat = |q: Quat| Quat::from_xyzw(-q.x, q.y, -q.z, q.w).normalize();
    out.declared_travel_dir = clip.declared_travel_dir.map(mirror_pos);
    out.declared_facing = clip.declared_facing.map(mirror_pos);
    for sim in out.cloth_sim.iter_mut().chain(out.figures.iter_mut().filter_map(|f| f.cloth_sim.as_mut())) {
        (sim.wind, sim.gravity) = (mirror_pos(sim.wind), mirror_pos(sim.gravity));
    }

    let src_by_id: HashMap<LinkId, &LinkTrack> =
        clip.link_tracks.iter().map(|t| (t.link_id, t)).collect();

    for tr in &mut out.link_tracks {
        let src_id = rig.link_id(&other_side(&tr.link_name)).unwrap_or(tr.link_id);
        if let Some(src) = src_by_id.get(&src_id) {
            tr.positions = src.positions.iter().map(|&p| mirror_pos(p)).collect();
            tr.rotations = src.rotations.iter().map(|&q| mirror_quat(q)).collect();
            tr.scales = src.scales.clone();
        }
    }
    // Events named for a side trade sides too: the left foot now lands when the right one did.
    for ev in &mut out.events {
        ev.name = other_side(&ev.name);
    }
    let twin = |l: LinkId| rig.links.get(l.0).and_then(|link| rig.link_id(&other_side(&link.name))).unwrap_or(l);
    for hit in &mut out.hitboxes {
        hit.name = other_side(&hit.name);
        hit.bone = twin(hit.bone);
        hit.local_offset = mirror_pos(hit.local_offset);
    }
    for arc in &mut out.smear_arcs {
        arc.name = other_side(&arc.name);
        arc.bone = twin(arc.bone);
        arc.base_local = mirror_pos(arc.base_local);
        arc.tip_local = mirror_pos(arc.tip_local);
    }
    // The joint on the other side that holds the other bone of the pair.
    let twin_joint = |j: &Joint| {
        let pair = (twin(j.parent), twin(j.child));
        if pair == (j.parent, j.child) { j.id } else { rig.joints.iter().find(|k| (k.parent, k.child) == pair).map_or(j.id, |k| k.id) }
    };
    for tr in &mut out.joint_tracks {
        let Some(joint) = rig.joints.get(tr.joint_id.0) else { continue };
        let src_id = twin_joint(joint);
        let Some(src) = clip.joint_tracks.iter().find(|t| t.joint_id == src_id) else { continue };
        let axis = |j: &Joint| rig.links[j.parent.0].rest_world.transform_dir(j.axis_parent);
        let along = mirror_pos(axis(&rig.joints[src_id.0])).dot(axis(joint));
        // A mirror turns a slide's direction over with its axis, and a turn's direction the other way.
        let same_way = if matches!(joint.kind, JointKind::Slider { .. }) { along > 0.0 } else { along < 0.0 };
        tr.values = src.values.iter().map(|&v| if same_way { v } else { -v }).collect();
    }
    out.motors.iter_mut().for_each(|id| *id = twin_joint(&rig.joints[id.0]));
    for (name, _) in &mut out.peak_joint_torques {
        if let Some(joint) = rig.joints.iter().find(|j| j.name == *name) {
            *name = rig.joints[twin_joint(joint).0].name.clone();
        }
    }
    // Garments and hair hang from the new poses; the engine simulates them again.
    out.cloth_tracks.clear();
    out.groom_tracks.clear();
    out
}

/// `rig` with its sockets, and what it holds in them, on the other side: a clip from [`mirror_clip_3d`] moves them as
/// the clip itself moves those of `rig`.
#[must_use]
pub fn mirror_gear_3d(rig: &RigGraph) -> RigGraph {
    let mut out = rig.clone();
    let twin = |l: LinkId| rig.link_id(&other_side(&rig.links[l.0].name)).unwrap_or(l);
    let across = |p: Vec3| Vec3::new(p.x, -p.y, p.z);
    let turned = |q: Quat| Quat::from_xyzw(-q.x, q.y, -q.z, q.w);
    for s in &mut out.sockets {
        (s.parent, s.local_offset, s.local_rot) = (twin(s.parent), across(s.local_offset), turned(s.local_rot));
    }
    for p in &mut out.equipped_props {
        (p.parent, p.local_offset, p.local_rot) = (twin(p.parent), across(p.local_offset), turned(p.local_rot));
        (p.base_local, p.tip_local) = (across(p.base_local), across(p.tip_local));
        p.offhand_grip_local = p.offhand_grip_local.map(across);
        p.mesh = std::sync::Arc::new(p.mesh.mirrored());
    }
    out
}

/// True for the arm that `asked` names, or when it names none, for the one that does not hold the prop on `holder`.
pub(crate) fn grips_right(asked: &str, holder: &str) -> bool {
    if asked.is_empty() { holder.ends_with("_L") } else { asked.eq_ignore_ascii_case("right") || asked.eq_ignore_ascii_case("r") }
}

/// `name` with a trailing `_L` / `_R` swapped for the other side; any other name unchanged.
pub(crate) fn other_side(name: &str) -> String {
    if let Some(stem) = name.strip_suffix("_L") {
        format!("{stem}_R")
    } else if let Some(stem) = name.strip_suffix("_R") {
        format!("{stem}_L")
    } else {
        name.to_string()
    }
}

/// Blend an `overlay` clip (e.g. sword swing or aim) onto a `base` clip (e.g. run cycle) for `mask_links`,
/// preserving hierarchical parent-to-child FK continuity across the masked subtree boundary!
#[must_use]
pub fn apply_additive_layer_3d(
    rig: &RigGraph,
    base: &Clip,
    overlay: &Clip,
    mask_links: &[LinkId],
    weight: f64,
    name: impl Into<String>,
) -> Clip {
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
    let mut new_tracks = init_link_tracks(rig, n);

    for fi in 0..n {
        let t = out.times[fi];
        let u = if out.duration > 1e-9 { t / out.duration } else { 0.0 };
        let t_ov = u * overlay.duration;
        let base_poses = base.sample_all_links(rig, t);
        let ov_poses = overlay.sample_all_links(rig, t_ov);

        let mut blended = base_poses.clone();
        let mut moved = vec![false; rig.links.len()];
        // BFS top-down so children inherit their parent's blended world transform
        let mut q = std::collections::VecDeque::new();
        q.push_back(rig.root);
        let mut vis = vec![false; rig.links.len()];
        if !rig.links.is_empty() {
            vis[rig.root.0] = true;
        }
        while let Some(lid) = q.pop_front() {
            let parent = parent_of.get(&lid).map(|p| p.0);
            let layered = mask.contains(&lid);
            // What hangs from a layered bone goes along with it.
            if layered || parent.is_some_and(|p| moved[p]) {
                let w = if layered { w } else { 0.0 };
                // Where a bone sits on its parent. A squashed bone's scale is not its children's, so it stays out.
                let on_parent = |poses: &[Transform]| {
                    let place = |i: usize| Transform::from_pos_rot(poses[i].pos, poses[i].rot);
                    parent.map_or(place(lid.0), |p| place(p).inverse_rigid().compose(&place(lid.0)))
                };
                // Mixed at the joint, which stays put as a part turns about it.
                let joint = rig.held_at(lid);
                let (b, o) = (on_parent(&base_poses), on_parent(&ov_poses));
                let rot = b.rot.slerp(o.rot, w);
                let at = b.transform_point(joint).lerp(o.transform_point(joint), w);
                let place = Transform::from_pos_rot(at - rot.rotate_vec3(joint), rot);
                let held = parent.map_or(place, |p| Transform::from_pos_rot(blended[p].pos, blended[p].rot).compose(&place));
                blended[lid.0] = Transform { scale: base_poses[lid.0].scale.lerp(ov_poses[lid.0].scale, w), ..held };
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
        push_frame_poses(&mut new_tracks, &blended);
    }

    out.link_tracks = new_tracks;
    // Garments and hair hang from the new poses; the engine simulates them again.
    out.cloth_tracks.clear();
    out.groom_tracks.clear();
    let mut over = overlay.clone();
    let stretch = out.duration / overlay.duration.max(1e-9);
    over.move_marks(&|t| t * stretch);
    let taken = mask.iter().map(|l| &rig.links[l.0]).map(|l| (l.name.as_str(), l.tags.as_slice()));
    layer_events(&mut out.events, over.events, taken, w);
    out.hitboxes.extend(over.hitboxes);
    out.smear_arcs.extend(over.smear_arcs);
    out
}

/// Add an overlay's events to the base clip's. A footstep comes from the clip its foot follows: the
/// overlay for a foot among the `taken` links (name, tags) at half weight or more, else the base.
pub(crate) fn layer_events<'a>(
    base: &mut Vec<AnimEvent>,
    overlay: Vec<AnimEvent>,
    taken: impl Iterator<Item = (&'a str, &'a [String])>,
    weight: f64,
) {
    let feet: Vec<&str> = taken
        .filter(|(name, tags)| weight >= 0.5 && (name.contains("foot") || tags.iter().any(|t| t.contains("foot"))))
        .map(|(name, _)| name)
        .collect();
    let follows_overlay = |e: &AnimEvent| {
        let side = ["_L", "_R"].into_iter().find(|s| e.name.ends_with(s)).unwrap_or("");
        feet.iter().any(|f| f.ends_with(side))
    };
    let step = |e: &AnimEvent| e.name.starts_with("footstep");
    base.retain(|e| !step(e) || !follows_overlay(e));
    base.extend(overlay.into_iter().filter(|e| !step(e) || follows_overlay(e)));
}

/// Apply game-engine root-motion mode (`Extract` bakes world travel onto all links; `InPlace` locks XY drift)
/// to a clip and the clips packed in it.
pub fn apply_root_motion_3d(rig: &RigGraph, clip: &mut Clip, mode: RootMotionMode) {
    for c in &mut clip.packed_clips {
        apply_root_motion_3d(rig, c, mode);
    }
    // Read before the mode changes: a clip already extracted has no travel left to add.
    let velocity = clip.in_place_velocity();
    clip.root_motion_mode = mode;
    let n = clip.num_frames();
    if n == 0 || clip.link_tracks.is_empty() {
        return;
    }
    let shift: Vec<Vec3> = match mode {
        RootMotionMode::Extract if velocity != Vec3::ZERO => {
            clip.looped = false;
            clip.times.iter().map(|&t| velocity * t).collect()
        }
        RootMotionMode::InPlace => {
            let Some(root_tr) = clip.link_tracks.iter().find(|t| t.link_id == rig.root) else {
                return;
            };
            let p0 = root_tr.positions[0];
            root_tr.positions.iter().map(|&p| Vec3::new(p0.x - p.x, p0.y - p.y, 0.0)).collect()
        }
        _ => return,
    };
    for tr in &mut clip.link_tracks {
        tr.positions.iter_mut().zip(&shift).for_each(|(p, &d)| *p += d);
    }
    for frames in clip.soft_frames_mut() {
        frames.iter_mut().zip(&shift).for_each(|(frame, &d)| frame.iter_mut().for_each(|p| *p += d));
    }
}

/// Apply weighted 3D spine/chest/head Look-At aiming toward `target_world` across every frame.
pub fn apply_look_at_3d(rig: &RigGraph, clip: &mut Clip, target_world: Vec3, weight: f64) {
    let w = weight.clamp(0.0, 1.0);
    if w < 1e-4 || clip.times.is_empty() {
        return;
    }
    let chain: &[(&str, f64)] = &[("spine", 0.20), ("chest", 0.30), ("head", 0.65)];
    let n = clip.num_frames();
    // Build parent-to-children map so rotating spine/chest carries descendant links cleanly
    let mut children: HashMap<LinkId, Vec<LinkId>> = HashMap::new();
    for j in &rig.joints {
        if !j.is_loop_closure {
            children.entry(j.parent).or_default().push(j.child);
        }
    }
    let collect_desc = |root: LinkId| -> Vec<LinkId> {
        let mut out = Vec::new();
        let mut stack = vec![root];
        while let Some(u) = stack.pop() {
            if let Some(ch) = children.get(&u) {
                for &c in ch {
                    out.push(c);
                    stack.push(c);
                }
            }
        }
        out
    };

    for &(bname, share) in chain {
        let Some(bid) = rig.link_id(bname) else { continue };
        let desc = collect_desc(bid);
        let held = rig.held_at(bid);
        let Some(bi_idx) = clip.link_tracks.iter().position(|t| t.link_id == bid) else {
            continue;
        };
        for fi in 0..n {
            let rot = clip.link_tracks[bi_idx].rotations[fi];
            let pos = clip.link_tracks[bi_idx].positions[fi] + rot.rotate_vec3(held);
            let fwd = rot.rotate_vec3(Vec3::X).normalize_or_zero();
            let to_t = (target_world - pos).normalize_or_zero();
            if to_t.length_sq() < 1e-6 || fwd.length_sq() < 1e-6 {
                continue;
            }
            let mut full_dq = Quat::from_rotation_arc(fwd, to_t).normalize();
            if full_dq.w < 0.0 {
                full_dq = Quat::from_xyzw(-full_dq.x, -full_dq.y, -full_dq.z, -full_dq.w);
            }
            let v = Vec3::new(full_dq.x, full_dq.y, full_dq.z);
            let s = v.length();
            let (axis, mut ang) = if s > 1e-8 {
                (v / s, 2.0 * s.atan2(full_dq.w))
            } else {
                (Vec3::Z, 0.0)
            };
            ang = (ang * w * share).clamp(-1.05, 1.05);
            let dq = Quat::from_axis_angle(axis, ang).normalize();
            let turned = dq.mul(rot).normalize();
            clip.link_tracks[bi_idx].rotations[fi] = turned;
            clip.link_tracks[bi_idx].positions[fi] = pos - turned.rotate_vec3(held);
            for &cid in &desc {
                if let Some(ci) = clip.link_tracks.iter().position(|t| t.link_id == cid) {
                    let dp = clip.link_tracks[ci].positions[fi] - pos;
                    clip.link_tracks[ci].positions[fi] = pos + dq.rotate_vec3(dp);
                    clip.link_tracks[ci].rotations[fi] =
                        dq.mul(clip.link_tracks[ci].rotations[fi]).normalize();
                }
            }
        }
    }
}

/// Lock the off-hand 2-bone arm (`upper_arm_L`/`forearm_L` or `_R`) onto an equipped 3D weapon's
/// `offhand_grip_local` via analytic 2-bone IK on every frame of `clip`.
pub fn apply_two_hand_grip_3d(
    rig: &RigGraph,
    clip: &mut Clip,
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

    let (ua_held, fa_held) = (rig.held_at(ua_id), rig.held_at(fa_id));
    let (ua_rest, fa_rest) = (rig.links[ua_id.0].rest_world, rig.links[fa_id.0].rest_world);
    let upper = fa_rest.transform_point(fa_held) - ua_rest.transform_point(ua_held);
    let l1 = upper.length().max(1e-6);
    // From the elbow to the wrist.
    let fa_tail_local = rig.far_end(fa_id).map_or(Vec3::new(0.0, 0.0, 0.26), |end| end - fa_held);
    let l2 = fa_tail_local.length().max(1e-6);
    let ua_axis_rest = ua_rest.rot.conjugate().rotate_vec3(upper.normalize_or_zero());
    let ua_axis = if ua_axis_rest.length_sq() > 0.25 { ua_axis_rest } else { Vec3::Z };
    let fa_axis = fa_tail_local.normalize_or_zero();
    let fa_axis = if fa_axis.length_sq() > 0.25 { fa_axis } else { Vec3::Z };

    // The hand, and whatever else hangs from the arm, goes with it.
    let ids: Vec<LinkId> = clip.link_tracks.iter().map(|t| t.link_id).collect();
    let joints: Vec<_> = rig.joints.iter().filter(|j| !j.is_loop_closure).map(|j| (j.child, j.parent)).collect();
    let hanging = hangers(&joints, &ids, [ua_id, fa_id, fa_id]);

    let prop_local_tf = Transform::from_pos_rot(prop.local_offset, prop.local_rot);
    let n = clip.num_frames();
    for fi in 0..n {
        let wp_tf = Transform::from_pos_rot(
            clip.link_tracks[wp_ti].positions[fi],
            clip.link_tracks[wp_ti].rotations[fi],
        );
        let target = wp_tf.compose(&prop_local_tf).transform_point(grip_local);
        let before = [ua_ti, fa_ti].map(|ti| pose_at(clip, ti, fi));
        let shoulder = before[0].transform_point(ua_held);
        let to_t = target - shoulder;
        let dist = to_t.length().min((l1 + l2) * 0.995).max((l1 - l2).abs() + 1e-3);
        let dir = to_t.normalize_or_zero();
        if dir.length_sq() < 1e-6 {
            continue;
        }
        // Law of cosines for elbow bend; pole points outward & slightly down/back
        let cos_a = ((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist)).clamp(-1.0, 1.0);
        let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
        let pole_hint = Vec3::new(-0.35, if is_right { -1.0 } else { 1.0 }, -0.45);
        let pole = (pole_hint - dir * pole_hint.dot(dir)).normalize_or_zero();
        let pole = if pole.length_sq() > 1e-4 { pole } else { dir.any_orthogonal() };
        let elbow = shoulder + dir * (l1 * cos_a) + pole * (l1 * sin_a);

        let u_dir = (elbow - shoulder).normalize_or_zero();
        let f_dir = (target - elbow).normalize_or_zero();
        // Turned no further than the grip needs, so that the arm and the hand do not roll.
        let hung = |joint: Vec3, held: Vec3, was: Quat, axis: Vec3, dir: Vec3| {
            let rot = Quat::from_rotation_arc(was.rotate_vec3(axis), dir).mul(was).normalize();
            Transform::from_pos_rot(joint - rot.rotate_vec3(held), rot)
        };
        let arm = [hung(shoulder, ua_held, before[0].rot, ua_axis, u_dir), hung(elbow, fa_held, before[1].rot, fa_axis, f_dir)];
        for &(ti, bone) in &hanging {
            let on_bone = before[bone].inverse_rigid().compose(&pose_at(clip, ti, fi));
            set_pose(clip, ti, fi, &arm[bone].compose(&on_bone));
        }
        set_pose(clip, ua_ti, fi, &arm[0]);
        set_pose(clip, fa_ti, fi, &arm[1]);
    }
}
