//! 3D Cloth, Combat, Traversal, Quadruped, Ragdoll, Synced Duel, Facial, Retarget & State-Machine DSL Dispatch.

use crate::engine::{animated, bone, bones, bool_kw, clip_named, count_kw, either, f64_kw, forward_kw, get_kw, get_pos_or_kw, hang_cloth, moving, moving_3d, length_kw, name_at, named, names_of, need, need_at, opt_bool, opt_f64, opt_str, opt_vec3, point_kw, rig_with_bones, str_kw, vec3_kw, BoneDryEngine, Moving, RuntimeVal, MAX_CLOTH_SIDE};
use bonedry_core::dsl::{Arg, CallExpr, Value};
use bonedry_core::{
    AnimEvent, Clip, ClothGarment3D, ClothMaterial, GroomCurves3D, HitboxKind, HitboxWindow3D,
    LinkId, RigGraph, RootMotionMode, Transform, StateMachineSpec, StateNodeSpec, StateTransitionSpec, Vec3,
};
use bonedry_motion::{
    apply_additive_layer_3d, apply_blink_cycle_3d, apply_foot_lock_3d, apply_hitstop_3d,
    apply_jiggle_bone_3d, apply_lip_sync_3d, apply_look_at_3d, apply_motion_polish_3d,
    apply_root_motion_3d, apply_squash_stretch_3d, apply_stepped_3d, apply_two_hand_grip_3d,
    clean_mocap_3d, compose_pair_scene_3d, generate_crouch_walk_3d,
    generate_dodge_roll_3d, generate_hit_react_3d, generate_idle_breathe_3d, generate_jump_arc_3d,
    generate_quadruped_gait_3d, generate_ragdoll_death_3d, generate_run_cycle_3d,
    generate_strafe_pack_3d, generate_swing_attack_3d, mirror_clip_3d, mirror_gear_3d, retarget_clip_3d,
    CleanMocapConfig,
};
use bonedry_solve::ClothSim3DConfig;
use std::borrow::Cow;
use std::collections::HashMap;

pub(crate) fn is_gamedev_3d_op(name: &str) -> bool {
    matches!(
        name,
        "cloth_cape"
            | "cloth_skirt"
            | "cloth_panel"
            | "cloth_hair"
            | "cloth_sim"
            | "idle_breathe"
            | "run_cycle"
            | "swing_attack"
            | "hit_react"
            | "mirror_clip"
            | "additive_layer"
            | "root_motion"
            | "event"
            | "tag"
            | "hitbox"
            | "pack_clips"
            | "look_at"
            | "two_hand_grip"
            | "jump_arc"
            | "dodge_roll"
            | "crouch_walk"
            | "strafe_pack"
            | "quadruped_gait"
            | "state_machine"
            | "retarget"
            | "foot_lock"
            | "polish_motion"
            | "ragdoll_death"
            | "pair_scene"
            | "blink_cycle"
            | "lip_sync"
            | "clean_mocap"
            | "stepped"
            | "squash_stretch"
            | "hitstop"
            | "jiggle_bone"
            | "groom_curves"
            | "shutter"
    )
}

impl BoneDryEngine {
    /// Say how far `link` stays from its ik_track() path at worst, when anyone can see it.
    #[inline(never)]
    pub(crate) fn note_ik_miss(&self, clip: &str, link: &str, (gap, at): (f64, f64)) {
        if gap > 0.005 {
            let note = format!("ik_track(\"{link}\") in \"{clip}\": it does not reach its path; it stays up to {gap:.3} m away, at {at:.2} s");
            let start = note.split(';').next().unwrap_or_default();
            let mut notes = self.notes.borrow_mut();
            notes.retain(|n| !n.starts_with(start));
            notes.push(note);
        }
    }

    /// Say what a clip in a pack holds in another place than the figure of the pack does.
    pub(crate) fn note_gear(&self, clip: &str, of_pack: &[(&str, &str)], own: &[(&str, &str)]) {
        for (prop, bone) in of_pack {
            if let Some((_, other)) = own.iter().find(|(p, b)| p == prop && b != bone) {
                self.notes.borrow_mut().push(format!("pack_clips(): {clip} has {prop} on {other}, but a pack has one figure, and there it stays on {bone}"));
            }
        }
    }

    #[inline(never)]
    pub(crate) fn eval_gamedev_call_3d(
        &self,
        call: &CallExpr,
        input: RuntimeVal,
        env: &HashMap<String, RuntimeVal>,
        sc: f64,
    ) -> Result<RuntimeVal, String> {
        match call.name.as_str() {
            "cloth_cape" => {
                let mut rig = rig_with_bones(input, "cloth_cape()")?;
                let name = named(call, "cape")?.to_string();
                let attach_name = str_kw(&call.args, "attach", "chest")?;
                let attach_id = rig
                    .link_id(attach_name)
                    .or_else(|| rig.link_id("spine"))
                    .or_else(|| rig.link_id("torso"))
                    .unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let default_collar = rig.links[attach_id.0]
                    .bone_tail_local
                    .map(|tail| attach_tf.transform_point(tail * 0.85) + Vec3::new(-0.09, 0.0, 0.0))
                    .unwrap_or(attach_tf.pos + Vec3::new(-0.09, 0.0, 0.14));
                let collar = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(default_collar);
                let width_top = opt_f64(either(&call.args, "width_top", "width"))?.map_or(0.36, |v| v * sc);
                let width_bottom = opt_f64(either(&call.args, "width_bottom", "flare"))?.map_or(width_top * 1.65, |v| v * sc);
                let length = length_kw(&call.args, "length", 0.95, sc)?;
                let cols = count_kw(&call.args, "cols", 7, MAX_CLOTH_SIDE)?;
                let rows = count_kw(&call.args, "rows", 10, MAX_CLOTH_SIDE)?;
                let color = rgba_kw(&call.args, Vec3::new(0.76, 0.16, 0.18))?;
                let mut mat = material_kw(&call.args, "cape")?;
                if let Some(d) = opt_f64(get_kw(&call.args, "drag"))? {
                    mat.drag = d.max(0.0);
                }
                if let Some(b) = opt_f64(get_kw(&call.args, "bend"))? {
                    mat.bend_compliance = b.max(1e-4);
                }
                rig.cloths.retain(|c| c.name != name);
                rig.cloths.push(ClothGarment3D::make_cape_3d(
                    name,
                    attach_id,
                    attach_tf,
                    collar,
                    width_top,
                    width_bottom,
                    length,
                    cols,
                    rows,
                    color,
                    mat,
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_skirt" => {
                let mut rig = rig_with_bones(input, "cloth_skirt()")?;
                let name = named(call, "skirt")?.to_string();
                let (attach_id, attach_tf) = attached(&rig, get_kw(&call.args, "attach"), Some("pelvis"))?;
                let waist = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(attach_tf.pos);
                let radius = length_kw(&call.args, "radius", 0.17, sc)?;
                let flare = length_kw(&call.args, "flare", radius * 1.9, sc)?;
                let length = length_kw(&call.args, "length", 0.48, sc)?;
                let around = if get_kw(&call.args, "segs").is_some() { "segs" } else { "cols" };
                let segs = count_kw(&call.args, around, 16, MAX_CLOTH_SIDE)?;
                let rows = count_kw(&call.args, "rows", 7, MAX_CLOTH_SIDE)?;
                let color = rgba_kw(&call.args, Vec3::new(0.24, 0.44, 0.78))?;
                let mat = material_kw(&call.args, "cotton")?;
                rig.cloths.retain(|c| c.name != name);
                rig.cloths.push(ClothGarment3D::make_skirt_3d(
                    name,
                    attach_id,
                    attach_tf,
                    waist,
                    radius,
                    flare,
                    length,
                    segs,
                    rows,
                    color,
                    mat,
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_panel" => {
                let mut rig = rig_with_bones(input, "cloth_panel()")?;
                let name = named(call, "banner")?.to_string();
                let (attach_id, attach_tf) = attached(&rig, get_kw(&call.args, "attach"), None)?;
                let at = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(attach_tf.pos + Vec3::new(0.0, 0.0, 1.0));
                let width = length_kw(&call.args, "width", 0.6, sc)?;
                let height = opt_f64(either(&call.args, "height", "length"))?.map_or(0.8, |v| v * sc);
                let cols = count_kw(&call.args, "cols", 8, MAX_CLOTH_SIDE)?;
                let rows = count_kw(&call.args, "rows", 10, MAX_CLOTH_SIDE)?;
                let color = rgba_kw(&call.args, Vec3::new(0.86, 0.62, 0.18))?;
                let mat = material_kw(&call.args, "cotton")?;
                rig.cloths.retain(|c| c.name != name);
                rig.cloths.push(ClothGarment3D::make_panel_3d(
                    name,
                    attach_id,
                    attach_tf,
                    at,
                    width,
                    height,
                    cols,
                    rows,
                    color,
                    mat,
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_hair" => {
                let mut rig = rig_with_bones(input, "cloth_hair()")?;
                let name = named(call, "ponytail")?.to_string();
                let (attach_id, attach_tf) = attached(&rig, get_kw(&call.args, "attach"), Some("head"))?;
                let root_w = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(attach_tf.pos + Vec3::new(-0.08, 0.0, 0.06));
                let width = length_kw(&call.args, "width", 0.14, sc)?;
                let length = length_kw(&call.args, "length", 0.45, sc)?;
                let cols = count_kw(&call.args, "cols", 4, MAX_CLOTH_SIDE)?;
                let rows = count_kw(&call.args, "rows", 7, MAX_CLOTH_SIDE)?;
                let color = rgba_kw(&call.args, Vec3::new(0.24, 0.16, 0.10))?;
                rig.cloths.retain(|c| c.name != name);
                rig.cloths.push(ClothGarment3D::make_hair_3d(
                    name,
                    attach_id,
                    attach_tf,
                    root_w,
                    width,
                    length,
                    cols,
                    rows,
                    color,
                    ClothMaterial::hair(),
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_sim" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "cloth_sim")?;
                let mut cfg = ClothSim3DConfig::default();
                cfg.gravity = vec3_kw(&call.args, "gravity", cfg.gravity)?;
                cfg.wind = vec3_kw(&call.args, "wind", cfg.wind)?;
                sim_kw(&call.args, &mut cfg.gust_amp, &mut cfg.gust_hz, &mut cfg.substeps, &mut cfg.iterations, &mut cfg.collide_body)?;
                blow(rig, c, &cfg);
                Ok(val)
            }

            "idle_breathe" => {
                let m = animated(input, "idle_breathe")?;
                let amp = f64_kw(&call.args, "amp", 1.0)?;
                let c = generate_idle_breathe_3d(&m.rig, m.name.clone(), m.duration, m.fps, amp);
                Ok(m.with(c))
            }

            "run_cycle" => {
                let m = animated(input, "run_cycle")?;
                let speed = length_kw(&call.args, "speed", 3.2, sc)?;
                let stride = length_kw(&call.args, "stride", 1.25, sc)?;
                let c = generate_run_cycle_3d(&m.rig, m.name.clone(), m.fps, speed, stride, forward_kw(&call.args, "run_cycle")?);
                Ok(m.with(c))
            }

            "swing_attack" => {
                let m = animated(input, "swing_attack")?;
                let arm = str_kw(&call.args, "arm", "right")?;
                let damage = f64_kw(&call.args, "damage", 25.0)?;
                let radius = length_kw(&call.args, "radius", 0.22, sc)?;
                let c = generate_swing_attack_3d(&m.rig, m.name.clone(), m.duration, m.fps, arm, damage, radius);
                Ok(m.with(c))
            }

            "hit_react" => {
                let m = animated(input, "hit_react")?;
                let dir = vec3_kw(&call.args, "dir", Vec3::new(-1.0, 0.0, 0.0))?;
                let strength = f64_kw(&call.args, "strength", 1.0)?;
                let c = generate_hit_react_3d(&m.rig, m.name.clone(), m.duration, m.fps, dir, strength);
                Ok(m.with(c))
            }

            "mirror_clip" => {
                let done = self.finalize_val(input);
                let (rig, src) = match &done {
                    RuntimeVal::ClipBuilder(m) if m.clip.is_some() => clip_of(m, "mirror_clip")?,
                    _ => clip_named(env, name_at(call, 0, "clip")?, "mirror_clip")?,
                };
                let name = new_name(call, || format!("{}_mirrored", src.name))?;
                Ok(Moving::of(Box::new(mirror_gear_3d(rig)), mirror_clip_3d(rig, &src, name)))
            }

            "additive_layer" => {
                let done = self.finalize_val(input);
                let ((rig, base), over) = match &done {
                    RuntimeVal::ClipBuilder(m) if m.clip.is_some() => (clip_of(m, "additive_layer")?, name_at(call, 0, "overlay")?),
                    _ => (clip_named(env, name_at(call, 0, "base")?, "additive_layer")?, name_at(call, 1, "overlay")?),
                };
                let (_, over) = clip_named(env, over, "additive_layer")?;
                let mask = bones(rig, call, get_kw(&call.args, "mask"))?;
                let weight = f64_kw(&call.args, "weight", 1.0)?;
                let name = new_name(call, || format!("{}_{}", base.name, over.name))?;
                Ok(Moving::of(rig.clone(), apply_additive_layer_3d(rig, &base, &over, &mask, weight, name)))
            }

            "root_motion" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "root_motion")?;
                let mode = root_motion_mode(call)?;
                hang_cloth(rig, c);
                apply_root_motion_3d(rig, c, mode);
                Ok(val)
            }

            "event" => {
                let mut val = input;
                let (_, c) = moving_3d(&mut val, "event")?;
                let event = event_of(call)?;
                c.events.push(event);
                Ok(val)
            }

            "tag" => {
                let mut val = input;
                if matches!(&val, RuntimeVal::ClipBuilder(m) if m.clip.is_none() && m.actuates.is_empty()) {
                    return Err("tag() must follow a 3D motion stage such as walk_cycle()".into());
                }
                let (_, clip) = moving_3d(&mut val, "tag")?;
                let tag = name_at(call, 0, "name")?;
                let from = opt_f64(get_kw(&call.args, "from"))?;
                let to = opt_f64(get_kw(&call.args, "to"))?;
                // An ignored argument would silently tag the whole clip.
                if call.args.len() != 1 + usize::from(from.is_some()) + usize::from(to.is_some()) {
                    return Err("tag() takes one name, and from=<seconds> and to=<seconds>".into());
                }
                if !clip.packed_clips.is_empty() && (from.is_some() || to.is_some()) {
                    return Err("tag(): use from/to on each clip before pack_clips(); on a pack, tag() covers every clip whole".into());
                }
                for c in &mut clip.packed_clips {
                    c.add_tag(tag, None, None).map_err(|e| format!("tag(): {e}"))?;
                }
                clip.add_tag(tag, from, to).map_err(|e| format!("tag(): {e}"))?;
                Ok(val)
            }

            "hitbox" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "hitbox")?;
                let hb_name = named(call, "hitbox")?.to_string();
                let bone = either(&call.args, "bone", "parent").map_or(Ok(rig.root), |b| bone(rig, call, b))?;
                let start_time = opt_f64(either(&call.args, "from", "start"))?
                    .unwrap_or(0.0);
                let end_time = opt_f64(either(&call.args, "to", "end"))?
                    .unwrap_or(c.duration);
                let local_offset = opt_vec3(either(&call.args, "at", "offset"))?
                    .unwrap_or(Vec3::ZERO)
                    * sc;
                let radius = length_kw(&call.args, "radius", 0.20, sc)?;
                let damage = f64_kw(&call.args, "damage", 20.0)?;
                let kind = hitbox_kind(call)?;
                c.hitboxes.push(HitboxWindow3D {
                    name: hb_name,
                    kind,
                    bone,
                    local_offset,
                    radius,
                    start_time,
                    end_time,
                    damage,
                });
                Ok(val)
            }

            "pack_clips" => {
                let mut pack = match self.finish_val(input) {
                    RuntimeVal::ClipBuilder(mut m) => {
                        let c = m.clip.take().map_or_else(|| m.stand(), |c| *c);
                        Some((m.rig, c))
                    }
                    _ => None,
                };
                for name in names_of(Some(need_at(call, 0, "clips=[idle, walk, run]")?))? {
                    let (rig, c) = clip_named(env, name, "pack_clips")?;
                    let mut c = c.into_owned();
                    match &mut pack {
                        Some((figure, first)) => {
                            let [of_pack, own] = [&**figure, &**rig].map(|r| r.equipped_props.iter().map(|p| (&*p.name, &*r.links[p.parent.0].name)).collect::<Vec<_>>());
                            self.note_gear(name, &of_pack, &own);
                            // Keep packs one level deep: export and lint read only that far.
                            let inner = std::mem::take(&mut c.packed_clips);
                            first.packed_clips.push(c);
                            first.packed_clips.extend(inner);
                        }
                        None => pack = Some((rig.clone(), c)),
                    }
                }
                let (rig, first) = pack.ok_or("pack_clips(): at least one clip is required")?;
                Ok(Moving::of(rig, first))
            }

            "look_at" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "look_at")?;
                let target = need_at(call, 0, "target=(x,y,z)")?.as_vec3()? * sc;
                let weight = f64_kw(&call.args, "weight", 1.0)?;
                apply_look_at_3d(rig, c, target, weight);
                Ok(val)
            }

            "two_hand_grip" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "two_hand_grip")?;
                let prop = opt_str(get_pos_or_kw(&call.args, 0, "prop"))?;
                let arm = str_kw(&call.args, "arm", "")?;
                apply_two_hand_grip_3d(rig, c, prop, arm);
                Ok(val)
            }

            "jump_arc" => {
                let m = animated(input, "jump_arc")?;
                let height = length_kw(&call.args, "height", 0.65, sc)?;
                let forward = length_kw(&call.args, "forward", 0.60, sc)?;
                let c = generate_jump_arc_3d(&m.rig, m.name.clone(), m.duration, m.fps, height, forward);
                Ok(m.with(c))
            }

            "dodge_roll" => {
                let m = animated(input, "dodge_roll")?;
                let dir = vec3_kw(&call.args, "dir", Vec3::X)?;
                let dist = length_kw(&call.args, "distance", 1.35, sc)?;
                let c = generate_dodge_roll_3d(&m.rig, m.name.clone(), m.duration, m.fps, dir, dist);
                Ok(m.with(c))
            }

            "crouch_walk" => {
                let m = animated(input, "crouch_walk")?;
                if ["leg_L", "leg_R"].iter().any(|side| m.rig.links_with_tag(side).len() < 2) {
                    return Err("crouch_walk() needs two legs, each of two or more bones tagged leg_L or leg_R".into());
                }
                let speed = length_kw(&call.args, "speed", 0.75, sc)?;
                let stride = length_kw(&call.args, "stride", 0.55, sc)?;
                let c = generate_crouch_walk_3d(&m.rig, m.name.clone(), m.fps, speed, stride);
                Ok(m.with(c))
            }

            "strafe_pack" => {
                let m = animated(input, "strafe_pack")?;
                let speed = length_kw(&call.args, "speed", 1.4, sc)?;
                let stride = length_kw(&call.args, "stride", 0.85, sc)?;
                let eight_way = bool_kw(&call.args, "eight_way", false)?;
                let c = generate_strafe_pack_3d(&m.rig, m.name.clone(), m.fps, speed, stride, eight_way);
                Ok(m.with(c))
            }

            "quadruped_gait" => {
                let m = animated(input, "quadruped_gait")?;
                let gait = opt_str(get_pos_or_kw(&call.args, 0, "gait"))?.unwrap_or("gallop");
                let speed = length_kw(&call.args, "speed", 4.2, sc)?;
                let c = generate_quadruped_gait_3d(&m.rig, m.name.clone(), m.duration, m.fps, gait, speed);
                Ok(m.with(c))
            }

            "state_machine" => {
                let mut val = input;
                let (_, c) = moving_3d(&mut val, "state_machine")?;
                let clips = c.all_clips().iter().map(|c| (c.name.clone(), c.looped)).collect();
                c.state_machine = Some(state_machine_of(call, "LocomotionSM", clips)?);
                Ok(val)
            }

            "retarget" => {
                // Supports `dst_rig | retarget(src_clip, foot_lock=true)` OR `retarget(src_clip, to=dst_rig)`
                let src_name = name_at(call, 0, "clip")?;
                let dst_rig = match input {
                    rig @ RuntimeVal::Rig(_) => rig,
                    _ => {
                        let to = need(call, "to")?.as_str()?;
                        env.get(to).cloned().ok_or_else(|| format!("retarget(): 3D target rig '{to}' not found"))?
                    }
                };
                let dst_rig = Box::new(rig_with_bones(dst_rig, "retarget()")?);
                let (src_rig, src_clip) = clip_named(env, src_name, "retarget")?;
                let foot_lock = bool_kw(&call.args, "foot_lock", true)?;
                let name = new_name(call, || format!("{}_retargeted", src_clip.name))?;
                let made = retarget_clip_3d(src_rig, &src_clip, &dst_rig, name, foot_lock);
                Ok(Moving::of(dst_rig, made))
            }

            "foot_lock" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "foot_lock")?;
                let thresh = length_kw(&call.args, "thresh", 0.05, sc)?;
                apply_foot_lock_3d(rig, c, thresh);
                Ok(val)
            }

            "polish_motion" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "polish_motion")?;
                let passes = opt_f64(get_pos_or_kw(&call.args, 0, "passes"))?.unwrap_or(4.0) as usize;
                apply_motion_polish_3d(rig, c, passes);
                Ok(val)
            }

            "ragdoll_death" => {
                let mut val = input;
                let (rig, src) = clip_of(moving(&mut val, "ragdoll_death")?, "ragdoll_death")?;
                let trig = f64_kw(&call.args, "at", 0.15)?;
                let extra_dur = f64_kw(&call.args, "duration", 0.85)?;
                let impulse = vec3_kw(&call.args, "impulse", Vec3::new(-2.8, 0.2, 1.4))?;
                let name = new_name(call, || format!("{}_ragdoll", src.name))?;
                Ok(Moving::of(rig.clone(), generate_ragdoll_death_3d(rig, &src, trig, extra_dur, impulse, name)))
            }

            "pair_scene" => {
                let (rig_a, clip_a) = clip_named(env, name_at(call, 0, "a")?, "pair_scene")?;
                let (rig_b, clip_b) = clip_named(env, name_at(call, 1, "b")?, "pair_scene")?;
                let off_a = point_kw(&call.args, "offset_a", Vec3::new(-0.55, 0.0, 0.0), sc)?;
                let off_b = point_kw(&call.args, "offset_b", Vec3::new(0.65, 0.0, 0.0), sc)?;
                let yaw_a = f64_kw(&call.args, "yaw_a", 0.0)?;
                let yaw_b = f64_kw(&call.args, "yaw_b", 180.0)?;
                let sync_hb = bool_kw(&call.args, "sync_hitbox", true)?;
                let sname = str_kw(&call.args, "name", "pair_scene_3d")?;
                let (rig, clip) = compose_pair_scene_3d(rig_a, &clip_a, off_a, yaw_a, rig_b, &clip_b, off_b, yaw_b, sync_hb, sname);
                Ok(Moving::of(Box::new(rig), clip))
            }

            "blink_cycle" => {
                let mut val = input;
                let (_, c) = moving_3d(&mut val, "blink_cycle")?;
                let interval = f64_kw(&call.args, "interval", 2.6)?;
                let bdur = f64_kw(&call.args, "duration", 0.18)?;
                let phase = f64_kw(&call.args, "phase", 0.25)?;
                apply_blink_cycle_3d(c, interval, bdur, phase);
                Ok(val)
            }

            "lip_sync" => {
                let mut val = input;
                let (_, c) = moving_3d(&mut val, "lip_sync")?;
                let text = name_at(call, 0, "text=\"...\"")?;
                let at = f64_kw(&call.args, "at", 0.05)?;
                let cps = f64_kw(&call.args, "cps", 12.0)?;
                apply_lip_sync_3d(c, text, at, cps);
                Ok(val)
            }

            "clean_mocap" => {
                let mut val = input;
                let Moving { rig, looped, clip, .. } = moving(&mut val, "clean_mocap")?;
                let mut cfg = CleanMocapConfig::default();
                if let Some(d) = opt_f64(get_kw(&call.args, "denoise"))? {
                    cfg.denoise_passes = (d.max(0.0) as usize).min(12);
                }
                if let Some(fl) = opt_bool(get_kw(&call.args, "foot_lock"))? {
                    cfg.lock_feet = fl;
                }
                if let Some(ft) = opt_f64(get_kw(&call.args, "foot_thresh"))? {
                    cfg.foot_thresh_m = (ft * sc).clamp(0.005, 0.20);
                }
                if let Some(gz) = opt_f64(get_kw(&call.args, "ground_z"))? {
                    cfg.ground_z = Some(gz * sc);
                }
                if let Some(lb) = opt_bool(get_kw(&call.args, "loop_blend"))? {
                    cfg.make_loop = lb;
                }
                if let Some(c) = clip {
                    clean_mocap_3d(rig, c, cfg);
                    *looped = c.looped;
                }
                Ok(val)
            }

            "stepped" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "stepped")?;
                let target_fps = opt_f64(get_pos_or_kw(&call.args, 0, "fps"))?.unwrap_or(12.0);
                let keep_root_smooth = bool_kw(&call.args, "keep_root_smooth", true)?;
                hang_cloth(rig, c);
                apply_stepped_3d(rig, c, target_fps, keep_root_smooth);
                Ok(val)
            }

            "squash_stretch" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "squash_stretch")?;
                let amount = opt_f64(get_pos_or_kw(&call.args, 0, "amount"))?.unwrap_or(0.22);
                let at = opt_f64(get_kw(&call.args, "at"))?;
                let window = f64_kw(&call.args, "window", 0.22)?;
                let ids = bones(rig, call, get_kw(&call.args, "bones"))?;
                let bones: Vec<String> = ids.iter().map(|b| rig.links[b.0].name.clone()).collect();
                apply_squash_stretch_3d(rig, c, &bones, amount, at, window);
                Ok(val)
            }

            "hitstop" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "hitstop")?;
                let at = opt_f64(get_pos_or_kw(&call.args, 0, "at"))?.unwrap_or(c.duration * 0.35);
                let frames = f64_kw(&call.args, "frames", 3.0)?
                    .max(1.0) as usize;
                let shake = length_kw(&call.args, "shake", 0.015, sc)?;
                hang_cloth(rig, c);
                apply_hitstop_3d(c, at, frames, shake);
                Ok(val)
            }

            "jiggle_bone" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "jiggle_bone")?;
                let mut ids = bones(rig, call, get_pos_or_kw(&call.args, 0, "bone"))?;
                ids.extend(bones(rig, call, get_kw(&call.args, "bones"))?);
                let bones: Vec<String> = ids.iter().map(|b| rig.links[b.0].name.clone()).collect();
                let stiffness = f64_kw(&call.args, "stiffness", 75.0)?;
                let damping = f64_kw(&call.args, "damping", 5.5)?;
                let amp = f64_kw(&call.args, "amp", 0.45)?;
                let gravity = f64_kw(&call.args, "gravity", 0.0)?;
                apply_jiggle_bone_3d(rig, c, &bones, stiffness, damping, amp, gravity);
                Ok(val)
            }

            "groom_curves" => {
                let mut rig = rig_with_bones(input, "groom_curves()")?;
                let name = named(call, "hair_groom")?.to_string();
                let attach_name = str_kw(&call.args, "attach", "head")?;
                let attach_id = rig
                    .link_id(attach_name)
                    .or_else(|| rig.link_id("head"))
                    .or_else(|| rig.link_id("chest"))
                    .unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let default_scalp = rig.links[attach_id.0]
                    .bone_tail_local
                    .map(|tail| attach_tf.transform_point(tail * 0.55))
                    .unwrap_or(attach_tf.pos + Vec3::new(0.0, 0.0, 0.08));
                let scalp = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(default_scalp);
                let scalp_r = length_kw(&call.args, "radius", 0.09, sc)?;
                let length = length_kw(&call.args, "length", 0.42, sc)?;
                let guides = count_kw(&call.args, "guides", 8, 1_000)?;
                let strands = count_kw(&call.args, "strands", 48, 100_000)?;
                let cvs = count_kw(&call.args, "cvs", 6, 100)?;
                let clump = f64_kw(&call.args, "clump", 0.45)?;
                let width_root = length_kw(&call.args, "width_root", 0.008, sc)?;
                let width_tip = length_kw(&call.args, "width_tip", 0.001, sc)?;
                let color = rgba_kw(&call.args, Vec3::new(0.24, 0.16, 0.10))?;
                rig.grooms.retain(|g| g.name != name);
                rig.grooms.push(GroomCurves3D::make_groom_3d(
                    name,
                    attach_id,
                    attach_tf,
                    scalp,
                    scalp_r,
                    length,
                    guides,
                    strands,
                    cvs,
                    clump,
                    width_root,
                    width_tip,
                    color,
                    ClothMaterial::hair(),
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "shutter" => {
                let mut val = input;
                let (_, c) = moving_3d(&mut val, "shutter")?;
                let subframes = opt_f64(get_pos_or_kw(&call.args, 0, "subframes"))?.unwrap_or(3.0)
                    .clamp(1.0, 9.0) as usize;
                let open = f64_kw(&call.args, "open", -0.25)?;
                let close = f64_kw(&call.args, "close", 0.25)?;
                c.shutter = Some((subframes, open, close));
                Ok(val)
            }
            other => Err(format!("unknown 3D gamedev operator '{other}'")),
        }
    }
}

/// The clip of `m` and its figure.
pub(crate) fn clip_of<'a>(m: &'a Moving, op: &str) -> Result<(&'a Box<RigGraph>, Cow<'a, Clip>), String> {
    m.clip.as_deref().map(|c| (&m.rig, Cow::Borrowed(c))).ok_or_else(|| format!("{op}() must follow a 3D clip stage"))
}

/// Move the garments and hair of a clip, and of the clips packed in it, by `cfg` from now on.
fn blow(rig: &RigGraph, clip: &mut Clip, cfg: &ClothSim3DConfig) {
    clip.cloth_sim = Some(cfg.clone());
    // It moves them at every frame, also where stepped() or hitstop() before it held them.
    clip.holds.clear();
    clip.cloth_tracks.clear();
    clip.groom_tracks.clear();
    hang_cloth(rig, clip);
    clip.packed_clips.iter_mut().for_each(|c| blow(rig, c, cfg));
}

/// The name of a clip made from another.
#[inline(never)]
pub(crate) fn new_name(call: &CallExpr, default: impl FnOnce() -> String) -> Result<String, String> {
    Ok(opt_str(get_kw(&call.args, "name"))?.map_or_else(default, str::to_string))
}

/// The link that a garment hangs from, or the root, with its rest pose.
#[inline(never)]
fn attached(rig: &RigGraph, name: Option<&Value>, default: Option<&str>) -> Result<(LinkId, Transform), String> {
    let id = opt_str(name)?.or(default).and_then(|n| rig.link_id(n)).unwrap_or(rig.root);
    Ok((id, rig.links[id.0].rest_world))
}

#[inline(never)]
pub(crate) fn rgba_kw(args: &[Arg], default: Vec3) -> Result<[f32; 4], String> {
    let c = vec3_kw(args, "color", default)?;
    Ok([c.x as f32, c.y as f32, c.z as f32, 1.0])
}

#[inline(never)]
pub(crate) fn material_kw(args: &[Arg], default: &str) -> Result<ClothMaterial, String> {
    Ok(ClothMaterial::from_preset(opt_str(either(args, "material", "preset"))?.unwrap_or(default)))
}

/// The settings of cloth_sim() that are alike in 2D and 3D.
#[inline(never)]
pub(crate) fn sim_kw(args: &[Arg], gust: &mut f64, gust_hz: &mut f64, substeps: &mut usize, iterations: &mut usize, collide_body: &mut bool) -> Result<(), String> {
    *gust = f64_kw(args, "gust", *gust)?;
    *gust_hz = f64_kw(args, "gust_hz", *gust_hz)?;
    *substeps = (f64_kw(args, "substeps", *substeps as f64)? as usize).clamp(1, 32);
    *iterations = (f64_kw(args, "iterations", *iterations as f64)? as usize).clamp(1, 24);
    *collide_body = bool_kw(args, "collide_body", *collide_body)?;
    Ok(())
}

#[inline(never)]
pub(crate) fn root_motion_mode(call: &CallExpr) -> Result<RootMotionMode, String> {
    match opt_str(get_pos_or_kw(&call.args, 0, "mode"))? {
        None | Some("extract") => Ok(RootMotionMode::Extract),
        Some("in_place") | Some("inplace") => Ok(RootMotionMode::InPlace),
        Some("none") => Ok(RootMotionMode::None),
        Some(o) => Err(format!("invalid root_motion mode '{o}'")),
    }
}

#[inline(never)]
pub(crate) fn event_of(call: &CallExpr) -> Result<AnimEvent, String> {
    Ok(AnimEvent {
        time: time_of(call)?,
        name: name_at(call, 0, "name")?.to_string(),
        value: opt_str(get_kw(&call.args, "value"))?.map(str::to_string),
    })
}

#[inline(never)]
pub(crate) fn time_of(call: &CallExpr) -> Result<f64, String> {
    either(&call.args, "at", "time").ok_or_else(|| format!("{}() requires at=<seconds>", call.name))?.as_f64()
}

#[inline(never)]
pub(crate) fn hitbox_kind(call: &CallExpr) -> Result<HitboxKind, String> {
    match opt_str(get_kw(&call.args, "kind"))? {
        None | Some("hitbox") | Some("attack") => Ok(HitboxKind::Hitbox),
        Some("hurtbox") => Ok(HitboxKind::Hurtbox),
        Some("iframe") | Some("i_frame") | Some("invuln") => Ok(HitboxKind::IFrame),
        Some(o) => Err(format!("invalid hitbox kind '{o}'")),
    }
}

/// The state machine over a pack of clips, each given by its name and whether it loops.
#[inline(never)]
pub(crate) fn state_machine_of(call: &CallExpr, default_name: &str, clips: Vec<(String, bool)>) -> Result<StateMachineSpec, String> {
    let entry = opt_str(get_kw(&call.args, "entry"))?.map_or_else(|| clips[0].0.clone(), str::to_string);
    let states = clips.into_iter().enumerate().map(|(i, (name, looped))| StateNodeSpec {
        clip_name: name.clone(),
        name,
        looped,
        position: [180.0 * (i as f32), if i % 2 == 0 { 0.0 } else { 120.0 }],
    });
    let mut transitions = Vec::new();
    if let Some(list) = get_kw(&call.args, "transitions") {
        for item in list.as_list()? {
            let tup = match item {
                Value::Tuple(t) if (2..=5).contains(&t.len()) => t,
                _ => return Err(format!("state_machine(): transitions=[(\"from\", \"to\", blend, \"condition\", exit_time), ...], got {item:?}")),
            };
            transitions.push(StateTransitionSpec {
                from: tup[0].as_str()?.to_string(),
                to: tup[1].as_str()?.to_string(),
                blend_s: opt_f64(tup.get(2))?.unwrap_or(0.15),
                condition: opt_str(tup.get(3))?.unwrap_or("").to_string(),
                exit_time: opt_f64(tup.get(4))?,
            });
        }
    }
    Ok(StateMachineSpec {
        name: str_kw(&call.args, "name", default_name)?.to_string(),
        entry_state: entry,
        states: states.collect(),
        transitions,
    })
}
