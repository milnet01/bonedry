//! 3D Cloth, Combat, Traversal, Quadruped, Ragdoll, Synced Duel, Facial, Retarget & State-Machine DSL Dispatch.

use crate::engine::{
    bool_kw, count_kw, f64_kw, forward_kw, get_kw, get_pos_or_kw, hang_cloth, opt_bool, opt_f64,
    opt_str, opt_vec3, rig_with_bones, str_kw, vec3_kw, BoneDryEngine, RuntimeVal, MAX_CLOTH_SIDE,
};
use bonedry_core::dsl::{CallExpr, Value};
use bonedry_core::{
    AnimEvent, Clip, ClothGarment3D, ClothMaterial, GroomCurves3D, HitboxKind, HitboxWindow3D,
    RigGraph, RootMotionMode, StateMachineSpec, StateNodeSpec, StateTransitionSpec, Vec3,
};
use bonedry_motion::{
    apply_additive_layer_3d, apply_blink_cycle_3d, apply_foot_lock_3d, apply_hitstop_3d,
    apply_jiggle_bone_3d, apply_lip_sync_3d, apply_look_at_3d, apply_motion_polish_3d,
    apply_root_motion_3d, apply_squash_stretch_3d, apply_stepped_3d, apply_two_hand_grip_3d,
    clean_mocap_3d, compose_pair_scene_3d, generate_actuate, generate_crouch_walk_3d,
    generate_dodge_roll_3d, generate_hit_react_3d, generate_idle_breathe_3d, generate_jump_arc_3d,
    generate_quadruped_gait_3d, generate_ragdoll_death_3d, generate_run_cycle_3d,
    generate_strafe_pack_3d, generate_swing_attack_3d, mirror_clip_3d, retarget_clip_3d,
    CleanMocapConfig,
};
use bonedry_solve::{simulate_cloth_3d, simulate_grooms_3d, ClothSim3DConfig, XpbdConfig};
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
    #[inline(never)]
    pub(crate) fn eval_gamedev_call_3d(
        &self,
        call: &CallExpr,
        input: RuntimeVal,
        env: &HashMap<String, RuntimeVal>,
        sc: f64,
    ) -> Result<RuntimeVal, String> {
        let units_scale = &sc;
        match call.name.as_str() {
            "cloth_cape" => {
                let mut rig = rig_with_bones(input, "cloth_cape()")?;
                let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("cape")
                    .to_string();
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
                let sc = *units_scale;
                let collar = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(default_collar);
                let width_top = opt_f64(get_kw(&call.args, "width_top").or_else(|| get_kw(&call.args, "width")))?
                    .unwrap_or(0.36)
                    * sc;
                let width_bottom = opt_f64(get_kw(&call.args, "width_bottom").or_else(|| get_kw(&call.args, "flare")))?
                    .unwrap_or(width_top * 1.65)
                    * sc;
                let length = f64_kw(&call.args, "length", 0.95)?
                    * sc;
                let cols = count_kw(&call.args, "cols", 7, MAX_CLOTH_SIDE)?;
                let rows = count_kw(&call.args, "rows", 10, MAX_CLOTH_SIDE)?;
                let col_v = vec3_kw(&call.args, "color", Vec3::new(0.76, 0.16, 0.18))?;
                let mat_name = opt_str(get_kw(&call.args, "material").or_else(|| get_kw(&call.args, "preset")))?
                    .unwrap_or("cape");
                let mut mat = ClothMaterial::from_preset(mat_name);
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
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    mat,
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_skirt" => {
                let mut rig = rig_with_bones(input, "cloth_skirt()")?;
                let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("skirt")
                    .to_string();
                let attach_name = str_kw(&call.args, "attach", "pelvis")?;
                let attach_id = rig.link_id(attach_name).unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let sc = *units_scale;
                let waist = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(attach_tf.pos);
                let radius = f64_kw(&call.args, "radius", 0.17)?
                    * sc;
                let flare = f64_kw(&call.args, "flare", radius * 1.9)?
                    * sc;
                let length = f64_kw(&call.args, "length", 0.48)?
                    * sc;
                let around = if get_kw(&call.args, "segs").is_some() { "segs" } else { "cols" };
                let segs = count_kw(&call.args, around, 16, MAX_CLOTH_SIDE)?;
                let rows = count_kw(&call.args, "rows", 7, MAX_CLOTH_SIDE)?;
                let col_v = vec3_kw(&call.args, "color", Vec3::new(0.24, 0.44, 0.78))?;
                let mat_name = opt_str(get_kw(&call.args, "material").or_else(|| get_kw(&call.args, "preset")))?
                    .unwrap_or("cotton");
                let mat = ClothMaterial::from_preset(mat_name);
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
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    mat,
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_panel" => {
                let mut rig = rig_with_bones(input, "cloth_panel()")?;
                let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("banner")
                    .to_string();
                let attach_name = str_kw(&call.args, "attach", &rig.links[rig.root.0].name)?
                    .to_string();
                let attach_id = rig.link_id(&attach_name).unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let sc = *units_scale;
                let at = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(attach_tf.pos + Vec3::new(0.0, 0.0, 1.0));
                let width = f64_kw(&call.args, "width", 0.6)?
                    * sc;
                let height = opt_f64(get_kw(&call.args, "height").or_else(|| get_kw(&call.args, "length")))?
                    .unwrap_or(0.8)
                    * sc;
                let cols = count_kw(&call.args, "cols", 8, MAX_CLOTH_SIDE)?;
                let rows = count_kw(&call.args, "rows", 10, MAX_CLOTH_SIDE)?;
                let col_v = vec3_kw(&call.args, "color", Vec3::new(0.86, 0.62, 0.18))?;
                let mat_name = opt_str(get_kw(&call.args, "material").or_else(|| get_kw(&call.args, "preset")))?
                    .unwrap_or("cotton");
                let mat = ClothMaterial::from_preset(mat_name);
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
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    mat,
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_hair" => {
                let mut rig = rig_with_bones(input, "cloth_hair()")?;
                let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("ponytail")
                    .to_string();
                let attach_name = str_kw(&call.args, "attach", "head")?
                    .to_string();
                let attach_id = rig.link_id(&attach_name).unwrap_or(rig.root);
                let attach_tf = rig.links[attach_id.0].rest_world;
                let sc = *units_scale;
                let root_w = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(attach_tf.pos + Vec3::new(-0.08 * sc, 0.0, 0.06 * sc));
                let width = f64_kw(&call.args, "width", 0.14)?
                    * sc;
                let length = f64_kw(&call.args, "length", 0.45)?
                    * sc;
                let cols = count_kw(&call.args, "cols", 4, MAX_CLOTH_SIDE)?;
                let rows = count_kw(&call.args, "rows", 7, MAX_CLOTH_SIDE)?;
                let col_v = vec3_kw(&call.args, "color", Vec3::new(0.24, 0.16, 0.10))?;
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
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    ClothMaterial::hair(),
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "cloth_sim" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    mut clip,
                } = input
                else {
                    return Err("cloth_sim() must follow a 3D clip stage".into());
                };
                if clip.is_none() && !actuates.is_empty() {
                    clip = Some(Box::new(generate_actuate(
                        &rig,
                        name.clone(),
                        duration,
                        fps,
                        looped,
                        &actuates,
                        XpbdConfig::default(),
                    )));
                }
                let mut cfg = ClothSim3DConfig::default();
                if let Some(g) = opt_vec3(get_kw(&call.args, "gravity"))? {
                    cfg.gravity = g;
                }
                if let Some(w) = opt_vec3(get_kw(&call.args, "wind"))? {
                    cfg.wind = w;
                }
                if let Some(ga) = opt_f64(get_kw(&call.args, "gust"))? {
                    cfg.gust_amp = ga;
                }
                if let Some(gh) = opt_f64(get_kw(&call.args, "gust_hz"))? {
                    cfg.gust_hz = gh;
                }
                if let Some(s) = opt_f64(get_kw(&call.args, "substeps"))? {
                    cfg.substeps = (s as usize).clamp(1, 32);
                }
                if let Some(it) = opt_f64(get_kw(&call.args, "iterations"))? {
                    cfg.iterations = (it as usize).clamp(1, 24);
                }
                if let Some(cb) = opt_bool(get_kw(&call.args, "collide_body"))? {
                    cfg.collide_body = cb;
                }
                if let Some(ref mut c) = clip {
                    if !rig.cloths.is_empty() {
                        simulate_cloth_3d(&rig, c, &cfg);
                    }
                    if !rig.grooms.is_empty() {
                        c.groom_tracks = simulate_grooms_3d(&rig, c, &cfg);
                    }
                    c.cloth_sim = Some(cfg);
                }
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    looped,
                    actuates,
                    clip,
                })
            }

            "idle_breathe" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    ..
                } = input
                else {
                    return Err("idle_breathe() must follow animate()".into());
                };
                let amp = f64_kw(&call.args, "amp", 1.0)?;
                let c = generate_idle_breathe_3d(&rig, name.clone(), duration, fps, amp);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(c)),
                })
            }

            "run_cycle" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    fps,
                    ..
                } = input
                else {
                    return Err("run_cycle() must follow animate()".into());
                };
                let speed = f64_kw(&call.args, "speed", 3.2)?;
                let stride = f64_kw(&call.args, "stride", 1.25)?
                    * sc;
                let c = generate_run_cycle_3d(&rig, name.clone(), fps, speed, stride, forward_kw(&call.args, "run_cycle")?);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(c)),
                })
            }

            "swing_attack" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    ..
                } = input
                else {
                    return Err("swing_attack() must follow animate()".into());
                };
                let arm = str_kw(&call.args, "arm", "right")?;
                let damage = f64_kw(&call.args, "damage", 25.0)?;
                let radius = f64_kw(&call.args, "radius", 0.22)?
                    * sc;
                let c = generate_swing_attack_3d(&rig, name.clone(), duration, fps, arm, damage, radius);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(c)),
                })
            }

            "hit_react" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    ..
                } = input
                else {
                    return Err("hit_react() must follow animate()".into());
                };
                let dir = vec3_kw(&call.args, "dir", Vec3::new(-1.0, 0.0, 0.0))?;
                let strength = f64_kw(&call.args, "strength", 1.0)?;
                let c = generate_hit_react_3d(&rig, name.clone(), duration, fps, dir, strength);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(c)),
                })
            }

            "mirror_clip" => {
                let finalized = self.finalize_val(input);
                let (rig, src_clip) = match finalized {
                    RuntimeVal::ClipBuilder {
                        rig,
                        clip: Some(c),
                        ..
                    } => (rig, c),
                    _ => {
                        let cname = get_pos_or_kw(&call.args, 0, "clip")
                            .ok_or("mirror_clip() requires a clip input or clip variable name")?
                            .as_str()?;
                        match env.get(cname) {
                            Some(RuntimeVal::ClipBuilder {
                                rig,
                                clip: Some(c),
                                ..
                            }) => (rig.clone(), c.clone()),
                            _ => return Err(format!("mirror_clip(): 3D clip '{cname}' not found")),
                        }
                    }
                };
                let out_name = opt_str(get_kw(&call.args, "name"))?
                    .map(ToOwned::to_owned)
                    .unwrap_or_else(|| format!("{}_mirrored", src_clip.name));
                let mirrored = mirror_clip_3d(&rig, &src_clip, out_name.clone());
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: out_name,
                    duration: mirrored.duration,
                    fps: mirrored.fps,
                    looped: mirrored.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(mirrored)),
                })
            }

            "additive_layer" => {
                let finalized = self.finalize_val(input);
                let (rig, base_clip, overlay_clip) = match finalized {
                    RuntimeVal::ClipBuilder {
                        rig,
                        clip: Some(base_c),
                        ..
                    } => {
                        let ov_name = get_pos_or_kw(&call.args, 0, "overlay")
                            .ok_or("additive_layer() requires overlay clip name")?
                            .as_str()?;
                        let ov_c = match env.get(ov_name) {
                            Some(RuntimeVal::ClipBuilder { clip: Some(c), .. }) => c.clone(),
                            _ => return Err(format!("additive_layer(): 3D clip '{ov_name}' not found")),
                        };
                        (rig, base_c, ov_c)
                    }
                    _ => {
                        let base_name = get_pos_or_kw(&call.args, 0, "base")
                            .ok_or("additive_layer() requires base clip name")?
                            .as_str()?;
                        let ov_name = get_pos_or_kw(&call.args, 1, "overlay")
                            .ok_or("additive_layer() requires overlay clip name")?
                            .as_str()?;
                        let (rig, base_c) = match env.get(base_name) {
                            Some(RuntimeVal::ClipBuilder {
                                rig,
                                clip: Some(c),
                                ..
                            }) => (rig.clone(), c.clone()),
                            _ => return Err(format!("additive_layer(): 3D clip '{base_name}' not found")),
                        };
                        let ov_c = match env.get(ov_name) {
                            Some(RuntimeVal::ClipBuilder { clip: Some(c), .. }) => c.clone(),
                            _ => return Err(format!("additive_layer(): 3D clip '{ov_name}' not found")),
                        };
                        (rig, base_c, ov_c)
                    }
                };
                let mask_names: Vec<String> = match get_kw(&call.args, "mask") {
                    Some(v) => v
                        .as_list()?
                        .iter()
                        .map(|x| x.as_str().map(ToOwned::to_owned))
                        .collect::<Result<Vec<_>, _>>()?,
                    None => Vec::new(),
                };
                let mut mask_ids = Vec::with_capacity(mask_names.len());
                for bn in &mask_names {
                    if let Some(lid) = rig.link_id(bn) {
                        mask_ids.push(lid);
                    } else {
                        return Err(format!("additive_layer(): unknown bone '{bn}'"));
                    }
                }
                let weight = f64_kw(&call.args, "weight", 1.0)?;
                let out_name = opt_str(get_kw(&call.args, "name"))?
                    .map(ToOwned::to_owned)
                    .unwrap_or_else(|| format!("{}_{}", base_clip.name, overlay_clip.name));
                let layered = apply_additive_layer_3d(
                    &rig,
                    &base_clip,
                    &overlay_clip,
                    &mask_ids,
                    weight,
                    out_name.clone(),
                );
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: out_name,
                    duration: layered.duration,
                    fps: layered.fps,
                    looped: layered.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(layered)),
                })
            }

            "root_motion" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, clip, .. } = &mut val else {
                    return Err("root_motion() must follow a 3D clip stage".into());
                };
                let mode = match opt_str(get_pos_or_kw(&call.args, 0, "mode"))?
                {
                    None | Some("extract") => RootMotionMode::Extract,
                    Some("in_place") | Some("inplace") => RootMotionMode::InPlace,
                    Some("none") => RootMotionMode::None,
                    Some(o) => return Err(format!("invalid root_motion mode '{o}'")),
                };
                if let Some(c) = clip {
                    hang_cloth(rig, c);
                    apply_root_motion_3d(rig, c, mode);
                }
                Ok(val)
            }

            "event" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { clip, .. } = &mut val else {
                    return Err("event() must follow a 3D clip stage".into());
                };
                let time = get_kw(&call.args, "at")
                    .or_else(|| get_kw(&call.args, "time"))
                    .ok_or("event() requires at=<seconds>")?
                    .as_f64()?;
                let ev_name = get_pos_or_kw(&call.args, 0, "name")
                    .ok_or("event() requires name")?
                    .as_str()?
                    .to_string();
                let value = get_kw(&call.args, "value")
                    .map(|v| v.as_str().map(ToOwned::to_owned))
                    .transpose()?;
                if let Some(c) = clip {
                    c.events.push(AnimEvent {
                        time,
                        name: ev_name,
                        value,
                    });
                }
                Ok(val)
            }

            "tag" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { clip: Some(clip), .. } = &mut val else {
                    return Err("tag() must follow a 3D motion stage such as walk_cycle()".into());
                };
                let tag = get_pos_or_kw(&call.args, 0, "name").ok_or("tag() requires a tag name")?.as_str()?;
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
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, duration, clip, .. } = &mut val else {
                    return Err("hitbox() must follow a 3D clip stage".into());
                };
                let hb_name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("hitbox")
                    .to_string();
                let bone_name = opt_str(get_kw(&call.args, "bone").or_else(|| get_kw(&call.args, "parent")))?
                    .unwrap_or(&rig.links[rig.root.0].name)
                    .to_string();
                let bone = rig
                    .link_id(&bone_name)
                    .ok_or_else(|| format!("hitbox '{hb_name}': unknown bone '{bone_name}'"))?;
                let start_time = opt_f64(get_kw(&call.args, "from").or_else(|| get_kw(&call.args, "start")))?
                    .unwrap_or(0.0);
                let end_time = opt_f64(get_kw(&call.args, "to").or_else(|| get_kw(&call.args, "end")))?
                    .unwrap_or(*duration);
                let local_offset = opt_vec3(get_kw(&call.args, "at").or_else(|| get_kw(&call.args, "offset")))?
                    .unwrap_or(Vec3::ZERO)
                    * sc;
                let radius = f64_kw(&call.args, "radius", 0.20)?
                    * sc;
                let damage = f64_kw(&call.args, "damage", 20.0)?;
                let kind = match opt_str(get_kw(&call.args, "kind"))? {
                    None | Some("hitbox") | Some("attack") => HitboxKind::Hitbox,
                    Some("hurtbox") => HitboxKind::Hurtbox,
                    Some("iframe") | Some("i_frame") | Some("invuln") => HitboxKind::IFrame,
                    Some(o) => return Err(format!("invalid hitbox kind '{o}'")),
                };
                if let Some(c) = clip {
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
                }
                Ok(val)
            }

            "pack_clips" => {
                let finalized = self.finish_val(input);
                let list_val = get_pos_or_kw(&call.args, 0, "clips")
                    .ok_or("pack_clips() requires a list of clips, e.g. pack_clips([idle, walk, run])")?
                    .as_list()?;
                let mut gathered: Vec<(RigGraph, Clip)> = Vec::new();
                if let RuntimeVal::ClipBuilder {
                    rig,
                    clip: Some(c),
                    ..
                } = finalized
                {
                    gathered.push((*rig, *c));
                }
                for item in list_val {
                    let cname = item.as_str()?;
                    match env.get(cname) {
                        Some(RuntimeVal::ClipBuilder {
                            rig,
                            clip: Some(c),
                            ..
                        }) => gathered.push(((**rig).clone(), (**c).clone())),
                        _ => return Err(format!("pack_clips(): 3D clip '{cname}' not found")),
                    }
                }
                if gathered.is_empty() {
                    return Err("pack_clips(): at least one clip is required".into());
                }
                let (rig, mut primary) = gathered.remove(0);
                // Keep packs one level deep: export and lint read only that far.
                for (_, mut extra) in gathered {
                    let inner = std::mem::take(&mut extra.packed_clips);
                    primary.packed_clips.push(extra);
                    primary.packed_clips.extend(inner);
                }
                let pname = primary.name.clone();
                let pdur = primary.duration;
                let pfps = primary.fps;
                let ploop = primary.looped;
                Ok(RuntimeVal::ClipBuilder {
                    rig: Box::new(rig),
                    name: pname,
                    duration: pdur,
                    fps: pfps,
                    looped: ploop,
                    actuates: Vec::new(),
                    clip: Some(Box::new(primary)),
                })
            }

            "look_at" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, clip, .. } = &mut val else {
                    return Err("look_at() must follow a 3D clip stage".into());
                };
                let target = get_pos_or_kw(&call.args, 0, "target")
                    .ok_or("look_at() requires target=(x,y,z)")?
                    .as_vec3()?
                    * sc;
                let weight = f64_kw(&call.args, "weight", 1.0)?;
                if let Some(c) = clip {
                    apply_look_at_3d(rig, c, target, weight);
                }
                Ok(val)
            }

            "two_hand_grip" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, clip, .. } = &mut val else {
                    return Err("two_hand_grip() must follow a 3D clip stage".into());
                };
                let prop = opt_str(get_pos_or_kw(&call.args, 0, "prop"))?;
                let arm = str_kw(&call.args, "arm", "left")?;
                if let Some(c) = clip {
                    apply_two_hand_grip_3d(rig, c, prop, arm);
                }
                Ok(val)
            }

            "jump_arc" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    ..
                } = input
                else {
                    return Err("jump_arc() must follow animate()".into());
                };
                let height = f64_kw(&call.args, "height", 0.65)?
                    * sc;
                let forward = f64_kw(&call.args, "forward", 0.60)?
                    * sc;
                let c = generate_jump_arc_3d(&rig, name.clone(), duration, fps, height, forward);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(c)),
                })
            }

            "dodge_roll" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    ..
                } = input
                else {
                    return Err("dodge_roll() must follow animate()".into());
                };
                let dir = vec3_kw(&call.args, "dir", Vec3::X)?;
                let dist = f64_kw(&call.args, "distance", 1.35)?
                    * sc;
                let c = generate_dodge_roll_3d(&rig, name.clone(), duration, fps, dir, dist);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(c)),
                })
            }

            "crouch_walk" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    fps,
                    ..
                } = input
                else {
                    return Err("crouch_walk() must follow animate()".into());
                };
                if ["leg_L", "leg_R"].iter().any(|side| rig.links_with_tag(side).len() < 2) {
                    return Err("crouch_walk() needs two legs, each of two or more bones tagged leg_L or leg_R".into());
                }
                let speed = f64_kw(&call.args, "speed", 0.75)?;
                let stride = f64_kw(&call.args, "stride", 0.55)?
                    * sc;
                let c = generate_crouch_walk_3d(&rig, name.clone(), fps, speed, stride);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(c)),
                })
            }

            "strafe_pack" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    fps,
                    ..
                } = input
                else {
                    return Err("strafe_pack() must follow animate()".into());
                };
                let speed = f64_kw(&call.args, "speed", 1.4)?;
                let stride = f64_kw(&call.args, "stride", 0.85)?
                    * sc;
                let eight_way = bool_kw(&call.args, "eight_way", false)?;
                let c = generate_strafe_pack_3d(&rig, name.clone(), fps, speed, stride, eight_way);
                let pname = c.name.clone();
                let pdur = c.duration;
                let ploop = c.looped;
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: pname,
                    duration: pdur,
                    fps,
                    looped: ploop,
                    actuates: Vec::new(),
                    clip: Some(Box::new(c)),
                })
            }

            "quadruped_gait" => {
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration,
                    fps,
                    ..
                } = input
                else {
                    return Err("quadruped_gait() must follow animate()".into());
                };
                let gait = opt_str(get_pos_or_kw(&call.args, 0, "gait"))?.unwrap_or("gallop");
                let speed = f64_kw(&call.args, "speed", 4.2)?;
                let c = generate_quadruped_gait_3d(&rig, name.clone(), duration, fps, gait, speed);
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    duration: c.duration,
                    fps,
                    looped: c.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(c)),
                })
            }

            "state_machine" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { clip, .. } = &mut val else {
                    return Err("state_machine() must follow a 3D clip/pack stage".into());
                };
                let sm_name = str_kw(&call.args, "name", "LocomotionSM")?
                    .to_string();
                if let Some(c) = clip {
                    let all = c.all_clips();
                    let states: Vec<StateNodeSpec> = all
                        .iter()
                        .enumerate()
                        .map(|(i, cl)| StateNodeSpec {
                            name: cl.name.clone(),
                            clip_name: cl.name.clone(),
                            looped: cl.looped,
                            position: [180.0 * (i as f32), if i % 2 == 0 { 0.0 } else { 120.0 }],
                        })
                        .collect();
                    let entry = opt_str(get_kw(&call.args, "entry"))?
                        .map(ToOwned::to_owned)
                        .unwrap_or_else(|| {
                            states
                                .first()
                                .map(|s| s.name.clone())
                                .unwrap_or_else(|| c.name.clone())
                        });
                    let mut transitions = Vec::new();
                    if let Some(tlist) = get_kw(&call.args, "transitions") {
                        for item in tlist.as_list()? {
                            if let Value::Tuple(tup) = item {
                                if tup.len() >= 2 {
                                    let from = tup[0].as_str()?.to_string();
                                    let to = tup[1].as_str()?.to_string();
                                    let blend_s = tup.get(2).and_then(|v| v.as_f64().ok()).unwrap_or(0.15);
                                    let cond = tup
                                        .get(3)
                                        .and_then(|v| v.as_str().ok())
                                        .unwrap_or("")
                                        .to_string();
                                    let exit_time = tup.get(4).and_then(|v| v.as_f64().ok());
                                    transitions.push(StateTransitionSpec {
                                        from,
                                        to,
                                        blend_s,
                                        condition: cond,
                                        exit_time,
                                    });
                                }
                            }
                        }
                    }
                    c.state_machine = Some(StateMachineSpec {
                        name: sm_name,
                        entry_state: entry,
                        states,
                        transitions,
                    });
                }
                Ok(val)
            }

            "retarget" => {
                // Supports `dst_rig | retarget(src_clip, foot_lock=true)` OR `retarget(src_clip, to=dst_rig)`
                let (dst_rig, src_name) = match input {
                    RuntimeVal::Rig(r) => {
                        let sn = get_pos_or_kw(&call.args, 0, "clip")
                            .ok_or("retarget() requires source clip variable name")?
                            .as_str()?;
                        (r, sn)
                    }
                    _ => {
                        let sn = get_pos_or_kw(&call.args, 0, "clip")
                            .ok_or("retarget() requires source clip variable name")?
                            .as_str()?;
                        let dn = get_kw(&call.args, "to")
                            .ok_or("retarget() requires destination rig (pipe `dst_rig | retarget(clip)` or `to=dst_rig`)")?
                            .as_str()?;
                        let r = match env.get(dn) {
                            Some(RuntimeVal::Rig(r)) => r.clone(),
                            _ => return Err(format!("retarget(): 3D target rig '{dn}' not found")),
                        };
                        (r, sn)
                    }
                };
                let dst_rig = rig_with_bones(RuntimeVal::Rig(dst_rig), "retarget()")?;
                let (src_rig, src_clip) = match env.get(src_name) {
                    Some(RuntimeVal::ClipBuilder { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                    _ => return Err(format!("retarget(): 3D source clip '{src_name}' not found")),
                };
                let foot_lock = bool_kw(&call.args, "foot_lock", true)?;
                let out_name = opt_str(get_kw(&call.args, "name"))?
                    .map(ToOwned::to_owned)
                    .unwrap_or_else(|| format!("{}_retargeted", src_clip.name));
                let retargeted = retarget_clip_3d(&src_rig, &src_clip, &dst_rig, out_name.clone(), foot_lock);
                Ok(RuntimeVal::ClipBuilder {
                    rig: Box::new(dst_rig),
                    name: out_name,
                    duration: retargeted.duration,
                    fps: retargeted.fps,
                    looped: retargeted.looped,
                    actuates: Vec::new(),
                    clip: Some(Box::new(retargeted)),
                })
            }

            "foot_lock" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, clip, .. } = &mut val else {
                    return Err("foot_lock() must follow a 3D clip stage".into());
                };
                let thresh = f64_kw(&call.args, "thresh", 0.05)?
                    * sc;
                if let Some(c) = clip {
                    apply_foot_lock_3d(rig, c, thresh);
                }
                Ok(val)
            }

            "polish_motion" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, clip, .. } = &mut val else {
                    return Err("polish_motion() must follow a 3D clip stage".into());
                };
                let passes = opt_f64(get_pos_or_kw(&call.args, 0, "passes"))?.unwrap_or(4.0) as usize;
                if let Some(c) = clip {
                    apply_motion_polish_3d(rig, c, passes);
                }
                Ok(val)
            }

            "ragdoll_death" => {
                let finalized = self.finalize_val(input);
                let RuntimeVal::ClipBuilder {
                    rig,
                    name,
                    fps,
                    clip: Some(src_clip),
                    ..
                } = finalized
                else {
                    return Err("ragdoll_death() must follow a 3D clip stage".into());
                };
                let trig = f64_kw(&call.args, "at", 0.15)?;
                let extra_dur = f64_kw(&call.args, "duration", 0.85)?;
                let impulse = vec3_kw(&call.args, "impulse", Vec3::new(-2.8, 0.2, 1.4))?;
                let out_name = opt_str(get_kw(&call.args, "name"))?
                    .map(ToOwned::to_owned)
                    .unwrap_or_else(|| format!("{name}_ragdoll"));
                let rd = generate_ragdoll_death_3d(&rig, &src_clip, trig, extra_dur, impulse, out_name.clone());
                Ok(RuntimeVal::ClipBuilder {
                    rig,
                    name: out_name,
                    duration: rd.duration,
                    fps,
                    looped: false,
                    actuates: Vec::new(),
                    clip: Some(Box::new(rd)),
                })
            }

            "pair_scene" => {
                let a_name = get_pos_or_kw(&call.args, 0, "a")
                    .ok_or("pair_scene() requires clip A")?
                    .as_str()?;
                let b_name = get_pos_or_kw(&call.args, 1, "b")
                    .ok_or("pair_scene() requires clip B")?
                    .as_str()?;
                let (rig_a, clip_a) = match env.get(a_name) {
                    Some(RuntimeVal::ClipBuilder { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                    _ => return Err(format!("pair_scene(): 3D clip '{a_name}' not found")),
                };
                let (rig_b, clip_b) = match env.get(b_name) {
                    Some(RuntimeVal::ClipBuilder { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                    _ => return Err(format!("pair_scene(): 3D clip '{b_name}' not found")),
                };
                let off_a = vec3_kw(&call.args, "offset_a", Vec3::new(-0.55, 0.0, 0.0))?
                    * sc;
                let off_b = vec3_kw(&call.args, "offset_b", Vec3::new(0.65, 0.0, 0.0))?
                    * sc;
                let yaw_a = f64_kw(&call.args, "yaw_a", 0.0)?;
                let yaw_b = f64_kw(&call.args, "yaw_b", 180.0)?;
                let sync_hb = bool_kw(&call.args, "sync_hitbox", true)?;
                let sname = str_kw(&call.args, "name", "pair_scene_3d")?
                    .to_string();
                let (rig, clip) = compose_pair_scene_3d(
                    &rig_a, &clip_a, off_a, yaw_a, &rig_b, &clip_b, off_b, yaw_b, sync_hb, sname.clone(),
                );
                Ok(RuntimeVal::ClipBuilder {
                    rig: Box::new(rig),
                    name: sname,
                    duration: clip.duration,
                    fps: clip.fps,
                    looped: false,
                    actuates: Vec::new(),
                    clip: Some(Box::new(clip)),
                })
            }

            "blink_cycle" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { clip, .. } = &mut val else {
                    return Err("blink_cycle() must follow a 3D clip stage".into());
                };
                let interval = f64_kw(&call.args, "interval", 2.6)?;
                let bdur = f64_kw(&call.args, "duration", 0.18)?;
                let phase = f64_kw(&call.args, "phase", 0.25)?;
                if let Some(c) = clip {
                    apply_blink_cycle_3d(c, interval, bdur, phase);
                }
                Ok(val)
            }

            "lip_sync" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { clip, .. } = &mut val else {
                    return Err("lip_sync() must follow a 3D clip stage".into());
                };
                let text = get_pos_or_kw(&call.args, 0, "text")
                    .ok_or("lip_sync() requires text=\"...\"")?
                    .as_str()?;
                let at = f64_kw(&call.args, "at", 0.05)?;
                let cps = f64_kw(&call.args, "cps", 12.0)?;
                if let Some(c) = clip {
                    apply_lip_sync_3d(c, text, at, cps);
                }
                Ok(val)
            }

            "clean_mocap" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, looped, clip, .. } = &mut val else {
                    return Err("clean_mocap() must follow a 3D clip stage".into());
                };
                let mut cfg = CleanMocapConfig::default();
                if let Some(d) = opt_f64(get_kw(&call.args, "denoise"))? {
                    cfg.denoise_passes = (d.max(0.0) as usize).min(12);
                }
                if let Some(fl) = opt_bool(get_kw(&call.args, "foot_lock"))? {
                    cfg.lock_feet = fl;
                }
                if let Some(ft) = opt_f64(get_kw(&call.args, "foot_thresh"))? {
                    cfg.foot_thresh_m = ft.clamp(0.005, 0.20) * *units_scale;
                }
                if let Some(gz) = opt_f64(get_kw(&call.args, "ground_z"))? {
                    cfg.ground_z = Some(gz * *units_scale);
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
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, clip, .. } = &mut val else {
                    return Err("stepped() must follow a 3D clip stage".into());
                };
                let target_fps = opt_f64(get_pos_or_kw(&call.args, 0, "fps"))?.unwrap_or(12.0);
                let keep_root_smooth = bool_kw(&call.args, "keep_root_smooth", true)?;
                if let Some(c) = clip {
                    hang_cloth(rig, c);
                    apply_stepped_3d(rig, c, target_fps, keep_root_smooth);
                }
                Ok(val)
            }

            "squash_stretch" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, clip, .. } = &mut val else {
                    return Err("squash_stretch() must follow a 3D clip stage".into());
                };
                let amount = get_kw(&call.args, "amount")
                    .or_else(|| get_pos_or_kw(&call.args, 0, "amount"))
                    .and_then(|v| v.as_f64().ok())
                    .unwrap_or(0.22);
                let at = opt_f64(get_kw(&call.args, "at"))?;
                let window = f64_kw(&call.args, "window", 0.22)?;
                let bones: Vec<String> = match get_kw(&call.args, "bones") {
                    Some(Value::List(items)) => items
                        .iter()
                        .filter_map(|v| v.as_str().ok().map(|s| s.to_string()))
                        .collect(),
                    _ => Vec::new(),
                };
                if let Some(c) = clip {
                    apply_squash_stretch_3d(rig, c, &bones, amount, at, window);
                }
                Ok(val)
            }

            "hitstop" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, duration, clip, .. } = &mut val else {
                    return Err("hitstop() must follow a 3D clip stage".into());
                };
                let at = opt_f64(get_pos_or_kw(&call.args, 0, "at"))?.unwrap_or(*duration * 0.35);
                let frames = f64_kw(&call.args, "frames", 3.0)?
                    .max(1.0) as usize;
                let shake = f64_kw(&call.args, "shake", 0.015)?
                    * *units_scale;
                if let Some(c) = clip {
                    hang_cloth(rig, c);
                    apply_hitstop_3d(c, at, frames, shake);
                }
                Ok(val)
            }

            "jiggle_bone" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { rig, clip, .. } = &mut val else {
                    return Err("jiggle_bone() must follow a 3D clip stage".into());
                };
                let mut bones: Vec<String> = Vec::new();
                if let Some(b) = get_pos_or_kw(&call.args, 0, "bone") {
                    if let Ok(s) = b.as_str() {
                        bones.push(s.to_string());
                    } else if let Value::List(items) = b {
                        for it in items {
                            if let Ok(s) = it.as_str() {
                                bones.push(s.to_string());
                            }
                        }
                    }
                }
                if let Some(Value::List(items)) = get_kw(&call.args, "bones") {
                    for it in items {
                        if let Ok(s) = it.as_str() {
                            bones.push(s.to_string());
                        }
                    }
                }
                let stiffness = f64_kw(&call.args, "stiffness", 75.0)?;
                let damping = f64_kw(&call.args, "damping", 5.5)?;
                let amp = f64_kw(&call.args, "amp", 0.45)?;
                let gravity = f64_kw(&call.args, "gravity", 0.0)?;
                if let Some(c) = clip {
                    apply_jiggle_bone_3d(rig, c, &bones, stiffness, damping, amp, gravity);
                }
                Ok(val)
            }

            "groom_curves" => {
                let mut rig = rig_with_bones(input, "groom_curves()")?;
                let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("hair_groom")
                    .to_string();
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
                let sc = *units_scale;
                let scalp = opt_vec3(get_kw(&call.args, "at"))?
                    .map(|p| p * sc)
                    .unwrap_or(default_scalp);
                let scalp_r = f64_kw(&call.args, "radius", 0.09)?
                    * sc;
                let length = f64_kw(&call.args, "length", 0.42)?
                    * sc;
                let guides = count_kw(&call.args, "guides", 8, 1_000)?;
                let strands = count_kw(&call.args, "strands", 48, 100_000)?;
                let cvs = count_kw(&call.args, "cvs", 6, 100)?;
                let clump = f64_kw(&call.args, "clump", 0.45)?;
                let width_root = f64_kw(&call.args, "width_root", 0.008)?
                    * sc;
                let width_tip = f64_kw(&call.args, "width_tip", 0.001)?
                    * sc;
                let col_v = vec3_kw(&call.args, "color", Vec3::new(0.24, 0.16, 0.10))?;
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
                    [col_v.x as f32, col_v.y as f32, col_v.z as f32, 1.0],
                    ClothMaterial::hair(),
                ));
                Ok(RuntimeVal::Rig(rig))
            }

            "shutter" => {
                let mut val = self.finalize_val(input);
                let RuntimeVal::ClipBuilder { clip, .. } = &mut val else {
                    return Err("shutter() must follow a 3D clip stage".into());
                };
                let subframes = opt_f64(get_pos_or_kw(&call.args, 0, "subframes"))?.unwrap_or(3.0)
                    .clamp(1.0, 9.0) as usize;
                let open = f64_kw(&call.args, "open", -0.25)?;
                let close = f64_kw(&call.args, "close", 0.25)?;
                if let Some(c) = clip {
                    c.shutter = Some((subframes, open, close));
                }
                Ok(val)
            }
            other => Err(format!("unknown 3D gamedev operator '{other}'")),
        }
    }
}
