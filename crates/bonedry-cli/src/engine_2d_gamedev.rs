//! 2D Cloth, Props, Combat, Traversal, Quadruped, Ragdoll, Synced Duel, Facial, Retarget & State-Machine DSL Dispatch.

use crate::engine::{bool_kw, clip_named, count_kw, either, f64_kw, get_kw, get_pos_or_kw, length_kw, name_at, named, names_of, need_at, opt_f64, opt_str, opt_vec2, str_kw, vec2_kw, BoneDryEngine, RuntimeVal, MAX_CLOTH_SIDE};
use crate::engine_gamedev::{event_of, hitbox_kind, material_kw, new_name, rgba_kw, root_motion_mode, sim_kw, state_machine_of, time_of};
use crate::engine_2d::{animated_2d, blow_2d, bone_2d, bones_2d, clip_named_2d, expect_rig_2d, hang_cloth_2d, moving_2d, parse_color_rgb, rig_with_bones_2d, Moving2D};
use bonedry_bind::{
    build_chest_prop_2d, build_rope_2d, build_sign_prop_2d, build_weapon_prop_2d,
};
use bonedry_core::dsl::{CallExpr, Value};
use bonedry_core::{
    Clip2D, ClothGarment2D, ClothMaterial, EquippedProp2D, HitboxWindow2D,
    Mesh2D, Rig2D, SlotSwap2D, Socket2D, Vec2, Vec3,
};
use bonedry_motion::{
    apply_additive_layer_2d, apply_blink_cycle_2d, apply_foot_lock_2d, apply_hitstop_2d,
    apply_jiggle_bone_2d, apply_lip_sync_2d, apply_look_at_2d, apply_motion_polish_2d,
    apply_root_motion_2d, apply_stepped_2d, apply_two_hand_grip_2d, compose_pair_scene_2d,
    generate_crouch_walk_2d, generate_dodge_roll_2d, generate_hit_react_2d,
    generate_idle_breathe_2d, generate_jump_arc_2d, generate_quadruped_gait_2d,
    generate_ragdoll_death_2d, generate_run_cycle_2d, generate_strafe_pack_2d,
    generate_swing_attack_2d, mirror_clip_2d, mirror_gear_2d, mirror_keyframes_2d, retarget_clip_3d_to_2d,
    Keyframe2DSpec,
};
use bonedry_solve::ClothSim2DConfig;
use std::borrow::Cow;
use std::collections::HashMap;
use std::sync::Arc;

pub(crate) fn is_gamedev_2d_op(name: &str) -> bool {
    matches!(
        name,
        "cloth_cape" | "cloth_cape_2d"
            | "cloth_skirt" | "cloth_skirt_2d" | "cloth_panel" | "cloth_panel_2d"
            | "cloth_hair" | "cloth_hair_2d"
            | "cloth_sim" | "cloth_sim_2d"
            | "rope_2d" | "prop_chest_2d" | "prop_sign" | "prop_sign_2d"
            | "ground_plane" | "socket" | "equip" | "retarget"
            | "idle_breathe" | "run_cycle" | "swing_attack" | "hit_react"
            | "mirror_clip" | "additive_layer" | "root_motion"
            | "event" | "hitbox" | "swap_slot" | "pack_clips"
            | "look_at" | "two_hand_grip" | "jump_arc" | "dodge_roll"
            | "crouch_walk" | "strafe_pack" | "quadruped_gait" | "state_machine"
            | "foot_lock" | "polish_motion" | "ragdoll_death" | "pair_scene"
            | "blink_cycle" | "lip_sync"
            | "stepped" | "hitstop" | "jiggle_bone"
    )
}

#[inline(never)]
pub(crate) fn eval_gamedev_call_2d(
    engine: &BoneDryEngine,
    call: &CallExpr,
    input: RuntimeVal,
    env: &HashMap<String, RuntimeVal>,
    units_scale: f64,
    ppu_2d: f64,
) -> Result<RuntimeVal, String> {
    let sc = units_scale;
    match call.name.as_str() {
        "cloth_cape" | "cloth_cape_2d" => {
            let mut rig = rig_with_bones_2d(input, &call.name)?;
            let name = named(call, "cape")?.to_string();
            let attach_name = str_kw(&call.args, "attach", "torso")?;
            let attach_id = rig
                .link_id(attach_name)
                .or_else(|| rig.link_id("chest"))
                .unwrap_or(rig.root);
            let attach_tf = rig.links[attach_id.0].rest_world;
            let default_collar = rig.links[attach_id.0]
                .bone_length
                .map(|len| attach_tf.transform_point(Vec2::new(len * 0.85, 0.0)))
                .unwrap_or(attach_tf.pos);
            let collar = opt_vec2(get_kw(&call.args, "at"))?
                .map(|p| p * sc)
                .unwrap_or(default_collar);
            let width_top = opt_f64(either(&call.args, "width_top", "width"))?.map_or(0.08, |v| v * sc);
            let width_bottom = opt_f64(either(&call.args, "width_bottom", "flare"))?.map_or(width_top * 3.5, |v| v * sc);
            let length = length_kw(&call.args, "length", 0.72, sc)?;
            let cols = count_kw(&call.args, "cols", 4, MAX_CLOTH_SIDE)?;
            let rows = count_kw(&call.args, "rows", 7, MAX_CLOTH_SIDE)?;
            let z_order = f64_kw(&call.args, "z_order", -5.0)? as i32;
            let color = rgba_kw(&call.args, Vec3::new(0.76, 0.18, 0.20))?;
            let mut mat = material_kw(&call.args, "cape")?;
            if let Some(d) = opt_f64(get_kw(&call.args, "drag"))? {
                mat.drag = d.max(0.0);
            }
            if let Some(b) = opt_f64(get_kw(&call.args, "bend"))? {
                mat.bend_compliance = b.max(1e-4);
            }
            // Replace any existing garment with the same name
            rig.cloths.retain(|c| c.name != name);
            rig.cloths.push(ClothGarment2D::make_cape_2d(
                name,
                attach_id,
                attach_tf,
                collar,
                width_top,
                width_bottom,
                length,
                cols,
                rows,
                z_order,
                color,
                mat,
            ));
            Ok(RuntimeVal::Rig2D(rig))
        }

        "cloth_skirt" | "cloth_skirt_2d" | "cloth_panel" | "cloth_panel_2d" => {
            let mut rig = rig_with_bones_2d(input, &call.name)?;
            let is_panel = call.name.starts_with("cloth_panel");
            let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or(if is_panel { "banner" } else { "skirt" })
                .to_string();
            let attach_name = str_kw(&call.args, "attach", if is_panel { &rig.links[rig.root.0].name } else { "pelvis" })?.to_string();
            let attach_id = rig.link_id(&attach_name).unwrap_or(rig.root);
            let attach_tf = rig.links[attach_id.0].rest_world;
            let at = opt_vec2(get_kw(&call.args, "at"))?
                .map(|p| p * sc)
                .unwrap_or(attach_tf.pos);
            let width_top = opt_f64(either(&call.args, "width_top", "width"))?.map_or(if is_panel { 0.45 } else { 0.16 }, |v| v * sc);
            let width_bottom = opt_f64(either(&call.args, "width_bottom", "flare"))?.map_or(if is_panel { width_top } else { width_top * 2.1 }, |v| v * sc);
            let length = opt_f64(either(&call.args, "length", "height"))?.map_or(if is_panel { 0.65 } else { 0.42 }, |v| v * sc);
            let cols = count_kw(&call.args, "cols", 5, MAX_CLOTH_SIDE)?;
            let rows = count_kw(&call.args, "rows", 7, MAX_CLOTH_SIDE)?;
            let z_order = f64_kw(&call.args, "z_order", 4.0)? as i32;
            let color = rgba_kw(&call.args, Vec3::new(0.28, 0.56, 0.84))?;
            let mat = material_kw(&call.args, "cotton")?;
            rig.cloths.retain(|c| c.name != name);
            rig.cloths.push(ClothGarment2D::make_skirt_2d(
                name,
                attach_id,
                attach_tf,
                at,
                width_top,
                width_bottom,
                length,
                cols,
                rows,
                z_order,
                color,
                mat,
            ));
            Ok(RuntimeVal::Rig2D(rig))
        }

        "cloth_hair" | "cloth_hair_2d" => {
            let mut rig = rig_with_bones_2d(input, "cloth_hair()")?;
            let name = named(call, "ponytail")?.to_string();
            let attach_name = str_kw(&call.args, "attach", "head")?.to_string();
            let attach_id = rig.link_id(&attach_name).unwrap_or(rig.root);
            let attach_tf = rig.links[attach_id.0].rest_world;
            let at = opt_vec2(get_kw(&call.args, "at"))?
                .map(|p| p * sc)
                .unwrap_or(attach_tf.pos + Vec2::new(-0.08, 0.12));
            let width = length_kw(&call.args, "width", 0.14, sc)?;
            let length = length_kw(&call.args, "length", 0.45, sc)?;
            let cols = count_kw(&call.args, "cols", 3, MAX_CLOTH_SIDE)?;
            let rows = count_kw(&call.args, "rows", 6, MAX_CLOTH_SIDE)?;
            let z_order = f64_kw(&call.args, "z_order", 1.0)? as i32;
            let color = rgba_kw(&call.args, Vec3::new(0.28, 0.18, 0.10))?;
            rig.cloths.retain(|c| c.name != name);
            rig.cloths.push(ClothGarment2D::make_hair_2d(
                name,
                attach_id,
                attach_tf,
                at,
                width,
                length,
                cols,
                rows,
                z_order,
                color,
                ClothMaterial::hair(),
            ));
            Ok(RuntimeVal::Rig2D(rig))
        }

        "cloth_sim" | "cloth_sim_2d" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "cloth_sim()")?;
            let mut cfg = ClothSim2DConfig {
                gravity: rig.gravity,
                ..ClothSim2DConfig::default()
            };
            cfg.gravity = vec2_kw(&call.args, "gravity", cfg.gravity)?;
            cfg.wind = vec2_kw(&call.args, "wind", cfg.wind)?;
            sim_kw(&call.args, &mut cfg.gust_amp, &mut cfg.gust_hz, &mut cfg.substeps, &mut cfg.iterations, &mut cfg.collide_body)?;
            blow_2d(rig, c, &cfg);
            Ok(val)
        }

        "rope_2d" => {
            let name = named(call, "rope_2d")?;
            let from = opt_vec2(get_kw(&call.args, "from"))?.map_or(Vec2::new(-1.0, 1.2), |p| p * sc);
            let to = opt_vec2(get_kw(&call.args, "to"))?.map_or(Vec2::new(1.0, 1.2), |p| p * sc);
            let segments = count_kw(&call.args, "segments", 8, 1000)?;
            let radius = length_kw(&call.args, "radius", 0.038, sc)?;
            let pin_end = bool_kw(&call.args, "pin_end", false)?;
            let mut rig = build_rope_2d(name, from, to, segments, radius, pin_end)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "prop_chest_2d" => {
            let name = named(call, "chest_2d")?;
            let mut rig = build_chest_prop_2d(name)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "prop_sign" | "prop_sign_2d" => {
            let name = named(call, "sign_2d")?;
            let mut rig = build_sign_prop_2d(name)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "ground_plane" => {
            let mut rig = expect_rig_2d(input, "ground_plane()")?;
            let y = f64_kw(&call.args, "y", 0.0)? * sc;
            rig.ground_y = Some(y);
            if let Some(f) = opt_f64(get_kw(&call.args, "friction"))? {
                for l in &mut rig.links {
                    l.friction = f;
                }
            }
            if let Some(r) = opt_f64(get_kw(&call.args, "restitution"))? {
                for l in &mut rig.links {
                    l.restitution = r;
                }
            }
            Ok(RuntimeVal::Rig2D(rig))
        }

        "socket" => {
            let mut rig = rig_with_bones_2d(input, "socket()")?;
            let sname = name_at(call, 0, "name")?.to_string();
            let parent_name = opt_str(either(&call.args, "parent", "bone"))?
                .unwrap_or(&rig.links[rig.root.0].name)
                .to_string();
            let parent = rig
                .link_id(&parent_name)
                .ok_or_else(|| format!("socket '{sname}': unknown parent '{parent_name}'"))?;
            let local_offset = opt_vec2(either(&call.args, "at", "offset"))?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let local_angle = f64_kw(&call.args, "angle", 0.0)?
                .to_radians();
            let scale = vec2_kw(&call.args, "scale", Vec2::ONE)?;
            rig.sockets.retain(|s| s.name != sname);
            rig.sockets.push(Socket2D {
                name: sname,
                parent,
                local_offset,
                local_angle,
                scale,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "equip" => {
            let mut rig = rig_with_bones_2d(input, "equip()")?;
            let preset = name_at(call, 0, "preset (sword, greatsword, axe, staff, shield, rifle)")?;
            let sock_name = str_kw(&call.args, "socket", "weapon_R")?.to_string();
            let prop_name = str_kw(&call.args, "name", preset)?.to_string();
            let scale = f64_kw(&call.args, "scale", 1.0)?;
            let col_rgb = parse_color_rgb(get_kw(&call.args, "color"))?;
            let extra_off = vec2_kw(&call.args, "offset", Vec2::ZERO)? * sc;
            let extra_ang = f64_kw(&call.args, "angle", 0.0)?
                .to_radians();
            let z_order = f64_kw(&call.args, "z_order", 6.0)? as i32;

            let (parent, base_off, base_ang) = if let Some(s) =
                rig.sockets.iter().find(|s| s.name == sock_name)
            {
                (s.parent, s.local_offset, s.local_angle)
            } else {
                let parent_id = rig
                    .link_id("forearm_R")
                    .or_else(|| rig.link_id("hand_R"))
                    .unwrap_or(rig.root);
                // At the far end of the arm, pointing on from it.
                let off = rig.far_end(parent_id).unwrap_or(Vec2::new(0.24, 0.0));
                let along = (off - rig.held_at(parent_id)).angle();
                rig.sockets.push(Socket2D {
                    name: sock_name.clone(),
                    parent: parent_id,
                    local_offset: off,
                    local_angle: along,
                    scale: Vec2::ONE,
                });
                (parent_id, off, along)
            };

            // Support mounting any custom loaded .svg or assembly_2d part onto a socket, else procedural preset
            let custom_mesh: Option<Arc<Mesh2D>> = env
                .values()
                .find_map(|v| match v {
                    RuntimeVal::Assembly2D(parts) => parts
                        .iter()
                        .find(|p| p.name == preset)
                        .and_then(|p| p.mesh.clone()),
                    _ => None,
                })
                .or_else(|| engine.store.current.parts_2d.get(preset).cloned());

            let (mesh, base_local, tip_local, offhand_grip_local) = if let Some(cm) = custom_mesh {
                let mut m = (*cm).clone();
                if (scale - 1.0).abs() > 1e-4 {
                    for p in &mut m.positions {
                        *p = *p * scale;
                    }
                    for o in &mut m.outline {
                        *o = *o * scale;
                    }
                }
                if let Some(c) = col_rgb {
                    m.style.fill = [c[0], c[1], c[2], 1.0];
                }
                let bb = m.aabb();
                let sz = bb.size();
                let (b, t) = if sz.x >= sz.y {
                    (Vec2::new(bb.min.x, 0.0), Vec2::new(bb.max.x, 0.0))
                } else {
                    (Vec2::new(0.0, bb.min.y), Vec2::new(0.0, bb.max.y))
                };
                (Arc::new(m), b, t, None)
            } else {
                build_weapon_prop_2d(preset, &prop_name, scale, col_rgb)?
            };
            rig.equipped_props.retain(|p| p.name != prop_name);
            rig.equipped_props.push(EquippedProp2D {
                name: prop_name,
                socket_name: sock_name,
                parent,
                local_offset: base_off + extra_off,
                local_angle: base_ang + extra_ang,
                mesh,
                base_local,
                tip_local,
                offhand_grip_local,
                z_order,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "retarget" => {
            let dst_rig = rig_with_bones_2d(input, "retarget()")?;
            let (src_rig, src_clip) = clip_named(env, name_at(call, 0, "clip")?, "retarget")?;
            let name = new_name(call, || format!("{}_2d", src_clip.name))?;
            let made = retarget_clip_3d_to_2d(src_rig, &src_clip, &dst_rig, name);
            Ok(Moving2D::of(Box::new(dst_rig), made))
        }

        "idle_breathe" => {
            let m = animated_2d(input, &call.name)?;
            let amp = f64_kw(&call.args, "amp", 1.0)?;
            let c = generate_idle_breathe_2d(&m.rig, m.name.clone(), m.duration, m.fps, amp);
            Ok(m.anew(c))
        }

        "run_cycle" => {
            let m = animated_2d(input, &call.name)?;
            let speed = length_kw(&call.args, "speed", 3.4, sc)?;
            let stride = length_kw(&call.args, "stride", 1.25, sc)?;
            let c = generate_run_cycle_2d(&m.rig, m.name.clone(), m.duration, m.fps, speed, stride);
            Ok(m.anew(c))
        }

        "swing_attack" => {
            let m = animated_2d(input, &call.name)?;
            let arm = str_kw(&call.args, "arm", "right")?;
            let damage = f64_kw(&call.args, "damage", 25.0)?;
            let radius = length_kw(&call.args, "radius", 0.24, sc)?;
            let c = generate_swing_attack_2d(&m.rig, m.name.clone(), m.duration, m.fps, arm, damage, radius);
            Ok(m.anew(c))
        }

        "hit_react" => {
            let m = animated_2d(input, &call.name)?;
            let dir_x = match get_kw(&call.args, "dir") {
                Some(Value::Tuple(v)) if !v.is_empty() => v[0].as_f64()?,
                Some(v) => v.as_f64()?,
                None => -1.0,
            };
            let strength = f64_kw(&call.args, "strength", 1.0)?;
            let c = generate_hit_react_2d(&m.rig, m.name.clone(), m.duration, m.fps, dir_x, strength);
            Ok(m.anew(c))
        }

        "mirror_clip" => {
            let done = engine.finalize_val(input);
            let (rig, src) = match &done {
                RuntimeVal::ClipBuilder2D(m) if m.clip.is_some() => clip_of_2d(m, "mirror_clip")?,
                _ => clip_named_2d(env, name_at(call, 0, "clip")?, "mirror_clip")?,
            };
            let name = new_name(call, || format!("{}_mirrored", src.name))?;
            let of = match &done {
                RuntimeVal::ClipBuilder2D(m) if m.clip.is_some() => Some(&done),
                _ => env.get(name_at(call, 0, "clip")?),
            };
            let keys = keys_of(of).iter().map(|keys| mirror_keyframes_2d(rig, keys)).collect();
            Ok(Moving2D::of_keyed(Box::new(mirror_gear_2d(rig)), mirror_clip_2d(rig, &src, name), keys))
        }

        "additive_layer" => {
            let done = engine.finalize_val(input);
            let ((rig, base), over) = match &done {
                RuntimeVal::ClipBuilder2D(m) if m.clip.is_some() => (clip_of_2d(m, "additive_layer")?, name_at(call, 0, "overlay")?),
                _ => (clip_named_2d(env, name_at(call, 0, "base")?, "additive_layer")?, name_at(call, 1, "overlay")?),
            };
            let (_, over) = clip_named_2d(env, over, "additive_layer")?;
            let mask = bones_2d(rig, call, get_kw(&call.args, "mask"))?;
            let weight = f64_kw(&call.args, "weight", 1.0)?;
            let name = new_name(call, || format!("{}_{}", base.name, over.name))?;
            Ok(Moving2D::of(rig.clone(), apply_additive_layer_2d(rig, &base, &over, &mask, weight, name)))
        }

        "root_motion" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "root_motion()")?;
            let mode = root_motion_mode(call)?;
            hang_cloth_2d(rig, c);
            apply_root_motion_2d(rig, c, mode);
            Ok(val)
        }

        "event" => {
            let mut val = input;
            let (_, c) = moving_2d(&mut val, "event()")?;
            c.events.push(event_of(call)?);
            Ok(val)
        }

        "hitbox" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "hitbox()")?;
            let hb_name = named(call, "hitbox")?.to_string();
            let bone = either(&call.args, "bone", "parent").map_or(Ok(rig.root), |b| bone_2d(rig, call, b))?;
            let start_time = opt_f64(either(&call.args, "from", "start"))?
                .unwrap_or(0.0);
            let end_time = opt_f64(either(&call.args, "to", "end"))?
                .unwrap_or(c.duration);
            let local_offset = opt_vec2(either(&call.args, "at", "offset"))?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let radius = length_kw(&call.args, "radius", 0.22, sc)?;
            let damage = f64_kw(&call.args, "damage", 20.0)?;
            let kind = hitbox_kind(call)?;
            c.hitboxes.push(HitboxWindow2D {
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

        "swap_slot" => {
            let mut val = input;
            let (_, c) = moving_2d(&mut val, "swap_slot()")?;
            let time = time_of(call)?;
            let slot = name_at(call, 0, "slot")?.to_string();
            let attachment = either(&call.args, "attachment", "to")
                .map(|v| v.as_str().map(ToOwned::to_owned))
                .transpose()?
                .unwrap_or_default();
            c.slot_swaps.push(SlotSwap2D {
                time,
                slot,
                attachment,
            });
            Ok(val)
        }

        "pack_clips" => {
            let mut keys = Vec::new();
            let mut pack = match engine.finalize_val(input) {
                RuntimeVal::ClipBuilder2D(mut m) => {
                    m.lay();
                    keys = m.all_keys();
                    m.clip.take().map(|c| (m.rig, *c))
                }
                _ => None,
            };
            for name in names_of(Some(need_at(call, 0, "clips=[idle, walk, run]")?))? {
                let (rig, c) = clip_named_2d(env, name, "pack_clips")?;
                let mut c = c.into_owned();
                keys.extend(keys_of(env.get(name)));
                match &mut pack {
                    Some((figure, first)) => {
                        let [of_pack, own] = [&**figure, &**rig].map(|r| r.equipped_props.iter().map(|p| (&*p.name, &*r.links[p.parent.0].name)).collect::<Vec<_>>());
                        engine.note_gear(name, &of_pack, &own);
                        // Keep packs one level deep: export and lint read only that far.
                        let inner = std::mem::take(&mut c.packed_clips);
                        first.packed_clips.push(c);
                        first.packed_clips.extend(inner);
                    }
                    None => pack = Some((rig.clone(), c)),
                }
            }
            let (rig, first) = pack.ok_or("pack_clips(): at least one clip is required")?;
            Ok(Moving2D::of_keyed(rig, first, keys))
        }

        "look_at" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "look_at()")?;
            let target = need_at(call, 0, "target=(x,y)")?.as_vec2()? * sc;
            let weight = f64_kw(&call.args, "weight", 1.0)?;
            apply_look_at_2d(rig, c, target, weight);
            Ok(val)
        }

        "two_hand_grip" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "two_hand_grip()")?;
            let prop = opt_str(get_pos_or_kw(&call.args, 0, "prop"))?;
            let arm = str_kw(&call.args, "arm", "")?;
            apply_two_hand_grip_2d(rig, c, prop, arm);
            Ok(val)
        }

        "jump_arc" => {
            let m = animated_2d(input, &call.name)?;
            let height = length_kw(&call.args, "height", 0.65, sc)?;
            let forward = length_kw(&call.args, "forward", 0.60, sc)?;
            let c = generate_jump_arc_2d(&m.rig, m.name.clone(), m.duration, m.fps, height, forward);
            Ok(m.anew(c))
        }

        "dodge_roll" => {
            let m = animated_2d(input, &call.name)?;
            let dir_x = match get_kw(&call.args, "dir") {
                Some(Value::Tuple(v)) if !v.is_empty() => v[0].as_f64()?,
                Some(v) => v.as_f64()?,
                None => 1.0,
            };
            let dist = length_kw(&call.args, "distance", 1.35, sc)?;
            let c = generate_dodge_roll_2d(&m.rig, m.name.clone(), m.duration, m.fps, dir_x, dist);
            Ok(m.anew(c))
        }

        "crouch_walk" => {
            let m = animated_2d(input, &call.name)?;
            let speed = length_kw(&call.args, "speed", 0.75, sc)?;
            let stride = length_kw(&call.args, "stride", 0.55, sc)?;
            let c = generate_crouch_walk_2d(&m.rig, m.name.clone(), m.duration, m.fps, speed, stride);
            Ok(m.anew(c))
        }

        "strafe_pack" => {
            let m = animated_2d(input, &call.name)?;
            let speed = length_kw(&call.args, "speed", 1.4, sc)?;
            let stride = length_kw(&call.args, "stride", 0.75, sc)?;
            let c = generate_strafe_pack_2d(&m.rig, m.name.clone(), m.duration, m.fps, speed, stride);
            Ok(m.anew(c))
        }

        "quadruped_gait" => {
            let m = animated_2d(input, &call.name)?;
            let gait = opt_str(get_pos_or_kw(&call.args, 0, "gait"))?.unwrap_or("gallop");
            let speed = length_kw(&call.args, "speed", 3.8, sc)?;
            let c = generate_quadruped_gait_2d(&m.rig, m.name.clone(), m.duration, m.fps, gait, speed);
            Ok(m.anew(c))
        }

        "state_machine" => {
            let mut val = input;
            let (_, c) = moving_2d(&mut val, "state_machine()")?;
            let clips = c.all_clips().iter().map(|c| (c.name.clone(), c.looped)).collect();
            c.state_machine = Some(state_machine_of(call, "LocomotionSM2D", clips)?);
            Ok(val)
        }

        "foot_lock" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "foot_lock()")?;
            let thresh = length_kw(&call.args, "thresh", 0.05, sc)?;
            apply_foot_lock_2d(rig, c, thresh);
            Ok(val)
        }

        "polish_motion" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "polish_motion()")?;
            let passes = opt_f64(get_pos_or_kw(&call.args, 0, "passes"))?.unwrap_or(4.0) as usize;
            apply_motion_polish_2d(rig, c, passes);
            Ok(val)
        }

        "ragdoll_death" => {
            let mut val = input;
            let (rig, src) = moving_2d(&mut val, "ragdoll_death()")?;
            let trig = f64_kw(&call.args, "at", 0.15)?;
            let extra_dur = f64_kw(&call.args, "duration", 0.85)?;
            let impulse = vec2_kw(&call.args, "impulse", Vec2::new(-2.8, 1.5))?;
            let name = new_name(call, || format!("{}_ragdoll", src.name))?;
            let made = generate_ragdoll_death_2d(rig, src, trig, extra_dur, impulse, name);
            Ok(Moving2D::of(Box::new(rig.clone()), made))
        }

        "pair_scene" => {
            let (rig_a, clip_a) = clip_named_2d(env, name_at(call, 0, "a")?, "pair_scene")?;
            let (rig_b, clip_b) = clip_named_2d(env, name_at(call, 1, "b")?, "pair_scene")?;
            let off_a = opt_vec2(get_kw(&call.args, "offset_a"))?.map_or(Vec2::new(-0.55, 0.0), |p| p * sc);
            let off_b = opt_vec2(get_kw(&call.args, "offset_b"))?.map_or(Vec2::new(0.65, 0.0), |p| p * sc);
            let flip_a = bool_kw(&call.args, "flip_a", false)?;
            let flip_b = bool_kw(&call.args, "flip_b", true)?;
            let sync_hb = bool_kw(&call.args, "sync_hitbox", true)?;
            let sname = str_kw(&call.args, "name", "pair_scene_2d")?;
            let (rig, clip) = compose_pair_scene_2d(rig_a, &clip_a, off_a, flip_a, rig_b, &clip_b, off_b, flip_b, sync_hb, sname);
            Ok(Moving2D::of(Box::new(rig), clip))
        }

        "blink_cycle" => {
            let mut val = input;
            let (_, c) = moving_2d(&mut val, "blink_cycle()")?;
            let interval = f64_kw(&call.args, "interval", 2.6)?;
            let bdur = f64_kw(&call.args, "duration", 0.18)?;
            let phase = f64_kw(&call.args, "phase", 0.25)?;
            apply_blink_cycle_2d(c, interval, bdur, phase);
            Ok(val)
        }

        "lip_sync" => {
            let mut val = input;
            let (_, c) = moving_2d(&mut val, "lip_sync()")?;
            let text = name_at(call, 0, "text=\"...\"")?;
            let at = f64_kw(&call.args, "at", 0.05)?;
            let cps = f64_kw(&call.args, "cps", 12.0)?;
            apply_lip_sync_2d(c, text, at, cps);
            Ok(val)
        }

        "stepped" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "stepped()")?;
            let target_fps = opt_f64(get_pos_or_kw(&call.args, 0, "fps"))?.unwrap_or(12.0);
            let keep_root_smooth = bool_kw(&call.args, "keep_root_smooth", true)?;
            hang_cloth_2d(rig, c);
            apply_stepped_2d(rig, c, target_fps, keep_root_smooth);
            Ok(val)
        }

        "hitstop" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "hitstop()")?;
            let at = opt_f64(get_pos_or_kw(&call.args, 0, "at"))?.unwrap_or(c.duration * 0.35);
            let frames = f64_kw(&call.args, "frames", 3.0)?
                .max(1.0) as usize;
            let shake = length_kw(&call.args, "shake", 0.015, sc)?;
            hang_cloth_2d(rig, c);
            apply_hitstop_2d(c, at, frames, shake);
            Ok(val)
        }

        "jiggle_bone" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "jiggle_bone()")?;
            let mut ids = bones_2d(rig, call, get_pos_or_kw(&call.args, 0, "bone"))?;
            ids.extend(bones_2d(rig, call, get_kw(&call.args, "bones"))?);
            let bones: Vec<String> = ids.iter().map(|b| rig.links[b.0].name.clone()).collect();
            let stiffness = f64_kw(&call.args, "stiffness", 75.0)?;
            let damping = f64_kw(&call.args, "damping", 5.5)?;
            let amp = f64_kw(&call.args, "amp", 0.45)?;
            let gravity = f64_kw(&call.args, "gravity", 0.0)?;
            apply_jiggle_bone_2d(rig, c, &bones, stiffness, damping, amp, gravity);
            Ok(val)
        }
        other => Err(format!("unknown 2D gamedev operator '{other}'")),
    }
}

/// The clip of `m` and its figure.
fn clip_of_2d<'a>(m: &'a Moving2D, op: &str) -> Result<(&'a Box<Rig2D>, Cow<'a, Clip2D>), String> {
    m.clip.as_deref().map(|c| (&m.rig, Cow::Borrowed(c))).ok_or_else(|| format!("{op}() must follow a 2D clip stage"))
}

/// The keyframes of a clip and of each clip packed with it.
fn keys_of(val: Option<&RuntimeVal>) -> Vec<Vec<Keyframe2DSpec>> {
    match val {
        Some(RuntimeVal::ClipBuilder2D(m)) => m.all_keys(),
        _ => Vec::new(),
    }
}
