//! 2D Cloth, Props, Combat, Traversal, Quadruped, Ragdoll, Synced Duel, Facial, Retarget & State-Machine DSL Dispatch.

use crate::engine::{
    bool_kw, count_kw, f64_kw, get_kw, get_pos_or_kw, opt_bool, opt_f64, opt_str, opt_vec2, str_kw,
    vec2_kw, BoneDryEngine, RuntimeVal, MAX_CLOTH_SIDE,
};
use crate::engine_2d::{
    ensure_clip_2d, expect_rig_2d, finalize_clip_builder_2d, hang_cloth_2d, parse_color_rgb, parse_str_list, rig_with_bones_2d,
};
use bonedry_bind::{
    build_chest_prop_2d, build_rope_2d, build_sign_prop_2d, build_weapon_prop_2d,
};
use bonedry_core::dsl::{CallExpr, Value};
use bonedry_core::{
    AnimEvent, Clip2D, ClothGarment2D, ClothMaterial, EquippedProp2D, HitboxKind, HitboxWindow2D,
    Mesh2D, Rig2D, RootMotionMode, SlotSwap2D, Socket2D, StateMachineSpec, StateNodeSpec,
    StateTransitionSpec, Vec2,
};
use bonedry_motion::{
    apply_additive_layer_2d, apply_blink_cycle_2d, apply_foot_lock_2d, apply_hitstop_2d,
    apply_jiggle_bone_2d, apply_lip_sync_2d, apply_look_at_2d, apply_motion_polish_2d,
    apply_root_motion_2d, apply_stepped_2d, apply_two_hand_grip_2d, compose_pair_scene_2d,
    generate_crouch_walk_2d, generate_dodge_roll_2d, generate_hit_react_2d,
    generate_idle_breathe_2d, generate_jump_arc_2d, generate_quadruped_gait_2d,
    generate_ragdoll_death_2d, generate_run_cycle_2d, generate_strafe_pack_2d,
    generate_swing_attack_2d, mirror_clip_2d, retarget_clip_3d_to_2d,
};
use bonedry_solve::{simulate_cloth_2d, ClothSim2DConfig};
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
    let _ = engine;
    match call.name.as_str() {
        "cloth_cape" | "cloth_cape_2d" => {
            let mut rig = rig_with_bones_2d(input, &call.name)?;
            let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("cape")
                .to_string();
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
            let width_top = opt_f64(get_kw(&call.args, "width_top").or_else(|| get_kw(&call.args, "width")))?
                .unwrap_or(0.08)
                * sc;
            let width_bottom = opt_f64(get_kw(&call.args, "width_bottom").or_else(|| get_kw(&call.args, "flare")))?
                .unwrap_or(width_top * 3.5)
                * sc;
            let length = f64_kw(&call.args, "length", 0.72)?
                * sc;
            let cols = count_kw(&call.args, "cols", 4, MAX_CLOTH_SIDE)?;
            let rows = count_kw(&call.args, "rows", 7, MAX_CLOTH_SIDE)?;
            let z_order = f64_kw(&call.args, "z_order", -5.0)? as i32;
            let col_rgb = parse_color_rgb(get_kw(&call.args, "color"))?.unwrap_or([0.76, 0.18, 0.20]);
            let mat_name = opt_str(get_kw(&call.args, "material").or_else(|| get_kw(&call.args, "preset")))?
                .unwrap_or("cape");
            let mut mat = ClothMaterial::from_preset(mat_name);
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
                [col_rgb[0], col_rgb[1], col_rgb[2], 1.0],
                mat,
            ));
            Ok(RuntimeVal::Rig2D(rig))
        }

        "cloth_skirt" | "cloth_skirt_2d" | "cloth_panel" | "cloth_panel_2d" => {
            let mut rig = rig_with_bones_2d(input, &call.name)?;
            let is_panel = call.name.starts_with("cloth_panel");
            let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or(if is_panel { "banner" } else { "skirt" })
                .to_string();
            let attach_name = str_kw(&call.args, "attach", if is_panel { &rig.links[rig.root.0].name } else { "pelvis" })?
                .to_string();
            let attach_id = rig.link_id(&attach_name).unwrap_or(rig.root);
            let attach_tf = rig.links[attach_id.0].rest_world;
            let at = opt_vec2(get_kw(&call.args, "at"))?
                .map(|p| p * sc)
                .unwrap_or(attach_tf.pos);
            let width_top = opt_f64(get_kw(&call.args, "width_top").or_else(|| get_kw(&call.args, "width")))?
                .unwrap_or(if is_panel { 0.45 } else { 0.16 })
                * sc;
            let width_bottom = opt_f64(get_kw(&call.args, "width_bottom").or_else(|| get_kw(&call.args, "flare")))?
                .unwrap_or(if is_panel { width_top } else { width_top * 2.1 })
                * sc;
            let length = opt_f64(get_kw(&call.args, "length").or_else(|| get_kw(&call.args, "height")))?
                .unwrap_or(if is_panel { 0.65 } else { 0.42 })
                * sc;
            let cols = count_kw(&call.args, "cols", 5, MAX_CLOTH_SIDE)?;
            let rows = count_kw(&call.args, "rows", 7, MAX_CLOTH_SIDE)?;
            let z_order = f64_kw(&call.args, "z_order", 4.0)? as i32;
            let col_rgb = parse_color_rgb(get_kw(&call.args, "color"))?.unwrap_or([0.28, 0.56, 0.84]);
            let mat_name = opt_str(get_kw(&call.args, "material").or_else(|| get_kw(&call.args, "preset")))?
                .unwrap_or("cotton");
            let mat = ClothMaterial::from_preset(mat_name);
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
                [col_rgb[0], col_rgb[1], col_rgb[2], 1.0],
                mat,
            ));
            Ok(RuntimeVal::Rig2D(rig))
        }

        "cloth_hair" | "cloth_hair_2d" => {
            let mut rig = rig_with_bones_2d(input, "cloth_hair()")?;
            let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("ponytail")
                .to_string();
            let attach_name = str_kw(&call.args, "attach", "head")?
                .to_string();
            let attach_id = rig.link_id(&attach_name).unwrap_or(rig.root);
            let attach_tf = rig.links[attach_id.0].rest_world;
            let at = opt_vec2(get_kw(&call.args, "at"))?
                .map(|p| p * sc)
                .unwrap_or(attach_tf.pos + Vec2::new(-0.08 * sc, 0.12 * sc));
            let width = f64_kw(&call.args, "width", 0.14)?
                * sc;
            let length = f64_kw(&call.args, "length", 0.45)?
                * sc;
            let cols = count_kw(&call.args, "cols", 3, MAX_CLOTH_SIDE)?;
            let rows = count_kw(&call.args, "rows", 6, MAX_CLOTH_SIDE)?;
            let z_order = f64_kw(&call.args, "z_order", 1.0)? as i32;
            let col_rgb = parse_color_rgb(get_kw(&call.args, "color"))?.unwrap_or([0.28, 0.18, 0.10]);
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
                [col_rgb[0], col_rgb[1], col_rgb[2], 1.0],
                ClothMaterial::hair(),
            ));
            Ok(RuntimeVal::Rig2D(rig))
        }

        "cloth_sim" | "cloth_sim_2d" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("cloth_sim() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let mut cfg = ClothSim2DConfig {
                gravity: rig.gravity,
                ..ClothSim2DConfig::default()
            };
            if let Some(g) = opt_vec2(get_kw(&call.args, "gravity"))? {
                cfg.gravity = g;
            }
            if let Some(w) = opt_vec2(get_kw(&call.args, "wind"))? {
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
                simulate_cloth_2d(&rig, c, &cfg);
                c.cloth_sim = Some(cfg);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "rope_2d" => {
            let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("rope_2d");
            let from = vec2_kw(&call.args, "from", Vec2::new(-1.0, 1.2))?
                * sc;
            let to = vec2_kw(&call.args, "to", Vec2::new(1.0, 1.2))?
                * sc;
            let segments = count_kw(&call.args, "segments", 8, 1000)?;
            let radius = f64_kw(&call.args, "radius", 0.038)?
                * sc;
            let pin_end = bool_kw(&call.args, "pin_end", false)?;
            let mut rig = build_rope_2d(name, from, to, segments, radius, pin_end)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "prop_chest_2d" => {
            let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("chest_2d");
            let mut rig = build_chest_prop_2d(name)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "prop_sign" | "prop_sign_2d" => {
            let name = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or("sign_2d");
            let mut rig = build_sign_prop_2d(name)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "ground_plane" => {
            let mut rig = expect_rig_2d(input, "ground_plane()")?;
            let y = f64_kw(&call.args, "y", 0.0)?
                * sc;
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
            let sname = get_pos_or_kw(&call.args, 0, "name")
                .ok_or("socket() requires name")?
                .as_str()?
                .to_string();
            let parent_name = opt_str(get_kw(&call.args, "parent").or_else(|| get_kw(&call.args, "bone")))?
                .unwrap_or(&rig.links[rig.root.0].name)
                .to_string();
            let parent = rig
                .link_id(&parent_name)
                .ok_or_else(|| format!("socket '{sname}': unknown parent '{parent_name}'"))?;
            let local_offset = opt_vec2(get_kw(&call.args, "at").or_else(|| get_kw(&call.args, "offset")))?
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
            let preset = get_pos_or_kw(&call.args, 0, "preset")
                .ok_or("equip() requires preset (sword, greatsword, axe, staff, shield, rifle)")?
                .as_str()?;
            let sock_name = str_kw(&call.args, "socket", "weapon_R")?
                .to_string();
            let prop_name = str_kw(&call.args, "name", preset)?
                .to_string();
            let scale = f64_kw(&call.args, "scale", 1.0)?;
            let col_rgb = parse_color_rgb(get_kw(&call.args, "color"))?;
            let extra_off = vec2_kw(&call.args, "offset", Vec2::ZERO)?
                * sc;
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
                let len = rig.links[parent_id.0].bone_length.unwrap_or(0.24);
                let off = Vec2::new(len, 0.0);
                rig.sockets.push(Socket2D {
                    name: sock_name.clone(),
                    parent: parent_id,
                    local_offset: off,
                    local_angle: 0.0,
                    scale: Vec2::ONE,
                });
                (parent_id, off, 0.0)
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
            let src_name = get_pos_or_kw(&call.args, 0, "clip")
                .ok_or("retarget() requires 3D source clip variable name")?
                .as_str()?;
            let (src_rig, src_clip) = match env.get(src_name) {
                Some(RuntimeVal::ClipBuilder { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                _ => return Err(format!("retarget(): 3D source clip '{src_name}' not found")),
            };
            let out_name = opt_str(get_kw(&call.args, "name"))?
                .map(ToOwned::to_owned)
                .unwrap_or_else(|| format!("{}_2d", src_clip.name));
            let c2d = retarget_clip_3d_to_2d(&src_rig, &src_clip, &dst_rig, out_name.clone());
            Ok(RuntimeVal::ClipBuilder2D {
                rig: Box::new(dst_rig),
                name: out_name,
                duration: c2d.duration,
                fps: c2d.fps,
                looped: c2d.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(Box::new(c2d)),
            })
        }

        "idle_breathe" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                keyframes,
                draw_orders,
                ..
            } = input
            else {
                return Err("idle_breathe() requires a 2D animate() pipeline".into());
            };
            let amp = f64_kw(&call.args, "amp", 1.0)?;
            let c = generate_idle_breathe_2d(&rig, name.clone(), duration, fps, amp);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates,
                ik_tracks: Vec::new(),
                keyframes,
                draw_orders,
                clip: Some(Box::new(c)),
            })
        }

        "run_cycle" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                keyframes,
                draw_orders,
                ..
            } = input
            else {
                return Err("run_cycle() requires a 2D animate() pipeline".into());
            };
            let speed = f64_kw(&call.args, "speed", 3.4)?;
            let stride = f64_kw(&call.args, "stride", 1.25)?
                * sc;
            let c = generate_run_cycle_2d(&rig, name.clone(), duration, fps, speed, stride);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates,
                ik_tracks: Vec::new(),
                keyframes,
                draw_orders,
                clip: Some(Box::new(c)),
            })
        }

        "swing_attack" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                keyframes,
                draw_orders,
                ..
            } = input
            else {
                return Err("swing_attack() requires a 2D animate() pipeline".into());
            };
            let arm = str_kw(&call.args, "arm", "right")?;
            let damage = f64_kw(&call.args, "damage", 25.0)?;
            let radius = f64_kw(&call.args, "radius", 0.24)?
                * sc;
            let c = generate_swing_attack_2d(&rig, name.clone(), duration, fps, arm, damage, radius);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates,
                ik_tracks: Vec::new(),
                keyframes,
                draw_orders,
                clip: Some(Box::new(c)),
            })
        }

        "hit_react" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                keyframes,
                draw_orders,
                ..
            } = input
            else {
                return Err("hit_react() requires a 2D animate() pipeline".into());
            };
            let dir_x = match get_kw(&call.args, "dir") {
                Some(Value::Tuple(v)) if !v.is_empty() => v[0].as_f64()?,
                Some(v) => v.as_f64()?,
                None => -1.0,
            };
            let strength = f64_kw(&call.args, "strength", 1.0)?;
            let c = generate_hit_react_2d(&rig, name.clone(), duration, fps, dir_x, strength);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates,
                ik_tracks: Vec::new(),
                keyframes,
                draw_orders,
                clip: Some(Box::new(c)),
            })
        }

        "mirror_clip" => {
            let finalized = finalize_clip_builder_2d(input);
            let (rig, src_clip) = match finalized {
                RuntimeVal::ClipBuilder2D {
                    rig,
                    clip: Some(c),
                    ..
                } => (rig, c),
                _ => {
                    let cname = get_pos_or_kw(&call.args, 0, "clip")
                        .ok_or("mirror_clip() requires a 2D clip input or variable name")?
                        .as_str()?;
                    match env.get(cname) {
                        Some(RuntimeVal::ClipBuilder2D {
                            rig,
                            clip: Some(c),
                            ..
                        }) => (rig.clone(), c.clone()),
                        _ => return Err(format!("mirror_clip(): 2D clip '{cname}' not found")),
                    }
                }
            };
            let out_name = opt_str(get_kw(&call.args, "name"))?
                .map(ToOwned::to_owned)
                .unwrap_or_else(|| format!("{}_mirrored", src_clip.name));
            let mirrored = mirror_clip_2d(&rig, &src_clip, out_name.clone());
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: out_name,
                duration: mirrored.duration,
                fps: mirrored.fps,
                looped: mirrored.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(Box::new(mirrored)),
            })
        }

        "additive_layer" => {
            let finalized = finalize_clip_builder_2d(input);
            let (rig, base_clip, overlay_clip) = match finalized {
                RuntimeVal::ClipBuilder2D {
                    rig,
                    clip: Some(base_c),
                    ..
                } => {
                    let ov_name = get_pos_or_kw(&call.args, 0, "overlay")
                        .ok_or("additive_layer() requires overlay clip name")?
                        .as_str()?;
                    let ov_c = match env.get(ov_name) {
                        Some(RuntimeVal::ClipBuilder2D { clip: Some(c), .. }) => c.clone(),
                        _ => return Err(format!("additive_layer(): 2D clip '{ov_name}' not found")),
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
                        Some(RuntimeVal::ClipBuilder2D {
                            rig,
                            clip: Some(c),
                            ..
                        }) => (rig.clone(), c.clone()),
                        _ => return Err(format!("additive_layer(): 2D clip '{base_name}' not found")),
                    };
                    let ov_c = match env.get(ov_name) {
                        Some(RuntimeVal::ClipBuilder2D { clip: Some(c), .. }) => c.clone(),
                        _ => return Err(format!("additive_layer(): 2D clip '{ov_name}' not found")),
                    };
                    (rig, base_c, ov_c)
                }
            };
            let mask_names = parse_str_list(get_kw(&call.args, "mask"))?;
            let mut mask_ids = Vec::with_capacity(mask_names.len());
            for bn in &mask_names {
                if let Some(lid) = rig.link_id(bn) {
                    mask_ids.push(lid);
                } else {
                    return Err(format!("additive_layer(): unknown 2D bone '{bn}'"));
                }
            }
            let weight = f64_kw(&call.args, "weight", 1.0)?;
            let out_name = opt_str(get_kw(&call.args, "name"))?
                .map(ToOwned::to_owned)
                .unwrap_or_else(|| format!("{}_{}", base_clip.name, overlay_clip.name));
            let layered = apply_additive_layer_2d(
                &rig,
                &base_clip,
                &overlay_clip,
                &mask_ids,
                weight,
                out_name.clone(),
            );
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: out_name,
                duration: layered.duration,
                fps: layered.fps,
                looped: layered.looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(Box::new(layered)),
            })
        }

        "root_motion" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("root_motion() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let mode = match opt_str(get_pos_or_kw(&call.args, 0, "mode"))?
            {
                None | Some("extract") => RootMotionMode::Extract,
                Some("in_place") | Some("inplace") => RootMotionMode::InPlace,
                Some("none") => RootMotionMode::None,
                Some(o) => return Err(format!("invalid root_motion mode '{o}'")),
            };
            if let Some(ref mut c) = clip {
                hang_cloth_2d(&rig, c);
                apply_root_motion_2d(&rig, c, mode);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "event" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("event() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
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
            if let Some(ref mut c) = clip {
                c.events.push(AnimEvent {
                    time,
                    name: ev_name,
                    value,
                });
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "hitbox" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("hitbox() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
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
                .unwrap_or(duration);
            let local_offset = opt_vec2(get_kw(&call.args, "at").or_else(|| get_kw(&call.args, "offset")))?
                .unwrap_or(Vec2::ZERO)
                * sc;
            let radius = f64_kw(&call.args, "radius", 0.22)?
                * sc;
            let damage = f64_kw(&call.args, "damage", 20.0)?;
            let kind = match opt_str(get_kw(&call.args, "kind"))? {
                None | Some("hitbox") | Some("attack") => HitboxKind::Hitbox,
                Some("hurtbox") => HitboxKind::Hurtbox,
                Some("iframe") | Some("i_frame") | Some("invuln") => HitboxKind::IFrame,
                Some(o) => return Err(format!("invalid hitbox kind '{o}'")),
            };
            if let Some(ref mut c) = clip {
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
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "swap_slot" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("swap_slot() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let time = get_kw(&call.args, "at")
                .or_else(|| get_kw(&call.args, "time"))
                .ok_or("swap_slot() requires at=<seconds>")?
                .as_f64()?;
            let slot = get_pos_or_kw(&call.args, 0, "slot")
                .ok_or("swap_slot() requires slot name")?
                .as_str()?
                .to_string();
            let attachment = get_kw(&call.args, "attachment")
                .or_else(|| get_kw(&call.args, "to"))
                .map(|v| v.as_str().map(ToOwned::to_owned))
                .transpose()?
                .unwrap_or_default();
            if let Some(ref mut c) = clip {
                c.slot_swaps.push(SlotSwap2D {
                    time,
                    slot,
                    attachment,
                });
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "pack_clips" => {
            let finalized = finalize_clip_builder_2d(input);
            let list_val = get_pos_or_kw(&call.args, 0, "clips")
                .ok_or("pack_clips() requires a list of clips, e.g. pack_clips([idle, walk, run])")?
                .as_list()?;
            let mut gathered: Vec<(Rig2D, Clip2D)> = Vec::new();
            if let RuntimeVal::ClipBuilder2D {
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
                    Some(RuntimeVal::ClipBuilder2D {
                        rig,
                        clip: Some(c),
                        ..
                    }) => gathered.push(((**rig).clone(), (**c).clone())),
                    _ => return Err(format!("pack_clips(): 2D clip '{cname}' not found")),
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
            Ok(RuntimeVal::ClipBuilder2D {
                rig: Box::new(rig),
                name: pname,
                duration: pdur,
                fps: pfps,
                looped: ploop,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(Box::new(primary)),
            })
        }

        "look_at" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("look_at() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let target = get_pos_or_kw(&call.args, 0, "target")
                .ok_or("look_at() requires target=(x,y)")?
                .as_vec2()?
                * sc;
            let weight = f64_kw(&call.args, "weight", 1.0)?;
            if let Some(ref mut c) = clip {
                apply_look_at_2d(&rig, c, target, weight);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "two_hand_grip" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("two_hand_grip() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let prop = opt_str(get_pos_or_kw(&call.args, 0, "prop"))?;
            let arm = str_kw(&call.args, "arm", "left")?;
            if let Some(ref mut c) = clip {
                apply_two_hand_grip_2d(&rig, c, prop, arm);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "jump_arc" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                keyframes,
                draw_orders,
                ..
            } = input
            else {
                return Err("jump_arc() requires a 2D animate() pipeline".into());
            };
            let height = f64_kw(&call.args, "height", 0.65)?
                * sc;
            let forward = f64_kw(&call.args, "forward", 0.60)?
                * sc;
            let c = generate_jump_arc_2d(&rig, name.clone(), duration, fps, height, forward);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates,
                ik_tracks: Vec::new(),
                keyframes,
                draw_orders,
                clip: Some(Box::new(c)),
            })
        }

        "dodge_roll" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                keyframes,
                draw_orders,
                ..
            } = input
            else {
                return Err("dodge_roll() requires a 2D animate() pipeline".into());
            };
            let dir_x = match get_kw(&call.args, "dir") {
                Some(Value::Tuple(v)) if !v.is_empty() => v[0].as_f64()?,
                Some(v) => v.as_f64()?,
                None => 1.0,
            };
            let dist = f64_kw(&call.args, "distance", 1.35)?
                * sc;
            let c = generate_dodge_roll_2d(&rig, name.clone(), duration, fps, dir_x, dist);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates,
                ik_tracks: Vec::new(),
                keyframes,
                draw_orders,
                clip: Some(Box::new(c)),
            })
        }

        "crouch_walk" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                keyframes,
                draw_orders,
                ..
            } = input
            else {
                return Err("crouch_walk() requires a 2D animate() pipeline".into());
            };
            let speed = f64_kw(&call.args, "speed", 0.75)?;
            let stride = f64_kw(&call.args, "stride", 0.55)?
                * sc;
            let c = generate_crouch_walk_2d(&rig, name.clone(), duration, fps, speed, stride);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates,
                ik_tracks: Vec::new(),
                keyframes,
                draw_orders,
                clip: Some(Box::new(c)),
            })
        }

        "strafe_pack" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                keyframes,
                draw_orders,
                ..
            } = input
            else {
                return Err("strafe_pack() requires a 2D animate() pipeline".into());
            };
            let speed = f64_kw(&call.args, "speed", 1.4)?;
            let stride = f64_kw(&call.args, "stride", 0.75)?
                * sc;
            let c = generate_strafe_pack_2d(&rig, name.clone(), duration, fps, speed, stride);
            let pname = c.name.clone();
            let pdur = c.duration;
            let ploop = c.looped;
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: pname,
                duration: pdur,
                fps,
                looped: ploop,
                actuates,
                ik_tracks: Vec::new(),
                keyframes,
                draw_orders,
                clip: Some(Box::new(c)),
            })
        }

        "quadruped_gait" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                actuates,
                keyframes,
                draw_orders,
                ..
            } = input
            else {
                return Err("quadruped_gait() requires a 2D animate() pipeline".into());
            };
            let gait = opt_str(get_pos_or_kw(&call.args, 0, "gait"))?.unwrap_or("gallop");
            let speed = f64_kw(&call.args, "speed", 3.8)?;
            let c = generate_quadruped_gait_2d(&rig, name.clone(), duration, fps, gait, speed);
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration: c.duration,
                fps,
                looped: c.looped,
                actuates,
                ik_tracks: Vec::new(),
                keyframes,
                draw_orders,
                clip: Some(Box::new(c)),
            })
        }

        "state_machine" => {
            let finalized = finalize_clip_builder_2d(input);
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                mut clip,
            } = finalized
            else {
                return Err("state_machine() requires a 2D clip/pack pipeline".into());
            };
            let sm_name = str_kw(&call.args, "name", "LocomotionSM2D")?
                .to_string();
            if let Some(ref mut c) = clip {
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
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "foot_lock" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("foot_lock() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let thresh = f64_kw(&call.args, "thresh", 0.05)?
                * sc;
            if let Some(ref mut c) = clip {
                apply_foot_lock_2d(&rig, c, thresh);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "polish_motion" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("polish_motion() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let passes = opt_f64(get_pos_or_kw(&call.args, 0, "passes"))?.unwrap_or(4.0) as usize;
            if let Some(ref mut c) = clip {
                apply_motion_polish_2d(&rig, c, passes);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "ragdoll_death" => {
            let finalized = finalize_clip_builder_2d(input);
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                fps,
                clip: Some(src_clip),
                ..
            } = finalized
            else {
                return Err("ragdoll_death() requires a 2D clip pipeline".into());
            };
            let trig = f64_kw(&call.args, "at", 0.15)?;
            let extra_dur = f64_kw(&call.args, "duration", 0.85)?;
            let impulse = vec2_kw(&call.args, "impulse", Vec2::new(-2.8, 1.5))?;
            let out_name = opt_str(get_kw(&call.args, "name"))?
                .map(ToOwned::to_owned)
                .unwrap_or_else(|| format!("{name}_ragdoll"));
            let rd = generate_ragdoll_death_2d(&rig, &src_clip, trig, extra_dur, impulse, out_name.clone());
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name: out_name,
                duration: rd.duration,
                fps,
                looped: false,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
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
                Some(RuntimeVal::ClipBuilder2D { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                _ => return Err(format!("pair_scene(): 2D clip '{a_name}' not found")),
            };
            let (rig_b, clip_b) = match env.get(b_name) {
                Some(RuntimeVal::ClipBuilder2D { rig, clip: Some(c), .. }) => (rig.clone(), c.clone()),
                _ => return Err(format!("pair_scene(): 2D clip '{b_name}' not found")),
            };
            let off_a = vec2_kw(&call.args, "offset_a", Vec2::new(-0.55, 0.0))?
                * sc;
            let off_b = vec2_kw(&call.args, "offset_b", Vec2::new(0.65, 0.0))?
                * sc;
            let flip_a = bool_kw(&call.args, "flip_a", false)?;
            let flip_b = bool_kw(&call.args, "flip_b", true)?;
            let sync_hb = bool_kw(&call.args, "sync_hitbox", true)?;
            let sname = str_kw(&call.args, "name", "pair_scene_2d")?
                .to_string();
            let (rig, clip) = compose_pair_scene_2d(
                &rig_a, &clip_a, off_a, flip_a, &rig_b, &clip_b, off_b, flip_b, sync_hb, sname.clone(),
            );
            Ok(RuntimeVal::ClipBuilder2D {
                rig: Box::new(rig),
                name: sname,
                duration: clip.duration,
                fps: clip.fps,
                looped: false,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                clip: Some(Box::new(clip)),
            })
        }

        "blink_cycle" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("blink_cycle() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let interval = f64_kw(&call.args, "interval", 2.6)?;
            let bdur = f64_kw(&call.args, "duration", 0.18)?;
            let phase = f64_kw(&call.args, "phase", 0.25)?;
            if let Some(ref mut c) = clip {
                apply_blink_cycle_2d(c, interval, bdur, phase);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "lip_sync" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("lip_sync() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let text = get_pos_or_kw(&call.args, 0, "text")
                .ok_or("lip_sync() requires text=\"...\"")?
                .as_str()?;
            let at = f64_kw(&call.args, "at", 0.05)?;
            let cps = f64_kw(&call.args, "cps", 12.0)?;
            if let Some(ref mut c) = clip {
                apply_lip_sync_2d(c, text, at, cps);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "stepped" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("stepped() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let target_fps = opt_f64(get_pos_or_kw(&call.args, 0, "fps"))?.unwrap_or(12.0);
            let keep_root_smooth = bool_kw(&call.args, "keep_root_smooth", true)?;
            if let Some(ref mut c) = clip {
                hang_cloth_2d(&rig, c);
                apply_stepped_2d(&rig, c, target_fps, keep_root_smooth);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "hitstop" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("hitstop() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
            let at = opt_f64(get_pos_or_kw(&call.args, 0, "at"))?.unwrap_or(duration * 0.35);
            let frames = f64_kw(&call.args, "frames", 3.0)?
                .max(1.0) as usize;
            let shake = f64_kw(&call.args, "shake", 0.015)?
                * sc;
            if let Some(ref mut c) = clip {
                hang_cloth_2d(&rig, c);
                apply_hitstop_2d(c, at, frames, shake);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }

        "jiggle_bone" => {
            let RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                mut actuates,
                ik_tracks,
                mut keyframes,
                mut draw_orders,
                mut clip,
            } = input
            else {
                return Err("jiggle_bone() requires a 2D animate() pipeline".into());
            };
            ensure_clip_2d(&rig, &name, duration, fps, looped, &mut actuates, &ik_tracks, &mut keyframes, &mut draw_orders, &mut clip);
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
            if let Some(ref mut c) = clip {
                apply_jiggle_bone_2d(&rig, c, &bones, stiffness, damping, amp, gravity);
            }
            Ok(RuntimeVal::ClipBuilder2D {
                rig,
                name,
                duration,
                fps,
                looped,
                actuates,
                ik_tracks,
                keyframes,
                draw_orders,
                clip,
            })
        }
        other => Err(format!("unknown 2D gamedev operator '{other}'")),
    }
}
