//! 2D BoneDry-Pipe DSL evaluator (`engine_2d`), cleanly decoupled from 3D `engine.rs` while
//! sharing `RuntimeVal`, `TxStore`, `AddonRegistry`, and polymorphic operator dispatch.

use crate::engine::{bool_kw, check_frames, count_kw, either, f64_kw, frames_of, get_kw, get_pos_or_kw, join_base, length_kw, lint_kw, name_at, named, names_of, need, need_at, opt_f64, opt_str, opt_vec2, range_kw, swing_kw, str_kw, unknown_bone, vec2_kw, BoneDryEngine, Moving, RuntimeVal, Swing};
use bonedry_bind::{
    bind_rigid_2d, bind_skin_2d, build_biped_2d, build_car_2d, build_plant_2d, build_quadruped_2d,
    build_ragdoll_2d, resize_biped_2d, BIPED_2D_HEIGHT, recompute_rig2d_inertia, PartInput2D, Skin2DConfig, Skin2DMethod,
};
use bonedry_core::d2::{parse_svg_str, SvgImportOptions};
use bonedry_core::dsl::{CallExpr, Value};
use bonedry_core::{
    Clip2D, DeformMode2D, DrawOrderEvent2D, EqualityConstraint2D, ExportArtifact, ExportContext2D,
    IkConstraint2D, IkSolver2DKind, JointKind2D, LinkId, LinkTrack2D, Mesh2D, PathConstraint2D, PathSpacing2D,
    Rig2D, Shape2D, Transform2D, TransformConstraint2D, Vec2,
};
use bonedry_export::{extrude_clip_2d_to_3d, extrude_rig_2d_to_3d, project_rig_3d_to_2d};
use bonedry_lint::{lint_rig_and_clip_2d, LintConfig};
use bonedry_motion::{
    apply_actuate_2d, apply_keyframes_2d, apply_secondary_chain_2d, apply_squash_stretch_2d, blend_rig2d_policy,
    generate_actuate_2d, generate_ik_track_multi_2d, generate_jump_cycle_2d, generate_simulate_2d,
    generate_walk_cycle_2d, generate_wind_sway_2d, rollout_rig2d_policy, smooth_clip_spring_2d,
    transition_inertial_quintic_2d, ActuateTarget2D, EaseMode, IkTrack2DSpec, Keyframe2DSpec,
    PolicyMlp, WalkCycle2DConfig,
};
use bonedry_solve::{
    resolve_clip_collisions_2d, simulate_cloth_2d, ClothSim2DConfig, CollisionResolveConfig2D,
    JointDrive2D, XpbdConfig2D,
};
use std::borrow::Cow;
use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

fn parse_vec2_list(v: Option<&Value>, scale: f64) -> Result<Vec<Vec2>, String> {
    let Some(val) = v else {
        return Ok(Vec::new());
    };
    let items = val.as_list()?;
    let mut out = Vec::with_capacity(items.len());
    for item in items {
        out.push(item.as_vec2()? * scale);
    }
    Ok(out)
}

pub(crate) fn parse_color_rgb(v: Option<&Value>) -> Result<Option<[f32; 3]>, String> {
    let Some(val) = v else {
        return Ok(None);
    };
    let c = val.as_vec3()?;
    Ok(Some([c.x as f32, c.y as f32, c.z as f32]))
}

fn parse_deform_mode_2d(v: Option<&Value>) -> Result<DeformMode2D, String> {
    match v.map(|x| x.as_str()).transpose()? {
        None | Some("cor") => Ok(DeformMode2D::Cor),
        Some("dqs") | Some("dual_complex") => Ok(DeformMode2D::DualComplex),
        Some("lbs") => Ok(DeformMode2D::Lbs),
        Some(other) => Err(format!("invalid 2D deform mode '{other}' (expected cor, dqs, or lbs)")),
    }
}

fn parse_ik_solver_2d(v: Option<&Value>) -> Result<IkSolver2DKind, String> {
    match v.map(|x| x.as_str()).transpose()? {
        None | Some("2bone") | Some("two_bone") => Ok(IkSolver2DKind::TwoBone),
        Some("fabrik") => Ok(IkSolver2DKind::Fabrik),
        Some("sdls") => Ok(IkSolver2DKind::Sdls),
        Some(other) => Err(format!("invalid 2D IK solver '{other}' (expected 2bone, fabrik, or sdls)")),
    }
}

/// Returns `true` if `call` should route to the 2D DSL evaluator.
pub(crate) fn is_2d_call(
    call: &CallExpr,
    input: &RuntimeVal,
    env: &HashMap<String, RuntimeVal>,
) -> bool {
    if matches!(
        input,
        RuntimeVal::Assembly2D(_) | RuntimeVal::Rig2D(_) | RuntimeVal::ClipBuilder2D(_)
    ) {
        return true;
    }
    if matches!(call.name.as_str(), "export" | "animate") {
        let named = if matches!(input, RuntimeVal::Rig(_) | RuntimeVal::ClipBuilder(_)) { None } else { get_pos_or_kw(&call.args, 0, "rig") };
        return named.and_then(|v| v.as_str().ok()).is_some_and(|n| matches!(env.get(n), Some(RuntimeVal::Rig2D(_))));
    }
    if matches!(
        call.name.as_str(),
        "pack_clips" | "mirror_clip" | "additive_layer" | "transition" | "pair_scene"
    ) {
        // Inspect first referenced clip variable in `env` to disambiguate 2D vs 3D standalone calls.
        let first_ref = get_pos_or_kw(&call.args, 0, "clips")
            .or_else(|| get_pos_or_kw(&call.args, 0, "base"))
            .or_else(|| get_pos_or_kw(&call.args, 0, "clip"))
            .or_else(|| get_pos_or_kw(&call.args, 0, "a"))
            .or_else(|| get_pos_or_kw(&call.args, 0, "from"));
        if let Some(val) = first_ref {
            let name_opt = match val {
                Value::List(items) => items.first().and_then(|v| v.as_str().ok()),
                _ => val.as_str().ok(),
            };
            if let Some(cname) = name_opt {
                if matches!(env.get(cname), Some(RuntimeVal::ClipBuilder2D(_))) {
                    return true;
                }
            }
        }
    }
    matches!(
        call.name.as_str(),
        "assembly_2d"
            | "load_svg"
            | "skeleton_2d"
            | "biped_2d"
            | "quadruped_2d"
            | "ragdoll_2d"
            | "car_2d"
            | "plant_2d"
            | "rope_2d"
            | "prop_chest_2d"
            | "prop_sign"
            | "prop_sign_2d"
            | "part_rect"
            | "part_rounded_rect"
            | "part_circle"
            | "part_capsule_2d"
            | "part_gear_2d"
            | "part_poly"
            | "part_edge"
            | "rig_2d"
            | "project_2d"
            | "transition_2d"
    )
}

/// While the body holds a pose, what hangs on `link` holds its shape too and only goes with the link.
fn hold_with(body: &[LinkTrack2D], holds: &[usize], link: Option<LinkId>, frames: &mut [Vec<Vec2>]) {
    let Some(tr) = body.iter().find(|t| Some(t.link_id) == link).filter(|_| holds.len() == frames.len()) else { return };
    let pose = |fi: usize| Transform2D::from_pos_angle(tr.positions[fi], tr.angles[fi]);
    let mut first = vec![None; frames.len()];
    for (fi, &held) in holds.iter().enumerate() {
        let from = *first[held].get_or_insert(fi);
        if from < fi {
            let (was, now) = (pose(from).inverse(), pose(fi));
            frames[fi] = frames[from].iter().map(|&p| now.transform_point(was.transform_point(p))).collect();
        }
    }
}

/// Simulate the garments of a clip, and of the clips packed in it, that have no movement yet.
pub(crate) fn hang_cloth_2d(rig: &Rig2D, clip: &mut Clip2D) {
    if clip.cloth_tracks.len() < rig.cloths.len() {
        let winds = clip.winds();
        let mut tracks = Vec::new();
        for (links, cfg) in &winds {
            let part = (winds.len() > 1).then(|| {
                let mut part = rig.clone();
                part.cloths.retain(|c| links.contains(&c.pins.first().map_or(0, |p| p.link.0)));
                part
            });
            clip.cloth_tracks.clear();
            simulate_cloth_2d(part.as_ref().unwrap_or(rig), clip, cfg);
            tracks.append(&mut clip.cloth_tracks);
        }
        clip.cloth_tracks = tracks;
        for (track, cloth) in clip.cloth_tracks.iter_mut().zip(&rig.cloths) {
            let link = cloth.pins.first().map(|p| p.link);
            hold_with(&clip.link_tracks, &clip.holds, link, &mut track.frames);
        }
    }
    clip.packed_clips.iter_mut().for_each(|c| hang_cloth_2d(rig, c));
}

/// Move the garments of a clip, and of the clips packed in it, by `cfg` from now on.
pub(crate) fn blow_2d(rig: &Rig2D, clip: &mut Clip2D, cfg: &ClothSim2DConfig) {
    clip.cloth_sim = Some(cfg.clone());
    // It moves them at every frame, also where stepped() or hitstop() before it held them.
    clip.holds.clear();
    clip.cloth_tracks.clear();
    hang_cloth_2d(rig, clip);
    clip.packed_clips.iter_mut().for_each(|c| blow_2d(rig, c, cfg));
}

/// A 2D figure, and the movement that a script builds up for it from animate() on.
#[derive(Debug, Clone)]
pub(crate) struct Moving2D {
    pub(crate) rig: Box<Rig2D>,
    pub(crate) name: String,
    pub(crate) duration: f64,
    pub(crate) fps: f64,
    pub(crate) looped: bool,
    /// The joint moves, kept for good like the keyframes and the draw orders: a new movement gets them all again.
    pub(crate) actuates: Vec<(ActuateTarget2D, Swing)>,
    pub(crate) ik_tracks: Vec<IkTrack2DSpec>,
    pub(crate) keyframes: Vec<Keyframe2DSpec>,
    pub(crate) draw_orders: Vec<DrawOrderEvent2D>,
    /// How many of the joint moves, keyframes and draw orders `clip` has.
    pub(crate) laid: [usize; 3],
    pub(crate) clip: Option<Box<Clip2D>>,
    /// The keyframes that a finished clip came with, and those of each clip packed with it: a joint move that poses a
    /// keyed bone anew has them laid over it again.
    pub(crate) held_keys: Vec<Vec<Keyframe2DSpec>>,
}

impl Moving2D {
    /// A finished clip and the figure it moves.
    #[inline(never)]
    pub(crate) fn of(rig: Box<Rig2D>, clip: Clip2D) -> RuntimeVal {
        let empty = Self {
            rig,
            name: String::new(),
            duration: 0.0,
            fps: 0.0,
            looped: false,
            actuates: Vec::new(),
            ik_tracks: Vec::new(),
            keyframes: Vec::new(),
            draw_orders: Vec::new(),
            laid: [0; 3],
            clip: None,
            held_keys: Vec::new(),
        };
        Box::new(empty).with(clip)
    }

    /// [`Self::of`] with the keyframes that the clip and those packed with it have.
    pub(crate) fn of_keyed(rig: Box<Rig2D>, clip: Clip2D, keys: Vec<Vec<Keyframe2DSpec>>) -> RuntimeVal {
        let mut done = Self::of(rig, clip);
        if let RuntimeVal::ClipBuilder2D(m) = &mut done {
            m.held_keys = keys;
        }
        done
    }

    /// The keyframes of the clip and of each clip packed with it.
    pub(crate) fn all_keys(&self) -> Vec<Vec<Keyframe2DSpec>> {
        let mut keys = self.held_keys.clone();
        keys.resize(1 + self.clip.as_ref().map_or(0, |c| c.packed_clips.len()), Vec::new());
        keys[0].extend(self.keyframes.iter().cloned());
        keys
    }

    /// The same figure with a new movement, over which the joint moves, keyframes and draw orders are laid again.
    #[inline(never)]
    pub(crate) fn with(mut self: Box<Self>, mut clip: Clip2D) -> RuntimeVal {
        if let Some(wind) = self.clip.and_then(|c| c.cloth_sim) {
            // cloth_sim() counts for the next movement too.
            clip.packed_clips.iter_mut().for_each(|c| c.cloth_sim = Some(wind.clone()));
            clip.cloth_sim.get_or_insert(wind);
        }
        self.name = clip.name.clone();
        self.duration = clip.duration;
        self.fps = clip.fps;
        self.looped = clip.looped;
        self.laid = [0; 3];
        self.held_keys.clear();
        self.clip = Some(Box::new(clip));
        RuntimeVal::ClipBuilder2D(self)
    }

    /// `with`, and a later ik_track() starts afresh.
    pub(crate) fn anew(mut self: Box<Self>, clip: Clip2D) -> RuntimeVal {
        self.ik_tracks.clear();
        self.with(clip)
    }

    /// Make the movement if there is none yet, then lay the joint moves, keyframes and draw orders over it that it does
    /// not have yet. The joint moves go to the clips packed with it too.
    #[inline(never)]
    pub(crate) fn lay(&mut self) -> &mut Clip2D {
        let Self { rig, name, duration, fps, looped, actuates, ik_tracks, keyframes, draw_orders, laid, clip, held_keys } = self;
        let on = |drives: &[(ActuateTarget2D, Swing)], looped: bool| -> Vec<ActuateTarget2D> {
            let drive = |(t, swing): &(ActuateTarget2D, Swing)| {
                let (continuous, cyclic) = swing.on(looped);
                ActuateTarget2D { continuous, cyclic, ..t.clone() }
            };
            drives.iter().map(drive).collect()
        };
        let clip = clip.get_or_insert_with(|| {
            if !ik_tracks.is_empty() {
                Box::new(generate_ik_track_multi_2d(rig, &*name, *duration, *fps, *looped, ik_tracks))
            } else if !actuates.is_empty() {
                laid[0] = actuates.len();
                Box::new(generate_actuate_2d(rig, &*name, *duration, *fps, *looped, &on(actuates, *looped), XpbdConfig2D::default()))
            } else {
                let mut c = Clip2D::new(&**name, *duration, *fps, *looped);
                apply_keyframes_2d(rig, &mut c, &[], &[]);
                Box::new(c)
            }
        });
        let mut posed_anew = vec![false; rig.links.len()];
        if laid[0] < actuates.len() {
            let new = &actuates[laid[0]..];
            posed_anew = apply_actuate_2d(rig, clip, &on(new, clip.looped));
            for (k, c) in clip.packed_clips.iter_mut().enumerate() {
                let posed_anew = apply_actuate_2d(rig, c, &on(new, c.looped));
                let mut keys = held_keys.get(k + 1).cloned().unwrap_or_default();
                keys.retain(|key| posed_anew[key.link.0]);
                apply_keyframes_2d(rig, c, &keys, &[]);
                c.cloth_tracks.clear();
            }
        }
        if laid[0] < actuates.len() || laid[1] < keyframes.len() {
            // The garments hung from the poses that changed.
            clip.cloth_tracks.clear();
        }
        // A keyframe laid before the joint moves counts over them all the same.
        let (old, new) = keyframes.split_at(laid[1]);
        let mut keys = [held_keys.first().map_or(&[][..], |k| k), old].concat();
        keys.retain(|key| posed_anew[key.link.0]);
        keys.extend_from_slice(new);
        apply_keyframes_2d(rig, clip, &keys, &draw_orders[laid[2]..]);
        *laid = [actuates.len(), keyframes.len(), draw_orders.len()];
        clip
    }

    #[inline(never)]
    pub(crate) fn finish(&mut self) {
        if self.clip.is_some() || !(self.actuates.is_empty() && self.ik_tracks.is_empty() && self.keyframes.is_empty() && self.draw_orders.is_empty()) {
            self.lay();
        }
        if let Some(c) = &mut self.clip {
            hang_cloth_2d(&self.rig, c);
        }
    }
}

/// The figure and its movement, for a stage that changes the movement.
#[inline(never)]
pub(crate) fn moving_2d<'a>(val: &'a mut RuntimeVal, op: &str) -> Result<(&'a Rig2D, &'a mut Clip2D), String> {
    let RuntimeVal::ClipBuilder2D(m) = val else {
        return Err(format!("{op} requires a 2D animate() pipeline"));
    };
    m.lay();
    let m = &mut **m;
    Ok((&*m.rig, m.clip.as_deref_mut().expect("lay() makes a clip")))
}

/// What animate() began, for a stage that makes a new movement.
#[inline(never)]
pub(crate) fn animated_2d(val: RuntimeVal, op: &str) -> Result<Box<Moving2D>, String> {
    match val {
        RuntimeVal::ClipBuilder2D(m) => Ok(m),
        _ => Err(format!("{op}() requires a 2D animate() pipeline")),
    }
}

/// A clip that a script has given a name, and its figure. After animate() alone the figure stands still.
#[inline(never)]
pub(crate) fn clip_named_2d<'a>(env: &'a HashMap<String, RuntimeVal>, name: &str, op: &str) -> Result<(&'a Box<Rig2D>, Cow<'a, Clip2D>), String> {
    match env.get(name) {
        Some(RuntimeVal::ClipBuilder2D(m)) => {
            Ok((&m.rig, m.clip.as_deref().map_or_else(|| Cow::Owned(m.clone().lay().clone()), Cow::Borrowed)))
        }
        _ => Err(format!("{op}(): 2D clip '{name}' not found")),
    }
}

/// The bone or part that an argument names.
#[inline(never)]
pub(crate) fn bone_2d(rig: &Rig2D, call: &CallExpr, name: &Value) -> Result<LinkId, String> {
    let name = name.as_str()?;
    rig.link_id(name).ok_or_else(|| unknown_bone(call, name))
}

/// The bones that a list names; none if it is not given.
#[inline(never)]
pub(crate) fn bones_2d(rig: &Rig2D, call: &CallExpr, names: Option<&Value>) -> Result<Vec<LinkId>, String> {
    names_of(names)?.into_iter().map(|n| rig.link_id(n).ok_or_else(|| unknown_bone(call, n))).collect()
}

/// Give a two-legged figure the `height` its script asks for.
fn stand_as_tall_as_asked(rig: &mut Rig2D, args: &[bonedry_core::dsl::Arg], units_scale: f64) -> Result<(), String> {
    if let Some(height) = opt_f64(get_kw(args, "height"))?.map(|h| h * units_scale) {
        if !(0.05..=50.0).contains(&height) {
            return Err(format!("height must be from 0.05 to 50 m, not {height}"));
        }
        resize_biped_2d(rig, height / BIPED_2D_HEIGHT);
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn eval_call_2d(
    engine: &BoneDryEngine,
    call: &CallExpr,
    input: RuntimeVal,
    env: &HashMap<String, RuntimeVal>,
    units_scale: f64,
    ppu_2d: f64,
    lint_cfg: &mut LintConfig,
    pending_artifacts: &mut Vec<ExportArtifact>,
    base_dir: Option<&Path>,
) -> Result<RuntimeVal, String> {
    let sc = units_scale;
    match call.name.as_str() {
        "assembly_2d" => Ok(RuntimeVal::Assembly2D(Vec::new())),

        "load_svg" => {
            let raw_path = name_at(call, 0, "path")?;
            let ppu = f64_kw(&call.args, "ppu", ppu_2d)?;
            let refine = opt_f64(get_kw(&call.args, "refine"))?
                .map(|e| e * sc);
            let svg_text = if raw_path.trim_start().starts_with("<svg") {
                raw_path.to_string()
            } else {
                let bytes = engine.read_input_bytes_pub(raw_path, base_dir)?;
                String::from_utf8(bytes)
                    .map_err(|e| format!("SVG '{raw_path}' is not valid UTF-8: {e}"))?
            };
            let svg_parts = parse_svg_str(
                &svg_text,
                &SvgImportOptions {
                    ppu,
                    curve_steps: 10,
                    refine_edge: refine,
                },
            )?;
            let mut parts = match input {
                RuntimeVal::Assembly2D(p) => p,
                _ => Vec::new(),
            };
            for sp in svg_parts {
                parts.push(PartInput2D {
                    name: sp.name,
                    mesh: Some(Arc::new(sp.mesh)),
                    colliders: Vec::new(),
                    rest_world: Transform2D::from_pos(sp.center_world),
                    z_order: sp.z_order,
                    is_static: false,
                    restitution: 0.2,
                    friction: 0.5,
                    density: None,
                    tags: Vec::new(),
                });
            }
            Ok(RuntimeVal::Assembly2D(parts))
        }

        "part_rect" | "part_rounded_rect" | "part_circle" | "part_capsule" | "part_capsule_2d"
        | "part_gear_2d" | "part_gear" | "part_poly" | "part_edge" => {
            let mut parts = match input {
                RuntimeVal::Assembly2D(p) => p,
                RuntimeVal::Unit => Vec::new(),
                _ => return Err(format!("{} expects a 2D assembly input", call.name)),
            };
            let name = get_pos_or_kw(&call.args, 0, "name")
                .ok_or_else(|| format!("{} expects part name", call.name))?
                .as_str()?.to_string();
            let at = vec2_kw(&call.args, "at", Vec2::ZERO)? * sc;
            let angle_deg = opt_f64(either(&call.args, "angle", "rot"))?
                .unwrap_or(0.0);
            let z_order = f64_kw(&call.args, "z_order", parts.len() as f64)?
                .round() as i32;
            let is_static = bool_kw(&call.args, "static", false)?;
            let restitution = f64_kw(&call.args, "restitution", 0.2)?;
            let friction = f64_kw(&call.args, "friction", 0.5)?;
            let density = opt_f64(get_kw(&call.args, "density"))?;
            let color = parse_color_rgb(get_kw(&call.args, "color"))?;
            let tag_opt = opt_str(get_kw(&call.args, "tag"))?;
            let tags = tag_opt.map(|t| vec![t.to_string()]).unwrap_or_default();

            let (mesh_opt, colliders, static_force) = match call.name.as_str() {
                "part_rect" => {
                    let sz = need(call, "size=(w,h)")?.as_vec2()? * sc;
                    let mut m = Mesh2D::make_rect(&name, sz.x, sz.y);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let col = Shape2D::Rect { center: Vec2::ZERO, half_extents: sz * 0.5 };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_rounded_rect" => {
                    let sz = need(call, "size=(w,h)")?.as_vec2()? * sc;
                    let r = opt_f64(either(&call.args, "r", "radius"))?.map_or(0.02, |v| v * sc);
                    let mut m = Mesh2D::make_rounded_rect(&name, sz.x, sz.y, r, 4);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let col = Shape2D::Rect { center: Vec2::ZERO, half_extents: sz * 0.5 };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_circle" => {
                    let r = either(&call.args, "r", "radius")
                        .ok_or("part_circle requires r=R")?
                        .as_f64()? * sc;
                    let segs = f64_kw(&call.args, "segs", 28.0)? as usize;
                    let mut m = Mesh2D::make_circle(&name, r, segs);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let col = Shape2D::Circle { center: Vec2::ZERO, radius: r };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_capsule" | "part_capsule_2d" => {
                    let r = need(call, "r=R")?.as_f64()? * sc;
                    let len = need(call, "len=L")?.as_f64()? * sc;
                    let vert = bool_kw(&call.args, "vertical", false)?;
                    let mut m = Mesh2D::make_capsule(&name, r, len, vert, 12);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let hl = 0.5 * len;
                    let col = if vert {
                        Shape2D::Capsule { a: Vec2::new(0.0, -hl), b: Vec2::new(0.0, hl), radius: r }
                    } else {
                        Shape2D::Capsule { a: Vec2::new(-hl, 0.0), b: Vec2::new(hl, 0.0), radius: r }
                    };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_gear_2d" | "part_gear" => {
                    let teeth = f64_kw(&call.args, "teeth", 16.0)? as usize;
                    let module = length_kw(&call.args, "module", 0.01, sc)?;
                    let mut m = Mesh2D::make_gear(&name, teeth, module);
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    let pitch_r = 0.5 * (teeth as f64) * module;
                    let col = Shape2D::Circle { center: Vec2::ZERO, radius: pitch_r };
                    (Some(Arc::new(m)), vec![col], false)
                }
                "part_poly" => {
                    let pts = parse_vec2_list(get_kw(&call.args, "pts"), sc)?;
                    if pts.len() < 3 {
                        return Err("part_poly requires pts=[(x,y), ...] with >= 3 points".into());
                    }
                    let refine = opt_f64(get_kw(&call.args, "refine"))?
                        .map(|e| e * sc);
                    let mut m = if let Some(edge) = refine {
                        Mesh2D::make_polygon_refined(&name, &pts, edge)
                    } else {
                        Mesh2D::make_polygon(&name, &pts)
                    };
                    if let Some(c) = color { m = m.with_color(c[0], c[1], c[2]); }
                    (Some(Arc::new(m)), Vec::new(), false)
                }
                "part_edge" => {
                    let pts = parse_vec2_list(get_kw(&call.args, "pts"), sc)?;
                    if pts.len() < 2 {
                        return Err("part_edge requires pts=[(x,y), ...] with >= 2 points".into());
                    }
                    let closed = bool_kw(&call.args, "closed", false)?;
                    (None, vec![Shape2D::EdgeChain { points: pts, closed }], true)
                }
                _ => unreachable!(),
            };

            parts.push(PartInput2D {
                name,
                mesh: mesh_opt,
                colliders,
                rest_world: Transform2D::from_pos_angle(at, angle_deg.to_radians()),
                z_order,
                is_static: is_static || static_force,
                restitution,
                friction,
                density,
                tags,
            });
            Ok(RuntimeVal::Assembly2D(parts))
        }

        "rig_2d" | "rig_from_parts" => {
            let parts = match input {
                RuntimeVal::Assembly2D(p) => p,
                _ => return Err("rig_2d expects a 2D assembly input".into()),
            };
            let root = opt_str(get_kw(&call.args, "root"))?;
            let name = str_kw(&call.args, "name", "rig_2d")?;
            let density = f64_kw(&call.args, "density", 100.0)?;
            let gravity = vec2_kw(&call.args, "gravity", Vec2::new(0.0, -9.81))?;
            let ground_y = opt_f64(get_kw(&call.args, "ground_y"))?
                .map(|y| y * sc);
            let ppu = f64_kw(&call.args, "ppu", ppu_2d)?;
            let rig = bind_rigid_2d(name, root, &parts, density, gravity, ground_y, ppu)?;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "skeleton_2d" => {
            let name = named(call, "skeleton_2d")?;
            let mut rig = Rig2D::new(name);
            rig.ppu = f64_kw(&call.args, "ppu", ppu_2d)?;
            rig.ground_y = opt_f64(get_kw(&call.args, "ground_y"))?
                .map(|y| y * sc);
            Ok(RuntimeVal::Rig2D(rig))
        }

        "biped_2d" => {
            let name = named(call, "biped_2d")?;
            let style = str_kw(&call.args, "style", "side")?;
            let mut rig = build_biped_2d(name, style);
            stand_as_tall_as_asked(&mut rig, &call.args, units_scale)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "quadruped_2d" => {
            let name = named(call, "quadruped_2d")?;
            let mut rig = build_quadruped_2d(name);
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "ragdoll_2d" => {
            let name = named(call, "ragdoll_2d")?;
            let mut rig = build_ragdoll_2d(name);
            stand_as_tall_as_asked(&mut rig, &call.args, units_scale)?;
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "car_2d" => {
            let name = named(call, "car_2d")?;
            let mut rig = build_car_2d(name);
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "plant_2d" => {
            let name = named(call, "plant_2d")?;
            let mut rig = build_plant_2d(name);
            rig.ppu = ppu_2d;
            Ok(RuntimeVal::Rig2D(rig))
        }

        "bone" | "bone_2d" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = name_at(call, 0, "name")?.to_string();
            let parent_id = get_kw(&call.args, "parent").map(|p| bone_2d(&rig, call, p)).transpose()?;
            let head = need(call, "head=(x,y)")?.as_vec2()? * sc;
            let tail = need(call, "tail=(x,y)")?.as_vec2()? * sc;
            let z_order = f64_kw(&call.args, "z_order", 0.0)?
                .round() as i32;
            let tag = opt_str(get_kw(&call.args, "tag"))?
                .map(ToOwned::to_owned);
            let lid = rig.add_bone_world(name, parent_id, head, tail, z_order, tag);
            if let Some(r) = opt_f64(get_kw(&call.args, "radius"))? {
                let len = rig.links[lid.0].bone_length.unwrap_or(0.1);
                let mut m = Mesh2D::make_capsule(&rig.links[lid.0].name, r * sc, len, false, 10)
                    .transformed(&Transform2D::from_pos(Vec2::new(0.5 * len, 0.0)));
                if let Some(c) = parse_color_rgb(get_kw(&call.args, "color"))? {
                    m = m.with_color(c[0], c[1], c[2]);
                }
                rig.links[lid.0].mesh = Some(Arc::new(m));
            }
            Ok(RuntimeVal::Rig2D(rig))
        }

        "bind_skin_2d" | "bind_skin" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let mesh_name = name_at(call, 0, "mesh=\"part_name\"")?;
            let (mesh_arc, mesh_rest_world, default_z) = env
                .values()
                .find_map(|v| match v {
                    RuntimeVal::Assembly2D(parts) => parts.iter().find(|p| p.name == mesh_name).and_then(|p| {
                        p.mesh.clone().map(|m| (m, p.rest_world, p.z_order))
                    }),
                    _ => None,
                })
                .or_else(|| {
                    engine
                        .store
                        .current
                        .parts_2d
                        .get(mesh_name)
                        .cloned()
                        .map(|m| (m, Transform2D::IDENTITY, 0))
                })
                .ok_or_else(|| format!("2D mesh part '{mesh_name}' not found"))?;
            let method = match opt_str(get_kw(&call.args, "method"))? {
                Some("harmonic") => Skin2DMethod::Harmonic,
                _ => Skin2DMethod::Geodesic,
            };
            let res = f64_kw(&call.args, "res", 64.0)? as usize;
            let stiffness = f64_kw(&call.args, "stiffness", 0.55)?;
            let cor = bool_kw(&call.args, "cor", true)?;
            let mode = parse_deform_mode_2d(get_kw(&call.args, "mode"))?;
            let z_order = opt_f64(get_kw(&call.args, "z_order"))?
                .map(|z| z as i32)
                .unwrap_or(default_z);
            let mut joint_links = bones_2d(&rig, call, get_kw(&call.args, "bones"))?;
            if joint_links.is_empty() {
                joint_links = rig.links.iter().map(|l| l.id).collect();
            }
            let sm = bind_skin_2d(
                &rig,
                mesh_arc,
                mesh_rest_world,
                &joint_links,
                &Skin2DConfig {
                    resolution: res,
                    stiffness,
                    method,
                    compute_cor: cor,
                    deform_mode: mode,
                    z_order,
                },
            )?;
            rig.skinned_meshes.push(sm);
            Ok(RuntimeVal::Rig2D(rig))
        }

        "joint" | "joint_2d" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = name_at(call, 0, "name")?.to_string();
            let parent = bone_2d(&rig, call, need(call, "parent")?)?;
            let child = bone_2d(&rig, call, need(call, "child")?)?;
            let jtype = str_kw(&call.args, "type", "revolute")?;
            let anchor = opt_vec2(either(&call.args, "at", "anchor"))?
                .map(|v| v * sc)
                .unwrap_or(rig.links[child.0].rest_world.pos);
            let axis = vec2_kw(&call.args, "axis", Vec2::X)?;
            let damping = f64_kw(&call.args, "damping", 0.05)?;
            let compliance = f64_kw(&call.args, "compliance", 0.0)?;

            let kind = match jtype {
                "fixed" => JointKind2D::Fixed,
                "weld" => JointKind2D::Weld { compliance },
                "revolute" | "hinge" => {
                    let range = range_kw(&call.args, "range")?.map(|(lo, hi)| (lo.to_radians(), hi.to_radians()));
                    JointKind2D::Revolute { range }
                }
                "prismatic" | "slider" => {
                    let range = range_kw(&call.args, "range")?.map(|(lo, hi)| (lo * sc, hi * sc));
                    JointKind2D::Prismatic { axis, range }
                }
                "distance" => {
                    let (min_d, max_d) = range_kw(&call.args, "range")?
                        .map(|(a, b)| (a * sc, b * sc))
                        .unwrap_or_else(|| {
                            let d = rig.links[parent.0].rest_world.pos.distance(rig.links[child.0].rest_world.pos);
                            (d, d)
                        });
                    JointKind2D::Distance { min: min_d, max: max_d, compliance }
                }
                "spring" => {
                    let rest_len = opt_f64(get_kw(&call.args, "rest_len"))?
                        .map(|v| v * sc)
                        .unwrap_or_else(|| {
                            rig.links[parent.0].rest_world.pos.distance(rig.links[child.0].rest_world.pos)
                        });
                    let stiffness = f64_kw(&call.args, "stiffness", 200.0)?;
                    JointKind2D::Spring { rest_len, stiffness, damping }
                }
                "wheel" => {
                    let stiffness = f64_kw(&call.args, "stiffness", 800.0)?;
                    let range = range_kw(&call.args, "range")?.map(|(a, b)| (a * sc, b * sc));
                    JointKind2D::Wheel {
                        axis,
                        suspension_stiffness: stiffness,
                        suspension_damping: damping,
                        range,
                    }
                }
                other => return Err(format!("unknown 2D joint type '{other}'")),
            };

            let jid = rig.add_joint_world(name, parent, child, kind, anchor, axis, damping);
            if let Some(mt) = opt_f64(get_kw(&call.args, "max_torque"))? {
                rig.joints[jid.0].max_torque = Some(mt);
            }
            Ok(RuntimeVal::Rig2D(rig))
        }

        "loop_pin" | "loop_pin_2d" | "loop_connect" | "loop_weld" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = name_at(call, 0, "name")?.to_string();
            let la = bone_2d(&rig, call, need(call, "a")?)?;
            let lb = bone_2d(&rig, call, need(call, "b")?)?;
            let (anchor_a, anchor_b) = if let Some(at_v) = get_kw(&call.args, "at") {
                let w = at_v.as_vec2()? * sc;
                (
                    rig.links[la.0].rest_world.inverse().transform_point(w),
                    rig.links[lb.0].rest_world.inverse().transform_point(w),
                )
            } else {
                let aa = vec2_kw(&call.args, "anchor_a", Vec2::ZERO)? * sc;
                let ab = vec2_kw(&call.args, "anchor_b", Vec2::ZERO)? * sc;
                (aa, ab)
            };
            let compliance = f64_kw(&call.args, "compliance", 0.0)?;
            rig.add_contact_exclude(la, lb);
            if call.name == "loop_weld" {
                let rel_angle = bonedry_core::d2::angle_diff(
                    rig.links[la.0].rest_world.rot.angle(),
                    rig.links[lb.0].rest_world.rot.angle(),
                );
                rig.equalities.push(EqualityConstraint2D::WeldConnect {
                    name,
                    link_a: la,
                    anchor_a,
                    link_b: lb,
                    anchor_b,
                    rel_angle,
                    compliance,
                });
            } else {
                rig.equalities.push(EqualityConstraint2D::PinConnect {
                    name,
                    link_a: la,
                    anchor_a,
                    link_b: lb,
                    anchor_b,
                    compliance,
                });
            }
            Ok(RuntimeVal::Rig2D(rig))
        }

        "gear_couple" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = name_at(call, 0, "name")?.to_string();
            let mn = need(call, "master")?.as_str()?;
            let sn = need(call, "slave")?.as_str()?;
            let mj = rig.joint_id(mn).ok_or_else(|| format!("unknown joint '{mn}'"))?;
            let sj = rig.joint_id(sn).ok_or_else(|| format!("unknown joint '{sn}'"))?;
            let ratio = f64_kw(&call.args, "ratio", -1.0)?;
            let phase_offset = f64_kw(&call.args, "phase", 0.0)?
                .to_radians();
            rig.equalities.push(EqualityConstraint2D::GearCouple {
                name,
                master_joint: mj,
                slave_joint: sj,
                ratio,
                phase_offset,
                compliance: 0.0,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "piston" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = name_at(call, 0, "name")?.to_string();
            let bl = bone_2d(&rig, call, need(call, "base")?)?;
            let tl = bone_2d(&rig, call, need(call, "target")?)?;
            let ba = vec2_kw(&call.args, "base_anchor", Vec2::ZERO)? * sc;
            let ta = vec2_kw(&call.args, "target_anchor", Vec2::ZERO)? * sc;
            let stroke = range_kw(&call.args, "stroke")?.map_or((0.05, 0.50), |(a, b)| (a * sc, b * sc));
            rig.equalities.push(EqualityConstraint2D::Piston {
                name,
                base_link: bl,
                base_anchor: ba,
                target_link: tl,
                target_anchor: ta,
                cylinder_link: bl,
                rod_link: tl,
                stroke_range: stroke,
                compliance: 0.0,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "ik_constraint" | "ik_2d" | "ik_constraint_2d" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = name_at(call, 0, "name")?.to_string();
            let bones = bones_2d(&rig, call, get_kw(&call.args, "bones"))?;
            let target_world = vec2_kw(&call.args, "target", Vec2::ZERO)? * sc;
            let bend_dir = match get_kw(&call.args, "bend") {
                Some(Value::Str(s)) => {
                    if s.eq_ignore_ascii_case("cw") || s == "-1" {
                        -1
                    } else {
                        1
                    }
                }
                Some(v) => {
                    if v.as_f64()? < 0.0 {
                        -1
                    } else {
                        1
                    }
                }
                None => 1,
            };
            let softness = f64_kw(&call.args, "soft", 0.0)? * sc;
            let stretch = bool_kw(&call.args, "stretch", false)?;
            let max_stretch = f64_kw(&call.args, "max_stretch", 1.35)?;
            let mix = f64_kw(&call.args, "mix", 1.0)?;
            let solver = parse_ik_solver_2d(get_kw(&call.args, "solver"))?;
            rig.ik_constraints.push(IkConstraint2D {
                name,
                bones,
                target_world,
                bend_dir,
                softness,
                stretch,
                max_stretch,
                mix,
                solver,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "path_constraint" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = name_at(call, 0, "name")?.to_string();
            let bones = bones_2d(&rig, call, get_kw(&call.args, "bones"))?;
            let points = parse_vec2_list(get_kw(&call.args, "pts"), sc)?;
            let closed = bool_kw(&call.args, "closed", false)?;
            let offset = f64_kw(&call.args, "offset", 0.0)? * sc;
            let mix = f64_kw(&call.args, "mix", 1.0)?;
            rig.path_constraints.push(PathConstraint2D {
                name,
                bones,
                points,
                closed,
                position_offset: offset,
                spacing: PathSpacing2D::Length,
                mix,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "aim_constraint" | "transform_constraint" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let name = name_at(call, 0, "name")?.to_string();
            let bone = bone_2d(&rig, call, need(call, "bone")?)?;
            let target = bone_2d(&rig, call, need(call, "target")?)?;
            let mix = f64_kw(&call.args, "mix", 1.0)?;
            let offset_angle = f64_kw(&call.args, "offset", 0.0)?
                .to_radians();
            rig.transform_constraints.push(TransformConstraint2D {
                name,
                bone,
                target,
                pos_mix: if call.name == "aim_constraint" { 0.0 } else { mix },
                rot_mix: mix,
                scale_mix: 0.0,
                aim: call.name == "aim_constraint",
                offset_angle,
            });
            Ok(RuntimeVal::Rig2D(rig))
        }

        "contact_exclude" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let la = bone_2d(&rig, call, need_at(call, 0, "a")?)?;
            let lb = bone_2d(&rig, call, need_at(call, 1, "b")?)?;
            rig.add_contact_exclude(la, lb);
            Ok(RuntimeVal::Rig2D(rig))
        }

        "auto_inertia" => {
            let mut rig = expect_rig_2d(input, &call.name)?;
            let density = f64_kw(&call.args, "density", 100.0)?;
            recompute_rig2d_inertia(&mut rig, density);
            Ok(RuntimeVal::Rig2D(rig))
        }

        // 2D <-> 3D Bridge operators
        "extrude_3d" => {
            let depth = length_kw(&call.args, "depth", 0.05, sc)?;
            match input {
                RuntimeVal::Rig2D(r2) => Ok(RuntimeVal::Rig(extrude_rig_2d_to_3d(&r2, depth))),
                mut val => {
                    let (rig, c) = moving_2d(&mut val, "extrude_3d()")?;
                    hang_cloth_2d(rig, c);
                    Ok(Moving::of(Box::new(extrude_rig_2d_to_3d(rig, depth)), extrude_clip_2d_to_3d(rig, c, depth)))
                }
            }
        }

        "project_2d" => {
            let plane = opt_str(get_pos_or_kw(&call.args, 0, "plane"))?.unwrap_or("xz");
            match input {
                RuntimeVal::Rig(r3) => {
                    let (flat, left_out) = project_rig_3d_to_2d(&r3, plane);
                    engine.notes.borrow_mut().extend(left_out);
                    Ok(RuntimeVal::Rig2D(flat))
                }
                _ => Err("project_2d expects a 3D rig input".into()),
            }
        }

        // 2D Animation Pipeline
        "animate" | "animate_2d" => {
            // animate("rig") alone starts from the rig of that name.
            let input = match (input, get_pos_or_kw(&call.args, 0, "rig").and_then(|v| v.as_str().ok()).and_then(|n| env.get(n))) {
                (RuntimeVal::Rig2D(rig), _) => RuntimeVal::Rig2D(rig),
                (_, Some(RuntimeVal::Rig2D(rig))) => RuntimeVal::Rig2D(rig.clone()),
                (other, _) => other,
            };
            let rig = rig_with_bones_2d(input, &call.name)?;
            let name = str_kw(&call.args, "name", "clip_2d")?.to_string();
            let duration = f64_kw(&call.args, "duration", 2.0)?;
            let fps = f64_kw(&call.args, "fps", 30.0)?;
            check_frames(duration, fps)?;
            let looped = bool_kw(&call.args, "loop", true)?;
            Ok(RuntimeVal::ClipBuilder2D(Box::new(Moving2D {
                rig: Box::new(rig),
                name,
                duration,
                fps,
                looped,
                actuates: Vec::new(),
                ik_tracks: Vec::new(),
                keyframes: Vec::new(),
                draw_orders: Vec::new(),
                laid: [0; 3],
                clip: None,
                held_keys: Vec::new(),
            })))
        }

        "simulate" | "simulate_2d" => {
            let m = animated_2d(input, &call.name)?;
            let substeps = count_kw(&call.args, "substeps", 12, 1000)?;
            let iters = count_kw(&call.args, "iterations", 6, 1000)?;
            let passes = frames_of(m.duration, m.fps) * (substeps * iters) as f64;
            if passes > 1e8 {
                return Err(format!("{} s with {substeps} substeps of {iters} iterations is {passes:.0} solver passes: the limit is 100000000", m.duration));
            }
            let damping = f64_kw(&call.args, "damping", 0.02)?;
            let contacts = bool_kw(&call.args, "contacts", true)?;
            let gravity = vec2_kw(&call.args, "gravity", m.rig.gravity)?;

            // Optional motor speed for wheel/revolute joints (e.g. `drive="j_wheel_rear"`, `speed=-12`)
            let mut drives = HashMap::new();
            let max_torque = f64_kw(&call.args, "max_torque", 500.0)?;
            if let Some(jname) = opt_str(get_kw(&call.args, "drive"))? {
                let spd = f64_kw(&call.args, "speed", -10.0)?;
                if jname == "wheels" {
                    for j in &m.rig.joints {
                        if matches!(j.kind, JointKind2D::Wheel { .. }) {
                            drives.insert(j.id, JointDrive2D::Velocity { target_vel: spd, max_torque });
                        }
                    }
                } else if let Some(jid) = m.rig.joint_id(jname) {
                    drives.insert(jid, JointDrive2D::Velocity { target_vel: spd, max_torque });
                }
            }
            let mut init_vels = HashMap::new();
            let pushes = match get_kw(&call.args, "impulse") {
                None => Vec::new(),
                Some(list @ Value::List(_)) => parse_vec2_list(Some(list), 1.0)?,
                Some(one) => vec![one.as_vec2()?],
            };
            let targets = bones_2d(&m.rig, call, get_kw(&call.args, "target"))?;
            let targets = if targets.is_empty() { vec![m.rig.root] } else { targets };
            // One push goes to every target; several need a target each.
            if pushes.len() > 1 && pushes.len() != targets.len() {
                return Err(format!("simulate(): {} impulses need as many targets, and there are {}", pushes.len(), targets.len()));
            }
            for (k, link) in targets.iter().enumerate() {
                if let Some(push) = pushes.get(k).or(pushes.first()) {
                    init_vels.insert(*link, (*push, 0.0));
                }
            }

            let cfg = XpbdConfig2D {
                substeps,
                iterations_per_substep: iters,
                velocity_damping: damping,
                angular_damping: damping * 1.5,
                gravity,
                enable_contacts: contacts,
                collision_margin: 0.0,
                contact_compliance: 0.0,
            };
            let sim_clip =
                generate_simulate_2d(&m.rig, &m.name, m.duration, m.fps, cfg, &init_vels, &drives);
            Ok(m.with(sim_clip))
        }

        "actuate" | "actuate_2d" => {
            let mut m = animated_2d(input, &call.name)?;
            let jname = name_at(call, 0, "joint")?;
            let jid = m.rig
                .joint_id(jname)
                .ok_or_else(|| format!("unknown 2D joint '{jname}'"))?;
            let is_linear = matches!(
                m.rig.joints[jid.0].kind,
                JointKind2D::Prismatic { .. } | JointKind2D::Wheel { .. }
            );
            let raw_from = f64_kw(&call.args, "from", 0.0)?;
            let raw_to = f64_kw(&call.args, "to", 360.0)?;
            let (from, to) = if is_linear {
                (raw_from * sc, raw_to * sc)
            } else {
                (raw_from.to_radians(), raw_to.to_radians())
            };
            let ease = opt_str(get_kw(&call.args, "ease"))?
                .map(EaseMode::parse)
                .unwrap_or(EaseMode::Smoothstep);
            let swing = swing_kw(&call.args, (!is_linear).then_some(raw_to - raw_from))?;
            let target = ActuateTarget2D {
                joint_id: jid,
                from,
                to,
                ease,
                cyclic: false,
                continuous: false,
            };
            m.actuates.push((target, swing));
            Ok(RuntimeVal::ClipBuilder2D(m))
        }

        "ik_track" | "ik_track_2d" => {
            let mut m = animated_2d(input, &call.name)?;
            let link = need_at(call, 0, "link")?;
            let lid = bone_2d(&m.rig, call, link)?;
            if bonedry_solve::active_chain_dofs_2d(&m.rig, lid).is_empty() {
                return Err(crate::engine::nothing_moves(link.as_str()?));
            }
            let default_tip = Vec2::new(m.rig.links[lid.0].bone_length.unwrap_or(0.0), 0.0);
            let tip_local = opt_vec2(get_kw(&call.args, "tip"))?
                .map(|v| v * sc)
                .unwrap_or(default_tip);
            let path = parse_vec2_list(get_kw(&call.args, "path"), sc)?;
            if path.is_empty() {
                return Err("ik_track requires non-empty path=[(x,y), ...]".into());
            }
            let solver = parse_ik_solver_2d(get_kw(&call.args, "solver"))?;
            let bend_dir = opt_f64(get_kw(&call.args, "bend"))?
                .map(|b| if b < 0.0 { -1 } else { 1 })
                .unwrap_or(1);
            let softness = f64_kw(&call.args, "soft", 0.0)? * sc;
            let stretch = bool_kw(&call.args, "stretch", false)?;
            let max_stretch = f64_kw(&call.args, "max_stretch", 1.35)?;
            let posture_weight = f64_kw(&call.args, "posture_weight", 0.04)?;
            let avoid = bool_kw(&call.args, "avoid_collisions", false)?;

            m.ik_tracks.push(IkTrack2DSpec {
                link: lid,
                tip_local,
                path,
                solver,
                bend_dir,
                softness,
                stretch,
                max_stretch,
                posture_weight,
            });
            let mut clip =
                generate_ik_track_multi_2d(&m.rig, &m.name, m.duration, m.fps, m.looped, &m.ik_tracks);
            if avoid {
                let _ = resolve_clip_collisions_2d(
                    &m.rig,
                    &mut clip,
                    &CollisionResolveConfig2D::default(),
                );
            }
            for spec in &m.ik_tracks {
                engine.note_ik_miss(&clip.name, &m.rig.links[spec.link.0].name, bonedry_motion::ik_track_miss_2d(&clip, spec));
            }
            Ok(m.with(clip))
        }

        "walk_cycle" | "walk_cycle_2d" => {
            let m = animated_2d(input, &call.name)?;
            let mut wcfg = WalkCycle2DConfig::default();
            if let Some(v) = opt_f64(get_kw(&call.args, "stride"))? {
                wcfg.stride_m = v * sc;
            }
            if let Some(v) = opt_f64(get_kw(&call.args, "speed"))? {
                wcfg.speed_mps = v * sc;
            }
            if let Some(v) = opt_f64(get_kw(&call.args, "step_height"))? {
                wcfg.step_height_m = v * sc;
            }
            if let Some(v) = opt_f64(get_kw(&call.args, "bounce"))? {
                wcfg.bounce_m = v * sc;
            }
            if let Some(v) = opt_f64(get_kw(&call.args, "lean"))? {
                wcfg.forward_lean_rad = v;
            }
            if let Some(v) = opt_f64(get_kw(&call.args, "soft"))? {
                wcfg.softness = v * sc;
            }
            let clip = generate_walk_cycle_2d(&m.rig, &m.name, m.duration, m.fps, m.looped, &wcfg);
            Ok(m.with(clip))
        }

        "jump_cycle" | "jump_cycle_2d" => {
            let m = animated_2d(input, &call.name)?;
            let h = length_kw(&call.args, "height", 0.65, sc)?;
            let clip = generate_jump_cycle_2d(&m.rig, &m.name, m.duration, m.fps, h);
            Ok(m.with(clip))
        }

        "wind_sway" | "wind_sway_2d" => {
            let m = animated_2d(input, &call.name)?;
            let speed = length_kw(&call.args, "speed", 5.0, sc)?;
            let gust_hz = f64_kw(&call.args, "gust_hz", 1.0)?;
            let stiffness = f64_kw(&call.args, "stiffness", 1.0)?;
            let clip =
                generate_wind_sway_2d(&m.rig, &m.name, m.duration, m.fps, m.looped, speed, gust_hz, stiffness);
            Ok(m.with(clip))
        }

        name if crate::engine_2d_gamedev::is_gamedev_2d_op(name) => {
            crate::engine_2d_gamedev::eval_gamedev_call_2d(engine, call, input, env, units_scale, ppu_2d)
        }

        "secondary_chain" | "secondary_chain_2d" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "secondary_chain()")?;
            let bnames = names_of(either(&call.args, "bones", "links"))?;
            let mut chain = Vec::with_capacity(bnames.len());
            let mut legacy_cape_only = !bnames.is_empty();
            for bn in &bnames {
                if let Some(id) = rig.link_id(bn) {
                    chain.push(id);
                    legacy_cape_only = false;
                } else if !bn.starts_with("cape_") {
                    return Err(format!("unknown bone '{bn}'"));
                }
            }
            let halflife = f64_kw(&call.args, "halflife", 0.08)?;
            let gravity = vec2_kw(&call.args, "gravity", rig.gravity)?;
            let wind = vec2_kw(&call.args, "wind", Vec2::ZERO)?;
            if !chain.is_empty() {
                apply_secondary_chain_2d(rig, c, &chain, halflife, gravity, wind);
            } else if legacy_cape_only && !rig.cloths.is_empty() {
                blow_2d(rig, c, &ClothSim2DConfig { gravity, wind, ..ClothSim2DConfig::default() });
            }
            Ok(val)
        }

        "squash_stretch" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "squash_stretch()")?;
            let ids = bones_2d(rig, call, get_kw(&call.args, "bones"))?;
            let amount = opt_f64(get_pos_or_kw(&call.args, 0, "amount"))?.unwrap_or(0.15);
            apply_squash_stretch_2d(rig, c, &ids, amount);
            Ok(val)
        }

        "keyframe" | "keyframe_2d" => {
            let mut m = animated_2d(input, &call.name)?;
            let time = either(&call.args, "time", "t").ok_or("keyframe() requires time=T")?.as_f64()?;
            let lid = bone_2d(&m.rig, call, either(&call.args, "link", "bone").ok_or("keyframe() requires link=\"name\"")?)?;
            let pos = opt_vec2(get_kw(&call.args, "at"))?
                .map(|v| v * sc);
            let angle = opt_f64(get_kw(&call.args, "angle"))?
                .map(f64::to_radians);
            let scale = opt_vec2(get_kw(&call.args, "scale"))?;
            let shear = opt_vec2(get_kw(&call.args, "shear"))?
                .map(|s| Vec2::new(s.x.to_radians(), s.y.to_radians()));
            let ease = opt_str(get_kw(&call.args, "ease"))?
                .map(EaseMode::parse)
                .unwrap_or(EaseMode::Smoothstep);
            m.keyframes.push(Keyframe2DSpec {
                time,
                link: lid,
                pos,
                angle,
                scale,
                shear,
                ease,
            });
            Ok(RuntimeVal::ClipBuilder2D(m))
        }

        "draw_order" => {
            let mut m = animated_2d(input, &call.name)?;
            let time = opt_f64(either(&call.args, "time", "t"))?
                .unwrap_or(0.0);
            let order = bones_2d(&m.rig, call, get_kw(&call.args, "order"))?;
            m.draw_orders.push(DrawOrderEvent2D { time, order });
            Ok(RuntimeVal::ClipBuilder2D(m))
        }

        "smooth" => {
            let mut val = input;
            let (_, c) = moving_2d(&mut val, "smooth()")?;
            let halflife = f64_kw(&call.args, "halflife", 0.06)?;
            smooth_clip_spring_2d(c, halflife);
            Ok(val)
        }

        "transition" | "transition_2d" => {
            let (rig, clip_a) = clip_named_2d(env, name_at(call, 0, "a")?, &call.name)?;
            let (_, clip_b) = clip_named_2d(env, name_at(call, 1, "b")?, &call.name)?;
            let dur = f64_kw(&call.args, "duration", 0.25)?;
            Ok(Moving2D::of(rig.clone(), transition_inertial_quintic_2d(&clip_a, &clip_b, "transition_2d".to_string(), dur)))
        }

        "policy_rollout" | "policy_blend" => {
            let mut m = animated_2d(input, &call.name)?;
            let bytes = engine.read_input_bytes_pub(name_at(call, 0, "policy=\"path.bdpol.json\"")?, base_dir)?;
            let policy = PolicyMlp::from_json_str(std::str::from_utf8(&bytes).map_err(|e| e.to_string())?)?;
            let seed = f64_kw(&call.args, "seed", 42.0)? as u64;
            let ee = opt_str(get_kw(&call.args, "end_effector"))?.and_then(|n| m.rig.link_id(n));
            let targets = parse_vec2_list(get_kw(&call.args, "targets"), sc)?;

            let out_clip = if call.name == "policy_blend" {
                m.lay();
                let rl_dur = f64_kw(&call.args, "duration", 2.0)?;
                check_frames(rl_dur, m.fps)?;
                let blend = f64_kw(&call.args, "blend", 0.25)?;
                let up = m.clip.as_ref().expect("lay() makes a clip");
                blend_rig2d_policy(&m.rig, up, &policy, &m.name, rl_dur, blend, seed, ee, &targets)
            } else {
                rollout_rig2d_policy(&m.rig, &policy, &m.name, m.duration, m.fps, seed, ee, &targets)
            };
            // It has the joint moves and keyframes already.
            Ok(if call.name == "policy_blend" { Moving2D::of(m.rig, out_clip) } else { m.with(out_clip) })
        }

        "avoid_collisions" | "avoid_collisions_2d" => {
            let mut val = input;
            let (rig, c) = moving_2d(&mut val, "avoid_collisions()")?;
            let margin = length_kw(&call.args, "margin", 0.004, sc)?;
            let _ = resolve_clip_collisions_2d(rig, c, &CollisionResolveConfig2D { margin, ..CollisionResolveConfig2D::default() });
            Ok(val)
        }

        "lint" | "lint_2d" => {
            lint_kw(&call.args, lint_cfg, either(&call.args, "skin_fold", "skin_collapse"))?;
            Ok(input)
        }

        "export" => {
            // Handed on as it was exported, so the strict check and any later stage see the same clip.
            let mut done = match input {
                RuntimeVal::Rig2D(_) | RuntimeVal::ClipBuilder2D(_) => input,
                _ => {
                    let rname = name_at(call, 0, "rig")?;
                    let Some(RuntimeVal::Rig2D(rig)) = env.get(rname) else { return Err(format!("export(): '{rname}' is not a rig")) };
                    match opt_str(get_pos_or_kw(&call.args, 1, "clip"))? {
                        Some(cname) => match env.get(cname) {
                            Some(RuntimeVal::ClipBuilder2D(m)) => RuntimeVal::ClipBuilder2D(Box::new(Moving2D { rig: Box::new(rig.clone()), ..(**m).clone() })),
                            _ => return Err(format!("export(): '{cname}' is not a clip")),
                        },
                        None => RuntimeVal::Rig2D(rig.clone()),
                    }
                }
            };
            if let RuntimeVal::ClipBuilder2D(m) = &mut done {
                m.lay();
                m.finish();
            }
            let (rig, clip_opt) = match &done {
                RuntimeVal::Rig2D(r) => (r, None),
                RuntimeVal::ClipBuilder2D(m) => (&*m.rig, m.clip.as_deref()),
                _ => return Err("export() requires a 2D rig or clip".into()),
            };
            let out_list = names_of(get_kw(&call.args, "out"))?;
            let lint_rep = lint_rig_and_clip_2d(rig, clip_opt, lint_cfg, engine.registry.lint_rules());
            for raw in out_list {
                let full = join_base(Path::new(raw), base_dir);
                let ctx = ExportContext2D {
                    rig,
                    clip: clip_opt,
                    lint: Some(&lint_rep),
                    requested_path: full,
                };
                pending_artifacts.extend(engine.registry.export_2d(&ctx)?);
            }
            Ok(done)
        }

        other => Err(format!("unsupported 2D operator '{other}'")),
    }
}

/// `expect_rig_2d` for a stage that needs a bone to work on.
pub(crate) fn rig_with_bones_2d(val: RuntimeVal, op: &str) -> Result<Rig2D, String> {
    expect_rig_2d(val, op).and_then(|r| if r.links.is_empty() { Err(format!("{op}: the rig has no bones yet")) } else { Ok(r) })
}

pub(crate) fn expect_rig_2d(val: RuntimeVal, op: &str) -> Result<Rig2D, String> {
    match val {
        RuntimeVal::Rig2D(r) => Ok(r),
        _ => Err(format!("{op} requires a 2D rig input")),
    }
}
