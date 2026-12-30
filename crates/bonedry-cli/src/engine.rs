use crate::engine_gamedev::clip_of;
use crate::engine_2d::{eval_call_2d, is_2d_call, Moving2D};
use bonedry_bind::{
    bake_twist_bones, bind_geodesic_voxel, bind_rigid_assembly, build_chest_prop_3d, spread_twist,
    build_door_prop_3d, build_quadruped_rig_3d, build_rootcause_tree_rig, build_rope_3d,
    build_standard_biped_rig, build_weapon_prop_3d, recompute_rig_inertia, refine_skin, GvbConfig,
    PartInput, RefineConfig, RefineMethod,
    PartInput2D, TwistBakeSpec,
};
use bonedry_core::dsl::{parse_program, Arg, CallExpr, PipeExpr, Stmt, Value};
use bonedry_core::{
    Axis, Clip, Clip2D, DeformMode, EqualityConstraint, EqualityConstraint2D,
    EquippedProp3D, ExportArtifact, ExportContext, FaceMarks, JointKind, Link, LinkId, LinkTrack, LintReport,
    PistonSpec, Quat, Rig2D, RigGraph, SceneDomain, SkinBinding, Socket3D, TendonSpec, Transform,
    TriMesh, TxStore, Vec2, Vec3,
};
use bonedry_export::{
    import_bvh_str, import_glb_animated_bytes, import_glb_bytes, AddonRegistry, BvhImportOptions,
};
use bonedry_lint::{lint_rig_and_clip, lint_rig_and_clip_2d, LintConfig};
use bonedry_motion::{
    apply_secondary_chain, build_humanoid_balance_rig, extract_joint_state_from_clip,
    apply_actuate, generate_actuate, generate_explode, generate_ik_track, generate_turntable, generate_walk_cycle,
    generate_wind_sway, rollout_balance_policy, rollout_rig_policy, smooth_clip_spring,
    transition_inertial_quintic, ActuateTarget, BalanceEpisodeTelemetry, EaseMode,
    ExplodeAxis, IkSolver3DKind, IkTrackSpec, PolicyMlp, RigEpisodeTelemetry,
    RigRlSpec, RigRolloutConfig, ShoveEvent, StrideWheelConfig, WindSwayConfig, BALANCE_ACT_DIM,
    BALANCE_OBS_DIM,
};
use bonedry_render::{render_balance_telemetry_sheet_png, render_rig_telemetry_sheet_png};
use bonedry_solve::{
    movable_joints_above, resolve_clip_collisions, simulate_cloth_3d, simulate_grooms_3d,
    CollisionResolveConfig, SdlsConfig, XpbdConfig,
};
use serde::Serialize;
use std::borrow::Cow;
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::hash::{DefaultHasher, Hash, Hasher};
#[cfg(not(target_arch = "wasm32"))]
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::roots::Roots;

#[derive(Debug, Clone)]
pub(crate) struct AssemblyPart {
    part: PartInput,
    collision_hulls: Vec<Arc<TriMesh>>,
    lod_meshes: Vec<(u8, Arc<TriMesh>)>,
}

impl AssemblyPart {
    fn simple(part: PartInput) -> Self {
        Self {
            part,
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) enum RuntimeVal {
    Unit,
    Assembly(Vec<AssemblyPart>),
    Rig(RigGraph),
    ClipBuilder(Box<Moving>),
    Assembly2D(Vec<PartInput2D>),
    Rig2D(Rig2D),
    ClipBuilder2D(Box<Moving2D>),
}

/// A figure, and the movement that a script builds up for it from animate() on.
#[derive(Debug, Clone)]
pub(crate) struct Moving {
    pub(crate) rig: Box<RigGraph>,
    pub(crate) name: String,
    pub(crate) duration: f64,
    pub(crate) fps: f64,
    pub(crate) looped: bool,
    /// The joint moves, kept for good: a new movement gets them all again.
    pub(crate) actuates: Vec<(ActuateTarget, Swing)>,
    /// How many of them `clip` has.
    pub(crate) laid: usize,
    pub(crate) clip: Option<Box<Clip>>,
}

/// What a script says about the way a driven joint goes. The clip that it is laid on settles the rest.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Swing {
    cyclic: Option<bool>,
    continuous: Option<bool>,
    whole_circles: bool,
}

impl Swing {
    /// `continuous` and `cyclic` on a clip. On one that loops, a turn through whole circles goes round at a steady
    /// speed and any other move goes there and back.
    pub(crate) fn on(self, looped: bool) -> (bool, bool) {
        let continuous = self.continuous.unwrap_or(looped && self.cyclic.is_none() && self.whole_circles);
        (continuous, self.cyclic.unwrap_or(looped && !continuous))
    }
}

impl Moving {
    /// A finished clip and the figure it moves.
    #[inline(never)]
    pub(crate) fn of(rig: Box<RigGraph>, clip: Clip) -> RuntimeVal {
        let empty = Self { rig, name: String::new(), duration: 0.0, fps: 0.0, looped: false, actuates: Vec::new(), laid: 0, clip: None };
        Box::new(empty).with(clip)
    }

    /// The same figure with a new movement, over which the joint moves are laid again.
    #[inline(never)]
    pub(crate) fn with(mut self: Box<Self>, mut clip: Clip) -> RuntimeVal {
        if let Some(wind) = self.clip.and_then(|c| c.cloth_sim) {
            // cloth_sim() counts for the next movement too.
            clip.packed_clips.iter_mut().for_each(|c| c.cloth_sim = Some(wind.clone()));
            clip.cloth_sim.get_or_insert(wind);
        }
        self.name = clip.name.clone();
        self.duration = clip.duration;
        self.fps = clip.fps;
        self.looped = clip.looped;
        self.laid = 0;
        self.clip = Some(Box::new(clip));
        RuntimeVal::ClipBuilder(self)
    }

    /// Lay the joint moves that the movement does not have yet over it and the clips packed with it, or make a
    /// movement of them.
    #[inline(never)]
    fn lay(&mut self, solver: XpbdConfig) {
        let Self { rig, name, duration, fps, looped, actuates, laid, clip } = self;
        if *laid == actuates.len() {
            return;
        }
        let new = &actuates[*laid..];
        *laid = actuates.len();
        let on = |looped: bool| -> Vec<ActuateTarget> {
            let drive = |(t, swing): &(ActuateTarget, Swing)| {
                let (continuous, cyclic) = swing.on(looped);
                ActuateTarget { continuous, cyclic, ..t.clone() }
            };
            new.iter().map(drive).collect()
        };
        if let Some(c) = clip {
            apply_actuate(rig, c, &on(c.looped));
            c.packed_clips.iter_mut().for_each(|c| apply_actuate(rig, c, &on(c.looped)));
        } else {
            *clip = Some(Box::new(generate_actuate(rig, name.clone(), *duration, *fps, *looped, &on(*looped), solver)));
        }
    }

    /// A clip in which the figure stands still.
    pub(crate) fn stand(&self) -> Clip {
        standing(&self.rig, Clip::new(self.name.clone(), self.duration, self.fps, self.looped))
    }

    #[inline(never)]
    fn finish(&mut self) {
        self.lay(XpbdConfig::default());
        if let Some(c) = &mut self.clip {
            spread_twist(&self.rig, c);
        }
    }
}

/// The figure and its movement, for a stage that changes the movement, with every joint move laid. After animate()
/// alone the figure stands still.
#[inline(never)]
pub(crate) fn moving<'a>(val: &'a mut RuntimeVal, op: &str) -> Result<&'a mut Moving, String> {
    let RuntimeVal::ClipBuilder(m) = val else {
        return Err(format!("{op}() must follow a 3D clip stage"));
    };
    m.finish();
    if m.clip.is_none() {
        m.clip = Some(Box::new(m.stand()));
    }
    Ok(m)
}

/// `moving` for a stage that needs the figure and its clip only.
#[inline(never)]
pub(crate) fn moving_3d<'a>(val: &'a mut RuntimeVal, op: &str) -> Result<(&'a RigGraph, &'a mut Clip), String> {
    let m = moving(val, op)?;
    Ok((&*m.rig, m.clip.as_deref_mut().expect("moving() makes a clip")))
}

/// What animate() began, for a stage that makes a new movement.
#[inline(never)]
pub(crate) fn animated(val: RuntimeVal, op: &str) -> Result<Box<Moving>, String> {
    match val {
        RuntimeVal::ClipBuilder(m) => Ok(m),
        _ => Err(format!("{op}() must follow animate()")),
    }
}

/// A clip that a script has given a name, and its figure. After animate() alone the figure stands still.
#[inline(never)]
pub(crate) fn clip_named<'a>(env: &'a HashMap<String, RuntimeVal>, name: &str, op: &str) -> Result<(&'a Box<RigGraph>, Cow<'a, Clip>), String> {
    match env.get(name) {
        Some(RuntimeVal::ClipBuilder(m)) => Ok((&m.rig, m.clip.as_deref().map_or_else(|| Cow::Owned(m.stand()), Cow::Borrowed))),
        _ => Err(format!("{op}(): 3D clip '{name}' not found")),
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct EvalOutput {
    pub links: usize,
    pub joints: usize,
    pub loops: usize,
    pub total_mass_kg: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clip_name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clip_frames: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_loop_residual_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub exported: Vec<String>,
    /// 0-token-when-clean: omitted completely from JSON when clean!
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lint: Option<LintReport>,
    /// One entry per skinned mesh processed by `refine_skin()` (omitted when unused).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skin_refine: Vec<SkinRefineSummary>,
    /// What a stage had to leave out.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
}

/// Compact `refine_skin()` outcome: whether the gate kept new weights, and why.
#[derive(Debug, Clone, Serialize)]
pub struct SkinRefineSummary {
    pub mesh: String,
    pub applied: bool,
    pub iterations: usize,
    pub fragility_reduction_pct: f64,
    pub arap_reduction_pct: f64,
    pub area_reduction_pct: f64,
    pub global_amplitude_ratio: f64,
    pub high_motion_amplitude_ratio: f64,
    /// `method="pis"`: the gated smoothing baseline's fragility reduction it had to beat.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub baseline_fragility_reduction_pct: Option<f64>,
    pub reason: String,
}

#[derive(Debug, Clone)]
pub enum LastTelemetry {
    Balance(BalanceEpisodeTelemetry, Vec<BalanceEpisodeTelemetry>),
    Rig(RigEpisodeTelemetry, Vec<RigEpisodeTelemetry>),
}

pub struct BoneDryEngine {
    pub store: TxStore,
    pub registry: AddonRegistry,
    pub last_lint: Option<LintReport>,
    pub last_telemetry: Option<LastTelemetry>,
    /// Virtual mounted input files (e.g. `forma` `.glb` bytes mounted by WASM host or tests).
    pub virtual_inputs: BTreeMap<String, Vec<u8>>,
    /// When true (WASM mode), exports are captured in `captured_outputs` instead of calling `std::fs::write`.
    pub memory_only: bool,
    /// When true alongside `strict`, lint warnings also fail evaluation with exit code 2.
    pub deny_warnings: bool,
    pub captured_outputs: Vec<ExportArtifact>,
    /// `bonedry mcp --root` folders: every file read or written must resolve inside one.
    /// Empty means no limit.
    pub roots: Roots,
    /// `refine_skin()` outcomes of the script being evaluated.
    skin_refine_log: RefCell<Vec<SkinRefineSummary>>,
    /// What stages of the script being evaluated had to leave out.
    pub(crate) notes: RefCell<Vec<String>>,
    /// What the engines that the script's own export() files are for have to say about the rigs.
    export_fit: RefCell<LintReport>,
}

impl Default for BoneDryEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl BoneDryEngine {
    pub fn new() -> Self {
        #[allow(unused_mut)]
        let mut registry = AddonRegistry::with_core();
        #[cfg(feature = "robotics")]
        {
            registry.register_addon(&bonedry_robotics::RoboticsAddon);
        }
        #[cfg(feature = "puffer")]
        {
            registry.register_addon(&bonedry_puffer::PufferAddon);
        }
        #[cfg(feature = "usd")]
        {
            registry.register_addon(&bonedry_usd::UsdAddon);
        }
        #[cfg(feature = "ue")]
        {
            registry.register_addon(&bonedry_ue::UnrealAddon);
        }
        #[cfg(feature = "godot")]
        {
            registry.register_addon(&bonedry_godot::GodotAddon);
        }
        #[cfg(feature = "unity")]
        {
            registry.register_addon(&bonedry_unity::UnityAddon);
        }
        #[cfg(feature = "spine")]
        {
            registry.register_addon(&bonedry_spine::SpineAddon);
        }
        Self {
            store: TxStore::new(),
            registry,
            last_lint: None,
            last_telemetry: None,
            virtual_inputs: BTreeMap::new(),
            memory_only: cfg!(target_arch = "wasm32"),
            deny_warnings: false,
            captured_outputs: Vec::new(),
            roots: Roots::default(),
            skin_refine_log: RefCell::new(Vec::new()),
            notes: RefCell::default(),
            export_fit: RefCell::default(),
        }
    }

    pub fn new_in_memory() -> Self {
        let mut e = Self::new();
        e.memory_only = true;
        e
    }

    pub fn mount_file(&mut self, path: impl Into<String>, bytes: Vec<u8>) {
        self.virtual_inputs.insert(path.into(), bytes);
    }

    pub fn unmount_file(&mut self, path: &str) {
        self.virtual_inputs.remove(path);
    }

    pub fn take_captured_outputs(&mut self) -> Vec<ExportArtifact> {
        std::mem::take(&mut self.captured_outputs)
    }

    pub(crate) fn read_input_bytes_pub(
        &self,
        raw_path: &str,
        base_dir: Option<&Path>,
    ) -> Result<Vec<u8>, String> {
        self.read_input_bytes(raw_path, base_dir)
    }

    fn read_input_bytes(&self, raw_path: &str, base_dir: Option<&Path>) -> Result<Vec<u8>, String> {
        if let Some(bytes) = self.virtual_inputs.get(raw_path) {
            return Ok(bytes.clone());
        }
        if let Some(fname) = Path::new(raw_path).file_name().and_then(|s| s.to_str()) {
            if let Some(bytes) = self.virtual_inputs.get(fname) {
                return Ok(bytes.clone());
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let p = Path::new(raw_path);
            let full = match base_dir {
                Some(bd) if p.is_relative() => bd.join(p),
                _ => p.to_path_buf(),
            };
            self.roots.check(&full, "input file")?;
            fs::read(&full).map_err(|e| format!("failed to read '{}': {e}", full.display()))
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = base_dir;
            Err(format!("file '{raw_path}' not mounted in WASM virtual filesystem"))
        }
    }

    /// Refuse unless every path is inside the --root folders, so a call that names one bad
    /// path writes nothing at all. In-memory engines write no files and are not limited.
    pub(crate) fn check_writes<'a>(
        &self,
        paths: impl IntoIterator<Item = &'a Path>,
    ) -> Result<(), String> {
        if self.memory_only {
            return Ok(());
        }
        paths
            .into_iter()
            .try_for_each(|p| self.roots.check(p, "output path"))
    }

    pub(crate) fn write_artifact(&mut self, art: ExportArtifact) -> Result<String, String> {
        let disp = art.path.display().to_string();
        if self.memory_only {
            self.captured_outputs.push(art);
            return Ok(disp);
        }
        self.roots.check(&art.path, "output path")?;
        #[cfg(not(target_arch = "wasm32"))]
        {
            if let Some(parent) = art.path.parent() {
                if !parent.as_os_str().is_empty() {
                    fs::create_dir_all(parent).map_err(|e| e.to_string())?;
                }
            }
            fs::write(&art.path, &art.bytes)
                .map_err(|e| format!("failed to write '{}': {e}", art.path.display()))?;
            Ok(disp)
        }
        #[cfg(target_arch = "wasm32")]
        {
            self.captured_outputs.push(art);
            Ok(disp)
        }
    }

    pub fn eval_script(
        &mut self,
        code: &str,
        strict: bool,
        extra_out: &[PathBuf],
        base_dir: Option<&Path>,
    ) -> Result<EvalOutput, String> {
        self.skin_refine_log.borrow_mut().clear();
        self.notes.borrow_mut().clear();
        self.export_fit.take();
        let prog = parse_program(code)?;
        // What export() in a script names lies next to the script; these files lie where the caller stands.
        self.check_writes(extra_out.iter().map(PathBuf::as_path))?;
        self.store.push_undo();

        let result = self.eval_program_inner(&prog, strict, extra_out, base_dir);
        if result.is_err() {
            let _ = self.store.undo();
        }
        result
    }

    /// Drop the lint report and the telemetry of the last script: they do not belong to the figure that is back.
    pub(crate) fn forget_reports(&mut self) {
        self.last_lint = None;
        self.last_telemetry = None;
    }

    fn eval_program_inner(
        &mut self,
        prog: &bonedry_core::dsl::Program,
        strict: bool,
        extra_out: &[PathBuf],
        base_dir: Option<&Path>,
    ) -> Result<EvalOutput, String> {
        let mut env: HashMap<String, RuntimeVal> = HashMap::new();
        let mut exported_paths: Vec<String> = Vec::new();
        let mut pending_artifacts: Vec<ExportArtifact> = Vec::new();
        let mut lint_cfg = LintConfig::default();
        let mut units_scale = self.store.current.units_scale;
        let mut ppu_2d = self.store.current.ppu_2d;
        let mut last_tel: Option<LastTelemetry> = None;

        for stmt in &prog.stmts {
            let (name, expr) = match stmt {
                Stmt::Assign { name, expr } => (Some(name), expr),
                Stmt::Expr(expr) => (None, expr),
            };
            let val = self.eval_pipe(
                expr,
                &env,
                &mut units_scale,
                &mut ppu_2d,
                &mut lint_cfg,
                &mut pending_artifacts,
                &mut last_tel,
                base_dir,
            )?;
            let val = self.finish_val(val);
            self.commit_val(name.map_or("_last", |n| n), &val, units_scale, ppu_2d);
            if let Some(name) = name {
                env.insert(name.clone(), val);
            }
        }
        if last_tel.is_some() {
            self.last_telemetry = last_tel;
        }

        // Run deterministic lint (core + addon rules) on active domain (3D or 2D)
        let lint_report = match self.store.current.active_domain {
            SceneDomain::D2 => {
                if let Some(ref rig2d) = self.store.current.rig_2d {
                    let active_clip = self
                        .store
                        .current
                        .active_clip_2d
                        .as_ref()
                        .and_then(|k| self.store.current.clips_2d.get(k))
                        .map(|c| c.as_ref());
                    let rep = lint_rig_and_clip_2d(
                        rig2d,
                        active_clip,
                        &lint_cfg,
                        self.registry.lint_rules(),
                    );
                    self.last_lint = Some(rep.clone());
                    Some(rep)
                } else {
                    None
                }
            }
            SceneDomain::D3 => {
                if let Some(ref rig) = self.store.current.rig {
                    let active_clip = self
                        .store
                        .current
                        .active_clip
                        .as_ref()
                        .and_then(|k| self.store.current.clips.get(k))
                        .map(|c| c.as_ref());
                    let mut rep = lint_rig_and_clip(
                        rig,
                        active_clip,
                        &lint_cfg,
                        self.registry.lint_rules(),
                    );
                    let mut fit = self.export_fit.take();
                    extra_out.iter().for_each(|p| fit.merge(self.registry.check_fit(p, rig)));
                    for issue in fit.issues {
                        // Two files for one engine say the same.
                        if !rep.issues.iter().any(|i| i.code == issue.code && i.message == issue.message) {
                            rep.push(issue);
                        }
                    }
                    self.last_lint = Some(rep.clone());
                    Some(rep)
                } else {
                    None
                }
            }
        };

        if strict {
            if let Some(ref rep) = lint_report {
                if rep.has_errors() || (self.deny_warnings && !rep.is_clean()) {
                    return Err(format!("strict lint failed:\n{}", rep.format_compact()));
                }
            }
        }

        // The script's own export() files, then any CLI/MCP `out=[...]` targets. Every
        // path is checked before the first write, so a refused call writes nothing.
        let out_arts = if extra_out.is_empty() {
            Vec::new()
        } else {
            self.build_export_artifacts(extra_out, None)?
        };
        self.check_writes(
            pending_artifacts
                .iter()
                .chain(&out_arts)
                .map(|a| a.path.as_path()),
        )?;
        for art in pending_artifacts.into_iter().chain(out_arts) {
            exported_paths.push(self.write_artifact(art)?);
        }

        let lint_out = lint_report.filter(|r| !r.is_clean());

        if self.store.current.active_domain == SceneDomain::D2 {
            let (links, joints, loops, total_mass_kg) =
                if let Some(ref rig) = self.store.current.rig_2d {
                    let (_, loop_j) = rig.partition_spanning_tree();
                    let loop_cnt = loop_j.len()
                        + rig
                            .equalities
                            .iter()
                            .filter(|e| !matches!(e, EqualityConstraint2D::GearCouple { .. }))
                            .count();
                    (rig.links.len(), rig.joints.len(), loop_cnt, rig.total_mass())
                } else {
                    (0, 0, 0, 0.0)
                };
            let active_clip = self
                .store
                .current
                .active_clip_2d
                .as_ref()
                .and_then(|k| self.store.current.clips_2d.get(k));
            return Ok(EvalOutput {
                links,
                joints,
                loops,
                total_mass_kg,
                clip_name: active_clip.map(|c| c.name.clone()),
                clip_frames: active_clip.map(|c| c.num_frames()),
                max_loop_residual_m: active_clip.map(|c| c.max_loop_residual_m),
                exported: exported_paths,
                lint: lint_out,
                skin_refine: self.skin_refine_log.take(),
            notes: self.notes.take(),
            });
        }

        let (links, joints, loops, total_mass_kg) = if let Some(ref rig) = self.store.current.rig {
            let (_, loop_j) = rig.partition_spanning_tree();
            let loop_cnt = loop_j.len()
                + rig
                    .equalities
                    .iter()
                    .filter(|e| !matches!(e, EqualityConstraint::GearCouple { .. }))
                    .count()
                + rig.pistons.len();
            (rig.links.len(), rig.joints.len(), loop_cnt, rig.total_mass())
        } else {
            (0, 0, 0, 0.0)
        };

        let active_clip = self
            .store
            .current
            .active_clip
            .as_ref()
            .and_then(|k| self.store.current.clips.get(k));

        Ok(EvalOutput {
            links,
            joints,
            loops,
            total_mass_kg,
            clip_name: active_clip.map(|c| c.name.clone()),
            clip_frames: active_clip.map(|c| c.num_frames()),
            max_loop_residual_m: active_clip.map(|c| c.max_loop_residual_m),
            exported: exported_paths,
            lint: lint_out,
            skin_refine: self.skin_refine_log.take(),
            notes: self.notes.take(),
        })
    }


    /// `finalize_val`, then the garments and hair, which hang from the last poses.
    pub(crate) fn finish_val(&self, val: RuntimeVal) -> RuntimeVal {
        let mut val = self.finalize_val(val);
        if let RuntimeVal::ClipBuilder(m) = &mut val {
            if let Some(c) = &mut m.clip {
                hang_cloth(&m.rig, c);
            }
        }
        val
    }

    pub(crate) fn finalize_val(&self, mut val: RuntimeVal) -> RuntimeVal {
        match &mut val {
            RuntimeVal::ClipBuilder(m) => m.finish(),
            RuntimeVal::ClipBuilder2D(m) => m.finish(),
            _ => {}
        }
        val
    }

    /// The policy that a stage names, and whether it is the one that keeps the balance walker on its feet.
    #[inline(never)]
    fn read_policy(&self, call: &CallExpr, rig: &RigGraph, base_dir: Option<&Path>) -> Result<(PolicyMlp, bool), String> {
        let raw = self.read_input_bytes(name_at(call, 0, "policy=\"path.bdpol.json\"")?, base_dir)?;
        let text = std::str::from_utf8(&raw).map_err(|e| format!("policy file is not valid UTF-8: {e}"))?;
        let policy = PolicyMlp::from_json_str(text)?;
        let balances = policy.obs_dim == BALANCE_OBS_DIM
            && policy.act_dim == BALANCE_ACT_DIM
            && rig.link_id("pelvis").is_some()
            && rig.link_id("foot_L").is_some();
        Ok((policy, balances))
    }

    fn commit_val(&mut self, var_name: &str, val: &RuntimeVal, units_scale: f64, ppu_2d: f64) {
        self.store.current.units_scale = units_scale;
        self.store.current.ppu_2d = ppu_2d;
        match val {
            RuntimeVal::Unit => {}
            RuntimeVal::Assembly(parts) => {
                self.store.current.active_domain = SceneDomain::D3;
                let mut map = BTreeMap::new();
                for ap in parts {
                    map.insert(ap.part.name.clone(), Arc::clone(&ap.part.mesh));
                }
                self.store.current.parts = Arc::new(map);
            }
            RuntimeVal::Rig(rig) => self.set_rig(rig),
            RuntimeVal::ClipBuilder(m) => {
                self.set_rig(&m.rig);
                if let Some(c) = &m.clip {
                    let mut clips = (*self.store.current.clips).clone();
                    let key = if var_name == "_last" {
                        c.name.clone()
                    } else {
                        var_name.to_string()
                    };
                    clips.insert(key.clone(), Arc::new((**c).clone()));
                    self.store.current.clips = Arc::new(clips);
                    self.store.current.active_clip = Some(key);
                }
            }
            RuntimeVal::Assembly2D(parts) => {
                self.store.current.active_domain = SceneDomain::D2;
                let mut map = BTreeMap::new();
                for p in parts {
                    if let Some(ref m) = p.mesh {
                        map.insert(p.name.clone(), Arc::clone(m));
                    }
                }
                self.store.current.parts_2d = Arc::new(map);
            }
            RuntimeVal::Rig2D(rig) => self.set_rig_2d(rig),
            RuntimeVal::ClipBuilder2D(m) => {
                self.set_rig_2d(&m.rig);
                if let Some(c) = &m.clip {
                    let mut clips = (*self.store.current.clips_2d).clone();
                    let key = if var_name == "_last" {
                        c.name.clone()
                    } else {
                        var_name.to_string()
                    };
                    clips.insert(key.clone(), Arc::new((**c).clone()));
                    self.store.current.clips_2d = Arc::new(clips);
                    self.store.current.active_clip_2d = Some(key);
                }
            }
        }
    }

    /// Make `rig` the active 3D rig. The active clip stays only if the bones are the same, resting in the same
    /// places, as a clip's poses are those of the figure it was made for.
    fn set_rig(&mut self, rig: &RigGraph) {
        let now = &mut self.store.current;
        let bones = |r: &RigGraph| r.links.iter().map(|l| (l.name.clone(), l.rest_world)).collect::<Vec<_>>();
        if now.rig.as_ref().is_some_and(|old| old.name != rig.name || bones(old) != bones(rig)) {
            now.active_clip = None;
        }
        now.active_domain = SceneDomain::D3;
        now.rig = Some(Arc::new(rig.clone()));
    }

    /// `set_rig` for a 2D rig.
    fn set_rig_2d(&mut self, rig: &Rig2D) {
        let now = &mut self.store.current;
        let bones = |r: &Rig2D| r.links.iter().map(|l| (l.name.clone(), l.rest_world)).collect::<Vec<_>>();
        if now.rig_2d.as_ref().is_some_and(|old| old.name != rig.name || bones(old) != bones(rig)) {
            now.active_clip_2d = None;
        }
        now.active_domain = SceneDomain::D2;
        now.rig_2d = Some(Arc::new(rig.clone()));
    }

    #[allow(clippy::too_many_arguments)]
    fn eval_pipe(
        &self,
        pipe: &PipeExpr,
        env: &HashMap<String, RuntimeVal>,
        units_scale: &mut f64,
        ppu_2d: &mut f64,
        lint_cfg: &mut LintConfig,
        pending_artifacts: &mut Vec<ExportArtifact>,
        last_tel: &mut Option<LastTelemetry>,
        base_dir: Option<&Path>,
    ) -> Result<RuntimeVal, String> {
        let mut cur = RuntimeVal::Unit;
        for (idx, stage) in pipe.stages.iter().enumerate() {
            if idx == 0 && stage.is_bare_ident {
                cur = env
                    .get(&stage.name)
                    .cloned()
                    .ok_or_else(|| format!("undefined variable '{}'", stage.name))?;
                continue;
            }
            let marks = soft_marks(&cur);
            ASKED.take();
            cur = self.eval_call(
                stage,
                cur,
                env,
                units_scale,
                ppu_2d,
                lint_cfg,
                pending_artifacts,
                last_tel,
                base_dir,
            )?;
            check_arguments(stage, &ASKED.take())?;
            check_cloth(&cur)?;
            drop_left_behind(&marks, &mut cur);
        }
        Ok(cur)
    }

    #[allow(clippy::too_many_arguments)]
    fn eval_call(
        &self,
        call: &CallExpr,
        input: RuntimeVal,
        env: &HashMap<String, RuntimeVal>,
        units_scale: &mut f64,
        ppu_2d: &mut f64,
        lint_cfg: &mut LintConfig,
        pending_artifacts: &mut Vec<ExportArtifact>,
        last_tel: &mut Option<LastTelemetry>,
        base_dir: Option<&Path>,
    ) -> Result<RuntimeVal, String> {
        // Route polymorphic 2D pipeline calls cleanly into `engine_2d`
        let flat = call.name != "units" && is_2d_call(call, &input, env);
        // What that looked at is not used yet.
        ASKED.take();
        if flat {
            return eval_call_2d(
                self,
                call,
                input,
                env,
                *units_scale,
                *ppu_2d,
                lint_cfg,
                pending_artifacts,
                base_dir,
            );
        }
        // Auto-detect `load("*.svg")` into 2D vector assembly
        if call.name == "load" {
            if let Some(raw_p) = get_pos_or_kw(&call.args, 0, "path").and_then(|v| v.as_str().ok()) {
                if raw_p.to_ascii_lowercase().ends_with(".svg") {
                    let mut svg_call = call.clone();
                    svg_call.name = "load_svg".into();
                    return eval_call_2d(
                        self,
                        &svg_call,
                        input,
                        env,
                        *units_scale,
                        *ppu_2d,
                        lint_cfg,
                        pending_artifacts,
                        base_dir,
                    );
                }
            }
        }
        let sc = *units_scale;
        match call.name.as_str() {
            "units" => {
                let u = name_at(call, 0, "unit")?;
                if u == "px" {
                    let ppu = f64_kw(&call.args, "ppu", 100.0)?
                        .max(1.0);
                    *ppu_2d = ppu;
                    *units_scale = 1.0 / ppu;
                } else {
                    *units_scale = match u {
                        "m" => 1.0,
                        "mm" => 1e-3,
                        "cm" => 1e-2,
                        other => return Err(format!("unsupported unit '{other}'")),
                    };
                }
                Ok(RuntimeVal::Unit)
            }
            "assembly" => Ok(RuntimeVal::Assembly(Vec::new())),
            "load" => {
                let raw_path = match get_pos_or_kw(&call.args, 0, "path") {
                    Some(v) => v.as_str()?,
                    None => "-",
                };
                let bytes = self.read_input_bytes(raw_path, base_dir)?;
                let imported = import_glb_bytes(&bytes)?;
                let parts = imported
                    .into_iter()
                    .map(|ip| AssemblyPart {
                        part: PartInput {
                            name: ip.name,
                            mesh: Arc::new(ip.mesh),
                            rest_world: ip.rest_world,
                            tags: Vec::new(),
                        },
                        collision_hulls: ip.collision_hulls.into_iter().map(Arc::new).collect(),
                        lod_meshes: ip
                            .lod_meshes
                            .into_iter()
                            .map(|(lvl, m)| (lvl, Arc::new(m)))
                            .collect(),
                    })
                    .collect();
                Ok(RuntimeVal::Assembly(parts))
            }
            "part_box" | "part_cyl" | "part_gear" | "part_capsule" => {
                let mut parts = assembly_input(input, &call.name)?;
                let name = name_at(call, 0, "name")?.to_string();
                let size = |key: &str| Ok::<f64, String>(need(call, key)?.as_f64()? * sc);
                let segs = |default: f64| Ok::<usize, String>(f64_kw(&call.args, "segs", default)?.min(4096.0) as usize);
                let mut mesh = match call.name.as_str() {
                    "part_box" => {
                        let size = need(call, "size=(sx,sy,sz)")?.as_vec3()? * sc;
                        TriMesh::make_box(name.clone(), size.x, size.y, size.z)
                    }
                    "part_cyl" => TriMesh::make_cylinder(name.clone(), size("r")?, size("h")?, segs(24.0)?, parse_axis(get_kw(&call.args, "axis"))?),
                    "part_gear" => {
                        let teeth = need(call, "teeth")?.as_f64()? as usize;
                        if teeth > 4096 {
                            return Err(format!("part_gear(): {teeth} teeth, the limit is 4096"));
                        }
                        TriMesh::make_gear(name.clone(), teeth, size("module")?, length_kw(&call.args, "thickness", 0.02, sc)?)
                    }
                    _ => {
                        let len = if get_kw(&call.args, "len").is_none() && get_kw(&call.args, "h").is_some() { "h" } else { "len" };
                        TriMesh::make_capsule(name.clone(), size("r")?, size(len)?, segs(16.0)?, 4, parse_axis(get_kw(&call.args, "axis"))?)
                    }
                };
                let at = vec3_kw(&call.args, "at", Vec3::ZERO)? * sc;
                let rot = if call.name == "part_capsule" { Quat::IDENTITY } else { turn_kw(&call.args)? };
                if let Some(c) = opt_vec3(get_kw(&call.args, "color"))? {
                    mesh = mesh.with_color(c.x as f32, c.y as f32, c.z as f32);
                }
                parts.push(AssemblyPart::simple(PartInput { name, mesh: Arc::new(mesh), rest_world: Transform::from_pos_rot(at, rot), tags: Vec::new() }));
                Ok(RuntimeVal::Assembly(parts))
            }
            "part_biped" => {
                let mut parts = assembly_input(input, "part_biped")?;
                let name = named(call, "biped_body")?.to_string();
                let mesh = Arc::new(TriMesh::make_biped_proxy(name.clone()));
                parts.push(AssemblyPart::simple(PartInput { name, mesh, rest_world: Transform::IDENTITY, tags: Vec::new() }));
                Ok(RuntimeVal::Assembly(parts))
            }
            "skeleton" => {
                let name = named(call, "skeleton")?;
                Ok(RuntimeVal::Rig(RigGraph::new(name)))
            }
            "bone" => {
                let mut rig = expect_rig(input, "bone()")?;
                let bname = name_at(call, 0, "name")?.to_string();
                let parent = get_kw(&call.args, "parent").map(|p| bone(&rig, call, p)).transpose()?;
                let head = need(call, "head=(x,y,z)")?.as_vec3()? * sc;
                let tail = need(call, "tail=(x,y,z)")?.as_vec3()? * sc;
                let tag = opt_str(get_kw(&call.args, "tag"))?.map(str::to_string);
                rig.add_bone_world(bname, parent, head, tail, tag);
                Ok(RuntimeVal::Rig(rig))
            }
            "humanoid_balance_rig" => {
                let name = named(call, "balance_walker")?;
                Ok(RuntimeVal::Rig(build_humanoid_balance_rig(name)))
            }
            "rope_3d" => {
                let name = named(call, "rope")?;
                let from = point_kw(&call.args, "from", Vec3::new(-1.0, 0.0, 2.0), sc)?;
                let to = point_kw(&call.args, "to", Vec3::new(1.0, 0.0, 2.0), sc)?;
                let segments = count_kw(&call.args, "segments", 8, 1000)?;
                let radius = length_kw(&call.args, "radius", 0.028, sc)?;
                let pin_end = bool_kw(&call.args, "pin_end", false)?;
                Ok(RuntimeVal::Rig(build_rope_3d(name, from, to, segments, radius, pin_end)?))
            }
            "prop_chest" => {
                let name = named(call, "chest")?;
                Ok(RuntimeVal::Rig(build_chest_prop_3d(name)?))
            }
            "prop_door" => {
                let name = named(call, "door")?;
                Ok(RuntimeVal::Rig(build_door_prop_3d(name)?))
            }
            "quadruped_rig" => {
                let name = named(call, "quadruped")?;
                Ok(RuntimeVal::Rig(build_quadruped_rig_3d(name)?))
            }
            "load_anim" => {
                let path_s = name_at(call, 0, "path=\"file.glb\"")?;
                let clip_idx = opt_f64(get_kw(&call.args, "clip"))?;
                let bytes = self.read_input_bytes(path_s, base_dir)?;
                let (rig, mut clips) = import_glb_animated_bytes(&bytes)?;
                if clips.is_empty() && clip_idx.is_none() {
                    return Ok(RuntimeVal::Rig(rig));
                }
                let clip = clip_idx.unwrap_or(0.0);
                if !(clip >= 0.0 && clip < clips.len() as f64) {
                    return Err(format!("load_anim(): clip={clip}, but '{path_s}' has {} clips, counted from 0", clips.len()));
                }
                let chosen = clips.remove(clip as usize);
                Ok(Moving::of(Box::new(rig), chosen))
            }
            "load_bvh" => {
                let path_s = name_at(call, 0, "path=\"file.bvh\"")?;
                let scale = opt_f64(get_kw(&call.args, "scale"))?;
                let up_s = str_kw(&call.args, "up", "y")?;
                let up_axis = up_s.chars().next().unwrap_or('y');
                let normalize_names = bool_kw(&call.args, "normalize_names", true)?;
                let cname = opt_str(get_kw(&call.args, "name"))?
                    .map(|s| s.to_string())
                    .unwrap_or_else(|| {
                        Path::new(path_s)
                            .file_stem()
                            .and_then(|s| s.to_str())
                            .unwrap_or("bvh_mocap")
                            .to_string()
                    });
                let bytes = self.read_input_bytes(path_s, base_dir)?;
                let text = std::str::from_utf8(&bytes)
                    .map_err(|e| format!("BVH file '{path_s}' is not valid UTF-8: {e}"))?;
                let (rig, clip) = import_bvh_str(
                    text,
                    &cname,
                    BvhImportOptions {
                        scale,
                        up_axis,
                        normalize_names,
                    },
                )?;
                Ok(Moving::of(Box::new(rig), clip))
            }
            "scale_rig" => {
                let mut rig = expect_rig(input, "scale_rig()")?;
                let factor = opt_f64(get_pos_or_kw(&call.args, 0, "factor"))?.unwrap_or(1.0)
                    .clamp(0.15, 5.0);
                rig.scale_by(factor);
                Ok(RuntimeVal::Rig(rig))
            }
            "turn" => {
                let yaw = need_at(call, 0, "yaw in degrees, e.g. turn(-90)")?.as_f64()?;
                let by = Transform::from_pos_rot(Vec3::ZERO, Quat::from_axis_angle(Vec3::Z, yaw.to_radians()));
                let mut val = self.finalize_val(input);
                match &mut val {
                    RuntimeVal::Rig(rig) => rig.turn(&by),
                    RuntimeVal::ClipBuilder(m) => {
                        m.rig.turn(&by);
                        if let Some(c) = &mut m.clip {
                            c.turn(&by);
                        }
                    }
                    _ => return Err("turn() requires a 3D rig or clip".into()),
                }
                Ok(val)
            }
            "equip" => {
                let mut rig = rig_with_bones(input, "equip()")?;
                let preset = name_at(call, 0, "preset (sword, greatsword, axe, staff, shield, rifle)")?;
                let sock_name = str_kw(&call.args, "socket", "weapon_R")?.to_string();
                let prop_name = str_kw(&call.args, "name", preset)?.to_string();
                let scale = f64_kw(&call.args, "scale", 1.0)?;
                let col_rgb = opt_vec3(get_kw(&call.args, "color"))?
                    .map(|c| [c.x as f32, c.y as f32, c.z as f32]);
                let extra_off = vec3_kw(&call.args, "offset", Vec3::ZERO)? * sc;
                let extra_rot = turn_kw(&call.args)?;

                let (parent, base_off, base_rot) = if let Some(s) =
                    rig.sockets.iter().find(|s| s.name == sock_name)
                {
                    (s.parent, s.local_offset, s.local_rot)
                } else {
                    let parent_id = rig
                        .link_id("forearm_R")
                        .or_else(|| rig.link_id("hand_R"))
                        .unwrap_or(rig.root);
                    // At the far end of the arm, pointing on from it.
                    let tail = rig.far_end(parent_id).unwrap_or(Vec3::new(0.0, 0.0, 0.24));
                    let along = Quat::from_rotation_arc(Vec3::Z, (tail - rig.held_at(parent_id)).normalize_or_zero());
                    rig.sockets.push(Socket3D {
                        name: sock_name.clone(),
                        parent: parent_id,
                        local_offset: tail,
                        local_rot: along,
                        scale: Vec3::ONE,
                    });
                    (parent_id, tail, along)
                };

                // Check custom assembly/loaded .glb part first, then fall back to procedural weapon presets
                let custom_mesh: Option<Arc<TriMesh>> = env
                    .values()
                    .find_map(|v| match v {
                        RuntimeVal::Assembly(parts) => parts
                            .iter()
                            .find(|ap| ap.part.name == preset)
                            .map(|ap| Arc::clone(&ap.part.mesh)),
                        _ => None,
                    })
                    .or_else(|| self.store.current.parts.get(preset).cloned());

                let (mesh, base_local, tip_local, offhand_grip_local) = if let Some(cm) = custom_mesh {
                    let mut m = (*cm).clone();
                    if (scale - 1.0).abs() > 1e-4 {
                        for p in &mut m.positions {
                            *p = *p * scale;
                        }
                    }
                    if let Some(c) = col_rgb {
                        m.material.base_color = [c[0], c[1], c[2], 1.0];
                    }
                    let bb = m.aabb();
                    let sz = bb.max - bb.min;
                    let (b, t) = if sz.z >= sz.x && sz.z >= sz.y {
                        (Vec3::new(0.0, 0.0, bb.min.z), Vec3::new(0.0, 0.0, bb.max.z))
                    } else if sz.x >= sz.y {
                        (Vec3::new(bb.min.x, 0.0, 0.0), Vec3::new(bb.max.x, 0.0, 0.0))
                    } else {
                        (Vec3::new(0.0, bb.min.y, 0.0), Vec3::new(0.0, bb.max.y, 0.0))
                    };
                    (Arc::new(m), b, t, None)
                } else {
                    build_weapon_prop_3d(preset, &prop_name, scale, col_rgb)?
                };
                rig.equipped_props.retain(|p| p.name != prop_name);
                rig.equipped_props.push(EquippedProp3D {
                    name: prop_name,
                    socket_name: sock_name,
                    parent,
                    local_offset: base_off + extra_off,
                    local_rot: base_rot.mul(extra_rot).normalize(),
                    mesh,
                    base_local,
                    tip_local,
                    offhand_grip_local,
                });
                Ok(RuntimeVal::Rig(rig))
            }
            "socket" => {
                let mut rig = rig_with_bones(input, "socket()")?;
                let sname = name_at(call, 0, "name")?.to_string();
                let parent_name = opt_str(either(&call.args, "parent", "bone"))?
                    .unwrap_or(&rig.links[rig.root.0].name)
                    .to_string();
                let parent = rig
                    .link_id(&parent_name)
                    .ok_or_else(|| format!("socket '{sname}': unknown parent '{parent_name}'"))?;
                let local_offset = opt_vec3(either(&call.args, "at", "offset"))?
                    .unwrap_or(Vec3::ZERO)
                    * sc;
                let local_rot = turn_kw(&call.args)?;
                let scale = vec3_kw(&call.args, "scale", Vec3::ONE)?;
                rig.sockets.retain(|s| s.name != sname);
                rig.sockets.push(Socket3D {
                    name: sname,
                    parent,
                    local_offset,
                    local_rot,
                    scale,
                });
                Ok(RuntimeVal::Rig(rig))
            }
            "face" => {
                let mut rig = expect_rig(input, "face()")?;
                let size = |key: &str, default: Option<(f64, f64)>| -> Result<(f64, f64), String> {
                    let Some(v) = get_kw(&call.args, key) else {
                        return default.ok_or_else(|| format!("face() requires {key}=(width, height)"));
                    };
                    let (w, h) = v.as_pair_f64()?;
                    if !(w > 0.0 && h > 0.0 && (w + h).is_finite()) {
                        return Err(format!("face(): {key} must be two sizes above zero, got ({w}, {h})"));
                    }
                    Ok((w * sc, h * sc))
                };
                let eyes = parse_vec3_list(get_kw(&call.args, "eyes"), sc)?;
                let mouth = opt_vec3(get_kw(&call.args, "mouth"))?.map(|p| p * sc);
                if eyes.is_empty() && mouth.is_none() {
                    return Err("face() requires eyes=[(x,y,z), ...] or mouth=(x,y,z)".into());
                }
                // A size is needed only with its area; the stand-in is never read.
                let marks = FaceMarks {
                    forward: forward_kw(&call.args, "face")?,
                    eye_size: size("eye_size", eyes.is_empty().then_some((1.0, 1.0)))?,
                    mouth_size: size("mouth_size", mouth.is_none().then_some((1.0, 1.0)))?,
                    eyes,
                    mouth,
                };
                rig.mark_face(&marks).map_err(|e| format!("face(): {e}; mark points on the skin, after any bind_skin()"))?;
                Ok(RuntimeVal::Rig(rig))
            }
            "biped_rig" => {
                let name = named(call, "biped")?;
                let cfg = skin_config(&call.args, 36.0)?;
                let rig = build_standard_biped_rig(name, &cfg)?;
                Ok(RuntimeVal::Rig(rig))
            }
            "tree_rig" => {
                let name = named(call, "rootcause_tree")?;
                let cfg = skin_config(&call.args, 36.0)?;
                let rig = build_rootcause_tree_rig(name, &cfg)?;
                Ok(RuntimeVal::Rig(rig))
            }
            "bind_skin" => {
                let mut rig = expect_rig(input, "bind_skin()")?;
                let asm_var = name_at(call, 0, "mesh")?;
                let parts = match env.get(asm_var) {
                    Some(RuntimeVal::Assembly(p)) => p,
                    _ => return Err(format!("bind_skin(): '{}' is not an assembly", asm_var)),
                };
                let cfg = skin_config(&call.args, 48.0)?;
                let bones: Vec<LinkId> = rig.links.iter().map(|l| l.id).collect();
                for ap in parts {
                    let (sm, _) = bind_geodesic_voxel(
                        &rig,
                        Arc::clone(&ap.part.mesh),
                        ap.part.rest_world,
                        &bones,
                        &cfg,
                    )?;
                    rig.skinned_meshes.push(sm);
                }
                Ok(RuntimeVal::Rig(rig))
            }
            "refine_skin" => {
                let mut rig = expect_rig(input, "refine_skin()")?;
                let method = str_kw(&call.args, "method", "smooth")?;
                let method = match method {
                    "smooth" => RefineMethod::Smooth,
                    "pis" => RefineMethod::Pis,
                    _ => {
                        return Err(format!(
                            "refine_skin(): unknown method '{method}' (supported: \"smooth\", \"pis\")"
                        ))
                    }
                };
                let gate = bool_kw(&call.args, "gate", true)?;
                let iters = f64_kw(&call.args, "iters", 32.0)?;
                if !(1.0..=4096.0).contains(&iters) {
                    return Err(format!("refine_skin(): iters={iters} must be in 1..=4096"));
                }
                if rig.skinned_meshes.is_empty() {
                    return Err("refine_skin() requires a skinned rig (run bind_skin() first)".into());
                }
                let cfg = RefineConfig {
                    method,
                    gate,
                    max_iterations: iters as usize,
                    ..RefineConfig::default()
                };
                for i in 0..rig.skinned_meshes.len() {
                    let (sm, rep) = refine_skin(&rig, &rig.skinned_meshes[i], &cfg);
                    rig.skinned_meshes[i] = sm;
                    self.skin_refine_log.borrow_mut().push(SkinRefineSummary {
                        mesh: rep.mesh,
                        applied: rep.applied,
                        iterations: rep.iterations,
                        fragility_reduction_pct: rep.fragility_reduction_pct,
                        arap_reduction_pct: rep.arap_reduction_pct,
                        area_reduction_pct: rep.area_reduction_pct,
                        global_amplitude_ratio: rep.motion.global_amplitude_ratio,
                        high_motion_amplitude_ratio: rep.motion.high_motion_amplitude_ratio,
                        baseline_fragility_reduction_pct: rep.baseline_fragility_reduction_pct,
                        reason: rep.reason,
                    });
                }
                Ok(RuntimeVal::Rig(rig))
            }
            "bake_twist_bones" => {
                let mut rig = expect_rig(input, "bake_twist_bones()")?;
                let limb_link = bone(&rig, call, need_at(call, 0, "limb")?)?;
                let count = f64_kw(&call.args, "count", 2.0)? as usize;
                bake_twist_bones(&mut rig, None, &TwistBakeSpec { limb_link, count })?;
                Ok(RuntimeVal::Rig(rig))
            }
            "rig_from_parts" => {
                let aparts = match input {
                    RuntimeVal::Assembly(p) => p,
                    _ => return Err("rig_from_parts() expects an assembly input".into()),
                };
                let root = opt_str(get_kw(&call.args, "root"))?;
                let rname = str_kw(&call.args, "name", "bonedry_rig")?;
                let density = f64_kw(&call.args, "density", 2700.0)?;
                let raw_parts: Vec<PartInput> = aparts.iter().map(|a| a.part.clone()).collect();
                let mut rig = bind_rigid_assembly(rname, &raw_parts, root, density)?;
                for (i, ap) in aparts.into_iter().enumerate() {
                    if let Some(link) = rig.links.get_mut(i) {
                        link.collision_hulls = ap.collision_hulls;
                        link.lod_meshes = ap.lod_meshes;
                    }
                }
                Ok(RuntimeVal::Rig(rig))
            }
            "joint" => {
                let mut rig = expect_rig(input, "joint()")?;
                let jname = name_at(call, 0, "name")?.to_string();
                let pid = bone(&rig, call, need(call, "parent")?)?;
                let cid = bone(&rig, call, need(call, "child")?)?;
                let jtype = str_kw(&call.args, "type", "hinge")?;
                let anchor = opt_vec3(get_kw(&call.args, "anchor"))?
                    .map(|v| v * sc)
                    .unwrap_or(rig.links[cid.0].rest_world.pos);
                let axis = vec3_kw(&call.args, "axis", Vec3::Y)?;
                let damping = f64_kw(&call.args, "damping", 0.2)?;

                let kind = match jtype {
                    "fixed" => JointKind::Fixed,
                    "hinge" => {
                        let range = range_kw(&call.args, "range")?.map(|(lo, hi)| (lo.to_radians(), hi.to_radians()));
                        JointKind::Hinge { axis, range }
                    }
                    "slider" => {
                        let range = range_kw(&call.args, "range")?.map(|(lo, hi)| (lo * sc, hi * sc));
                        JointKind::Slider { axis, range }
                    }
                    "ball" => {
                        let swing_limit = opt_f64(get_kw(&call.args, "swing"))?
                            .map(|d| d.to_radians());
                        let twist_limit = range_kw(&call.args, "twist")?.map(|(lo, hi)| (lo.to_radians(), hi.to_radians()));
                        JointKind::Ball { swing_limit, twist_limit }
                    }
                    other => return Err(format!("unknown joint type '{other}'")),
                };

                let is_fixed = matches!(kind, JointKind::Fixed);
                let jid = rig.add_joint_world(jname, pid, cid, kind, anchor, axis, damping);
                if is_fixed {
                    // A child rigidly fixed to a moving parent (e.g. an output arm hub mounted onto
                    // a rotating pinion shaft) inherits contact exclusion with the parent's own
                    // parent link (grandparent housing/shaft) so mating bearing surfaces don't
                    // false-trigger solid swept interpenetration.
                    if let Some(gp) = rig.joints.iter().find(|j| j.child == pid).map(|j| j.parent) {
                        rig.add_contact_exclude(gp, cid);
                    }
                }
                if let Some(mt) = opt_f64(get_kw(&call.args, "max_torque"))?
                {
                    rig.joints[jid.0].max_torque = Some(mt);
                }
                if let Some(arm) = opt_f64(get_kw(&call.args, "armature"))?
                {
                    rig.joints[jid.0].armature = arm;
                }
                Ok(RuntimeVal::Rig(rig))
            }
            "loop_connect" => {
                let mut rig = expect_rig(input, "loop_connect()")?;
                let cname = name_at(call, 0, "name")?.to_string();
                let la = bone(&rig, call, need(call, "a")?)?;
                let lb = bone(&rig, call, need(call, "b")?)?;
                let (anchor_a, anchor_b) = if let Some(at_val) = get_kw(&call.args, "at") {
                    let world_pin = at_val.as_vec3()? * sc;
                    let aa = rig.links[la.0].rest_world.inverse_rigid().transform_point(world_pin);
                    let ab = rig.links[lb.0].rest_world.inverse_rigid().transform_point(world_pin);
                    (aa, ab)
                } else {
                    let aa = vec3_kw(&call.args, "anchor_a", Vec3::ZERO)? * sc;
                    let ab = vec3_kw(&call.args, "anchor_b", Vec3::ZERO)? * sc;
                    (aa, ab)
                };
                let compliance = f64_kw(&call.args, "compliance", 0.0)?;
                rig.equalities.push(EqualityConstraint::Connect {
                    name: cname,
                    link_a: la,
                    anchor_a,
                    link_b: lb,
                    anchor_b,
                    compliance,
                });
                rig.add_contact_exclude(la, lb);
                Ok(RuntimeVal::Rig(rig))
            }
            "gear_couple" => {
                let mut rig = expect_rig(input, "gear_couple()")?;
                let gname = name_at(call, 0, "name")?.to_string();
                let m_name = need(call, "master")?.as_str()?;
                let s_name = need(call, "slave")?.as_str()?;
                let mj = rig
                    .joint_id(m_name)
                    .ok_or_else(|| format!("unknown master joint '{m_name}'"))?;
                let sj = rig
                    .joint_id(s_name)
                    .ok_or_else(|| format!("unknown slave joint '{s_name}'"))?;
                let ratio = need(call, "ratio")?.as_f64()?;
                let phase = f64_kw(&call.args, "phase", 0.0)?
                    .to_radians();
                rig.equalities.push(EqualityConstraint::GearCouple {
                    name: gname,
                    master_joint: mj,
                    slave_joint: sj,
                    ratio,
                    phase_offset: phase,
                    compliance: 0.0,
                });
                // Meshing gears intentionally touch at their pitch circles; exclude from solid CCD.
                let m_child = rig.joints[mj.0].child;
                let s_child = rig.joints[sj.0].child;
                rig.add_contact_exclude(m_child, s_child);
                Ok(RuntimeVal::Rig(rig))
            }
            "piston" => {
                let mut rig = expect_rig(input, "piston()")?;
                let pname = name_at(call, 0, "name")?.to_string();
                let base_link = bone(&rig, call, need(call, "base")?)?;
                let target_link = bone(&rig, call, need(call, "target")?)?;
                let base_anchor = vec3_kw(&call.args, "base_anchor", Vec3::ZERO)? * sc;
                let target_anchor = vec3_kw(&call.args, "target_anchor", Vec3::ZERO)? * sc;
                let (s_lo, s_hi) = range_kw(&call.args, "stroke")?.map_or((0.05, 0.50), |(lo, hi)| (lo * sc, hi * sc));
                let stroke_range = (s_lo, s_hi);

                // Create telescoping visual cylinder & rod sub-links automatically
                let p_base = rig.links[base_link.0].rest_world.transform_point(base_anchor);
                let p_target = rig.links[target_link.0].rest_world.transform_point(target_anchor);
                let dir = p_target - p_base;
                let len = dir.length().max(0.05);
                let axis = (dir / len).normalize_or_zero();
                let rot = Quat::from_rotation_arc(Vec3::Z, axis);

                // Size telescoping cylinder barrel & rod so both ends remain locked to their
                // clevis pins while staying coaxially engaged across the full stroke range.
                let part_len = (0.72 * len)
                    .max(0.56 * stroke_range.1)
                    .min(stroke_range.0.max(0.72 * len));
                let mut add = |end: &str, r: f64, color: [f32; 3], at: Vec3, tag: &str| {
                    let id = LinkId(rig.links.len());
                    let name = format!("{pname}_{end}");
                    let mesh = TriMesh::make_cylinder(name.clone(), r, part_len, 20, Axis::Z).with_color(color[0], color[1], color[2]);
                    rig.links.push(Link {
                        id,
                        name,
                        inertial: bonedry_bind::compute_polyhedral_inertia(&mesh, 7850.0),
                        mesh: Some(Arc::new(mesh)),
                        collision_hulls: Vec::new(),
                        lod_meshes: Vec::new(),
                        rest_world: Transform::from_pos_rot(at, rot),
                        bone_tail_local: None,
                        is_static: false,
                        tags: vec![tag.into()],
                        skin: SkinBinding::Rigid { link_id: id },
                    });
                    id
                };
                let cyl_id = add("cyl", 0.016, [0.22, 0.56, 0.82], p_base + axis * (0.5 * part_len), "piston_cylinder");
                let rod_id = add("rod", 0.0095, [0.86, 0.89, 0.93], p_target - axis * (0.5 * part_len), "piston_rod");

                // Exclude piston telescoping self/mount contacts
                rig.add_contact_exclude(cyl_id, rod_id);
                rig.add_contact_exclude(cyl_id, base_link);
                rig.add_contact_exclude(cyl_id, target_link);
                rig.add_contact_exclude(rod_id, base_link);
                rig.add_contact_exclude(rod_id, target_link);

                rig.pistons.push(PistonSpec {
                    name: pname,
                    base_link,
                    base_anchor,
                    target_link,
                    target_anchor,
                    cylinder_link: cyl_id,
                    rod_link: rod_id,
                    stroke_range,
                    compliance: 0.0,
                });
                Ok(RuntimeVal::Rig(rig))
            }
            "tendon" => {
                let mut rig = expect_rig(input, "tendon()")?;
                let tname = name_at(call, 0, "name")?.to_string();
                let stiffness = f64_kw(&call.args, "stiffness", 500.0)?;
                let damping = f64_kw(&call.args, "damping", 1.0)?;
                let mut via_sites = Vec::new();
                for site in get_kw(&call.args, "via").map_or(Ok(&[][..]), Value::as_list)? {
                    let Value::Tuple(site) = site else {
                        return Err(format!("tendon(): via=[(\"link\", (x,y,z)), ...], got {site:?}"));
                    };
                    let [link, at] = &site[..] else {
                        return Err(format!("tendon(): via takes a link and a point each, got {site:?}"));
                    };
                    via_sites.push((bone(&rig, call, link)?, at.as_vec3()? * sc));
                }
                rig.tendons.push(TendonSpec { name: tname, via_sites, stiffness, damping });
                Ok(RuntimeVal::Rig(rig))
            }
            "contact_exclude" => {
                let mut rig = expect_rig(input, "contact_exclude()")?;
                let la = bone(&rig, call, need_at(call, 0, "a")?)?;
                let lb = bone(&rig, call, need_at(call, 1, "b")?)?;
                rig.add_contact_exclude(la, lb);
                Ok(RuntimeVal::Rig(rig))
            }
            "auto_inertia" => {
                let mut rig = expect_rig(input, "auto_inertia()")?;
                let density = f64_kw(&call.args, "density", 2700.0)?;
                recompute_rig_inertia(&mut rig, density);
                Ok(RuntimeVal::Rig(rig))
            }
            "animate" => {
                let (rig, pos_clip_name) = if let RuntimeVal::Rig(r) = input {
                    let cname = opt_str(get_pos_or_kw(&call.args, 0, "name"))?.map(str::to_string);
                    (r, cname)
                } else if let Some(arg0) = get_pos_or_kw(&call.args, 0, "rig") {
                    let rname = arg0.as_str()?;
                    let found = env
                        .get(rname)
                        .and_then(|v| match v {
                            RuntimeVal::Rig(r) => Some(r.clone()),
                            _ => None,
                        })
                        .or_else(|| {
                            env.values().find_map(|v| match v {
                                RuntimeVal::Rig(r) if r.name == rname => Some(r.clone()),
                                _ => None,
                            })
                        });
                    match found {
                        Some(r) => (r, None),
                        None => return Err(format!("animate(): '{}' is not a rig", rname)),
                    }
                } else {
                    (expect_rig(input, "animate()")?, None)
                };
                let rig = rig_with_bones(RuntimeVal::Rig(rig), "animate()")?;
                let duration = f64_kw(&call.args, "duration", 2.0)?;
                let fps = f64_kw(&call.args, "fps", 60.0)?;
                check_frames(duration, fps)?;
                let looped = bool_kw(&call.args, "loop", true)?;
                let name = opt_str(get_kw(&call.args, "name"))?
                    .map(|s| s.to_string())
                    .or(pos_clip_name)
                    .unwrap_or_else(|| "clip".to_string());
                Ok(RuntimeVal::ClipBuilder(Box::new(Moving { rig: Box::new(rig), name, duration, fps, looped, actuates: Vec::new(), laid: 0, clip: None })))
            }
            "actuate" => {
                let mut m = animated(input, "actuate")?;
                let jname = name_at(call, 0, "joint")?;
                let jid = m.rig
                    .joint_id(jname)
                    .ok_or_else(|| format!("actuate(): unknown joint '{jname}'"))?;
                let kind = match m.rig.joints[jid.0].kind {
                    JointKind::Hinge { .. } | JointKind::Slider { .. } => None,
                    JointKind::Ball { .. } => Some("a ball joint, which turns every way"),
                    JointKind::Fixed => Some("fixed"),
                };
                if let Some(kind) = kind {
                    return Err(format!("actuate(): joint '{jname}' is {kind}; only a hinge or a slider can be driven"));
                }
                let is_slider = matches!(m.rig.joints[jid.0].kind, JointKind::Slider { .. });
                let from_raw = f64_kw(&call.args, "from", 0.0)?;
                let to_raw = need(call, "to=<val>")?.as_f64()?;
                let (from, to) = if is_slider {
                    (from_raw * sc, to_raw * sc)
                } else {
                    (from_raw.to_radians(), to_raw.to_radians())
                };
                let ease = opt_str(get_kw(&call.args, "ease"))?
                    .map(EaseMode::parse)
                    .unwrap_or(EaseMode::Cubic);
                let swing = swing_kw(&call.args, (!is_slider).then_some(to_raw - from_raw))?;
                let target = ActuateTarget {
                    joint_id: jid,
                    from,
                    to,
                    ease,
                    cyclic: false,
                    continuous: false,
                };
                m.actuates.push((target, swing));
                Ok(RuntimeVal::ClipBuilder(m))
            }
            "explode" => {
                let m = animated(input, "explode")?;
                let axis = match opt_str(get_kw(&call.args, "axis"))? {
                    None | Some("auto") => ExplodeAxis::Auto,
                    Some("x") => ExplodeAxis::Axis(Axis::X),
                    Some("y") => ExplodeAxis::Axis(Axis::Y),
                    Some("z") => ExplodeAxis::Axis(Axis::Z),
                    Some(o) => return Err(format!("invalid explode axis '{o}'")),
                };
                let factor = f64_kw(&call.args, "factor", 1.8)?;
                let ease = opt_str(get_kw(&call.args, "ease"))?
                    .map(EaseMode::parse)
                    .unwrap_or(EaseMode::Smoothstep);
                let clip = generate_explode(&m.rig, m.name.clone(), m.duration, m.fps, m.looped, axis, factor, ease);
                Ok(m.with(clip))
            }
            "turntable" => {
                let m = animated(input, "turntable")?;
                let turns = f64_kw(&call.args, "turns", 1.0)?;
                let axis = parse_axis(get_kw(&call.args, "axis"))?;
                let clip = generate_turntable(&m.rig, m.name.clone(), m.duration, m.fps, turns, axis);
                Ok(m.with(clip))
            }
            "policy_rollout" => {
                let m = animated(input, "policy_rollout")?;
                let (policy, balances) = self.read_policy(call, &m.rig, base_dir)?;
                let seed = f64_kw(&call.args, "seed", 42.0)? as u64;
                let mut clip = if balances {
                    let shove_scale = f64_kw(&call.args, "shove_scale", 0.65)?;
                    let label = str_kw(&call.args, "label", "4 Hits")?;
                    let hits = [(1.10, 1.55, 0.35), (3.10, -1.45, 0.65), (4.53, 1.30, -0.95), (6.10, -1.25, -0.85)];
                    let (clip, primary_tel) = rollout_balance_policy(&m.rig, &policy, label, seed, shove_scale, Some(scaled_shoves(&hits, shove_scale)));

                    let mut runs = vec![primary_tel.clone()];
                    for (label, seed, scale, hits) in [
                        ("5 Hits", 123, 0.65, &[(0.95, 1.35, 0.70, 0.65), (2.30, 0.85, 1.35, 0.65), (3.65, -1.20, 0.95, 0.65), (5.00, 1.45, 0.40, 0.65), (6.35, -0.90, 1.25, 0.65)][..]),
                        ("4 Hits->Fall", 7, 0.85, &[(1.00, 1.75, 0.40, 0.80), (2.45, 1.85, -0.60, 0.85), (3.90, -2.10, 0.95, 0.95), (5.10, 2.75, 1.35, 1.15)][..]),
                        ("3 Heavy Shoves", 1, 1.05, &[(1.05, 2.20, 0.85, 1.00), (2.45, -2.45, 1.10, 1.05), (3.75, 2.95, -1.35, 1.20)][..]),
                    ] {
                        let shoves = hits.iter().map(|&(time_s, x, y, strength)| ShoveEvent { time_s, dv_xy: [x, y], strength }).collect();
                        runs.push(rollout_balance_policy(&m.rig, &policy, label, seed, scale, Some(shoves)).1);
                    }
                    *last_tel = Some(LastTelemetry::Balance(primary_tel, runs));
                    clip
                } else {
                    let cfg = RigRolloutConfig {
                        label: str_kw(&call.args, "label", "Rig RL")?.to_string(),
                        seed,
                        duration: m.duration.max(1.0),
                        fps: m.fps,
                        ..rollout_config(&call.args, sc)?
                    };
                    let (clip, primary_tel) = rollout_rig_policy(&m.rig, &policy, &cfg)?;
                    let runs = more_runs(&m.rig, &policy, &cfg, primary_tel.clone(), false);
                    *last_tel = Some(LastTelemetry::Rig(primary_tel, runs));
                    clip
                };
                clip.name = m.name.clone();
                Ok(m.with(clip))
            }
            "policy_blend" => {
                // Smoothly splice an upstream procedural clip into a live `.bdpol.json` RL policy
                // using Bollo non-overshooting quintic inertialization + warm-start state handoff.
                let mut val = input;
                let m = moving(&mut val, "policy_blend")?;
                let (name, fps) = (m.name.clone(), m.fps);
                let (rig, proc_clip) = clip_of(m, "policy_blend")?;
                let (policy, balances) = self.read_policy(call, rig, base_dir)?;

                let at_t = f64_kw(&call.args, "at", proc_clip.duration)?.clamp(0.05, proc_clip.duration.max(0.05));
                let blend_dur = f64_kw(&call.args, "blend", 0.25)?.max(0.04);
                let rl_dur = f64_kw(&call.args, "duration", 3.0)?.max(0.5);
                // The rollout runs at 10 fps or more.
                check_frames(rl_dur, fps.max(10.0))?;
                let seed = f64_kw(&call.args, "seed", 42.0)? as u64;
                let return_home = bool_kw(&call.args, "return_home", false)?;
                let label = str_kw(&call.args, "label", "Proc->RL Blend")?.to_string();

                let proc_head = slice_clip_head(&proc_clip, at_t, fps);
                let merged_clip = if balances {
                    let shove_scale = f64_kw(&call.args, "shove_scale", 0.65)?;
                    let shoves = scaled_shoves(&[(0.45, 1.50, 0.35), (2.10, -1.40, 0.60)], shove_scale);
                    let (rl_clip, primary_tel) = rollout_balance_policy(rig, &policy, &label, seed, shove_scale, Some(shoves));
                    *last_tel = Some(LastTelemetry::Balance(primary_tel.clone(), vec![primary_tel]));
                    transition_inertial_quintic(&proc_head, &rl_clip, blend_dur, name.clone())
                } else {
                    let asked = rollout_config(&call.args, sc)?;
                    let ee_opt = asked.end_effector.as_deref().or(Some(policy.metadata.end_effector.as_str()).filter(|n| !n.is_empty()));
                    let spec = RigRlSpec::from_rig(rig, ee_opt, asked.task.as_deref())?;
                    let (q_init, dq_init) = extract_joint_state_from_clip(rig, &spec, &proc_head, proc_head.duration);
                    let cfg = RigRolloutConfig { label, seed, duration: rl_dur, fps, q_init: Some(q_init), dq_init: Some(dq_init), ..asked };
                    let (rl_clip, mut primary_tel) = rollout_rig_policy(rig, &policy, &cfg)?;
                    let mut blended = transition_inertial_quintic(&proc_head, &rl_clip, blend_dur, name.clone());
                    if return_home {
                        let home = standing(rig, Clip::new("home_hold", 0.9, fps.max(10.0), false));
                        blended = transition_inertial_quintic(&blended, &home, blend_dur, name.clone());
                    }

                    // Shift primary telemetry timestamps by `proc_head.duration` and mark blend seam
                    let offset = proc_head.duration;
                    for f in &mut primary_tel.frames {
                        f.time_s += offset;
                    }
                    primary_tel.duration_s = blended.duration;
                    primary_tel.blend_time_s = Some(offset);

                    let runs = more_runs(rig, &policy, &cfg, primary_tel.clone(), true);
                    *last_tel = Some(LastTelemetry::Rig(primary_tel, runs));
                    blended
                };
                Ok(Moving::of(rig.clone(), merged_clip))
            }
            "walk_cycle" => {
                let m = animated(input, "walk_cycle")?;
                let stride = length_kw(&call.args, "stride", 0.90, sc)?;
                let speed = length_kw(&call.args, "speed", 1.20, sc)?;
                let step_height = length_kw(&call.args, "step_height", 0.11, sc)?;
                let lean = f64_kw(&call.args, "lean", 0.10)?;
                let bounce = length_kw(&call.args, "bounce", 0.032, sc)?;
                let sec_hl = f64_kw(&call.args, "secondary_halflife", 0.09)?;
                let cfg = StrideWheelConfig {
                    stride_length_m: stride,
                    speed_mps: speed,
                    step_height_m: step_height,
                    lean_gain: lean,
                    bounce_m: bounce,
                    arm_swing_rad: 0.42,
                    secondary_halflife: sec_hl,
                    forward: forward_kw(&call.args, "walk_cycle")?,
                    stance_fraction: 0.5,
                };
                let clip = generate_walk_cycle(&m.rig, m.name.clone(), m.fps, &cfg);
                Ok(m.with(clip))
            }
            "wind_sway" => {
                let m = animated(input, "wind_sway")?;
                let direction = vec3_kw(&call.args, "dir", Vec3::X)?;
                let speed_mps = length_kw(&call.args, "speed", 6.0, sc)?;
                let gust_hz = f64_kw(&call.args, "gust_hz", 1.0)?;
                let stiffness = f64_kw(&call.args, "stiffness", 1.0)?;
                let cfg = WindSwayConfig { direction, speed_mps, gust_hz, stiffness };
                let clip = generate_wind_sway(&m.rig, m.name.clone(), m.duration, m.fps, m.looped, &cfg);
                Ok(m.with(clip))
            }
            name if crate::engine_gamedev::is_gamedev_3d_op(name) => {
                self.eval_gamedev_call_3d(call, input, env, sc)
            }

            "secondary_chain" => {
                let mut val = input;
                let (rig, c) = moving_3d(&mut val, "secondary_chain")?;
                let halflife = f64_kw(&call.args, "halflife", 0.08)?;
                let ids = bones(rig, call, Some(need(call, "bones=[...]")?))?;
                apply_secondary_chain(rig, c, &ids, halflife);
                Ok(val)
            }
            "transition" => {
                let (rig, clip_a) = clip_named(env, name_at(call, 0, "from")?, "transition")?;
                let (_, clip_b) = clip_named(env, name_at(call, 1, "to")?, "transition")?;
                let duration = f64_kw(&call.args, "duration", 0.25)?;
                let name = str_kw(&call.args, "name", "transition_clip")?;
                Ok(Moving::of(rig.clone(), transition_inertial_quintic(&clip_a, &clip_b, duration, name.to_string())))
            }
            "ik_track" => {
                let m = animated(input, "ik_track")?;
                let link = need_at(call, 0, "link")?;
                let lid = bone(&m.rig, call, link)?;
                let tip = vec3_kw(&call.args, "tip", Vec3::ZERO)? * sc;
                let waypoints = parse_vec3_list(Some(need(call, "path=[(x,y,z), ...]")?), sc)?;
                let posture_weight = f64_kw(&call.args, "posture_weight", 0.05)?;
                let avoid_col = bool_kw(&call.args, "avoid_collisions", false)?;
                let margin = length_kw(&call.args, "margin", 0.004, sc)?;
                let solver = match opt_str(get_kw(&call.args, "solver"))? {
                    None | Some("sdls") => IkSolver3DKind::Sdls,
                    Some("2bone" | "two_bone") => IkSolver3DKind::TwoBone,
                    Some("fabrik") => IkSolver3DKind::Fabrik,
                    Some(other) => return Err(format!("invalid IK solver '{other}' (expected sdls, 2bone, or fabrik)")),
                };
                if movable_joints_above(&m.rig, lid).is_empty() {
                    return Err(nothing_moves(link.as_str()?));
                }
                let mut sdls_config = SdlsConfig::default();
                sdls_config.avoid_collisions = avoid_col;
                sdls_config.collision_margin = margin.max(0.0);
                let spec = IkTrackSpec {
                    solver,
                    link_id: lid,
                    local_tip: tip,
                    waypoints,
                    posture_weight,
                    sdls_config,
                };
                let clip = generate_ik_track(&m.rig, m.name.clone(), m.duration, m.fps, m.looped, &spec);
                self.note_ik_miss(&clip.name, link.as_str()?, bonedry_motion::ik_track_miss(&clip, &spec));
                Ok(m.with(clip))
            }
            "avoid_collisions" => {
                // Ultra-fast active self-collision & geometry penetration prevention:
                // - mode="solver": native Müller unilateral GJK/EPA contact projection inside XPBD
                // - mode="project": joint-space FK Jacobian GJK/EPA + swept interval bisection
                // - mode="auto" (default): XPBD unilateral contacts (for actuate) + swept project guard
                let margin = length_kw(&call.args, "margin", 0.004, sc)?;
                let mode = str_kw(&call.args, "mode", "auto")?;
                if !["auto", "solver", "project"].contains(&mode) {
                    return Err(format!("avoid_collisions(): unknown mode '{mode}' (expected auto, solver or project)"));
                }
                let swept_guard = bool_kw(&call.args, "swept", true)?;
                let smooth_passes = f64_kw(&call.args, "smooth", 2.0)?
                    .clamp(0.0, 8.0) as usize;

                let mut m = animated(input, "avoid_collisions")?;
                if mode == "solver" && m.clip.is_some() {
                    return Err("avoid_collisions(): mode=\"solver\" works only on joints driven right after animate(), and there is a movement already; use mode=\"project\"".into());
                }
                let mut solver = XpbdConfig::default();
                if mode == "solver" || mode == "auto" {
                    solver.avoid_collisions = true;
                    solver.collision_margin = margin.max(0.0);
                    solver.contact_compliance = 0.0;
                }
                m.lay(solver);
                let Some(clip) = m.clip.take() else {
                    return Err("avoid_collisions() has no motion clip or actuations to guard".into());
                };
                let resolved = if mode == "solver" {
                    *clip
                } else {
                    let rcfg = CollisionResolveConfig {
                        margin: margin.max(0.0),
                        max_iters_per_frame: 24,
                        swept_guard,
                        smooth_passes,
                    };
                    resolve_clip_collisions(&m.rig, &clip, &rcfg).0
                };
                m.clip = Some(Box::new(resolved));
                Ok(RuntimeVal::ClipBuilder(m))
            }
            "smooth" => {
                let mut val = input;
                let (_, c) = moving_3d(&mut val, "smooth")?;
                let halflife = f64_kw(&call.args, "halflife", 0.06)?;
                *c = smooth_clip_spring(c, halflife);
                Ok(val)
            }
            "lint" => {
                lint_kw(&call.args, lint_cfg, get_kw(&call.args, "skin_collapse"))?;
                Ok(self.finalize_val(input))
            }
            "export" => {
                // What is piped in is exported, unless the call names a rig; it is handed on either way.
                let input = self.finish_val(input);
                let named = opt_str(get_pos_or_kw(&call.args, 0, "rig"))?;
                let (rig, moving) = match (&input, named) {
                    (RuntimeVal::Rig(rig), None) => (rig, None),
                    (RuntimeVal::ClipBuilder(m), None) => (&*m.rig, Some(m)),
                    _ => {
                        let rname = name_at(call, 0, "rig")?;
                        let Some(RuntimeVal::Rig(rig)) = env.get(rname) else {
                            return Err(format!("export(): '{rname}' is not a rig"));
                        };
                        match opt_str(get_pos_or_kw(&call.args, 1, "clip"))? {
                            Some(cname) => match env.get(cname) {
                                Some(RuntimeVal::ClipBuilder(m)) => (rig, Some(m)),
                                _ => return Err(format!("export(): '{cname}' is not a clip")),
                            },
                            None => (rig, None),
                        }
                    }
                };
                let mut still = None;
                let clip_opt = moving.map(|m| {
                    m.clip.as_deref().unwrap_or_else(|| {
                        let c = still.insert(m.stand());
                        hang_cloth(&m.rig, c);
                        c
                    })
                });

                let lint_rep =
                    lint_rig_and_clip(rig, clip_opt, lint_cfg, self.registry.lint_rules());

                for rel in names_of(Some(need(call, "out=[...]")?))? {
                    let full = join_base(Path::new(rel), base_dir);
                    if full.to_string_lossy().ends_with(".telemetry.png") {
                        if let (Some(c), Some(tel)) = (clip_opt, last_tel.as_ref().or(self.last_telemetry.as_ref())) {
                            let bytes = match tel {
                                LastTelemetry::Balance(pt, sc) => {
                                    render_balance_telemetry_sheet_png(rig, c, pt, sc)
                                }
                                LastTelemetry::Rig(pt, sc) => {
                                    render_rig_telemetry_sheet_png(rig, c, pt, sc)
                                }
                            };
                            pending_artifacts.push(ExportArtifact {
                                path: full,
                                bytes,
                                mime: "image/png".to_string(),
                            });
                            continue;
                        }
                    }
                    let ctx = ExportContext {
                        rig,
                        clip: clip_opt,
                        lint: Some(&lint_rep),
                        requested_path: full,
                    };
                    self.export_fit.borrow_mut().merge(self.registry.check_fit(&ctx.requested_path, rig));
                    let arts = self.registry.export(&ctx)?;
                    pending_artifacts.extend(arts);
                }
                Ok(input)
            }
            other => Err(format!("unknown BoneDry-Pipe operation '{other}'")),
        }
    }
}

/// The complaint about reaching with a link that no joint can move.
pub(crate) fn nothing_moves(link: &str) -> String {
    format!("ik_track(): no joint between the root and '{link}' can move, so it cannot reach anything")
}

/// `expect_rig` for a stage that needs a bone to work on.
pub(crate) fn rig_with_bones(val: RuntimeVal, op: &str) -> Result<RigGraph, String> {
    expect_rig(val, op).and_then(|r| if r.links.is_empty() { Err(format!("{op}: the rig has no bones yet")) } else { Ok(r) })
}

/// A `(low, high)` argument; the solvers panic on a reversed one.
pub(crate) fn range_kw(args: &[Arg], key: &str) -> Result<Option<(f64, f64)>, String> {
    let range = get_kw(args, key).map(|v| v.as_pair_f64()).transpose()?;
    match range {
        Some((lo, hi)) if !(lo <= hi) => Err(format!("{key}=({lo}, {hi}): the lower limit comes first")),
        _ => Ok(range),
    }
}

/// The most columns or rows of points a garment may have.
pub(crate) const MAX_CLOTH_SIDE: usize = 256;

/// A whole-number argument, refused above `max`: memory and time grow with it.
pub(crate) fn count_kw(args: &[Arg], key: &str, default: usize, max: usize) -> Result<usize, String> {
    let n = get_kw(args, key).map(|v| v.as_f64()).transpose()?.unwrap_or(default as f64);
    if n <= max as f64 { Ok(n as usize) } else { Err(format!("{key}={n}: the limit is {max}")) }
}

/// How many frames a clip takes, which plays at 1 fps or more.
pub(crate) fn frames_of(duration: f64, fps: f64) -> f64 {
    duration * fps.max(1.0)
}

/// Refuse a clip longer than `MAX_FRAMES`.
pub(crate) fn check_frames(duration: f64, fps: f64) -> Result<(), String> {
    let max = bonedry_core::clip::MAX_FRAMES;
    if frames_of(duration, fps) <= max as f64 { Ok(()) } else { Err(format!("{duration} s at {fps} fps is over the limit of {max} frames")) }
}

/// Refuse a clip whose garments and hair would take over about 1.2 GB: `MAX_CLOTH_POINTS` points over all frames.
fn check_cloth(val: &RuntimeVal) -> Result<(), String> {
    const MAX_CLOTH_POINTS: f64 = 50e6;
    let (points, frames) = match val {
        RuntimeVal::ClipBuilder(m) => {
            let hair = m.rig.grooms.iter().map(|g| g.num_strands * g.cvs_per_strand);
            (m.rig.cloths.iter().map(|c| c.rest_positions.len()).chain(hair).sum::<usize>(), frames_of(m.duration, m.fps))
        }
        RuntimeVal::ClipBuilder2D(m) => (m.rig.cloths.iter().map(|c| c.rest_positions.len()).sum(), frames_of(m.duration, m.fps)),
        _ => return Ok(()),
    };
    if points as f64 * frames <= MAX_CLOTH_POINTS {
        return Ok(());
    }
    Err(format!("{points} cloth and hair points over {frames:.0} frames: the limit is {MAX_CLOTH_POINTS} in all"))
}

/// One number for a list of numbers, to see whether a stage changed it.
fn mark(numbers: impl Iterator<Item = f64>) -> u64 {
    let mut h = DefaultHasher::new();
    numbers.for_each(|x| x.to_bits().hash(&mut h));
    h.finish()
}

/// The 3D or the 2D clip of a value.
fn clips_of(val: &RuntimeVal) -> (Option<&Clip>, Option<&Clip2D>) {
    match val {
        RuntimeVal::ClipBuilder(m) => (m.clip.as_deref(), None),
        RuntimeVal::ClipBuilder2D(m) => (None, m.clip.as_deref()),
        _ => (None, None),
    }
}

/// For each clip of a value, a mark of its poses, its garments and its hair; none when nothing hangs from it yet.
fn soft_marks(val: &RuntimeVal) -> Vec<[u64; 3]> {
    let (solid, flat) = clips_of(val);
    match (solid, flat) {
        (Some(c), _) if !(c.cloth_tracks.is_empty() && c.groom_tracks.is_empty()) => {
            let flat = |v: &Vec3| [v.x, v.y, v.z];
            let marks = |c: &Clip| {
                let poses = c.link_tracks.iter().flat_map(|t| {
                    let turns = t.rotations.iter().flat_map(|q| [q.x, q.y, q.z, q.w]);
                    t.positions.iter().chain(&t.scales).flat_map(flat).chain(turns)
                });
                let cape = c.cloth_tracks.iter().flat_map(|t| &t.frames).flatten().flat_map(flat);
                let hair = c.groom_tracks.iter().flat_map(|t| &t.frames).flatten().flat_map(flat);
                [mark(c.times.iter().copied().chain(poses)), mark(cape), mark(hair)]
            };
            c.all_clips().into_iter().map(marks).collect()
        }
        (_, Some(c)) if !c.cloth_tracks.is_empty() => {
            let flat = |v: &Vec2| [v.x, v.y];
            let marks = |c: &Clip2D| {
                let poses = c.link_tracks.iter().flat_map(|t| {
                    t.positions.iter().chain(&t.scales).chain(&t.shears).flat_map(flat).chain(t.angles.iter().copied())
                });
                let cape = c.cloth_tracks.iter().flat_map(|t| &t.frames).flatten().flat_map(flat);
                [mark(c.times.iter().copied().chain(poses)), mark(cape), 0]
            };
            c.all_clips().into_iter().map(marks).collect()
        }
        _ => Vec::new(),
    }
}

/// Drop the garments and hair that a stage left where they were while it moved the body (BONEDRY-0054). `before` is
/// what `soft_marks` gave for its input; what the stage moved itself, as root_motion() does, stays.
fn drop_left_behind(before: &[[u64; 3]], val: &mut RuntimeVal) {
    if before.is_empty() {
        return;
    }
    let now = soft_marks(val);
    let left: Vec<[bool; 2]> = before.iter().zip(&now).map(|(a, b)| [1, 2].map(|k| a[0] != b[0] && a[k] == b[k])).collect();
    match val {
        RuntimeVal::ClipBuilder(m) => {
            let Some(c) = &mut m.clip else { return };
            let drop = |c: &mut Clip, [cape, hair]: [bool; 2]| {
                if cape { c.cloth_tracks.clear() }
                if hair { c.groom_tracks.clear() }
            };
            left.first().into_iter().for_each(|&l| drop(c, l));
            c.packed_clips.iter_mut().zip(left.iter().skip(1)).for_each(|(c, &l)| drop(c, l));
        }
        RuntimeVal::ClipBuilder2D(m) => {
            let Some(c) = &mut m.clip else { return };
            if left.first().is_some_and(|l| l[0]) {
                c.cloth_tracks.clear();
            }
            c.packed_clips.iter_mut().zip(left.iter().skip(1)).filter(|(_, l)| l[0]).for_each(|(c, _)| c.cloth_tracks.clear());
        }
        _ => {}
    }
}

/// While the body holds a pose, what hangs on `link` holds its shape too and only goes with the link.
fn hold_with(body: &[LinkTrack], holds: &[usize], link: Option<LinkId>, frames: &mut [Vec<Vec3>]) {
    let Some(tr) = body.iter().find(|t| Some(t.link_id) == link).filter(|_| holds.len() == frames.len()) else { return };
    let pose = |fi: usize| Transform { pos: tr.positions[fi], rot: tr.rotations[fi], ..Transform::IDENTITY };
    let mut first = vec![None; frames.len()];
    for (fi, &held) in holds.iter().enumerate() {
        let from = *first[held].get_or_insert(fi);
        if from < fi {
            let by = pose(fi).compose(&pose(from).inverse_rigid());
            frames[fi] = frames[from].iter().map(|&p| by.transform_point(p)).collect();
        }
    }
}

/// Simulate the garments and hair of a clip, and of the clips packed in it, that have no movement yet.
pub(crate) fn hang_cloth(rig: &RigGraph, clip: &mut Clip) {
    let winds = clip.winds();
    // The figure with only the garments and hair on these links; None when that is all of them.
    let part = |links: &std::ops::Range<usize>| {
        (winds.len() > 1).then(|| {
            let mut part = rig.clone();
            part.cloths.retain(|c| links.contains(&c.pins.first().map_or(0, |p| p.link.0)));
            part.grooms.retain(|g| links.contains(&g.attach_link.0));
            part
        })
    };
    if clip.cloth_tracks.len() < rig.cloths.len() {
        let mut tracks = Vec::new();
        for (links, cfg) in &winds {
            clip.cloth_tracks.clear();
            simulate_cloth_3d(part(links).as_ref().unwrap_or(rig), clip, cfg);
            tracks.append(&mut clip.cloth_tracks);
        }
        clip.cloth_tracks = tracks;
        for (track, cloth) in clip.cloth_tracks.iter_mut().zip(&rig.cloths) {
            hold_with(&clip.link_tracks, &clip.holds, cloth.pins.first().map(|p| p.link), &mut track.frames);
        }
    }
    if clip.groom_tracks.len() < rig.grooms.len() {
        clip.groom_tracks = winds.iter().flat_map(|(links, cfg)| simulate_grooms_3d(part(links).as_ref().unwrap_or(rig), clip, cfg)).collect();
        for (track, hair) in clip.groom_tracks.iter_mut().zip(&rig.grooms) {
            hold_with(&clip.link_tracks, &clip.holds, Some(hair.attach_link), &mut track.frames);
        }
    }
    clip.packed_clips.iter_mut().for_each(|c| hang_cloth(rig, c));
}

/// The lint switches that both kinds of rig have.
#[inline(never)]
pub(crate) fn lint_kw(args: &[Arg], cfg: &mut LintConfig, skin: Option<&Value>) -> Result<(), String> {
    for (given, switch) in [
        (get_kw(args, "swept_collision"), &mut cfg.check_swept_collision),
        (get_kw(args, "ldlj"), &mut cfg.check_ldlj),
        (get_kw(args, "loop_closure"), &mut cfg.check_loops),
        (get_kw(args, "foot_slide"), &mut cfg.check_foot_slide),
        (skin, &mut cfg.check_skin_collapse),
    ] {
        *switch = opt_bool(given)?.unwrap_or(*switch);
    }
    Ok(())
}

fn assembly_input(val: RuntimeVal, op: &str) -> Result<Vec<AssemblyPart>, String> {
    match val {
        RuntimeVal::Assembly(p) => Ok(p),
        RuntimeVal::Unit => Ok(Vec::new()),
        _ => Err(format!("{op}() requires an assembly input")),
    }
}

#[inline(never)]
fn skin_config(args: &[Arg], resolution: f64) -> Result<GvbConfig, String> {
    Ok(GvbConfig {
        resolution: f64_kw(args, "res", resolution)? as usize,
        stiffness: f64_kw(args, "stiffness", 0.5)?,
        compute_cor: bool_kw(args, "cor", true)?,
        deform_mode: parse_deform_mode(get_kw(args, "mode"))?,
    })
}

/// The settings of a rollout that come from the script: what reaches, for what task, and where to.
#[inline(never)]
fn rollout_config(args: &[Arg], sc: f64) -> Result<RigRolloutConfig, String> {
    Ok(RigRolloutConfig {
        end_effector: opt_str(get_kw(args, "end_effector"))?.map(str::to_string),
        task: opt_str(get_kw(args, "task"))?.map(str::to_string),
        waypoints: parse_vec3_list(get_kw(args, "targets"), sc)?,
        q_init: None,
        dq_init: None,
        ..RigRolloutConfig::default()
    })
}

/// The first run and three more with other seeds, from rest and to the policy's own targets, for the telemetry sheet.
fn more_runs(rig: &RigGraph, policy: &PolicyMlp, cfg: &RigRolloutConfig, first: RigEpisodeTelemetry, by_seed: bool) -> Vec<RigEpisodeTelemetry> {
    let mut runs = vec![first];
    for (idx, off) in [(2u64, 101u64), (3, 202), (4, 303)] {
        let seed = cfg.seed.wrapping_add(off);
        let label = if by_seed { format!("Seed #{seed}") } else { format!("Run #{idx}") };
        let run = RigRolloutConfig { label, seed, waypoints: Vec::new(), q_init: None, dq_init: None, ..cfg.clone() };
        runs.extend(rollout_rig_policy(rig, policy, &run).ok().map(|(_, t)| t));
    }
    runs
}

/// Shoves of `(time, x, y)`, given for a scale of 0.65.
fn scaled_shoves(hits: &[(f64, f64, f64)], scale: f64) -> Vec<ShoveEvent> {
    hits.iter().map(|&(time_s, x, y)| ShoveEvent { time_s, dv_xy: [x * scale / 0.65, y * scale / 0.65], strength: scale }).collect()
}

fn expect_rig(val: RuntimeVal, op: &str) -> Result<RigGraph, String> {
    match val {
        RuntimeVal::Rig(r) => Ok(r),
        _ => Err(format!("{op} requires a rig input")),
    }
}

/// `forward=(x,y,z)` of walk_cycle / run_cycle / face: the way the character faces, +X if absent.
/// Only its horizontal part counts, so a vertical or zero direction is refused.
pub(crate) fn forward_kw(args: &[Arg], fname: &str) -> Result<Vec3, String> {
    let Some(v) = get_kw(args, "forward") else {
        return Ok(Vec3::X);
    };
    let f = v.as_vec3()?;
    if f.x.hypot(f.y) < 1e-6 {
        return Err(format!("{fname}(): forward must have a horizontal (x, y) part, got ({}, {}, {})", f.x, f.y, f.z));
    }
    Ok(f)
}

/// The value of an argument, if it is given.
/// A length, or a speed along the ground, in the script's units; `default` is in metres.
#[inline(never)]
pub(crate) fn length_kw(args: &[Arg], key: &str, default: f64, scale: f64) -> Result<f64, String> {
    Ok(opt_f64(get_kw(args, key))?.map_or(default, |v| v * scale))
}

/// A point in the script's units; `default` is in metres.
#[inline(never)]
pub(crate) fn point_kw(args: &[Arg], key: &str, default: Vec3, scale: f64) -> Result<Vec3, String> {
    Ok(opt_vec3(get_kw(args, key))?.map_or(default, |p| p * scale))
}

macro_rules! argument {
    ($opt:ident, $kw:ident, $as:ident, $t:ty) => {
        #[inline(never)]
        pub(crate) fn $opt(v: Option<&Value>) -> Result<Option<$t>, String> {
            v.map(|v| v.$as()).transpose()
        }

        #[inline(never)]
        pub(crate) fn $kw(args: &[Arg], key: &str, default: $t) -> Result<$t, String> {
            Ok($opt(get_kw(args, key))?.unwrap_or(default))
        }
    };
}
argument!(opt_f64, f64_kw, as_f64, f64);
argument!(opt_bool, bool_kw, as_bool, bool);
argument!(opt_vec3, vec3_kw, as_vec3, Vec3);
argument!(opt_vec2, vec2_kw, as_vec2, Vec2);

/// An argument, by its name, that a stage cannot do without. `what` is the name, and after it what it looks like.
#[inline(never)]
pub(crate) fn need<'a>(call: &'a CallExpr, what: &str) -> Result<&'a Value, String> {
    needed(call, what, get_kw(&call.args, name_in(what)))
}

/// `need` for an argument that may also stand at place `pos` without its name.
#[inline(never)]
pub(crate) fn need_at<'a>(call: &'a CallExpr, pos: usize, what: &str) -> Result<&'a Value, String> {
    needed(call, what, get_pos_or_kw(&call.args, pos, name_in(what)))
}

fn name_in(what: &str) -> &str {
    what.split(['=', ' ']).next().unwrap_or(what)
}

fn needed<'a>(call: &CallExpr, what: &str, found: Option<&'a Value>) -> Result<&'a Value, String> {
    found.ok_or_else(|| format!("{}() requires {what}", call.name))
}

/// `need_at` for a word.
#[inline(never)]
pub(crate) fn name_at<'a>(call: &'a CallExpr, pos: usize, what: &str) -> Result<&'a str, String> {
    need_at(call, pos, what)?.as_str()
}

/// The name that a stage gives to what it makes.
#[inline(never)]
pub(crate) fn named<'a>(call: &'a CallExpr, default: &'a str) -> Result<&'a str, String> {
    Ok(opt_str(get_pos_or_kw(&call.args, 0, "name"))?.unwrap_or(default))
}

/// An argument that goes by two names.
#[inline(never)]
pub(crate) fn either<'a>(args: &'a [Arg], key: &str, other: &str) -> Option<&'a Value> {
    get_kw(args, key).or_else(|| get_kw(args, other))
}

/// The names in a list; a single name is a list of one.
#[inline(never)]
pub(crate) fn names_of(v: Option<&Value>) -> Result<Vec<&str>, String> {
    match v {
        None => Ok(Vec::new()),
        Some(Value::List(names)) => names.iter().map(Value::as_str).collect(),
        Some(name) => Ok(vec![name.as_str()?]),
    }
}

/// The bones that a list names; none if it is not given.
#[inline(never)]
pub(crate) fn bones(rig: &RigGraph, call: &CallExpr, names: Option<&Value>) -> Result<Vec<LinkId>, String> {
    names_of(names)?.into_iter().map(|n| rig.link_id(n).ok_or_else(|| unknown_bone(call, n))).collect()
}

pub(crate) fn unknown_bone(call: &CallExpr, name: &str) -> String {
    format!("{}(): unknown bone '{name}'", call.name)
}

/// The bone or part that an argument names.
#[inline(never)]
pub(crate) fn bone(rig: &RigGraph, call: &CallExpr, name: &Value) -> Result<LinkId, String> {
    let name = name.as_str()?;
    rig.link_id(name).ok_or_else(|| unknown_bone(call, name))
}

/// A turn given in degrees round X, Y and Z.
#[inline(never)]
fn turn_kw(args: &[Arg]) -> Result<Quat, String> {
    let deg = vec3_kw(args, "rot", Vec3::ZERO)?;
    Ok(Quat::from_euler_xyz(deg.x.to_radians(), deg.y.to_radians(), deg.z.to_radians()))
}

#[inline(never)]
pub(crate) fn opt_str(v: Option<&Value>) -> Result<Option<&str>, String> {
    v.map(|v| v.as_str()).transpose()
}

#[inline(never)]
pub(crate) fn str_kw<'a>(args: &'a [Arg], key: &str, default: &'a str) -> Result<&'a str, String> {
    Ok(opt_str(get_kw(args, key))?.unwrap_or(default))
}

/// The `continuous` and `cyclic` settings of `actuate()`; `turn_deg` is how far a turning joint goes.
pub(crate) fn swing_kw(args: &[Arg], turn_deg: Option<f64>) -> Result<Swing, String> {
    let circles = turn_deg.map_or(0.0, |t| t.abs() / 360.0);
    Ok(Swing {
        cyclic: opt_bool(get_kw(args, "cyclic"))?,
        continuous: opt_bool(get_kw(args, "continuous"))?,
        whole_circles: circles >= 0.999 && (circles - circles.round()).abs() < 1e-3,
    })
}

/// What a stage looks for among its arguments: the names, and how many arguments without one.
#[derive(Default)]
struct Asked {
    names: BTreeSet<String>,
    unnamed: usize,
}

thread_local! {
    /// What the stage that runs now has looked for so far.
    static ASKED: std::cell::RefCell<Asked> = std::cell::RefCell::default();
}

/// Refuse an argument that a stage never looked at: a misspelt setting would do nothing, without a word.
#[inline(never)]
fn check_arguments(call: &CallExpr, asked: &Asked) -> Result<(), String> {
    let op = &call.name;
    let takes = || match asked.names.iter().map(String::as_str).collect::<Vec<_>>().join(", ") {
        names if names.is_empty() => "it takes none".to_string(),
        names => format!("it looked for: {names}"),
    };
    if let Some(name) = call.args.iter().filter_map(|a| a.key.as_deref()).find(|k| !asked.names.contains(*k)) {
        return Err(format!("{op}(): nothing uses the argument '{name}' here; {}", takes()));
    }
    if call.args.iter().filter(|a| a.key.is_none()).count() > asked.unnamed {
        return Err(format!("{op}(): too many arguments without a name; {}", takes()));
    }
    Ok(())
}

pub(crate) fn get_kw<'a>(args: &'a [Arg], key: &str) -> Option<&'a Value> {
    ASKED.with_borrow_mut(|a| {
        if !a.names.contains(key) {
            a.names.insert(key.to_string());
        }
    });
    args.iter()
        .find(|a| a.key.as_deref() == Some(key))
        .map(|a| &a.value)
}

pub(crate) fn get_pos_or_kw<'a>(args: &'a [Arg], pos: usize, key: &str) -> Option<&'a Value> {
    if let Some(v) = get_kw(args, key) {
        return Some(v);
    }
    ASKED.with_borrow_mut(|a| a.unnamed = a.unnamed.max(pos + 1));
    args.iter()
        .filter(|a| a.key.is_none())
        .nth(pos)
        .map(|a| &a.value)
}

fn parse_axis(v: Option<&Value>) -> Result<Axis, String> {
    match v.map(|x| x.as_str()).transpose()? {
        None | Some("z") | Some("Z") => Ok(Axis::Z),
        Some("x") | Some("X") => Ok(Axis::X),
        Some("y") | Some("Y") => Ok(Axis::Y),
        Some(other) => Err(format!("invalid axis '{other}' (expected x, y, or z)")),
    }
}

fn parse_deform_mode(v: Option<&Value>) -> Result<DeformMode, String> {
    match v.map(|x| x.as_str()).transpose()? {
        None | Some("cor") => Ok(DeformMode::Cor),
        Some("dqs") => Ok(DeformMode::Dqs),
        Some("lbs") => Ok(DeformMode::Lbs),
        Some(other) => Err(format!("invalid deform mode '{other}' (expected cor, dqs, or lbs)")),
    }
}

fn parse_vec3_list(v: Option<&Value>, scale: f64) -> Result<Vec<Vec3>, String> {
    let Some(val) = v else {
        return Ok(Vec::new());
    };
    let items = val.as_list()?;
    let mut out = Vec::with_capacity(items.len());
    for item in items {
        out.push(item.as_vec3()? * scale);
    }
    Ok(out)
}

fn slice_clip_head(clip: &Clip, duration: f64, fps: f64) -> Clip {
    let dur = duration.clamp(0.05, clip.duration.max(0.05));
    let fps = fps.max(clip.fps).max(10.0);
    let mut out = Clip::new(format!("{}_head", clip.name), dur, fps, false);
    out.blow_as(&[clip]);
    out.motors = clip.motors.clone();
    let n = out.num_frames();
    let mut tracks = Vec::with_capacity(clip.link_tracks.len());
    for tr in &clip.link_tracks {
        let mut positions = Vec::with_capacity(n);
        let mut rotations = Vec::with_capacity(n);
        let mut scales = Vec::with_capacity(n);
        for &t in &out.times {
            let tf = clip
                .sample_link_pose(tr.link_id, t.min(clip.duration))
                .unwrap_or_default();
            let q = if let Some(&prev) = rotations.last() {
                tf.rot.align_hemisphere(prev)
            } else {
                tf.rot
            };
            positions.push(tf.pos);
            rotations.push(q);
            scales.push(tf.scale);
        }
        tracks.push(LinkTrack {
            link_id: tr.link_id,
            link_name: tr.link_name.clone(),
            positions,
            rotations,
            scales,
        });
    }
    out.link_tracks = tracks;
    out
}

/// `out` with each part at rest all the time.
fn standing(rig: &RigGraph, mut out: Clip) -> Clip {
    let n = out.num_frames();
    out.link_tracks = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: vec![l.rest_world.pos; n],
            rotations: vec![l.rest_world.rot; n],
            scales: vec![l.rest_world.scale; n],
        })
        .collect();
    out
}

/// A requested path as the engine will open it: relative paths sit under `base_dir`.
pub(crate) fn join_base(p: &Path, base_dir: Option<&Path>) -> PathBuf {
    match base_dir {
        Some(bd) if p.is_relative() => bd.join(p),
        _ => p.to_path_buf(),
    }
}
