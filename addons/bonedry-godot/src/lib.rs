use bonedry_bind::{for_game_engine, humanoid_bones};
use bonedry_core::d2::angle_diff;
use bonedry_core::{
    AddonManifest, BoneDryAddon, Clip, Clip2D, DrawItem2D, ExportArtifact, ExportContext, ExportContext2D,
    ExporterAddon, LinkId, LintIssue, LintReport, LintSeverity, Quat, Rig2D, RigGraph, RigProfileAddon,
    StateMachineSpec, Vec2, Vec3,
};
use bonedry_core::sort::sort_numbers;
use bonedry_export::{export_glb_bytes_textured, tree_parents};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::fmt::Write;
use std::path::{Path, PathBuf};

/// Text between the double quotes of a Godot file.
fn quoted(text: &str) -> String {
    text.replace('\\', "\\\\").replace('"', "\\\"")
}

/// The name of a node, between quotes: Godot puts `_` for the characters it does not take, so paths must too.
fn node_name(name: &str) -> String {
    quoted(&name.replace(['.', ':', '@', '/', '"', '%'], "_"))
}

/// The name of a bone in a skeleton that Godot made of a .glb, between quotes.
fn bone_name(name: &str) -> String {
    quoted(&name.replace([':', '/'], "_"))
}

/// Map BoneDry semantic bones to Godot 4 `SkeletonProfileHumanoid` standard bone names.
pub fn build_godot_humanoid_bonemap(rig: &RigGraph) -> BTreeMap<&'static str, String> {
    // Put in one by one: a map collected from a list brings a sort of its own into the program.
    let mut map = BTreeMap::new();
    for (bone, _, link) in humanoid_bones(rig) {
        map.insert(bone, link.name.clone());
    }
    if let Some(root) = rig.link_by_name("root") {
        map.insert("Root", root.name.clone());
    }
    map
}

/// Emit a native Godot 4 `.bonemap.tres` text resource targeting `SkeletonProfileHumanoid`.
pub fn emit_godot_bonemap_tres(rig: &RigGraph) -> String {
    let map = build_godot_humanoid_bonemap(rig);
    let mut out = String::with_capacity(1024);
    let _ = writeln!(out, "[gd_resource type=\"BoneMap\" load_steps=2 format=3]\n");
    let _ = writeln!(out, "[sub_resource type=\"SkeletonProfileHumanoid\" id=\"SkeletonProfileHumanoid_1\"]\n");
    let _ = writeln!(out, "[resource]");
    let _ = writeln!(out, "profile = SubResource(\"SkeletonProfileHumanoid_1\")");
    for (profile_bone, src_bone) in &map {
        let _ = writeln!(out, "bone_map/{profile_bone} = &\"{}\"", bone_name(src_bone));
    }
    out
}

fn companion_bonemap_path(base: &Path) -> PathBuf {
    let mut p = base.to_path_buf();
    let fname = base.file_name().and_then(|s| s.to_str()).unwrap_or("rig");
    let stem = fname.strip_suffix(".godot.glb").unwrap_or(fname);
    p.set_file_name(format!("{stem}.bonemap.tres"));
    p
}

pub struct GodotRigProfile;

impl RigProfileAddon for GodotRigProfile {
    fn id(&self) -> &str {
        "godot4.humanoid"
    }

    fn description(&self) -> &str {
        "Godot 4 SkeletonProfileHumanoid rig profile (RH Y-up meters, <=4 skin influences, .bonemap.tres)"
    }

    fn validate(&self, rig: &RigGraph) -> LintReport {
        let mut rep = LintReport::default();
        if !rig.skinned_meshes.is_empty() {
            let map = build_godot_humanoid_bonemap(rig);
            // A tree or a crate has no human bones, and no hips to miss.
            if map.keys().any(|&bone| bone != "Root") && !map.contains_key("Hips") {
                rep.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "GODOT_MISSING_HIPS".into(),
                    message: "SkeletonProfileHumanoid expects a 'pelvis'/'hips' bone for retargeting".into(),
                    time_range: None,
                    links: Vec::new(),
                    contact_point: None,
                });
            }
        }
        rep
    }
}

pub struct GodotGlbExporter;

impl ExporterAddon for GodotGlbExporter {
    fn id(&self) -> &str {
        "godot.glb"
    }

    fn extensions(&self) -> &[&str] {
        &[".godot.glb"]
    }

    fn profile(&self) -> Option<&dyn RigProfileAddon> {
        Some(&GodotRigProfile)
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let (g_rig, mut g_clip, _) = for_game_engine(ctx.rig, ctx.clip)?;

        // Godot's importer loops a clip whose name ends so, and takes the ending off.
        if let Some(c) = &mut g_clip {
            for c in std::iter::once(&mut c.name).zip([c.looped]).chain(c.packed_clips.iter_mut().map(|p| (&mut p.name, p.looped))) {
                if c.1 {
                    c.0.push_str("-loop");
                }
            }
        }
        let glb_bytes = export_glb_bytes_textured(&g_rig, g_clip.as_ref())?;
        let mut artifacts = vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes: glb_bytes,
            mime: "model/gltf-binary".into(),
        }];

        // Emit SkeletonProfileHumanoid .bonemap.tres whenever humanoid bones are present
        let bmap = build_godot_humanoid_bonemap(&g_rig);
        if !bmap.is_empty() {
            let tres = emit_godot_bonemap_tres(&g_rig);
            artifacts.push(ExportArtifact {
                path: companion_bonemap_path(&ctx.requested_path),
                bytes: tres.into_bytes(),
                mime: "text/plain".into(),
            });
        }
        Ok(artifacts)
    }
}

/// The animations call this for each event of a clip; connect to the signal, or put a script of your own here.
const EVENTS_GD: &str = "extends Node2D

signal bonedry_event(event)

func on_bonedry_event(event):
	bonedry_event.emit(event)
";

/// Emit a native Godot 4 `.godot2d.tscn` scene with `Skeleton2D`, nested `Bone2D` hierarchy
/// (converted to Godot Y-down pixels via `rig.ppu`), `Polygon2D` meshes, and `AnimationPlayer`.
pub fn emit_godot2d_tscn(rig: &Rig2D, clip: Option<&Clip2D>) -> String {
    let ppu = rig.ppu.max(1.0);
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_of: HashMap<LinkId, LinkId> = HashMap::new();
    let mut children_of: HashMap<LinkId, Vec<LinkId>> = HashMap::new();
    for jid in &tree_joints {
        let j = &rig.joints[jid.0];
        parent_of.insert(j.child, j.parent);
        children_of.entry(j.parent).or_default().push(j.child);
    }

    // BFS order so parent nodes are declared before children in .tscn
    let mut order = Vec::with_capacity(rig.links.len());
    let mut visited = vec![false; rig.links.len()];
    if !rig.links.is_empty() {
        // The root, and the root of any further figure.
        let mut q: VecDeque<LinkId> = rig.links.iter().map(|l| l.id).filter(|l| !parent_of.contains_key(l)).collect();
        q.iter().for_each(|l| visited[l.0] = true);
        while let Some(u) = q.pop_front() {
            order.push(u);
            if let Some(ch) = children_of.get(&u) {
                for &v in ch {
                    if !visited[v.0] {
                        visited[v.0] = true;
                        q.push_back(v);
                    }
                }
            }
        }
    }

    // Build Godot node paths under Skeleton2D
    let mut node_path: HashMap<LinkId, String> = HashMap::new();
    for &lid in &order {
        let name = node_name(&rig.links[lid.0].name);
        let path = if let Some(&pid) = parent_of.get(&lid) {
            format!("{}/{name}", node_path.get(&pid).map(String::as_str).unwrap_or("Skeleton2D"))
        } else {
            format!("Skeleton2D/{name}")
        };
        node_path.insert(lid, path);
    }

    let mut out = String::with_capacity(6144);
    let has_ik = !rig.ik_constraints.is_empty();
    let all_clips_vec: Vec<&bonedry_core::Clip2D> = clip.map(|c| c.all_clips()).unwrap_or_default();
    let all_hitboxes: Vec<(String, LinkId, bonedry_core::Vec2, f64)> = {
        let mut seen = std::collections::HashSet::new();
        let mut list = Vec::new();
        for c in &all_clips_vec {
            for hb in &c.hitboxes {
                if seen.insert(node_name(&hb.name)) {
                    list.push((node_name(&hb.name), hb.bone, hb.local_offset, hb.radius));
                }
            }
        }
        list
    };
    // A clip may change what is drawn in front. Then each thing's z_index is its place from back to front, so that two
    // things of one `z_order` can change places too.
    let reordered = all_clips_vec.iter().any(|c| !c.draw_order_events.is_empty());
    let place = |links: &[LinkId], item: DrawItem2D| rig.draw_items(links).iter().position(|&i| i == item).unwrap_or(0);
    let at_rest = rig.draw_order_links();
    let z_index = |item: DrawItem2D, z_order: i32| if reordered { place(&at_rest, item) as i32 } else { z_order };
    let restacked: Vec<LinkId> = order
        .iter()
        .copied()
        .filter(|&l| {
            let rest = at_rest.iter().position(|&o| o == l);
            all_clips_vec.iter().any(|c| c.draw_order_events.iter().any(|ev| c.draw_order_at(rig, ev.time).iter().position(|&o| o == l) != rest))
        })
        .collect();
    let load_steps = 1
        + if !all_clips_vec.is_empty() { 1 + all_clips_vec.len() } else { 0 }
        + all_hitboxes.len()
        + if has_ik { 1 + rig.ik_constraints.len() } else { 0 };
    let _ = writeln!(out, "[gd_scene load_steps={load_steps} format=3]\n");

    for (hbi, (_, _, _, rad)) in all_hitboxes.iter().enumerate() {
        let _ = writeln!(out, "[sub_resource type=\"CircleShape2D\" id=\"HitboxShape_{hbi}\"]");
        let _ = writeln!(out, "radius = {:.2}\n", rad * ppu);
    }

    // Precompute Godot-space IK rest targets
    let mut ik_targets: Vec<(String, LinkId, bonedry_core::Vec2, bonedry_core::Vec2)> =
        Vec::with_capacity(rig.ik_constraints.len());
    for ik in &rig.ik_constraints {
        let tip_lid = ik.bones.last().copied().unwrap_or(rig.root);
        let tip_local = bonedry_core::Vec2::new(
            rig.links[tip_lid.0].bone_length.unwrap_or(0.0),
            0.0,
        );
        let rest_tip = rig.links[tip_lid.0].rest_world.transform_point(tip_local);
        ik_targets.push((format!("ik_target_{}", node_name(&ik.name)), tip_lid, tip_local, rest_tip));
    }

    // SkeletonModificationStack2D + per-IK sub-resources (TwoBoneIK or FABRIK)
    if has_ik {
        for (idx, ik) in rig.ik_constraints.iter().enumerate() {
            let target_node = &ik_targets[idx].0;
            if ik.bones.len() == 2 {
                let b0 = node_path.get(&ik.bones[0]).map(String::as_str).unwrap_or("Skeleton2D");
                let b1 = node_path.get(&ik.bones[1]).map(String::as_str).unwrap_or("Skeleton2D");
                let _ = writeln!(
                    out,
                    "[sub_resource type=\"SkeletonModification2DTwoBoneIK\" id=\"ModIK_{idx}\"]"
                );
                let _ = writeln!(out, "target_nodepath = NodePath(\"../{target_node}\")");
                let _ = writeln!(out, "flip_bend_direction = {}", ik.bend_dir > 0);
                let _ = writeln!(
                    out,
                    "joint_one_bone2d_node = NodePath(\"{}\")",
                    b0.strip_prefix("Skeleton2D/").unwrap_or(b0)
                );
                let _ = writeln!(
                    out,
                    "joint_two_bone2d_node = NodePath(\"{}\")\n",
                    b1.strip_prefix("Skeleton2D/").unwrap_or(b1)
                );
            } else {
                let _ = writeln!(
                    out,
                    "[sub_resource type=\"SkeletonModification2DFABRIK\" id=\"ModIK_{idx}\"]"
                );
                let _ = writeln!(out, "target_nodepath = NodePath(\"../{target_node}\")");
                let _ = writeln!(out, "fabrik_data_chain_length = {}", ik.bones.len());
                for (bi, &blid) in ik.bones.iter().enumerate() {
                    let bp = node_path.get(&blid).map(String::as_str).unwrap_or("Skeleton2D");
                    let _ = writeln!(
                        out,
                        "joint_data/{bi}/bone2d_node = NodePath(\"{}\")",
                        bp.strip_prefix("Skeleton2D/").unwrap_or(bp)
                    );
                }
                let _ = writeln!(out);
            }
        }
        let _ = writeln!(
            out,
            "[sub_resource type=\"SkeletonModificationStack2D\" id=\"ModStack_1\"]"
        );
        let _ = writeln!(out, "enabled = true");
        let _ = writeln!(out, "modification_count = {}", rig.ik_constraints.len());
        for idx in 0..rig.ik_constraints.len() {
            let _ = writeln!(out, "modifications/{idx} = SubResource(\"ModIK_{idx}\")");
        }
        let _ = writeln!(out);
    }

    if !all_clips_vec.is_empty() {
        let mut lib_entries = Vec::with_capacity(all_clips_vec.len());
        // One clip that squashes or mirrors the bones means every clip sets their size, or the last size would stay.
        let resized = all_clips_vec.iter().flat_map(|c| &c.link_tracks).flat_map(|t| &t.scales).any(|&s| (s - Vec2::ONE).length() > 1e-3);
        for (ci, c) in all_clips_vec.iter().enumerate() {
            let anim_id = format!("Animation_{}", ci + 1);
            lib_entries.push(format!("\"{}\": SubResource(\"{anim_id}\")", quoted(&c.name)));
            let _ = writeln!(out, "[sub_resource type=\"Animation\" id=\"{anim_id}\"]");
            let _ = writeln!(out, "resource_name = \"{}\"", quoted(&c.name));
            let _ = writeln!(out, "length = {:.4}", c.duration);
            let _ = writeln!(out, "loop_mode = {}", if c.looped { 1 } else { 0 });
            let mut track_idx = 0usize;
            let times_s: String = c
                .times
                .iter()
                .map(|t| format!("{t:.4}"))
                .collect::<Vec<_>>()
                .join(", ");
            for &lid in &order {
                let Some(npath) = node_path.get(&lid) else { continue };
                let n = c.num_frames();
                let mut pos_vals = Vec::with_capacity(n);
                let mut rot_vals = Vec::with_capacity(n);
                let mut turn = 0.0;
                let mut scales = Vec::with_capacity(n);
                for fi in 0..n {
                    let t = c.times[fi];
                    let w_tf = c.sample_link_pose(lid, t).unwrap_or(rig.links[lid.0].rest_world);
                    let local_tf = if let Some(&pid) = parent_of.get(&lid) {
                        let p_tf = c.sample_link_pose(pid, t).unwrap_or(rig.links[pid.0].rest_world);
                        p_tf.local_of(&w_tf)
                    } else {
                        w_tf
                    };
                    pos_vals.push(format!("Vector2({:.2}, {:.2})", local_tf.pos.x * ppu, -local_tf.pos.y * ppu));
                    // Godot turns by the difference of two keys, so the turns are counted.
                    turn += angle_diff(turn, local_tf.rot.angle());
                    rot_vals.push(format!("{:.5}", -turn));
                    scales.push(local_tf.scale);
                }
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\"{npath}:position\")");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({times_s}), \"values\": [{}] }}",
                    pos_vals.join(", ")
                );
                track_idx += 1;
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\"{npath}:rotation\")");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({times_s}), \"values\": [{}] }}",
                    rot_vals.join(", ")
                );
                track_idx += 1;
                if resized {
                    let scale_vals: Vec<String> = scales.iter().map(|s| format!("Vector2({:.4}, {:.4})", s.x, s.y)).collect();
                    let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                    let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\"{npath}:scale\")");
                    let _ = writeln!(
                        out,
                        "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({times_s}), \"values\": [{}] }}",
                        scale_vals.join(", ")
                    );
                    track_idx += 1;
                }
            }
            for (target_node, tip_lid, tip_local, _) in &ik_targets {
                let mut pos_vals = Vec::with_capacity(c.num_frames());
                for &t in &c.times {
                    let tip_tf = c
                        .sample_link_pose(*tip_lid, t)
                        .unwrap_or(rig.links[tip_lid.0].rest_world);
                    let w = tip_tf.transform_point(*tip_local);
                    pos_vals.push(format!("Vector2({:.2}, {:.2})", w.x * ppu, -w.y * ppu));
                }
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\"{target_node}:position\")");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({times_s}), \"values\": [{}] }}",
                    pos_vals.join(", ")
                );
                track_idx += 1;
            }
            for cloth in &rig.cloths {
                let Some(ct) = c.cloth_tracks.iter().find(|t| t.garment_name == cloth.name) else {
                    continue;
                };
                let mut poly_vals = Vec::with_capacity(c.num_frames());
                for fi in 0..c.num_frames().min(ct.frames.len()) {
                    let pts: String = ct.frames[fi]
                        .iter()
                        .map(|p| format!("{:.2}, {:.2}", p.x * ppu, -p.y * ppu))
                        .collect::<Vec<_>>()
                        .join(", ");
                    poly_vals.push(format!("PackedVector2Array({pts})"));
                }
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/path = NodePath(\"cloth_{}:polygon\")",
                    node_name(&cloth.name)
                );
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({times_s}), \"values\": [{}] }}",
                    poly_vals.join(", ")
                );
                track_idx += 1;
            }
            // Every clip says where each bone that ever changes places stands, so the last clip's order does not stay.
            for &lid in &restacked {
                let mut changes: Vec<f64> = c.draw_order_events.iter().map(|ev| (ev.time.max(0.0) * 1e4).round()).chain([0.0]).collect();
                sort_numbers(&mut changes);
                changes.dedup();
                let times: Vec<String> = changes.iter().map(|&t| format!("{:.4}", t / 1e4)).collect();
                let places: Vec<String> = changes
                    .iter()
                    .map(|&t| place(&c.draw_order_at(rig, t / 1e4 + 5e-5), DrawItem2D::Link(lid)).to_string())
                    .collect();
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\"{}:z_index\")", node_path[&lid]);
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({}), \"update\": 1, \"values\": [{}] }}",
                    times.join(", "),
                    places.join(", ")
                );
                track_idx += 1;
            }
            // Every clip says when each hit area is on, so none stays on after its own clip is cut short.
            for (hb_name, bone, _, _) in &all_hitboxes {
                let bpath = node_path.get(bone).map(String::as_str).unwrap_or("Skeleton2D");
                let windows: Vec<_> = c.hitboxes.iter().filter(|hb| node_name(&hb.name) == *hb_name).map(|hb| (hb.start_time, hb.end_time)).collect();
                let keys = hit_keys(&windows);
                let times: Vec<String> = keys.keys().map(|&t| format!("{:.4}", t as f64 / 1e4)).collect();
                let on: Vec<String> = keys.values().map(bool::to_string).collect();
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\"{bpath}/hitbox_{hb_name}:monitoring\")");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({}), \"update\": 1, \"values\": [{}] }}",
                    times.join(", "),
                    on.join(", ")
                );
                track_idx += 1;
            }
            // Method call track for gameplay AnimEvents
            if !c.events.is_empty() {
                let ev_times: String = c.events.iter().map(|e| format!("{:.4}", e.time)).collect::<Vec<_>>().join(", ");
                let ev_vals: String = c
                    .events
                    .iter()
                    .map(|e| format!("{{ \"args\": [\"{}\"], \"method\": &\"on_bonedry_event\" }}", quoted(&e.name)))
                    .collect::<Vec<_>>()
                    .join(", ");
                let _ = writeln!(out, "tracks/{track_idx}/type = \"method\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\".\")");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({ev_times}), \"values\": [{ev_vals}] }}"
                );
            }
            let _ = writeln!(out);
        }
        let _ = writeln!(out, "[sub_resource type=\"AnimationLibrary\" id=\"AnimationLibrary_1\"]");
        let _ = writeln!(out, "_data = {{ {} }}\n", lib_entries.join(", "));
    }

    // Godot reads a scene in order: every sub-resource stands before the first node.
    if let Some(sm) = clip.and_then(|c| c.state_machine.as_ref()) {
        emit_godot_state_machine_resources(&mut out, sm);
    }
    let has_events = all_clips_vec.iter().any(|c| !c.events.is_empty());
    if has_events {
        let _ = writeln!(out, "[sub_resource type=\"GDScript\" id=\"Events\"]\nscript/source = {EVENTS_GD:?}\n");
    }
    let _ = writeln!(out, "[node name=\"{}\" type=\"Node2D\"]{}\n", node_name(&rig.name), if has_events { "\nscript = SubResource(\"Events\")" } else { "" });
    let _ = writeln!(out, "[node name=\"Skeleton2D\" type=\"Skeleton2D\" parent=\".\"]");
    if has_ik {
        let _ = writeln!(out, "modification_stack = SubResource(\"ModStack_1\")");
    }
    let _ = writeln!(out);

    for &lid in &order {
        let link = &rig.links[lid.0];
        let parent_attr = if let Some(&pid) = parent_of.get(&lid) {
            node_path.get(&pid).cloned().unwrap_or_else(|| "Skeleton2D".into())
        } else {
            "Skeleton2D".into()
        };
        let local_tf = if let Some(&pid) = parent_of.get(&lid) {
            rig.links[pid.0].rest_world.local_of(&link.rest_world)
        } else {
            link.rest_world
        };
        let gx = local_tf.pos.x * ppu;
        let gy = -local_tf.pos.y * ppu;
        let grot = -local_tf.rot.angle();
        let len_px = link.bone_length.unwrap_or(0.1) * ppu;
        let _ = writeln!(out, "[node name=\"{}\" type=\"Bone2D\" parent=\"{parent_attr}\"]", node_name(&link.name));
        let _ = writeln!(out, "position = Vector2({gx:.2}, {gy:.2})");
        let _ = writeln!(out, "rotation = {grot:.5}");
        let _ = writeln!(out, "z_index = {}", z_index(DrawItem2D::Link(lid), link.z_order));
        let _ = writeln!(out, "z_as_relative = false");
        let _ = writeln!(out, "rest = Transform2D({:.5}, {:.5}, {:.5}, {:.5}, {gx:.2}, {gy:.2})",
            grot.cos(), grot.sin(), -grot.sin(), grot.cos());
        let _ = writeln!(out, "auto_calculate_length_and_angle = false");
        let _ = writeln!(out, "length = {len_px:.2}");
        let _ = writeln!(out, "bone_angle = 0.0");
        let _ = writeln!(out, "editor_settings/show_bone_gizmo = true");
        let _ = writeln!(out, "metadata/bone_length_px = {len_px:.2}\n");

        if let Some(ref mesh) = link.mesh {
            let poly_str: String = mesh
                .outline
                .iter()
                .map(|p| format!("{:.2}, {:.2}", p.x * ppu, -p.y * ppu))
                .collect::<Vec<_>>()
                .join(", ");
            let c = mesh.style.fill;
            let bpath = node_path.get(&lid).map(String::as_str).unwrap_or("Skeleton2D");
            let _ = writeln!(out, "[node name=\"{}_poly\" type=\"Polygon2D\" parent=\"{bpath}\"]", node_name(&link.name));
            let _ = writeln!(out, "color = Color({:.3}, {:.3}, {:.3}, {:.3})", c[0], c[1], c[2], c[3]);
            let _ = writeln!(out, "polygon = PackedVector2Array({poly_str})\n");
        }
    }

    // Emit IK target Node2D handles
    for (target_node, _, _, rest_tip) in &ik_targets {
        let _ = writeln!(out, "[node name=\"{target_node}\" type=\"Node2D\" parent=\".\"]");
        let _ = writeln!(
            out,
            "position = Vector2({:.2}, {:.2})\n",
            rest_tip.x * ppu,
            -rest_tip.y * ppu
        );
    }

    // Emit Godot 4 weighted Polygon2D nodes bound to Skeleton2D for SkinnedMesh2D
    for (k, sm) in rig.skinned_meshes.iter().enumerate() {
        let poly_str: String = sm
            .mesh
            .positions
            .iter()
            .map(|&p| {
                let w = sm.rest_world.transform_point(p);
                format!("{:.2}, {:.2}", w.x * ppu, -w.y * ppu)
            })
            .collect::<Vec<_>>()
            .join(", ");
        let tris_str: String = sm
            .mesh
            .indices
            .iter()
            .map(|t| format!("PackedInt32Array({}, {}, {})", t[0], t[1], t[2]))
            .collect::<Vec<_>>()
            .join(", ");
        let mut bone_entries: Vec<String> = Vec::with_capacity(sm.joint_links.len() * 2);
        let n_verts = sm.mesh.positions.len();
        for (local_bi, &lid) in sm.joint_links.iter().enumerate() {
            let full_path = node_path.get(&lid).map(String::as_str).unwrap_or("Skeleton2D");
            let rel_path = full_path.strip_prefix("Skeleton2D/").unwrap_or(full_path);
            let mut weights_for_bone = vec![0.0f32; n_verts];
            for vi in 0..n_verts {
                for slot in 0..4 {
                    if sm.joints[vi][slot] as usize == local_bi && sm.weights[vi][slot] > 0.0 {
                        weights_for_bone[vi] += sm.weights[vi][slot];
                    }
                }
            }
            let w_str = weights_for_bone
                .iter()
                .map(|w| format!("{w:.4}"))
                .collect::<Vec<_>>()
                .join(", ");
            bone_entries.push(format!("\"{rel_path}\""));
            bone_entries.push(format!("PackedFloat32Array({w_str})"));
        }
        let c = sm.mesh.style.fill;
        let _ = writeln!(out, "[node name=\"{}\" type=\"Polygon2D\" parent=\".\"]", node_name(&sm.name));
        let _ = writeln!(out, "color = Color({:.3}, {:.3}, {:.3}, {:.3})", c[0], c[1], c[2], c[3]);
        let _ = writeln!(out, "z_index = {}", z_index(DrawItem2D::Skinned(k), sm.z_order));
        let _ = writeln!(out, "skeleton = NodePath(\"../Skeleton2D\")");
        let _ = writeln!(out, "polygon = PackedVector2Array({poly_str})");
        let _ = writeln!(out, "polygons = [{tris_str}]");
        let _ = writeln!(out, "bones = [{}]\n", bone_entries.join(", "));
    }

    // Emit Godot 4 Polygon2D nodes for 2D XPBD cloth garments
    for (k, cloth) in rig.cloths.iter().enumerate() {
        let poly_str: String = cloth
            .rest_positions
            .iter()
            .map(|p| format!("{:.2}, {:.2}", p.x * ppu, -p.y * ppu))
            .collect::<Vec<_>>()
            .join(", ");
        let tris_str: String = cloth
            .triangles
            .iter()
            .map(|t| format!("PackedInt32Array({}, {}, {})", t[0], t[1], t[2]))
            .collect::<Vec<_>>()
            .join(", ");
        let c = cloth.color;
        let _ = writeln!(out, "[node name=\"cloth_{}\" type=\"Polygon2D\" parent=\".\"]", node_name(&cloth.name));
        let _ = writeln!(out, "z_index = {}", z_index(DrawItem2D::Cloth(k), cloth.z_order));
        let _ = writeln!(out, "color = Color({:.3}, {:.3}, {:.3}, {:.3})", c[0], c[1], c[2], c[3]);
        let _ = writeln!(out, "polygon = PackedVector2Array({poly_str})");
        let _ = writeln!(out, "polygons = [{tris_str}]\n");
    }

    // Emit Marker2D socket handles on parent Bone2D nodes
    for sock in &rig.sockets {
        let bpath = node_path.get(&sock.parent).map(String::as_str).unwrap_or("Skeleton2D");
        let _ = writeln!(out, "[node name=\"socket_{}\" type=\"Marker2D\" parent=\"{bpath}\"]", node_name(&sock.name));
        let _ = writeln!(
            out,
            "position = Vector2({:.2}, {:.2})",
            sock.local_offset.x * ppu,
            -sock.local_offset.y * ppu
        );
        let _ = writeln!(out, "rotation = {:.5}\n", -sock.local_angle);
    }

    // What the figure holds, on the bone that holds it
    for (k, prop) in rig.equipped_props.iter().enumerate() {
        let bpath = node_path.get(&prop.parent).map(String::as_str).unwrap_or("Skeleton2D");
        let outline: Vec<String> = prop.mesh.outline.iter().map(|p| format!("{:.2}, {:.2}", p.x * ppu, -p.y * ppu)).collect();
        let c = prop.mesh.style.fill;
        let _ = writeln!(out, "[node name=\"prop_{}\" type=\"Polygon2D\" parent=\"{bpath}\"]", node_name(&prop.name));
        let _ = writeln!(out, "position = Vector2({:.2}, {:.2})", prop.local_offset.x * ppu, -prop.local_offset.y * ppu);
        let _ = writeln!(out, "rotation = {:.5}", -prop.local_angle);
        let _ = writeln!(out, "z_index = {}", z_index(DrawItem2D::Prop(k), prop.z_order));
        let _ = writeln!(out, "z_as_relative = false");
        let _ = writeln!(out, "color = Color({:.3}, {:.3}, {:.3}, {:.3})", c[0], c[1], c[2], c[3]);
        let _ = writeln!(out, "polygon = PackedVector2Array({})\n", outline.join(", "));
    }

    // Emit Area2D + CollisionShape2D hitbox nodes on owning Bone2D nodes
    for (hbi, (hb_name, bone, local_off, _)) in all_hitboxes.iter().enumerate() {
        let bpath = node_path.get(bone).map(String::as_str).unwrap_or("Skeleton2D");
        let _ = writeln!(out, "[node name=\"hitbox_{hb_name}\" type=\"Area2D\" parent=\"{bpath}\"]");
        let _ = writeln!(
            out,
            "position = Vector2({:.2}, {:.2})",
            local_off.x * ppu,
            -local_off.y * ppu
        );
        let _ = writeln!(out, "monitoring = false\n");
        let _ = writeln!(
            out,
            "[node name=\"shape\" type=\"CollisionShape2D\" parent=\"{bpath}/hitbox_{hb_name}\"]"
        );
        let _ = writeln!(out, "shape = SubResource(\"HitboxShape_{hbi}\")\n");
    }

    if !all_clips_vec.is_empty() {
        let _ = writeln!(out, "[node name=\"AnimationPlayer\" type=\"AnimationPlayer\" parent=\".\"]");
        let _ = writeln!(out, "libraries = {{ \"\": SubResource(\"AnimationLibrary_1\") }}\n");
    }
    if clip.is_some_and(|c| c.state_machine.is_some()) {
        let _ = writeln!(out, "[node name=\"AnimationTree\" type=\"AnimationTree\" parent=\".\"]");
        let _ = writeln!(out, "tree_root = SubResource(\"StateMachine_1\")");
        let _ = writeln!(out, "anim_player = NodePath(\"../AnimationPlayer\")");
        let _ = writeln!(out, "advance_expression_base_node = NodePath(\"..\")");
        let _ = writeln!(out, "active = true\n");
    }

    out
}

fn emit_godot_state_machine_resources(out: &mut String, sm: &StateMachineSpec) {
    let state = |name: &str| quoted(&name.replace('/', "_"));
    // advance_mode 2 lets the tree take a transition by itself; 1 waits for travel().
    let _ = writeln!(out, "[sub_resource type=\"AnimationNodeStateMachineTransition\" id=\"SMTrans_Start\"]\nadvance_mode = 2\n");
    for (si, st) in sm.states.iter().enumerate() {
        let _ = writeln!(
            out,
            "[sub_resource type=\"AnimationNodeAnimation\" id=\"SMState_{si}\"]"
        );
        let _ = writeln!(out, "animation = &\"{}\"\n", quoted(&st.clip_name));
    }
    for (ti, tr) in sm.transitions.iter().enumerate() {
        let _ = writeln!(
            out,
            "[sub_resource type=\"AnimationNodeStateMachineTransition\" id=\"SMTrans_{ti}\"]"
        );
        let _ = writeln!(out, "xfade_time = {:.3}", tr.blend_s);
        let auto = !tr.condition.is_empty() || tr.exit_time.is_some();
        let _ = writeln!(out, "advance_mode = {}", if auto { 2 } else { 1 });
        if tr.condition.chars().all(|c| c.is_alphanumeric() || c == '_') && !tr.condition.is_empty() {
            // Set on the tree as parameters/conditions/<name>.
            let _ = writeln!(out, "advance_condition = &\"{}\"", tr.condition);
        } else if !tr.condition.is_empty() {
            // Read against the scene's root node, so its script holds the names used here.
            let _ = writeln!(out, "advance_expression = {:?}", tr.condition);
        }
        if tr.exit_time.is_some() {
            let _ = writeln!(out, "switch_mode = 2");
        }
        let _ = writeln!(out);
    }
    let _ = writeln!(
        out,
        "[sub_resource type=\"AnimationNodeStateMachine\" id=\"StateMachine_1\"]"
    );
    for (si, st) in sm.states.iter().enumerate() {
        let name = state(&st.name);
        let _ = writeln!(out, "\"states/{name}/node\" = SubResource(\"SMState_{si}\")");
        let _ = writeln!(out, "\"states/{name}/position\" = Vector2({:.1}, {:.1})", st.position[0], st.position[1]);
    }
    let mut trans_entries: Vec<String> = Vec::with_capacity(sm.transitions.len() + 1);
    if !sm.entry_state.is_empty() {
        trans_entries.push(format!("\"Start\", \"{}\", SubResource(\"SMTrans_Start\")", state(&sm.entry_state)));
    }
    for (ti, tr) in sm.transitions.iter().enumerate() {
        trans_entries.push(format!(
            "\"{}\", \"{}\", SubResource(\"SMTrans_{ti}\")",
            state(&tr.from), state(&tr.to)
        ));
    }
    let _ = writeln!(out, "transitions = [{}]\n", trans_entries.join(", "));
}

/// When a hit area is switched on and off, in tenths of a millisecond, starting off. It is on in any of its windows,
/// whether they meet, overlap or stand out of order.
fn hit_keys(windows: &[(f64, f64)]) -> BTreeMap<u64, bool> {
    let tick = |t: f64| (t.max(0.0) * 1e4).round() as u64;
    let mut keys = BTreeMap::from([(0, false)]);
    for t in windows.iter().flat_map(|w| [tick(w.0), tick(w.1)]) {
        keys.insert(t, windows.iter().any(|w| tick(w.0) <= t && t < tick(w.1)));
    }
    keys
}

/// Puts each hit area's on and off times in the model's own animations, so they hold in the player and in the tree.
/// The names come from metadata, never from the source, so a name cannot become code.
const HIT_TIMING_GD: &str = "extends Node3D

func _ready():
	var player := get_node_or_null(\"Model/AnimationPlayer\") as AnimationPlayer
	if player == null:
		return
	for w in get_meta(\"hit_windows\", []):
		if not player.has_animation(w[0]):
			continue
		var anim := player.get_animation(w[0])
		var from := player.get_node(player.root_node)
		var path := NodePath(str(from.get_path_to(get_node(w[1]))) + \":monitoring\")
		var t := anim.find_track(path, Animation.TYPE_VALUE)
		if t < 0:
			t = anim.add_track(Animation.TYPE_VALUE)
			anim.track_set_path(t, path)
			anim.value_track_set_update_mode(t, Animation.UPDATE_DISCRETE)
		anim.track_insert_key(t, 0.0, false)
		for i in range(2, w.size(), 2):
			anim.track_insert_key(t, w[i], w[i + 1])
";

/// Where a node that follows `link` goes, and the node to write for it first, if any.
/// A skinned rig is imported as one skeleton; a machine is imported as a node per part.
fn godot_mount(rig: &RigGraph, parents: &[Option<usize>], prefix: &str, name: &str, link: LinkId) -> (String, String) {
    let model = format!("Model/{}", node_name(&rig.name));
    if rig.skinned_meshes.is_empty() {
        let mut path = Vec::new();
        let mut at = Some(link.0);
        while let Some(l) = at {
            path.insert(0, node_name(&rig.links[l].name));
            at = parents[l];
        }
        return (format!("{model}/{}", path.join("/")), String::new());
    }
    let node = format!(
        "[node name=\"{prefix}_{name}\" type=\"BoneAttachment3D\" parent=\".\"]\nbone_name = \"{}\"\nuse_external_skeleton = true\nexternal_skeleton = NodePath(\"../{model}/Skeleton3D\")\n\n",
        bone_name(&rig.links[link.0].name)
    );
    (format!("{prefix}_{name}"), node)
}

/// A place on a bone, moved from Z-up to Godot's Y-up; `turn` is already Y-up.
fn godot_transform(turn: Quat, offset: Vec3) -> String {
    let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| turn.rotate_vec3(v));
    let rows = [x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z, offset.x, offset.z, -offset.y];
    // Adding zero turns -0 into 0.
    let cells = rows.map(|v| format!("{:.4}", (v * 1e4).round() / 1e4 + 0.0));
    format!("Transform3D({})", cells.join(", "))
}

/// Emit a drop-in Godot 4 3D `.godot.tscn` scene with companion `.glb` reference, `BoneAttachment3D` +
/// `Marker3D` sockets, `Area3D` + `CollisionShape3D` hitboxes, and `AnimationTree` (`AnimationNodeStateMachine`).
#[must_use]
pub fn emit_godot3d_tscn(rig: &RigGraph, clip: Option<&Clip>, glb_filename: &str) -> String {
    let mut out = String::with_capacity(4096);
    let _ = writeln!(out, "[gd_scene format=3]\n");
    let _ = writeln!(
        out,
        "[ext_resource type=\"PackedScene\" path=\"res://{glb_filename}\" id=\"Model_1\"]\n"
    );

    let all_clips_vec: Vec<&Clip> = clip.map(|c| c.all_clips()).unwrap_or_default();
    let mut all_hitboxes: Vec<(String, LinkId, bonedry_core::Vec3, f64)> = Vec::new();
    for c in &all_clips_vec {
        for hb in &c.hitboxes {
            if !all_hitboxes.iter().any(|(n, _, _, _)| *n == node_name(&hb.name)) {
                all_hitboxes.push((node_name(&hb.name), hb.bone, hb.local_offset, hb.radius));
            }
        }
    }
    for (hbi, (_, _, _, rad)) in all_hitboxes.iter().enumerate() {
        let _ = writeln!(
            out,
            "[sub_resource type=\"SphereShape3D\" id=\"HitboxShape3D_{hbi}\"]"
        );
        let _ = writeln!(out, "radius = {:.4}\n", rad.max(0.05));
    }
    if let Some(sm) = clip.and_then(|c| c.state_machine.as_ref()) {
        emit_godot_state_machine_resources(&mut out, sm);
    }

    if !all_hitboxes.is_empty() {
        let _ = writeln!(out, "[sub_resource type=\"GDScript\" id=\"HitTiming\"]\nscript/source = {HIT_TIMING_GD:?}\n");
    }

    let _ = writeln!(out, "[node name=\"{}\" type=\"Node3D\"]", node_name(&rig.name));
    if !all_hitboxes.is_empty() {
        let parents = tree_parents(rig);
        let windows: Vec<String> = all_clips_vec
            .iter()
            .flat_map(|c| all_hitboxes.iter().map(move |h| (c, h)))
            .map(|(c, (name, bone, _, _))| {
                let windows: Vec<_> = c.hitboxes.iter().filter(|hb| node_name(&hb.name) == *name).map(|hb| (hb.start_time, hb.end_time)).collect();
                let keys = hit_keys(&windows);
                // The script itself starts every area off.
                let on = keys.iter().filter(|k| k != &(&0, &false)).map(|(&t, on)| format!(", {:.4}, {on}", t as f64 / 1e4));
                let mount = godot_mount(rig, &parents, "HitboxAttach", name, *bone).0;
                format!("[\"{}\", \"{mount}/hitbox_{name}\"{}]", quoted(&c.name), on.collect::<String>())
            })
            .collect();
        let _ = writeln!(out, "script = SubResource(\"HitTiming\")\nmetadata/hit_windows = [{}]", windows.join(", "));
    }
    let _ = writeln!(
        out,
        "\n[node name=\"Model\" parent=\".\" instance=ExtResource(\"Model_1\")]\n"
    );

    let parents = tree_parents(rig);
    // A machine's sockets are nodes of the model already; on a skeleton they follow the bone from here.
    for sock in rig.sockets.iter().filter(|_| !rig.skinned_meshes.is_empty()) {
        let (mount, node) = godot_mount(rig, &parents, "Attach", &node_name(&sock.name), sock.parent);
        out.push_str(&node);
        let _ = writeln!(out, "[node name=\"SOCKET_{}\" type=\"Marker3D\" parent=\"{mount}\"]", node_name(&sock.name));
        // Z-up -> Godot Y-up (x, z, -y)
        let q = sock.local_rot;
        let turn = Quat { x: q.x, y: q.z, z: -q.y, w: q.w };
        let _ = writeln!(out, "transform = {}\n", godot_transform(turn, sock.local_offset));
    }

    for (hbi, (hb_name, bone, off, _)) in all_hitboxes.iter().enumerate() {
        let (mount, node) = godot_mount(rig, &parents, "HitboxAttach", hb_name, *bone);
        out.push_str(&node);
        let _ = writeln!(out, "[node name=\"hitbox_{hb_name}\" type=\"Area3D\" parent=\"{mount}\"]");
        let _ = writeln!(out, "transform = {}", godot_transform(Quat::IDENTITY, *off));
        let _ = writeln!(out, "monitoring = false\n");
        let _ = writeln!(out, "[node name=\"shape\" type=\"CollisionShape3D\" parent=\"{mount}/hitbox_{hb_name}\"]");
        let _ = writeln!(out, "shape = SubResource(\"HitboxShape3D_{hbi}\")\n");
    }

    if clip.and_then(|c| c.state_machine.as_ref()).is_some() {
        let _ = writeln!(out, "[node name=\"AnimationTree\" type=\"AnimationTree\" parent=\".\"]");
        let _ = writeln!(out, "tree_root = SubResource(\"StateMachine_1\")");
        let _ = writeln!(out, "anim_player = NodePath(\"../Model/AnimationPlayer\")");
        let _ = writeln!(out, "advance_expression_base_node = NodePath(\"..\")");
        let _ = writeln!(out, "active = true\n");
    }

    out
}

pub struct Godot3DTscnExporter;

impl ExporterAddon for Godot3DTscnExporter {
    fn id(&self) -> &str { "godot.3d.tscn" }
    fn extensions(&self) -> &[&str] { &[".godot.tscn"] }
    fn profile(&self) -> Option<&dyn RigProfileAddon> { Some(&GodotRigProfile) }
    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let fname = ctx
            .requested_path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("rig.godot.tscn");
        let stem = fname.strip_suffix(".godot.tscn").unwrap_or(fname);
        let glb_name = format!("{stem}.godot.glb");
        let tscn = emit_godot3d_tscn(ctx.rig, ctx.clip, &glb_name);
        let mut made = vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes: tscn.into_bytes(),
            mime: "text/plain".into(),
        }];
        // The scene does not load without the model it names.
        let model = ExportContext { rig: ctx.rig, clip: ctx.clip, lint: ctx.lint, requested_path: ctx.requested_path.with_file_name(glb_name) };
        made.extend(GodotGlbExporter.export(&model)?);
        Ok(made)
    }
}

pub struct Godot2DTscnExporter;

impl ExporterAddon for Godot2DTscnExporter {
    fn id(&self) -> &str { "godot.2d.tscn" }
    fn extensions(&self) -> &[&str] { &[] }
    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("Godot 2D (.godot2d.tscn) targets 2D rigs".into())
    }
    fn extensions_2d(&self) -> &[&str] { &[".godot2d.tscn"] }
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let tscn = emit_godot2d_tscn(ctx.rig, ctx.clip);
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes: tscn.into_bytes(),
            mime: "text/plain".into(),
        }])
    }
}

/// First-party Forma-style Godot 4 addon: 3D `.godot.glb` + `.bonemap.tres`, and 2D `.godot2d.tscn`.
pub struct GodotAddon;

impl BoneDryAddon for GodotAddon {
    fn manifest(&self) -> AddonManifest {
        AddonManifest {
            id: "bonedry-godot".into(),
            version: env!("CARGO_PKG_VERSION").into(),
            description: "Godot 4 3D (.godot.glb + .bonemap.tres) and 2D (Skeleton2D/Polygon2D .godot2d.tscn) exporter & profile".into(),
            extensions: vec![".godot.glb".into(), ".godot.tscn".into(), ".godot2d.tscn".into()],
            profiles: vec!["godot4.humanoid".into(), "godot4.skeleton2d".into()],
        }
    }

    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> {
        vec![
            Box::new(GodotGlbExporter),
            Box::new(Godot3DTscnExporter),
            Box::new(Godot2DTscnExporter),
        ]
    }

    fn rig_profiles(&self) -> Vec<Box<dyn RigProfileAddon>> {
        vec![Box::new(GodotRigProfile)]
    }
}
