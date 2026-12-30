//! What a figure holds is in every file (BONEDRY-0064), and Spine can read a change of drawing order (BONEDRY-0090).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Rig2D, RigGraph, SceneState, Transform, Transform2D, Vec2, Vec3};
use serde_json::Value;

/// The files that a script writes, and what it leaves behind.
fn files(script: &str, names: &[&str]) -> (SceneState, Vec<String>) {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    let list: Vec<String> = names.iter().map(|n| format!("\"{n}\"")).collect();
    engine.eval_script(&format!("{script}{}out=[{}])\n", if script.contains("_2d(") { "c | export(" } else { "export(r, c, " }, list.join(",")), false, &[], None).unwrap_or_else(|e| panic!("{e}"));
    let now = SceneState::clone(&engine.store.current);
    let made = engine.take_captured_outputs();
    let text = |n: &&str| String::from_utf8(made.iter().find(|a| a.path.ends_with(n)).unwrap_or_else(|| panic!("no {n}")).bytes.clone()).unwrap();
    (now, names.iter().map(text).collect())
}

const KNIGHT: &str = r#"r = biped_2d("k", height=1.75) | cloth_cape("cape", attach="torso", z_order=-3) | socket("grip", parent="forearm_R", at=(0.24, 0.01), angle=12) | equip("sword", socket="grip", z_order=1)
c = r | animate(name="go", duration=0.4, fps=10, loop=false) | actuate("j_head", from=0, to=20) | draw_order(time=0.2, order=["head", "torso"])
"#;

fn knight(name: &str) -> (Rig2D, String) {
    let (now, mut text) = files(KNIGHT, &[name]);
    (Rig2D::clone(now.rig_2d.as_deref().unwrap()), text.remove(0))
}

/// Where the points of the sword lie on its bone.
fn blade(rig: &Rig2D) -> Vec<Vec2> {
    let p = &rig.equipped_props[0];
    let held = Transform2D::from_pos_angle(p.local_offset, p.local_angle);
    p.mesh.positions.iter().map(|&v| held.transform_point(v)).collect()
}

fn floats(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(|n| n.as_f64().unwrap()).collect()
}

#[test]
fn spine_has_the_sword_in_the_hand_and_in_its_layer() {
    let (rig, text) = knight("k.spine.json");
    let doc: Value = serde_json::from_str(&text).unwrap();
    let slots = doc["slots"].as_array().unwrap();
    let slot = slots.iter().find(|s| s["name"] == "slot_prop_sword").expect("no sword");
    assert_eq!(slot["bone"], "forearm_R");
    let shape = floats(&doc["skins"][0]["attachments"]["slot_prop_sword"]["sword"]["vertices"]);
    for (want, got) in blade(&rig).iter().zip(shape.chunks(2)) {
        assert!(want.distance(Vec2::new(got[0], got[1]) / rig.ppu) < 1e-3);
    }
    // Slots stand from back to front, so each one's layer is no lower than the one before.
    let layer = |s: &Value| match s["name"].as_str().unwrap() {
        "slot_prop_sword" => 1,
        "slot_cloth_cape" => -3,
        n => rig.links[rig.link_id(n.strip_prefix("slot_").unwrap()).unwrap().0].z_order,
    };
    let layers: Vec<i32> = slots.iter().map(layer).collect();
    assert!(layers.is_sorted(), "{layers:?}");
}

/// Reads the change the way Spine's own loader does (spine-ts, SkeletonJson).
#[test]
fn spine_reads_a_change_of_drawing_order() {
    let (rig, text) = knight("k.spine.json");
    let doc: Value = serde_json::from_str(&text).unwrap();
    let slots: Vec<&str> = doc["slots"].as_array().unwrap().iter().map(|s| s["name"].as_str().unwrap()).collect();
    let offsets = doc["animations"]["go"]["drawOrder"][0]["offsets"].as_array().unwrap();
    let mut order = vec![usize::MAX; slots.len()];
    let (mut unchanged, mut at) = (Vec::new(), 0);
    for o in offsets {
        let slot = slots.iter().position(|s| *s == o["slot"].as_str().unwrap()).unwrap();
        assert!(slot >= at, "Spine never comes back to an earlier slot, and looks for it for ever");
        unchanged.extend(at..slot);
        order[(slot as i64 + o["offset"].as_i64().unwrap()) as usize] = slot;
        at = slot + 1;
    }
    unchanged.extend(at..slots.len());
    let mut rest = unchanged.into_iter();
    order.iter_mut().filter(|o| **o == usize::MAX).for_each(|o| *o = rest.next().unwrap());
    let mut want: Vec<&str> = slots.clone();
    let place = |n: &str| slots.iter().position(|s| *s == n).unwrap();
    let (head, torso) = (place("slot_head"), place("slot_torso"));
    assert!(torso < head && rig.links.len() > 2);
    want.swap(head, torso);
    assert_eq!(order.iter().map(|&o| slots[o]).collect::<Vec<_>>(), want);
}

#[test]
fn a_change_of_drawing_order_moves_only_what_it_names() {
    let (now, _) = files(KNIGHT, &["k.bd2d.json"]);
    let (rig, clip) = (now.rig_2d.as_deref().unwrap(), &now.clips_2d["go"]);
    let (before, after) = (clip.draw_order_at(rig, 0.0), clip.draw_order_at(rig, 0.3));
    let (head, torso) = (rig.link_id("head").unwrap(), rig.link_id("torso").unwrap());
    let mut want = before.clone();
    let place = |l| before.iter().position(|&x| x == l).unwrap();
    want.swap(place(head), place(torso));
    assert_eq!(after, want);
}

#[test]
fn godot_2d_has_the_sword_in_the_hand() {
    let (rig, text) = knight("k.godot2d.tscn");
    let node = &text[text.find("[node name=\"prop_sword\" type=\"Polygon2D\"").expect("no sword")..];
    let node = &node[..node.find("\n\n").unwrap()];
    assert!(node.lines().next().unwrap().contains("forearm_R\"]"), "{node}");
    // The clip changes the drawing order, so each z_index is a place in it: the sword's is between the parts of lower
    // and of higher layers.
    assert!(node.contains("z_as_relative = false"), "{node}");
    let place = |part: &str| -> i32 { part.split_once("z_index = ").unwrap().1.lines().next().unwrap().parse().unwrap() };
    for link in rig.links.iter().filter(|l| l.z_order != 1) {
        let bone = &text[text.find(&format!("[node name=\"{}\" type=\"Bone2D\"", link.name)).unwrap()..];
        assert_eq!(place(node) > place(bone), link.z_order < 1, "{}: {} and {}", link.name, place(node), place(bone));
    }
    let p = &rig.equipped_props[0];
    let want = format!("position = Vector2({:.2}, {:.2})\nrotation = {:.5}", p.local_offset.x * rig.ppu, -p.local_offset.y * rig.ppu, -p.local_angle);
    assert!(node.contains(&want), "{want} is not in {node}");
}

#[test]
fn unity_2d_has_the_parts_the_cape_and_the_sword() {
    let (rig, text) = knight("k.unity2d.json");
    let doc: Value = serde_json::from_str(&text).unwrap();
    let sprites = doc["sprites"].as_array().expect("no shapes");
    let parts = rig.links.iter().filter(|l| l.mesh.is_some()).count();
    assert_eq!(sprites.len(), parts + 1);
    let sword = sprites.iter().find(|s| s["name"] == "sword").unwrap();
    assert_eq!((sword["bone"].as_str(), sword["sortingOrder"].as_i64()), (Some("forearm_R"), Some(1)));
    let held = Transform2D::from_pos_angle(
        Vec2::new(sword["localOffset"][0].as_f64().unwrap(), sword["localOffset"][1].as_f64().unwrap()),
        sword["localAngleDeg"].as_f64().unwrap().to_radians(),
    );
    for (want, got) in blade(&rig).iter().zip(sword["vertices"].as_array().unwrap()) {
        let got = floats(got);
        assert!(want.distance(held.transform_point(Vec2::new(got[0], got[1]))) < 1e-9);
    }
    assert_eq!(doc["cloths"][0]["name"], "cape");
}

fn usd_block<'a>(usd: &'a str, start: &str, end: &str) -> &'a str {
    let from = &usd[usd.find(start).unwrap_or_else(|| panic!("no {start}"))..];
    &from[..from.find(end).unwrap()]
}

fn row(text: &str) -> Vec<f64> {
    text.split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).filter_map(|n| n.parse().ok()).collect()
}

fn held(rig: &RigGraph) -> (Transform, Vec3) {
    let p = &rig.equipped_props[0];
    (Transform { pos: p.local_offset, rot: p.local_rot, scale: Vec3::new(1.0, 1.0, 1.0) }, p.mesh.positions[0])
}

#[test]
fn usd_has_the_sword_on_a_machine() {
    let script = r#"r = assembly() | part_box("base", size=(0.2,0.2,0.2)) | part_box("arm", size=(0.1,0.1,0.5), at=(0,0,0.4)) | rig_from_parts(root="base", name="bot") | joint("j", parent="base", child="arm") | socket("grip", parent="arm", at=(0,0,0.3), rot=(0,75,0)) | equip("sword", socket="grip")
c = r | animate(name="a", duration=0.4, fps=10, loop=false) | actuate("j", from=0, to=60)
"#;
    let (now, usd) = files(script, &["b.usda"]);
    let rig = now.rig.as_deref().unwrap();
    // Inside the arm, so it goes where the arm goes.
    let sword = usd_block(usd_block(&usd[0], "def Xform \"arm\"", "\n    }\n"), "def Mesh \"prop_sword\"", "\n        }");
    let first = row(sword.lines().find(|l| l.contains("point3f[] points")).unwrap().split_once("= [").unwrap().1);
    let (at, p) = held(rig);
    assert!((at.transform_point(p) - Vec3::new(first[0], first[1], first[2])).length() < 1e-5);
}

#[test]
fn usd_has_the_sword_of_a_character() {
    let script = r#"r = biped_rig("hero", res=12) | socket("grip", parent="forearm_R", at=(0,0,0.25), rot=(0,75,0)) | equip("sword", socket="grip")
c = r | animate(name="go", duration=0.4, fps=10, loop=true) | walk_cycle()
"#;
    let (now, usd) = files(script, &["h.usda"]);
    let rig = now.rig.as_deref().unwrap();
    let sword = usd_block(&usd[0], "def Mesh \"prop_sword\"", "\n    }");
    assert!(sword.contains("SkelBindingAPI") && sword.contains("rel skel:skeleton = </hero/Skeleton_0>"));
    // Every point follows one joint, the forearm.
    let joints = usd_block(&usd[0], "uniform token[] joints = [", "]\n");
    let k = joints.split(", ").position(|j| j.trim_matches('"').ends_with("/forearm_R")).unwrap();
    assert!(sword.contains(&format!("int[] primvars:skel:jointIndices = [{k}] (\n            elementSize = 1\n            interpolation = \"constant\"")), "{sword}");
    let (at, p) = held(rig);
    let hand = rig.links[rig.link_id("forearm_R").unwrap().0].rest_world;
    let want = hand.transform_point(at.transform_point(p));
    let first = row(sword.lines().find(|l| l.contains("point3f[] points")).unwrap().split_once("= [").unwrap().1);
    let m = row(sword.lines().find(|l| l.contains("geomBindTransform")).unwrap().split_once('=').unwrap().1);
    // A row vector times the matrix: p' = p * M.
    let got: Vec<f64> = (0..3).map(|c| first[0] * m[c] + first[1] * m[4 + c] + first[2] * m[8 + c] + m[12 + c]).collect();
    assert!((want - Vec3::new(got[0], got[1], got[2])).length() < 1e-4, "{got:?} is not {want:?}");
}

/// A skinned character may also have parts that do not bend, on a joint of its skeleton or beside it.
#[test]
fn usd_has_the_stiff_parts_of_a_character() {
    let (now, _) = files("r = biped_rig(\"hero\", res=8)\nc = r | animate(name=\"go\", duration=0.4, fps=10, loop=true) | walk_cycle()\n", &["h.usda"]);
    let mut rig = RigGraph::clone(now.rig.as_deref().unwrap());
    let mut clip = bonedry_core::Clip::clone(now.clips.values().next().unwrap());
    let (head, foot) = (rig.link_id("head").unwrap(), rig.link_id("foot_L").unwrap());
    let brick = std::sync::Arc::new(bonedry_core::TriMesh::make_box("brick", 0.1, 0.1, 0.1));
    rig.links[head.0].mesh = Some(brick.clone());
    let drone = rig.add_bone_world("drone", None, Vec3::new(0.0, 0.0, 2.0), Vec3::new(0.0, 0.0, 2.1), None);
    rig.links[drone.0].mesh = Some(brick);
    let track = clip.link_tracks.iter().find(|t| t.link_id == foot).unwrap().clone();
    clip.link_tracks.push(bonedry_core::LinkTrack { link_id: drone, link_name: "drone".into(), ..track });
    let opts = bonedry_usd::UsdExportOptions::default();
    let one = bonedry_usd::emit_usda(&rig, Some(&clip), &opts);
    assert!(usd_block(&one, "def Mesh \"mesh_head\"", "\n    }").contains("primvars:skel:jointIndices"));
    let loose = usd_block(&one, "def Xform \"drone\"", "\n    }");
    assert!(loose.contains("def Mesh \"mesh_drone\"") && loose.contains("xformOp:translate.timeSamples"));
    let (_, still, moves, _) = bonedry_usd::emit_layered_usda(&rig, Some(&clip), "h", &opts);
    assert!(still.contains("def Mesh \"mesh_head\"") && usd_block(&still, "def Xform \"drone\"", "\n    }").contains("def Mesh"));
    assert!(usd_block(&moves, "over \"drone\"", "\n    }").contains("xformOp:translate.timeSamples"));
}

/// A figure of parts holds its weapon where its forearm ends, pointing on from it, and strikes there without one
/// (BONEDRY-0146).
#[test]
fn a_figure_of_parts_holds_and_strikes_at_the_end_of_its_arm() {
    let left_by = |script: &str| {
        let mut engine = BoneDryEngine::new_in_memory();
        engine.memory_only = true;
        engine.eval_script(script, false, &[], None).unwrap_or_else(|e| panic!("{e}"));
        SceneState::clone(&engine.store.current)
    };
    let armed = left_by("r = humanoid_balance_rig(\"p\") | equip(\"sword\")\n");
    let rig = armed.rig.as_deref().unwrap();
    let sword = &rig.equipped_props[0];
    let held = Transform::from_pos_rot(sword.local_offset, sword.local_rot);
    let (grip, tip) = (held.pos, held.transform_point(sword.tip_local));
    // The elbow is 0.12 m above the middle of the forearm.
    assert!(grip.distance(Vec3::new(0.0, 0.0, -0.12)) < 1e-9, "held at {grip:?}");
    assert!(tip.z < grip.z - 0.5 && tip.x.hypot(tip.y) < 1e-9, "the tip is at {tip:?}");

    let bare = left_by("r = humanoid_balance_rig(\"p\")\nc = r | animate(name=\"a\", duration=0.6, fps=20) | swing_attack(arm=\"right\")\n");
    let clip = &bare.clips[bare.active_clip.as_ref().unwrap()];
    // From the elbow, 1.4, 0.4 and 2.2 times the length of the forearm.
    let (hit, smear) = (&clip.hitboxes[0], &clip.smear_arcs[0]);
    for (name, at, want) in [("hit", hit.local_offset, -0.216), ("smear from", smear.base_local, 0.024), ("smear to", smear.tip_local, -0.408)] {
        assert!(at.distance(Vec3::Z * want) < 1e-9, "{name} {at:?}");
    }

    // Seen from the side, it holds its staff there too, and its other arm stays whole as it helps.
    let flat = left_by("r = humanoid_balance_rig(\"p\") | project_2d() | equip(\"staff\")\nc = r | animate(name=\"a\", duration=0.6, fps=20) | idle_breathe() | two_hand_grip()\n");
    let rig = flat.rig_2d.as_deref().unwrap();
    let clip = &flat.clips_2d[flat.active_clip_2d.as_ref().unwrap()];
    let staff = &rig.equipped_props[0];
    let held = Transform2D::from_pos_angle(staff.local_offset, staff.local_angle);
    assert!(held.pos.distance(Vec2::new(0.0, -0.12)) < 1e-6, "held at {:?}", held.pos);
    let on = held.transform_point(Vec2::X) - held.pos;
    assert!(on.distance(Vec2::new(0.0, -1.0)) < 1e-6, "it points along {on:?}");
    for &t in &clip.times {
        let poses = clip.sample_all_links(rig, t);
        let elbow = rig.joint_by_name("elbow_L").unwrap();
        let gap = poses[elbow.parent.0].transform_point(elbow.anchor_parent).distance(poses[elbow.child.0].transform_point(elbow.anchor_child));
        assert!(gap < 1e-6, "the elbow is {gap:.4} m apart at {t:.2} s");
    }
}
