//! Godot scenes hold what Godot needs to move, order and switch things (BONEDRY-0062).
//! Checked against Godot 4.8: the names and paths here are the ones its importer makes.

use bonedry_cli::BoneDryEngine;
use std::path::PathBuf;

fn files(script: &str, out: &str) -> Vec<(String, Vec<u8>)> {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(script, false, &[PathBuf::from(out)], None).unwrap();
    engine.take_captured_outputs().into_iter().map(|a| (a.path.display().to_string(), a.bytes)).collect()
}

fn text(script: &str, out: &str) -> String {
    let file = files(script, out).into_iter().find(|f| f.0 == out).unwrap();
    String::from_utf8(file.1).unwrap()
}

/// The part of the scene from the line holding `what` to the next empty line.
fn block<'a>(scene: &'a str, what: &str) -> &'a str {
    let from = scene.find(what).unwrap_or_else(|| panic!("no {what} in\n{scene}"));
    scene[from..].split("\n\n").next().unwrap()
}

const FIGHTER: &str = r#"
k = biped_rig("knight", res=12) | socket("weapon_R", parent="forearm_R", at=(0.0, 0.0, 0.25), rot=(0, 75, 0)) | equip("greatsword", socket="weapon_R")
idle = k | animate(name="idle", duration=0.6, fps=10, loop=true) | idle_breathe()
hit = k | animate(name="slash", duration=0.6, fps=30, loop=false) | swing_attack(arm="right")
p = pack_clips([idle, hit]) | state_machine(name="SM", entry="idle", transitions=[
  ("idle", "slash", 0.1, "attack_pressed"), ("slash", "idle", 0.2, "", 0.9), ("idle", "slash", 0.1, "speed > 3.5")])
"#;

#[test]
fn a_3d_scene_comes_with_its_model_and_finds_the_bones() {
    let made = files(FIGHTER, "k.godot.tscn");
    assert!(made.iter().any(|f| f.0 == "k.godot.glb"), "{:?}", made.iter().map(|f| &f.0).collect::<Vec<_>>());
    let scene = text(FIGHTER, "k.godot.tscn");
    assert!(scene.contains("path=\"res://k.godot.glb\""));
    let hand = block(&scene, "name=\"Attach_weapon_R\"");
    assert!(hand.contains("use_external_skeleton = true") && hand.contains("external_skeleton = NodePath(\"../Model/knight/Skeleton3D\")"), "{hand}");
    // Turned 75 degrees about the bone's Y, which is Godot's -Z.
    let grip = block(&scene, "name=\"SOCKET_weapon_R\"");
    assert!(grip.contains("Transform3D(0.2588, 0.9659, 0.0000, -0.9659, 0.2588, 0.0000, 0.0000, 0.0000, 1.0000, 0.0000, 0.2500, 0.0000)"), "{grip}");
}

#[test]
fn a_3d_hit_area_is_switched_on_for_its_window() {
    let scene = text(FIGHTER, "k.godot.tscn");
    let root = block(&scene, "[node name=\"knight\" type=\"Node3D\"]");
    assert!(root.contains("script = SubResource(\"HitTiming\")") && root.contains("[\"slash\", \"HitboxAttach_weapon_slash/hitbox_weapon_slash\", 0.") && root.contains("[\"idle\", \"HitboxAttach_weapon_slash/hitbox_weapon_slash\"]"), "{root}");
}

/// A machine with parts instead of skin has no skeleton: its hit areas hang from the parts.
/// Its sockets are nodes of the model already, and a second one of that name would push one out.
#[test]
fn a_machine_scene_hangs_things_from_its_parts() {
    let script = r#"r = assembly() | part_box("base", size=(0.2,0.2,0.2)) | part_box("arm", size=(0.1,0.1,0.5), at=(0,0,0.4)) | rig_from_parts(root="base", name="bot")
  | joint("j", parent="base", child="arm") | socket("tool", parent="arm", at=(0,0,0.3))
c = r | animate(name="a", duration=0.4, fps=10) | actuate("j", from=0, to=20) | hitbox("bash", bone="arm", from=0.1, to=0.3)
"#;
    let scene = text(script, "b.godot.tscn");
    assert!(scene.contains("[node name=\"hitbox_bash\" type=\"Area3D\" parent=\"Model/bot/base/arm\"]"), "{scene}");
    assert!(!scene.contains("SOCKET_tool") && !scene.contains("BoneAttachment3D"), "{scene}");
    let model = files(script, "b.godot.tscn").into_iter().find(|f| f.0 == "b.godot.glb").unwrap().1;
    assert!(String::from_utf8_lossy(&model).contains("\"SOCKET_tool\""));
}

#[test]
fn a_state_machine_starts_and_moves_on_by_itself() {
    let scene = text(FIGHTER, "k.godot.tscn");
    let start = scene.lines().find(|l| l.starts_with("transitions = ")).unwrap();
    assert!(start.contains("\"Start\", \"idle\", SubResource(\"SMTrans_Start\")"), "{start}");
    assert!(block(&scene, "id=\"SMTrans_Start\"").contains("advance_mode = 2"));
    let trans = |i: usize| block(&scene, &format!("id=\"SMTrans_{i}\"")).to_string();
    assert!(trans(0).contains("advance_condition = &\"attack_pressed\"") && trans(0).contains("advance_mode = 2"), "{}", trans(0));
    assert!(trans(1).contains("switch_mode = 2") && trans(1).contains("advance_mode = 2"), "{}", trans(1));
    assert!(trans(2).contains("advance_expression = \"speed > 3.5\"") && trans(2).contains("advance_mode = 2"), "{}", trans(2));
    assert!(block(&scene, "type=\"AnimationTree\"").contains("advance_expression_base_node = NodePath(\"..\")"));
}

#[test]
fn looped_clips_are_named_so_godot_loops_them() {
    let made = files(FIGHTER, "k.godot.glb");
    let glb = String::from_utf8_lossy(&made.iter().find(|f| f.0 == "k.godot.glb").unwrap().1).into_owned();
    assert!(glb.contains("\"idle-loop\"") && glb.contains("\"slash\"") && !glb.contains("\"slash-loop\""));
}

#[test]
fn a_2d_scene_keeps_its_layers_and_hit_windows() {
    let script = r#"
h = biped_2d("hero")
walk = h | animate(name="walk", duration=0.6, fps=10, loop=true) | walk_cycle()
hit = h | animate(name="slash", duration=0.6, fps=30, loop=false) | swing_attack(arm="front")
p = pack_clips([walk, hit])
"#;
    let scene = text(script, "h.godot2d.tscn");
    let bones = scene.split("\n\n").filter(|b| b.contains("type=\"Bone2D\""));
    for b in bones {
        assert!(b.contains("z_as_relative = false") && b.contains("auto_calculate_length_and_angle = false"), "{b}");
    }
    // The animations call a function for each event, so the scene has it.
    assert!(scene.contains("\"method\": &\"on_bonedry_event\"") && scene.contains("func on_bonedry_event(event)"));
    assert!(block(&scene, "[node name=\"hero\" type=\"Node2D\"]").contains("script = SubResource(\"Events\")"));
    // Every clip says when the area is off, and it goes on and off at once, not by blending.
    let keys: Vec<&str> = scene.lines().zip(scene.lines().skip(1)).filter(|(l, _)| l.contains(":monitoring\")")).map(|(_, k)| k).collect();
    assert_eq!(keys.len(), 2, "{keys:?}");
    assert!(keys.iter().all(|k| k.contains("\"update\": 1")), "{keys:?}");
    assert!(keys.iter().any(|k| k.contains("\"values\": [false]")) && keys.iter().any(|k| k.contains("\"values\": [false, true, false]")), "{keys:?}");
}

/// Windows of one hit area may meet, overlap and stand in any order; the area is on in all of them.
#[test]
fn hit_windows_that_touch_or_overlap_all_count() {
    let solid = r#"r = assembly() | part_box("base", size=(0.2,0.2,0.2)) | part_box("arm", size=(0.1,0.1,0.5), at=(0,0,0.4)) | rig_from_parts(root="base", name="bot") | joint("j", parent="base", child="arm")
"#;
    let flat = "r = biped_2d(\"bot\")\n";
    for (windows, times, on) in [
        ([(0.5, 0.7), (0.3, 0.5)], "0.3000, 0.5000, 0.7000", "true, true, false"),
        ([(0.2, 0.6), (0.4, 0.8)], "0.2000, 0.4000, 0.6000, 0.8000", "true, true, true, false"),
    ] {
        let clip = |bone: &str, moves: &str| {
            let hits: String = windows.iter().map(|(from, to)| format!(" | hitbox(\"bash\", bone=\"{bone}\", from={from}, to={to})")).collect();
            format!("c = r | animate(name=\"a\", duration=1, fps=10) | {moves}{hits}\n")
        };
        let scene = text(&format!("{solid}{}", clip("arm", "actuate(\"j\", from=0, to=20)")), "b.godot.tscn");
        let keys: Vec<String> = times.split(", ").zip(on.split(", ")).map(|(t, v)| format!("{t}, {v}")).collect();
        assert!(scene.contains(&format!("/hitbox_bash\", {}]", keys.join(", "))), "wanted {keys:?} in\n{}", block(&scene, "metadata/hit_windows"));
        let scene = text(&format!("{flat}{}", clip("head", "idle_breathe()")), "b.godot2d.tscn");
        let keys = block(&scene, "hitbox_bash:monitoring");
        assert!(keys.contains(&format!("PackedFloat32Array(0.0000, {times})")) && keys.contains(&format!("[false, {on}]")), "{keys}");
    }
}
