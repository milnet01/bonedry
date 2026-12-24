use bonedry_cli::BoneDryEngine;
use bonedry_core::{ActuatorSpec, EqualityConstraint, LinkId, PistonSpec, Vec3};
use std::path::{Path, PathBuf};

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

fn parse_glb_json(glb: &[u8]) -> serde_json::Value {
    assert!(glb.len() > 20 && &glb[0..4] == b"glTF");
    let json_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    serde_json::from_slice(&glb[20..20 + json_len]).expect("valid glTF JSON chunk")
}

#[test]
fn gamedev_2d_character_pack_multiclip_exports() {
    let script = std::fs::read_to_string(repo_root().join("examples/gamedev_2d_character_pack.bd"))
        .expect("read gamedev_2d_character_pack.bd");
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let outs = vec![
        PathBuf::from("hero.spine.json"),
        PathBuf::from("hero.godot2d.tscn"),
        PathBuf::from("hero.unity2d.json"),
        PathBuf::from("hero.png"),
        PathBuf::from("hero.anim.svg"),
    ];
    let out = engine
        .eval_script(&script, true, &outs, None)
        .expect("strict eval gamedev_2d_character_pack.bd");
    assert!(out.links >= 13);

    let arts = engine.take_captured_outputs();
    assert_eq!(arts.len(), 5);

    let find_art = |suffix: &str| -> &[u8] {
        &arts
            .iter()
            .find(|a| a.path.to_string_lossy().ends_with(suffix))
            .unwrap_or_else(|| panic!("missing artifact ending with '{suffix}'"))
            .bytes
    };

    // 1. Spine 4.2 JSON: 4 animations, socket bone, events, slot swap, cloth deform
    let spine_bytes = find_art(".spine.json");
    let spine: serde_json::Value = serde_json::from_slice(spine_bytes).unwrap();
    let anims = spine["animations"].as_object().unwrap();
    assert_eq!(anims.len(), 4, "expected 4 packed clips in Spine JSON");
    for clip_name in ["slash_attack", "idle", "walk", "run"] {
        assert!(anims.contains_key(clip_name), "missing Spine clip '{clip_name}'");
    }
    assert!(
        spine["bones"]
            .as_array()
            .unwrap()
            .iter()
            .any(|b| b["name"] == "socket_weapon_R"),
        "missing socket_weapon_R bone in Spine JSON"
    );
    assert!(
        spine["events"].as_object().map(|m| !m.is_empty()).unwrap_or(false),
        "expected Spine event definitions"
    );
    assert!(
        anims["slash_attack"]["events"].as_array().map(|a| !a.is_empty()).unwrap_or(false),
        "expected slash_attack events timeline in Spine JSON"
    );
    assert!(
        anims["slash_attack"]["slots"]["slot_head"]["attachment"]
            .as_array()
            .map(|a| !a.is_empty())
            .unwrap_or(false),
        "expected slot_head attachment swap timeline in Spine JSON"
    );

    // 2. Godot 4 2D scene: 4 Animation sub-resources, Marker2D socket, Area2D hitbox, method call event track
    let godot = String::from_utf8(find_art(".godot2d.tscn").to_vec()).unwrap();
    assert!(godot.contains("type=\"Marker2D\""), "expected Marker2D socket in Godot 2D");
    assert!(godot.contains("name=\"socket_weapon_R\""), "expected socket_weapon_R in Godot 2D");
    assert!(godot.contains("type=\"Area2D\""), "expected Area2D hitbox in Godot 2D");
    assert!(godot.contains("monitoring"), "expected Area2D monitoring track in Godot 2D");
    assert!(godot.contains("on_bonedry_event"), "expected on_bonedry_event method track in Godot 2D");
    assert!(godot.contains("\"slash_attack\": SubResource("));
    assert!(godot.contains("\"idle\": SubResource("));
    assert!(godot.contains("\"walk\": SubResource("));
    assert!(godot.contains("\"run\": SubResource("));

    // 3. Unity 2D JSON: sockets + 4 clips
    let unity: serde_json::Value = serde_json::from_slice(find_art(".unity2d.json")).unwrap();
    assert_eq!(unity["clips"].as_array().unwrap().len(), 4);
    assert_eq!(unity["sockets"].as_array().unwrap().len(), 1);

    // 4. PNG & anim.svg non-empty
    assert!(find_art(".png").len() > 4000);
    assert!(find_art(".anim.svg").len() > 2000);
}

#[test]
fn gamedev_3d_combat_hero_multiclip_glb_and_usda() {
    let script = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_combat_hero.bd"))
        .expect("read gamedev_3d_combat_hero.bd");
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let outs = vec![
        PathBuf::from("hero3d.glb"),
        PathBuf::from("hero3d.usda"),
        PathBuf::from("hero3d.png"),
    ];
    let _out = engine
        .eval_script(&script, true, &outs, None)
        .expect("strict eval gamedev_3d_combat_hero.bd");

    let arts = engine.take_captured_outputs();
    let glb_bytes = &arts
        .iter()
        .find(|a| a.path.to_string_lossy().ends_with(".glb"))
        .unwrap()
        .bytes;
    let gltf = parse_glb_json(glb_bytes);

    let anims = gltf["animations"].as_array().unwrap();
    assert_eq!(anims.len(), 3, "expected 3 packed clips in 3D GLB");
    let names: Vec<&str> = anims.iter().map(|a| a["name"].as_str().unwrap()).collect();
    assert_eq!(names, vec!["run_slash", "idle", "hit_react"]);

    assert!(
        gltf["nodes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|n| n["name"] == "SOCKET_weapon_R"),
        "expected SOCKET_weapon_R node in 3D GLB"
    );
    let extras = &anims[0]["extras"]["bonedry"];
    assert!(extras["events"].as_array().map(|a| !a.is_empty()).unwrap_or(false));
    assert!(extras["hitboxes"].as_array().map(|a| !a.is_empty()).unwrap_or(false));

    let png_bytes = &arts
        .iter()
        .find(|a| a.path.to_string_lossy().ends_with(".png"))
        .unwrap()
        .bytes;
    assert!(png_bytes.len() > 4000);
}

#[test]
fn gamedev_props_ropes_mirror_and_root_motion() {
    // 1. 2D rope bridge
    let bridge = std::fs::read_to_string(repo_root().join("examples/gamedev_2d_rope_bridge.bd"))
        .expect("read gamedev_2d_rope_bridge.bd");
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let res = engine
        .eval_script(&bridge, true, &[PathBuf::from("bridge.png")], None)
        .expect("eval 2D rope bridge");
    assert_eq!(res.links, 12); // anchor_a + 10 segs + anchor_b

    // 2. 3D props (chest, door, rope_3d) + mirror_clip + root_motion
    let script_3d = r#"
chest = prop_chest("loot_chest")
door  = prop_door("tavern_door")
rope  = rope_3d("chain", from=(0, 0, 2.0), to=(1.2, 0, 2.0), segments=6, pin_end=true)

rig = biped_rig("hero", res=24, cor=false)
slash_r = rig | animate(name="slash_r", duration=0.6, fps=30, loop=false) | swing_attack(arm="right")
slash_l = slash_r | mirror_clip(name="slash_l")
run_ip  = rig | animate(name="run_ip", duration=0.7, fps=30, loop=true) | run_cycle(speed=3.0) | root_motion("in_place")
pack    = pack_clips([slash_r, slash_l, run_ip]) | lint(swept_collision=false)
"#;
    let mut eng3 = BoneDryEngine::new();
    eng3.memory_only = true;
    eng3.eval_script(script_3d, true, &[PathBuf::from("pack3d.glb")], None)
        .expect("eval 3D props + mirror + root_motion");
    let arts = eng3.take_captured_outputs();
    let gltf = parse_glb_json(&arts[0].bytes);
    assert_eq!(gltf["animations"].as_array().unwrap().len(), 3);
    assert_eq!(
        gltf["animations"][2]["extras"]["bonedry"]["root_motion"],
        "in_place"
    );

    // 3. 2D props (chest_2d, sign) + mirror_clip + root_motion
    let script_2d = r#"
c = prop_chest_2d("chest2")
s = prop_sign("inn_sign")
hero = biped_2d("h", height=1.7)
sr = hero | animate(name="sr", duration=0.6, fps=30, loop=false) | swing_attack(arm="right")
sl = sr | mirror_clip(name="sl")
ri = hero | animate(name="ri", duration=0.7, fps=30, loop=true) | run_cycle(speed=3.2) | root_motion("extract")
p = pack_clips([sr, sl, ri]) | lint(swept_collision=false)
"#;
    let mut eng2 = BoneDryEngine::new();
    eng2.memory_only = true;
    eng2.eval_script(script_2d, true, &[PathBuf::from("pack2d.spine.json")], None)
        .expect("eval 2D props + mirror + root_motion");
    let arts2 = eng2.take_captured_outputs();
    let spine: serde_json::Value = serde_json::from_slice(&arts2[0].bytes).unwrap();
    assert_eq!(spine["animations"].as_object().unwrap().len(), 3);
}

#[test]
fn gamedev_equipped_weapons_state_machines_and_godot3d_tscn() {
    // 1. 3D Equipped Knight + State Machine -> .glb, .godot.tscn, .unity.glb (+ avatar), .ue.glb (+ retarget map), .png
    let script3 = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_knight_equipped.bd"))
        .expect("read gamedev_3d_knight_equipped.bd");
    let mut eng3 = BoneDryEngine::new();
    eng3.memory_only = true;
    let outs3 = vec![
        PathBuf::from("knight.glb"),
        PathBuf::from("knight.godot.tscn"),
        PathBuf::from("knight.unity.glb"),
        PathBuf::from("knight.ue.glb"),
        PathBuf::from("knight.png"),
    ];
    eng3.eval_script(&script3, true, &outs3, None)
        .expect("strict eval gamedev_3d_knight_equipped.bd");
    let arts3 = eng3.take_captured_outputs();

    let find3 = |suffix: &str| -> &[u8] {
        &arts3
            .iter()
            .find(|a| a.path.to_string_lossy().ends_with(suffix))
            .unwrap_or_else(|| panic!("missing 3D artifact ending with '{suffix}'"))
            .bytes
    };

    let gltf = parse_glb_json(find3("knight.glb"));
    assert_eq!(gltf["animations"].as_array().unwrap().len(), 5, "expected 5 packed clips");
    assert!(
        gltf["nodes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|n| n["name"] == "PROP_greatsword"),
        "expected equipped PROP_greatsword node in 3D GLB"
    );

    let tscn3 = String::from_utf8(find3(".godot.tscn").to_vec()).unwrap();
    assert!(tscn3.contains("AnimationNodeStateMachine"));
    assert!(tscn3.contains("type=\"AnimationTree\""));
    assert!(tscn3.contains("type=\"BoneAttachment3D\""));
    assert!(tscn3.contains("type=\"Marker3D\""));
    assert!(tscn3.contains("type=\"Area3D\""));
    assert!(tscn3.contains("attack_pressed"));

    let unity_av: serde_json::Value = serde_json::from_slice(find3(".unity_avatar.json")).unwrap();
    assert_eq!(unity_av["animator_state_machine"]["name"], "KnightSM");
    assert_eq!(unity_av["animator_state_machine"]["states"].as_array().unwrap().len(), 5);

    let ue_map: serde_json::Value = serde_json::from_slice(find3(".ue_retarget_map.json")).unwrap();
    assert_eq!(ue_map["state_machine"]["name"], "KnightSM");
    assert!(ue_map["sockets"].as_array().unwrap().iter().any(|s| s == "SOCKET_weapon_R"));

    // 2. 2D Equipped Knight + State Machine -> .godot2d.tscn, .unity2d.json, .png
    let script2 = std::fs::read_to_string(repo_root().join("examples/gamedev_2d_knight_equipped.bd"))
        .expect("read gamedev_2d_knight_equipped.bd");
    let mut eng2 = BoneDryEngine::new();
    eng2.memory_only = true;
    eng2.eval_script(
        &script2,
        true,
        &[
            PathBuf::from("k2d.godot2d.tscn"),
            PathBuf::from("k2d.unity2d.json"),
            PathBuf::from("k2d.png"),
        ],
        None,
    )
    .expect("strict eval gamedev_2d_knight_equipped.bd");
    let arts2 = eng2.take_captured_outputs();
    let tscn2 = String::from_utf8(
        arts2
            .iter()
            .find(|a| a.path.to_string_lossy().ends_with(".godot2d.tscn"))
            .unwrap()
            .bytes
            .clone(),
    )
    .unwrap();
    assert!(tscn2.contains("AnimationNodeStateMachine"));
    assert!(tscn2.contains("type=\"AnimationTree\""));
    let u2d: serde_json::Value = serde_json::from_slice(
        &arts2
            .iter()
            .find(|a| a.path.to_string_lossy().ends_with(".unity2d.json"))
            .unwrap()
            .bytes,
    )
    .unwrap();
    assert_eq!(u2d["stateMachine"]["name"], "Knight2DSM");
}

#[test]
fn gamedev_traversal_quadruped_and_retarget_roundtrip() {
    // 1. 3D Quadruped Wolf Gallop + Trot
    let wolf_src = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_quadruped_gallop.bd"))
        .expect("read gamedev_3d_quadruped_gallop.bd");
    let mut w_eng = BoneDryEngine::new();
    w_eng.memory_only = true;
    let w_out = w_eng
        .eval_script(&wolf_src, true, &[PathBuf::from("wolf.glb"), PathBuf::from("wolf.png")], None)
        .expect("strict eval gamedev_3d_quadruped_gallop.bd");
    assert_eq!(w_out.links, 15);
    let w_arts = w_eng.take_captured_outputs();
    let w_gltf = parse_glb_json(&w_arts[0].bytes);
    assert_eq!(w_gltf["animations"].as_array().unwrap().len(), 2);

    // 2. 8-way Strafe Pack + 3D->3D Chibi Retarget + 3D->2D Retarget + Animated GLB Roundtrip
    let retarget_src = r#"
tall = biped_rig("tall_hero", res=24, cor=false)
strafe8 = tall | animate(name="strafe", duration=0.8, fps=30, loop=true) | strafe_pack(speed=1.5, eight_way=true)
slash3 = tall | animate(name="slash3", duration=0.65, fps=30, loop=false) | swing_attack(arm="right")

chibi = biped_rig("chibi_hero", res=24, cor=false) | scale_rig(0.62)
chibi_slash = chibi | retarget(slash3, foot_lock=true, name="chibi_slash")

hero2d = biped_2d("side_hero", height=1.7)
hero2d_slash = hero2d | retarget(slash3, name="slash_from_3d") | lint(swept_collision=false)
"#;
    let mut r_eng = BoneDryEngine::new();
    r_eng.memory_only = true;
    r_eng
        .eval_script(retarget_src, true, &[PathBuf::from("retargeted_2d.png")], None)
        .expect("strict eval retarget 3D->3D and 3D->2D");

    // Export an animated 3D GLB, mount into VFS, load via `load_anim(...)`, and retarget onto a scaled rig!
    let mut src_eng = BoneDryEngine::new();
    src_eng.memory_only = true;
    src_eng
        .eval_script(
            r#"
rig = biped_rig("mocap_src", res=24, cor=false)
clip = rig | animate(name="mocap_slash", duration=0.6, fps=30, loop=false) | swing_attack(arm="right") | lint(swept_collision=false)
"#,
            true,
            &[PathBuf::from("mocap.glb")],
            None,
        )
        .expect("export mocap.glb");
    let mocap_glb = src_eng.take_captured_outputs().remove(0).bytes;

    let mut dst_eng = BoneDryEngine::new();
    dst_eng.memory_only = true;
    dst_eng.mount_file("mocap.glb", mocap_glb);
    dst_eng
        .eval_script(
            r#"
mocap = load_anim("mocap.glb", clip=0)
boss = biped_rig("boss", res=24, cor=false) | scale_rig(1.45)
boss_clip = boss | retarget(mocap, foot_lock=true, name="boss_slash") | lint(swept_collision=false)
"#,
            true,
            &[PathBuf::from("boss.glb")],
            None,
        )
        .expect("load_anim + retarget onto 1.45x boss rig");
    let boss_arts = dst_eng.take_captured_outputs();
    let boss_gltf = parse_glb_json(&boss_arts[0].bytes);
    assert_eq!(boss_gltf["animations"][0]["name"], "boss_slash");
}

#[test]
fn gamedev_foot_lock_custom_equip_ragdoll_death_pair_scene_and_facial() {
    // 1. Clean 3D Knight: custom assembly blade equip + cloth_hair + foot_lock + polish_motion + blink/lip_sync morphs
    let clean_src = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_clean_knight.bd"))
        .expect("read gamedev_3d_clean_knight.bd");
    let mut c_eng = BoneDryEngine::new();
    c_eng.memory_only = true;
    let c_out = c_eng
        .eval_script(&clean_src, true, &[PathBuf::from("clean.glb"), PathBuf::from("clean.png")], None)
        .expect("strict eval gamedev_3d_clean_knight.bd");
    assert!(
        c_out.lint.is_none(),
        "expected 0-token-when-clean lint after foot_lock + polish_motion, got: {:?}",
        c_out.lint
    );
    let c_arts = c_eng.take_captured_outputs();
    let c_gltf = parse_glb_json(&c_arts[0].bytes);
    assert!(
        c_gltf["nodes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|n| n["name"] == "PROP_forma_blade"),
        "expected custom-equipped PROP_forma_blade in GLB"
    );
    assert!(
        c_gltf["meshes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|m| m["extras"]["targetNames"] == serde_json::json!(FACE_SHAPES)),
        "expected glTF 2.0 facial morph targetNames {FACE_SHAPES:?}"
    );
    assert!(
        c_gltf["animations"][0]["channels"]
            .as_array()
            .unwrap()
            .iter()
            .any(|ch| ch["target"]["path"] == "weights"),
        "expected glTF weights animation channel for facial morphs"
    );

    // 2. 3D Two-Character Synced Duel (`pair_scene` + `ragdoll_death`)
    let duel3_src = std::fs::read_to_string(repo_root().join("examples/gamedev_3d_duel_pair.bd"))
        .expect("read gamedev_3d_duel_pair.bd");
    let mut d3_eng = BoneDryEngine::new();
    d3_eng.memory_only = true;
    let d3_out = d3_eng
        .eval_script(&duel3_src, true, &[PathBuf::from("duel3.glb"), PathBuf::from("duel3.png")], None)
        .expect("strict eval gamedev_3d_duel_pair.bd");
    assert_eq!(d3_out.links, 32, "expected 16 + 16 merged links in 3D pair_scene");
    let d3_arts = d3_eng.take_captured_outputs();
    let d3_gltf = parse_glb_json(&d3_arts[0].bytes);
    let evs = d3_gltf["animations"][0]["extras"]["bonedry"]["events"]
        .as_array()
        .unwrap();
    assert!(
        evs.iter().any(|e| e["name"] == "b_sfx_ragdoll_collapse"),
        "expected synced b_sfx_ragdoll_collapse event in 3D pair_scene"
    );

    // 3. 2D Two-Character Synced Duel (`custom_katana` + `cloth_hair` + `lip_sync` + `blink_cycle` + `ragdoll_death` + `pair_scene`)
    let duel2_src = std::fs::read_to_string(repo_root().join("examples/gamedev_2d_duel_pair.bd"))
        .expect("read gamedev_2d_duel_pair.bd");
    let mut d2_eng = BoneDryEngine::new();
    d2_eng.memory_only = true;
    let d2_out = d2_eng
        .eval_script(
            &duel2_src,
            true,
            &[PathBuf::from("duel2.spine.json"), PathBuf::from("duel2.png")],
            None,
        )
        .expect("strict eval gamedev_2d_duel_pair.bd");
    assert_eq!(d2_out.links, 26, "expected 13 + 13 merged links in 2D pair_scene");
    let d2_arts = d2_eng.take_captured_outputs();
    let spine: serde_json::Value = serde_json::from_slice(&d2_arts[0].bytes).unwrap();
    let slots = spine["animations"]["hero_vs_enemy_2d"]["slots"].as_object().unwrap();
    assert!(slots.contains_key("a_slot_eyes"), "expected blink slot swap in 2D pair_scene");
    assert!(slots.contains_key("a_slot_mouth"), "expected lip_sync mouth viseme slot swap in 2D pair_scene");
}

/// Evaluate `script` in memory and return the glTF JSON of its `.glb`.
fn eval_glb(script: &str) -> Result<serde_json::Value, String> {
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    engine.eval_script(script, false, &[PathBuf::from("out.glb")], None)?;
    Ok(parse_glb_json(&engine.take_captured_outputs()[0].bytes))
}

const TAG_RIG: &str = r#"
rig = biped_rig("hero", res=16, cor=false)
idle = rig | animate(name="idle", duration=2.0, fps=30, loop=true) | idle_breathe(amp=1.0)
"#;

#[test]
fn packing_a_pack_keeps_its_inner_clips() {
    let gltf = eval_glb(&format!(
        "{TAG_RIG}strafe = rig | animate(name=\"strafe\", duration=0.8, fps=30, loop=true) | strafe_pack()\n\
         pack = pack_clips([idle, strafe])\n"
    ))
    .unwrap();
    let names: Vec<&str> =
        gltf["animations"].as_array().unwrap().iter().map(|a| a["name"].as_str().unwrap()).collect();
    assert_eq!(names, ["idle", "strafe_fwd", "strafe_back", "strafe_left", "strafe_right"]);

    let script_2d = r#"
hero = biped_2d("hero")
idle = hero | animate(name="idle", duration=1.0, fps=30, loop=true) | idle_breathe()
run = hero | animate(name="run", duration=0.7, fps=30, loop=true) | run_cycle(speed=3.2)
walk = hero | animate(name="walk", duration=1.0, fps=30, loop=true) | walk_cycle()
moves = pack_clips([walk, run])
pack = pack_clips([idle, moves])
"#;
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    engine.eval_script(script_2d, false, &[PathBuf::from("out.spine.json")], None).unwrap();
    let spine: serde_json::Value = serde_json::from_slice(&engine.take_captured_outputs()[0].bytes).unwrap();
    let anims = spine["animations"].as_object().unwrap();
    assert!(["idle", "walk", "run"].iter().all(|n| anims.contains_key(*n)), "got {:?}", anims.keys());
}

#[test]
fn clip_tags_are_written_into_each_glb_animation() {
    let gltf = eval_glb(&format!(
        "{TAG_RIG}{}",
        r#"
idle_t = idle | tag("idle") | tag("do_not_enter", from=0.5, to=1.0)
run = rig | animate(name="run", fps=30, loop=true) | run_cycle(speed=3.0, stride=1.0) | tag("turning", from=0.25, to=0.125)
strafe = rig | animate(name="strafe", duration=0.8, fps=30, loop=true) | strafe_pack() | tag("locomotion")
pack = pack_clips([idle_t, run, strafe, idle])
"#
    ))
    .unwrap();
    let anims = gltf["animations"].as_array().unwrap();
    assert_eq!(anims.len(), 7);
    let tags = |i: usize| anims[i]["extras"]["bonedry"]["tags"].clone();
    // The end of a whole-clip tag must reach the last key as the file stores it (f32),
    // or an engine reading "end excluded" drops the last frame.
    let last_key = |i: usize| {
        let input = anims[i]["samplers"][0]["input"].as_u64().unwrap() as usize;
        gltf["accessors"][input]["max"][0].as_f64().unwrap()
    };
    assert_eq!(
        tags(0),
        serde_json::json!([
            { "tag": "idle", "start": 0.0, "end": last_key(0) },
            { "tag": "do_not_enter", "start": 0.5, "end": 1.0 }
        ])
    );
    assert_eq!(
        tags(1),
        serde_json::json!([
            { "tag": "turning", "start": 0.25, "end": last_key(1) },
            { "tag": "turning", "start": 0.0, "end": 0.125 }
        ]),
        "a range across the loop seam is written as two ranges"
    );
    for i in 2..6 {
        assert_eq!(
            tags(i),
            serde_json::json!([{ "tag": "locomotion", "start": 0.0, "end": last_key(i) }]),
            "tag() on a pack covers every clip whole"
        );
    }
    assert!(anims[6].get("extras").is_none(), "an untagged clip gains no extras");
}

#[test]
fn a_tag_that_would_mean_nothing_is_refused() {
    for (stage, want) in [
        (r#"tag("dancing")"#, "unknown tag 'dancing'"),
        (r#"tag("turning", from=2.5)"#, "from=2.5 is outside"),
        (r#"tag("turning", from=-0.1)"#, "from=-0.1 is outside"),
        (r#"tag("turning", from=0.5, to=0.5)"#, "covers no time"),
        (r#"tag("turning", to=-1)"#, "to=-1 is before"),
        (r#"tag("turning", to=sqrt(-1))"#, "not a finite number"),
        (r#"tag("turning", start=0.2, end=0.6)"#, "takes one name"),
        (r#"tag("turning", 0.2, 0.6)"#, "takes one name"),
    ] {
        let err = eval_glb(&format!("{TAG_RIG}out = idle | {stage}\n")).unwrap_err();
        assert!(err.contains(want), "{stage}: {err}");
    }
    let one_shot = "slash = rig | animate(name=\"s\", duration=0.6, fps=30) | swing_attack() | tag(\"turning\", from=0.4, to=0.2)\n";
    let err = eval_glb(&format!("{TAG_RIG}{one_shot}")).unwrap_err();
    assert!(err.contains("does not loop"), "{err}");
    let err = eval_glb(&format!("{TAG_RIG}p = pack_clips([idle, idle]) | tag(\"idle\", from=0.1)\n")).unwrap_err();
    assert!(err.contains("before pack_clips()"), "{err}");
    let err = eval_glb(&format!("{TAG_RIG}p = rig | animate(name=\"a\") | tag(\"idle\")\n")).unwrap_err();
    assert!(err.contains("must follow"), "{err}");
}

/// Read accessor `i` of a `.glb` as f32 rows of `width`.
fn read_f32(glb: &[u8], gltf: &serde_json::Value, i: &serde_json::Value, width: usize) -> Vec<Vec<f32>> {
    let acc = &gltf["accessors"][i.as_u64().unwrap() as usize];
    let view = &gltf["bufferViews"][acc["bufferView"].as_u64().unwrap() as usize];
    let json_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let start = 28 + json_len + view["byteOffset"].as_u64().unwrap() as usize;
    let count = acc["count"].as_u64().unwrap() as usize;
    glb[start..start + count * width * 4]
        .chunks(4 * width)
        .map(|row| row.chunks(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect())
        .collect()
}

const FACE_SHAPES: [&str; 5] = ["eyeBlinkLeft", "eyeBlinkRight", "jawOpen", "mouthSmileLeft", "mouthSmileRight"];

const FACE: &str = r#"face(eyes=[(0.087, 0.05, 1.635), (0.087, -0.05, 1.635)], eye_size=(0.05, 0.03), mouth=(0.1, 0.0, 1.55), mouth_size=(0.06, 0.02))"#;

#[test]
fn marked_face_moves_only_the_face_and_follows_the_blink() {
    let script = format!(
        "rig = biped_rig(\"hero\", res=16, cor=false) | {FACE} | scale_rig(2.0)\n\
         clip = rig | animate(name=\"talk\", duration=1.0, fps=30, loop=true) | idle_breathe() \
         | blink_cycle(interval=1.0, duration=0.2, phase=0.9) | lip_sync(\"aaa\", at=0.3)\n"
    );
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let out = engine.eval_script(&script, false, &[PathBuf::from("out.glb")], None).unwrap();
    assert!(!format!("{:?}", out.lint).contains("FACE_NOT_MARKED"));
    let glb = engine.take_captured_outputs().remove(0).bytes;
    let gltf = parse_glb_json(&glb);

    let mesh_i = gltf["meshes"].as_array().unwrap().iter().position(|m| m.get("weights").is_some()).unwrap();
    let mesh = &gltf["meshes"][mesh_i];
    assert_eq!(mesh["extras"]["targetNames"], serde_json::json!(FACE_SHAPES));
    let prim = &mesh["primitives"][0];
    let rest = read_f32(&glb, &gltf, &prim["attributes"]["POSITION"], 3);
    for (t, name) in FACE_SHAPES.iter().enumerate() {
        let offsets = read_f32(&glb, &gltf, &prim["targets"][t]["POSITION"], 3);
        let moved: Vec<usize> = (0..rest.len()).filter(|&i| offsets[i].iter().any(|v| v.abs() > 1e-6)).collect();
        assert!(!moved.is_empty(), "{name} moves nothing");
        // glTF is Y-up; the figure is twice its usual size, so its head starts at 2.8 m.
        assert!(moved.iter().all(|&i| rest[i][1] > 2.8), "{name} moves something below the head");
        let normals = read_f32(&glb, &gltf, &prim["targets"][t]["NORMAL"], 3);
        assert_eq!(normals.len(), rest.len());
        assert!(normals.iter().any(|n| n.iter().any(|v| v.abs() > 1e-4)), "{name} leaves the light as it was");
    }
    // The left eye is on the character's left: +Y in BoneDry, -Z in glTF.
    let left = read_f32(&glb, &gltf, &prim["targets"][0]["POSITION"], 3);
    assert!((0..rest.len()).filter(|&i| left[i][1].abs() > 1e-6).all(|i| rest[i][2] < 0.0));
    // An eye's centre vertex drops to the lid line: 0.4 of the half opening, doubled by scale_rig.
    let blink = read_f32(&glb, &gltf, &prim["targets"][0]["POSITION"], 3);
    let drop = blink.iter().map(|o| o[1]).fold(0.0, f32::min);
    assert!((drop + 0.012).abs() < 0.0015, "blink lowers the eye's middle by {drop}");

    let anim = &gltf["animations"][0];
    let channel = anim["channels"].as_array().unwrap().iter().find(|c| c["target"]["path"] == "weights").unwrap();
    let node = channel["target"]["node"].as_u64().unwrap() as usize;
    assert_eq!(gltf["nodes"][node]["mesh"], mesh_i, "the weights drive the mesh with the shapes");
    let sampler = &anim["samplers"][channel["sampler"].as_u64().unwrap() as usize];
    let weights = read_f32(&glb, &gltf, &sampler["output"], 1);
    assert_eq!(weights.len(), 31 * 5);
    let peak = |t: usize| weights.iter().skip(t).step_by(5).map(|w| w[0]).fold(0.0, f32::max);
    assert!(peak(0) > 0.8 && peak(0) == peak(1), "blink {} and {}", peak(0), peak(1));
    assert!(peak(2) > 0.5 && peak(3) > 0.1 && peak(3) == peak(4), "jaw {} smile {}", peak(2), peak(3));
}

#[test]
fn an_unmarked_face_gets_no_shapes_and_a_warning() {
    let clip = r#"clip = rig | animate(name="b", duration=1.0, fps=30, loop=true) | idle_breathe() | blink_cycle(interval=0.5) | lip_sync("a")"#;
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let script = format!("rig = biped_rig(\"hero\", res=16, cor=false)\n{clip}\n");
    let out = engine.eval_script(&script, false, &[PathBuf::from("out.glb")], None).unwrap();
    let lint = format!("{:?}", out.lint);
    assert!(lint.contains("mark the eyes") && lint.contains("mark the mouth"), "got {lint}");
    let gltf = parse_glb_json(&engine.take_captured_outputs()[0].bytes);

    let eyes_only = r#"face(eyes=[(0.087, 0.05, 1.635)], eye_size=(0.05, 0.03))"#;
    let script = format!("rig = biped_rig(\"hero\", res=16, cor=false) | {eyes_only}\n{clip}\n");
    let lint = format!("{:?}", BoneDryEngine::new().eval_script(&script, false, &[], None).unwrap().lint);
    assert!(!lint.contains("mark the eyes") && lint.contains("mark the mouth"), "got {lint}");
    assert!(gltf["meshes"].as_array().unwrap().iter().all(|m| m.get("weights").is_none()));
}

#[test]
fn face_marks_that_miss_the_mesh_are_refused() {
    for (face, want) in [
        ("face()", "requires eyes"),
        ("face(eyes=[(0.1, 0.05, 1.6)])", "requires eye_size"),
        ("face(mouth=(0.1, 0, 1.55), mouth_size=(0.06, 0))", "above zero"),
        ("face(eyes=[(0.087, 0.05, 1.635), (0.9, 0, 1.6)], eye_size=(0.05, 0.03))", "no mesh vertex near eye 2"),
        ("face(mouth=(0.1, 0, 2.55), mouth_size=(0.06, 0.02))", "no mesh vertex below the mouth"),
    ] {
        let err = eval_glb(&format!("rig = biped_rig(\"h\", res=16, cor=false) | {face}\n")).unwrap_err();
        assert!(err.contains(want), "{face}: {err}");
    }
}

#[test]
fn a_travelling_walk_passes_the_foot_slide_check_and_carries_the_hips() {
    let script = r#"
rig = biped_rig("hero", res=16, cor=false)
walk = rig | animate(name="walk", fps=120, loop=true) | walk_cycle(stride=0.9, speed=1.2) | root_motion("extract")
"#;
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let out = engine.eval_script(script, false, &[PathBuf::from("out.glb")], None).unwrap();
    assert!(!format!("{:?}", out.lint).contains("FOOT_SLIDE"), "a planted foot stands still: {:?}", out.lint);
    let walk_2d = r#"
hero = biped_2d("hero")
walk = hero | animate(name="walk", duration=1.0, fps=60, loop=true) | walk_cycle() | root_motion("extract")
"#;
    let lint = BoneDryEngine::new().eval_script(walk_2d, false, &[], None).unwrap().lint;
    assert!(!format!("{lint:?}").contains("FOOT_SLIDE"), "2D: {lint:?}");
    // The dog's hind shins carry the foot tag, so the paw is the shin's far end (BONEDRY-0038).
    let dog = r#"
dog = quadruped_2d("dog")
walk = dog | animate(name="walk", duration=1.0, fps=30, loop=true) | walk_cycle(stride=0.5, speed=1.0)
"#;
    let lint = BoneDryEngine::new().eval_script(dog, false, &[], None).unwrap().lint;
    assert!(!format!("{lint:?}").contains("FOOT_SLIDE"), "2D dog: {lint:?}");

    let glb = engine.take_captured_outputs().remove(0).bytes;
    let gltf = parse_glb_json(&glb);
    let pelvis = gltf["nodes"].as_array().unwrap().iter().position(|n| n["name"] == "pelvis").unwrap();
    let anim = &gltf["animations"][0];
    let hips = anim["channels"].as_array().unwrap().iter()
        .find(|c| c["target"]["node"] == pelvis && c["target"]["path"] == "translation").unwrap();
    let sampler = &anim["samplers"][hips["sampler"].as_u64().unwrap() as usize];
    let keys = read_f32(&glb, &gltf, &sampler["output"], 3);
    let travel = keys.last().unwrap()[0] - keys[0][0];
    assert!((travel - 0.9).abs() < 1e-3, "one stride moves the hips {travel} m, not 0.9");
}

/// How far the pelvis goes, first key to last, in animation `anim`.
fn pelvis_travel(glb: &[u8], gltf: &serde_json::Value, anim: usize) -> [f32; 3] {
    let pelvis = gltf["nodes"].as_array().unwrap().iter().position(|n| n["name"] == "pelvis").unwrap();
    let anim = &gltf["animations"][anim];
    let hips = anim["channels"].as_array().unwrap().iter()
        .find(|c| c["target"]["node"] == pelvis && c["target"]["path"] == "translation").unwrap();
    let sampler = &anim["samplers"][hips["sampler"].as_u64().unwrap() as usize];
    let keys = read_f32(glb, gltf, &sampler["output"], 3);
    [0, 1, 2].map(|k| keys.last().unwrap()[k] - keys[0][k])
}

#[test]
fn a_turned_pack_faces_and_travels_along_gltf_z_in_every_clip() {
    let script = |last: &str| format!(
        "rig = biped_rig(\"hero\", res=16, cor=false) | {FACE}\n\
         idle = rig | animate(name=\"idle\", duration=1.0, fps=30, loop=true) | idle_breathe()\n\
         walk = rig | animate(name=\"walk\", fps=120, loop=true) | walk_cycle(stride=0.9, speed=1.2) | root_motion(\"extract\")\n\
         run = rig | animate(name=\"run\", fps=120, loop=true) | run_cycle(stride=1.25, speed=3.0) | root_motion(\"extract\")\n\
         pack = pack_clips([idle, walk, run]){last}\n"
    );
    let bytes = |script: &str| {
        let mut engine = BoneDryEngine::new();
        engine.memory_only = true;
        let out = engine.eval_script(script, false, &[PathBuf::from("out.glb")], None).unwrap();
        assert!(!format!("{:?}", out.lint).contains("FOOT_SLIDE"), "{:?}", out.lint);
        engine.take_captured_outputs().remove(0).bytes
    };
    let (plain, turned) = (bytes(&script("")), bytes(&script(" | turn(-90)")));
    let (g0, g1) = (parse_glb_json(&plain), parse_glb_json(&turned));

    for (anim, stride) in [(0, 0.0), (1, 0.9), (2, 1.25)] {
        let [x, _, z] = pelvis_travel(&turned, &g1, anim);
        assert!(x.abs() < 1e-3 && (z - stride).abs() < 1e-3, "clip {anim} travels ({x}, {z}), not {stride} along +Z");
    }
    // glTF +X becomes +Z in the vertices and face shapes themselves, not only in a parent node.
    let rows = |glb: &[u8], g: &serde_json::Value| {
        let prim = &g["meshes"].as_array().unwrap().iter().find(|m| m.get("weights").is_some()).unwrap()["primitives"][0];
        [&prim["attributes"]["POSITION"], &prim["attributes"]["NORMAL"], &prim["targets"][0]["POSITION"], &prim["targets"][2]["POSITION"]]
            .map(|a| read_f32(glb, g, a, 3))
    };
    for (a, b) in rows(&plain, &g0).iter().zip(rows(&turned, &g1)) {
        for (p, q) in a.iter().zip(&b) {
            let want = [-p[2], p[1], p[0]];
            assert!((0..3).all(|k| (want[k] - q[k]).abs() < 1e-5), "{p:?} turned to {q:?}");
        }
    }
    assert!(g1["nodes"][0].get("rotation").is_none(), "the root node carries no turn");
}

#[test]
fn root_motion_and_foot_lock_follow_the_clips_travel_direction() {
    for stages in ["root_motion(\"extract\")", "foot_lock()", "foot_lock() | root_motion(\"extract\")", "root_motion(\"extract\") | foot_lock()"] {
        let script = |forward: &str, last: &str| format!(
            "rig = biped_rig(\"hero\", res=16, cor=false){last}\n\
             walk = rig | animate(name=\"walk\", fps=120, loop=true) | walk_cycle(stride=0.9, speed=1.2, forward={forward}) | {stages}\n"
        );
        let run = |script: &str| {
            let mut engine = BoneDryEngine::new();
            engine.memory_only = true;
            let out = engine.eval_script(script, false, &[PathBuf::from("out.glb")], None).unwrap();
            assert!(!format!("{:?}", out.lint).contains("FOOT_SLIDE"), "{stages}: {:?}", out.lint);
            engine.take_captured_outputs().remove(0).bytes
        };
        let turned = run(&script("(0,-1,0)", " | turn(-90)"));
        let gltf = parse_glb_json(&turned);
        let [x, _, z] = pelvis_travel(&turned, &gltf, 0);
        let want = if stages.contains("extract") { 0.9 } else { 0.0 };
        assert!(x.abs() < 1e-3 && (z - want).abs() < 1e-3, "{stages}: travels ({x}, {z}), not {want} along +Z");
    }
}

#[test]
fn an_extracted_strafe_pack_travels_the_way_each_clip_is_named() {
    let script = "rig = biped_rig(\"hero\", res=16, cor=false)\n\
         strafe = rig | animate(name=\"strafe\", fps=120, loop=true) | strafe_pack(stride=0.9, speed=1.2) | root_motion(\"extract\") | turn(-90)\n";
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let out = engine.eval_script(script, false, &[PathBuf::from("out.glb")], None).unwrap();
    assert!(!format!("{:?}", out.lint).contains("FOOT_SLIDE"), "{:?}", out.lint);
    let glb = engine.take_captured_outputs().remove(0).bytes;
    let gltf = parse_glb_json(&glb);
    // Facing glTF +Z puts the character's left on +X.
    for (anim, name, want) in [(0, "strafe_fwd", [0.0, 0.9]), (1, "strafe_back", [0.0, -0.9]), (2, "strafe_left", [0.9, 0.0]), (3, "strafe_right", [-0.9, 0.0])] {
        assert_eq!(gltf["animations"][anim]["name"], name);
        let [x, _, z] = pelvis_travel(&glb, &gltf, anim);
        assert!((x - want[0]).abs() < 1e-3 && (z - want[1]).abs() < 1e-3, "{name} travels ({x}, {z}), not {want:?}");
    }
}

#[test]
fn turn_refuses_a_missing_angle_or_input() {
    for (script, want) in [
        ("rig = biped_rig(\"h\", res=16, cor=false) | turn()\n", "requires yaw in degrees"),
        ("a = assembly() | part_box(\"b\", size=(1,1,1)) | turn(90)\n", "requires a 3D rig or clip"),
    ] {
        let err = eval_glb(script).unwrap_err();
        assert!(err.contains(want), "{err}");
    }
}

/// A rig made twice as large is the rig its script gives with every length doubled (BONEDRY-0051).
#[test]
fn a_scaled_rig_is_the_rig_built_at_that_size() {
    let script = r#"
rig = assembly() | part_box("base", size=(@0.4,@0.4,@0.1)) | part_box("arm", size=(@0.05,@0.06,@0.3), at=(@0.1,0,@0.2))
  | part_box("slide", size=(@0.05,@0.05,@0.1), at=(@0.1,0,@0.4)) | rig_from_parts(root="base")
  | joint("turn", parent="base", child="arm", type="hinge", anchor=(@0.1,0,@0.05), axis=(0,1,0), range=(-90,90))
  | joint("push", parent="arm", child="slide", type="slider", anchor=(@0.1,0,@0.35), axis=(0,0,1), range=(@-0.05,@0.05))
  | loop_connect("c", a="base", b="slide", at=(@0.1,0,@0.2)) | tendon("t", via=[("base",(@0.1,0,0)),("slide",(@0.1,0,@0.4))])
  | socket("grip", parent="arm", at=(0,0,@0.1)) | gear_couple("rack", master="turn", slave="push", ratio=@0.02, phase=@0.01)
"#;
    let build = |scale: f64| {
        let mut sized = script.split('@');
        let mut text = sized.next().unwrap().to_string();
        for part in sized {
            let end = part.find(|c: char| !matches!(c, '0'..='9' | '.' | '-')).unwrap();
            text += &format!("{}{}", part[..end].parse::<f64>().unwrap() * scale, &part[end..]);
        }
        let mut engine = BoneDryEngine::new_in_memory();
        engine.eval_script(&text, false, &[], None).expect(&text);
        let mut rig = engine.store.current.rig.as_deref().unwrap().clone();
        rig.links[1].collision_hulls = vec![rig.links[1].mesh.clone().unwrap()];
        rig.links[1].lod_meshes = vec![(1, rig.links[1].mesh.clone().unwrap())];
        for j in &mut rig.joints {
            (j.max_torque, j.damping, j.armature) = (Some(1.0), 1.0, 1.0);
        }
        rig.actuators = [0, 1].map(|j| ActuatorSpec { name: "motor".into(), joint: rig.joints[j].id, gear: 1.0, ctrl_range: None, kp: 1.0 }).into();
        for e in &mut rig.equalities {
            if let EqualityConstraint::Connect { compliance, .. } = e {
                *compliance = 1.0;
            }
        }
        rig.pistons = vec![PistonSpec {
            name: "ram".into(), base_link: LinkId(0), base_anchor: Vec3::X * scale, target_link: LinkId(1), target_anchor: Vec3::Y * scale,
            cylinder_link: LinkId(1), rod_link: LinkId(2), stroke_range: (0.1 * scale, 0.2 * scale), compliance: 1.0,
        }];
        (rig.tendons[0].stiffness, rig.tendons[0].damping) = (1.0, 1.0);
        rig
    };
    fn same(at: &str, a: &serde_json::Value, b: &serde_json::Value) {
        use serde_json::Value::{Array, Number, Object};
        // How strong a joint, tendon or thread is, no length in the script says.
        let strength = ["damping", "armature", "stiffness", "thickness", "max_torque", "kp", "compliance"].iter().any(|s| at.ends_with(s));
        match (a, b) {
            (Array(x), Array(y)) => {
                assert_eq!(x.len(), y.len(), "{at}");
                x.iter().zip(y).enumerate().for_each(|(i, (x, y))| same(&format!("{at}/{i}"), x, y));
            }
            (Object(x), Object(y)) => {
                assert_eq!(x.len(), y.len(), "{at}");
                x.iter().for_each(|(k, v)| same(&format!("{at}/{k}"), v, &y[k]));
            }
            (Number(x), Number(y)) if !strength => {
                let (x, y) = (x.as_f64().unwrap(), y.as_f64().unwrap());
                assert!((x - y).abs() <= 1e-6 * (1.0 + x.abs()), "{at}: {x} is not {y}");
            }
            _ => assert!(strength || a == b, "{at}: {a} is not {b}"),
        }
    }
    let (mut scaled, built) = (build(1.0), build(2.0));
    scaled.scale_by(2.0);
    // A cape hangs a fixed distance off its bone, so it is compared with itself.
    let mut caped = BoneDryEngine::new_in_memory();
    caped.eval_script("r = biped_rig(\"hero\", res=16, cor=false) | cloth_cape() | groom_curves()\ns = r | scale_rig(2.0)", false, &[], None).unwrap();
    let big = caped.store.current.rig.as_deref().unwrap().clone();
    caped.eval_script("r = biped_rig(\"hero\", res=16, cor=false) | cloth_cape() | groom_curves()", false, &[], None).unwrap();
    let small = caped.store.current.rig.as_deref().unwrap();
    let points = |r: &bonedry_core::RigGraph| {
        let (cape, hair) = (&r.cloths[0], &r.grooms[0]);
        let pins = cape.pins.iter().map(|p| p.local_offset);
        cape.rest_positions.iter().copied().chain(pins).chain(hair.guide_rest_cvs.iter().flatten().copied()).collect::<Vec<_>>()
    };
    assert!(points(small).iter().zip(points(&big)).all(|(a, b)| (*a * 2.0 - b).length() < 1e-9));
    same("rig", &serde_json::to_value(&scaled).unwrap(), &serde_json::to_value(&built).unwrap());
    for (a, b) in scaled.links.iter().zip(&built.links) {
        let shapes = |l: &bonedry_core::Link| {
            let all = l.mesh.iter().chain(&l.collision_hulls).chain(l.lod_meshes.iter().map(|(_, m)| m));
            all.flat_map(|m| m.positions.clone()).collect::<Vec<_>>()
        };
        let (a, b) = (shapes(a), shapes(b));
        assert!(a.len() == b.len() && a.iter().zip(&b).all(|(p, q)| (*p - *q).length() < 1e-6));
    }
    // Eight times the weight, on levers twice as long, falling for √2 times as long.
    let (turn, push, cord, time) = (&scaled.joints[0], &scaled.joints[1], &scaled.tendons[0], 2f64.sqrt());
    let EqualityConstraint::Connect { compliance: pin, .. } = &scaled.equalities[0] else { panic!("the loop comes first") };
    for (what, is, want) in [
        ("a hinge's torque", turn.max_torque.unwrap(), 16.0), ("a hinge's damping", turn.damping, 16.0 * time), ("a hinge's armature", turn.armature, 32.0),
        ("a slider's force", push.max_torque.unwrap(), 8.0), ("a slider's damping", push.damping, 4.0 * time), ("a slider's armature", push.armature, 8.0),
        ("a hinge motor", scaled.actuators[0].kp, 16.0), ("a slider motor", scaled.actuators[1].kp, 4.0),
        ("a tendon's stiffness", cord.stiffness, 4.0), ("a tendon's damping", cord.damping, 4.0 * time),
        ("a pin's give", *pin, 0.25), ("a piston's give", scaled.pistons[0].compliance, 0.25),
    ] {
        assert!((is - want).abs() < 1e-9, "{what} is {is} times as large, not {want}");
    }
}

/// A crouch bends a pair of legs, so a rig without one is refused (BONEDRY-0072).
#[test]
fn crouch_walk_refuses_a_rig_without_two_legs() {
    let err = eval_glb("q = quadruped_rig(\"wolf\") | animate(name=\"c\", duration=1.0, fps=30) | crouch_walk()\n").unwrap_err();
    assert!(err.contains("leg_L"), "{err}");
}
