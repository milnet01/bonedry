//! Broken or hostile files and extreme script values give an error, never a crash, and a name read
//! from a file cannot add code or markup to an export. The release build aborts on a panic, so a
//! panic here is a dead server.

use bonedry_cli::BoneDryEngine;
use bonedry_core::d2::{parse_svg_str, triangulate_polygon_refined, SvgImportOptions};
use bonedry_core::{Clip, Clip2D, LinkId, RigGraph, Vec2, Vec3};
use bonedry_export::{import_bvh_str, import_glb_animated_bytes, import_glb_bytes, BvhImportOptions};
use bonedry_motion::PolicyMlp;
use std::path::PathBuf;

fn glb(json: &str, bin: &[u8]) -> Vec<u8> {
    let mut json = json.as_bytes().to_vec();
    json.resize(json.len().next_multiple_of(4), b' ');
    let mut out = b"glTF".to_vec();
    out.extend(2u32.to_le_bytes());
    out.extend(((28 + json.len() + bin.len()) as u32).to_le_bytes());
    for (kind, data) in [(0x4E4F_534Au32, &json[..]), (0x004E_4942, bin)] {
        out.extend((data.len() as u32).to_le_bytes());
        out.extend(kind.to_le_bytes());
        out.extend(data);
    }
    out
}

/// A one-triangle mesh on a node called `name`; `count` and the last of its three indices are the caller's.
fn triangle(name: &str, count: u64, last: u16) -> Vec<u8> {
    let mut bin: Vec<u8> = [0.0f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0].iter().flat_map(|v| v.to_le_bytes()).collect();
    bin.extend([0u16, 1, last, 0].iter().flat_map(|v| v.to_le_bytes()));
    let json = serde_json::json!({
        "nodes": [{"name": name, "mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 1}]}],
        "accessors": [
            {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
            {"bufferView": 1, "componentType": 5123, "count": count, "type": "SCALAR"}
        ],
        "bufferViews": [{"byteOffset": 0}, {"byteOffset": 36}]
    });
    glb(&json.to_string(), &bin)
}

fn run_script(script: &str, out: &str) -> Result<String, String> {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(script, false, &[PathBuf::from(out)], None)?;
    let made = engine.take_captured_outputs();
    let art = made.iter().find(|a| a.path == PathBuf::from(out)).ok_or("nothing exported")?;
    Ok(String::from_utf8_lossy(&art.bytes).into_owned())
}

#[test]
fn a_broken_glb_is_refused() {
    let loads = |b: &[u8]| import_glb_bytes(b).map(|p| p[0].name.clone());
    assert_eq!(loads(&triangle("part", 3, 2)).as_deref(), Ok("part"));
    assert_eq!(loads(&triangle("臂部", 3, 2)).as_deref(), Ok("臂部"));
    assert!(loads(&triangle("part", 3, 9)).unwrap_err().contains("vertex index 9"));
    assert!(loads(&triangle("part", 1 << 62, 2)).unwrap_err().contains("more than the file holds"));

    let looped = glb(r#"{"scenes":[{"nodes":[0]}],"nodes":[{"children":[0]}]}"#, &[]);
    let shared = glb(r#"{"scenes":[{"nodes":[0]}],"nodes":[{"children":[1,1]},{}]}"#, &[]);
    for file in [&looped, &shared] {
        assert!(import_glb_bytes(file).unwrap_err().contains("must form a tree"));
    }
    assert!(import_glb_animated_bytes(&looped).unwrap_err().contains("must form a tree"));
    let ring = glb(r#"{"nodes":[{"children":[1]},{"children":[0]}]}"#, &[]);
    assert!(import_glb_bytes(&ring).unwrap_err().contains("must form a tree"));
}

#[test]
fn a_broken_animation_is_refused() {
    let animated_by = |nodes: usize, times: [f32; 2], moves: usize, channels: usize| {
        let mut bin: Vec<u8> = times.iter().flat_map(|t| t.to_le_bytes()).collect();
        bin.resize(8 + 12 * moves, 0);
        let json = serde_json::json!({
            "nodes": vec![serde_json::json!({}); nodes],
            "animations": [{
                "samplers": [{"input": 0, "output": 1}],
                "channels": vec![serde_json::json!({"sampler": 0, "target": {"node": 0, "path": "translation"}}); channels]
            }],
            "accessors": [
                {"bufferView": 0, "componentType": 5126, "count": 2, "type": "SCALAR"},
                {"bufferView": 1, "componentType": 5126, "count": moves, "type": "VEC3"}
            ],
            "bufferViews": [{"byteOffset": 0}, {"byteOffset": 8}]
        });
        import_glb_animated_bytes(&glb(&json.to_string(), &bin)).map(|(_, clips)| clips[0].num_frames())
    };
    let animated = |nodes, times, moves| animated_by(nodes, times, moves, 1);
    // Many channels that share one block of keys.
    assert!(animated_by(3, [0.0, 1.0], 250_000, 130).unwrap_err().contains("keys and values"));
    assert!(animated_by(3, [0.0, 3000.0], 2, 1000).unwrap_err().contains("samples"));
    assert_eq!(animated(3, [0.0, 1.0], 2), Ok(31));
    assert_eq!(animated(3, [0.0, 1.0], 1), Ok(31));
    assert!(animated(3, [f32::NAN, 1.0], 1).unwrap_err().contains("key time"));
    assert!(animated(3, [0.0, f32::INFINITY], 1).unwrap_err().contains("key time"));
    assert!(animated(10_000, [0.0, 3334.0], 2).unwrap_err().contains("limit"));
}

#[test]
fn an_angle_of_any_size_is_wrapped() {
    use bonedry_core::d2::{angle_diff, wrap_angle_pi};
    use std::f64::consts::PI;
    assert!(wrap_angle_pi(-1e300).abs() <= PI && wrap_angle_pi(f64::INFINITY).is_nan());
    assert!((wrap_angle_pi(3.0 * PI) - PI).abs() < 1e-9 && (angle_diff(3.0, -3.0) - (2.0 * PI - 6.0)).abs() < 1e-9);
}

#[test]
fn a_2d_rig_without_bones_is_not_exported() {
    for out in ["x.spine.json", "x.puffer2d.py", "x.svg", "x.godot2d.tscn"] {
        assert!(run_script("r = skeleton_2d(\"s\")", out).unwrap_err().contains("no bones"), "{out}");
    }
}

#[test]
fn a_very_deep_skeleton_loads() {
    // Each node's parent comes after it, so the first one sits at the bottom of the chain.
    let nodes: Vec<_> = (0..20_000).map(|i| if i == 0 { serde_json::json!({}) } else { serde_json::json!({"children": [i - 1]}) }).collect();
    let (rig, _) = import_glb_animated_bytes(&glb(&serde_json::json!({ "nodes": nodes }).to_string(), &[])).unwrap();
    assert_eq!(rig.links.len(), 20_000);
}

#[test]
fn a_bvh_with_a_false_frame_count_is_refused() {
    let bvh = |channels: &str, frames: &str| {
        let text = format!("HIERARCHY ROOT hips {{ OFFSET 0 0 0 {channels} End Site {{ OFFSET 0 1 0 }} }} MOTION Frames: {frames} Frame Time: 0.03 1 2 3 4 5 6");
        import_bvh_str(&text, "clip", BvhImportOptions::default()).map(|(_, c)| c.num_frames())
    };
    let three = "CHANNELS 3 Xposition Yposition Zposition";
    assert!(bvh(three, "2").is_ok());
    assert!(bvh(three, "1000000000000").unwrap_err().contains("motion values"));
    assert!(bvh("CHANNELS 0", "1000000000000").unwrap_err().contains("motion values"));
    assert!(bvh("CHANNELS 1000000000000000 Xposition", "1").is_err());
}

#[test]
fn a_broken_svg_or_a_tiny_refine_does_no_harm() {
    let parts = |attrs: &str| parse_svg_str(&format!("<svg><rect {attrs} width='10' height='10'/></svg>"), &SvgImportOptions::default()).unwrap();
    assert_eq!(parts("fill='#€'").len(), 1);
    assert_eq!(parts("fill='#aébcd'").len(), 1);
    assert_eq!(parts(r#"id='x" onload="run()'"#)[0].name, "x_ onload=_run()");

    let square = |at: f64, side: f64| [(0.0, 0.0), (side, 0.0), (side, side), (0.0, side)].map(|(x, y)| Vec2::new(at + x, at + y));
    for (at, side, edge) in [(0.0, 1e12, 0.06), (0.0, 1.0, 0.0), (1e20, 1e5, 0.1)] {
        let (points, _) = triangulate_polygon_refined(&square(at, side), edge);
        assert!(points.len() <= 8300, "{} points", points.len());
    }
}

#[test]
fn a_policy_whose_sizes_do_not_fit_is_refused() {
    let policy = |obs: usize, act: usize, i: usize, o: usize, weights: usize| {
        let weights = vec![0.0; weights];
        let layer = serde_json::json!({"in_dim": i, "out_dim": o, "weights": weights, "bias": [], "activation": "tanh"});
        PolicyMlp::from_json_str(&serde_json::json!({"format": "bdpol", "obs_dim": obs, "act_dim": act, "layers": [layer]}).to_string())
    };
    assert_eq!(policy(3, 2, 3, 2, 6).unwrap().infer(&[1.0; 3]).len(), 2);
    for (obs, act, i, o, w) in [(3, 2, 3, 2, 0), (3, 2, 4, 2, 8), (3, 1, 3, 2, 6), (1 << 32, 0, 1 << 32, 0, 0), (0, 1 << 50, 0, 1 << 50, 0)] {
        assert!(policy(obs, act, i, o, w).is_err(), "{obs} {act} {i} {o} {w}");
    }
}

#[test]
fn extreme_script_values_are_refused() {
    let bones = "skeleton(\"s\") | bone(\"a\", head=(0,0,0), tail=(0,0,1))";
    let policy = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/policies/forma_arm_reach_ppo.bdpol.json");
    let two = "assembly() | part_box(\"a\", size=(1,1,1)) | part_box(\"b\", size=(1,1,1), at=(0,0,2)) | rig_from_parts(root=\"a\")";
    for (script, why) in [
        (format!("c = {bones} | animate(duration=1000000000000, fps=30)"), "limit"),
        ("g = assembly() | part_gear(\"g\", teeth=1000000000000000, module=0.01)".into(), "limit"),
        (format!("r = {two} | joint(\"j\", parent=\"a\", child=\"b\", range=(90, -90))"), "lower limit"),
        (format!("r = {two} | joint(\"j\", parent=\"a\", child=\"b\", type=\"slider\", range=(1, -1))"), "lower limit"),
        (format!("r = {two} | joint(\"j\", parent=\"a\", child=\"b\", type=\"ball\", twist=(9, -9))"), "lower limit"),
        ("r = skeleton(\"s\") | socket(\"x\")".into(), "no bones"),
        ("r = skeleton(\"s\") | animate(duration=1)".into(), "no bones"),
        ("r = skeleton_2d(\"s\") | socket(\"x\")".into(), "no bones"),
        ("r = skeleton_2d(\"s\") | animate(duration=1)".into(), "no bones"),
        ("r = skeleton(\"s\") | cloth_cape()".into(), "no bones"),
        ("r = skeleton(\"s\") | cloth_skirt()".into(), "no bones"),
        ("r = skeleton(\"s\") | cloth_panel()".into(), "no bones"),
        ("r = skeleton(\"s\") | cloth_hair()".into(), "no bones"),
        ("r = skeleton(\"s\") | groom_curves()".into(), "no bones"),
        (format!("c = {bones} | animate(duration=1) | idle_breathe()\ne = skeleton(\"e\")\nr = e | retarget(\"c\")"), "no bones"),
        (format!("r = {bones} | cloth_cape(cols=1000000, rows=1000000)"), "limit"),
        (format!("r = {bones} | cloth_hair(rows=1000000000000)"), "limit"),
        ("r = biped_2d(\"s\") | cloth_cape(cols=1000000, rows=1000000)".into(), "limit"),
        (format!("c = {bones} | cloth_cape(cols=200, rows=200) | animate(duration=1600, fps=60) | cloth_sim()"), "limit"),
        ("c = biped_2d(\"s\") | cloth_cape(cols=200, rows=200) | animate(duration=1600, fps=60) | cloth_sim()".into(), "limit"),
        ("c = biped_2d(\"s\") | cloth_cape(cols=200, rows=200) | animate(duration=90000, fps=0.001)".into(), "limit"),
        ("c = biped_2d(\"s\") | animate(duration=10000000, fps=0)".into(), "limit"),
        ("r = biped_2d(\"s\") | animate(duration=90000, fps=0) | simulate_2d(substeps=1000, iterations=1000)".into(), "limit"),
        (format!("r = {bones} | groom_curves(strands=1000000000000)"), "limit"),
        (format!("r = {bones} | groom_curves(cvs=1000000000000)"), "limit"),
        ("r = rope_3d(\"r\", segments=1000000000000)".into(), "limit"),
        ("r = rope_2d(\"r\", segments=1000000000000)".into(), "limit"),
        ("r = biped_2d(\"s\") | animate(duration=600) | simulate_2d(substeps=1000, iterations=1000)".into(), "limit"),
        ("r = biped_2d(\"s\") | animate(duration=1) | simulate_2d(substeps=1000000000000000)".into(), "limit"),
        ("r = biped_2d(\"s\") | animate(duration=1) | simulate_2d(iterations=1000000000000000)".into(), "limit"),
        (format!("c = {bones} | animate(duration=1) | idle_breathe() | policy_blend(\"{policy}\", duration=1000000000000)"), "limit"),
        ("r = skeleton(\"a\rimport os\") | bone(\"a\", head=(0,0,0), tail=(0,0,1))".into(), "control character"),
    ] {
        let got = run_script(&script, "x.glb").expect_err(&script);
        assert!(got.contains(why), "{script}: {got}");
    }
    let clip = bonedry_core::Clip::new("long", 1e12, 60.0, false);
    assert!(clip.num_frames() <= 100_001 && clip.duration == 1e12);
}

/// Every clip of a pack carries the cape's movement (BONEDRY-0046).
#[test]
fn a_packed_clip_moves_the_cape() {
    let script = r#"
bare = biped_rig("hero", res=16, cor=false)
idle = bare | animate(name="idle", duration=0.5, fps=20) | idle_breathe()
run = bare | cloth_cape("cape") | animate(name="run", duration=0.5, fps=20) | run_cycle() | pack_clips(["idle"])
"#;
    let mut engine = BoneDryEngine::new_in_memory();
    engine.eval_script(script, false, &[], None).unwrap();
    let clip = &engine.store.current.clips["run"];
    assert_eq!([clip.cloth_tracks.len(), clip.packed_clips[0].cloth_tracks.len()], [1, 1]);
}

/// The bone that holds the others is the root, wherever the file lists it (BONEDRY-0049).
#[test]
fn a_glb_that_lists_its_root_last_keeps_its_skeleton() {
    let nodes = serde_json::json!([
        { "name": "hand" }, { "name": "arm", "children": [0] }, { "name": "lamp" }, { "name": "hips", "children": [1] }
    ]);
    let (rig, _) = import_glb_animated_bytes(&glb(&serde_json::json!({ "nodes": nodes }).to_string(), &[])).unwrap();
    assert_eq!(rig.links[rig.root.0].name, "hips");
    assert_eq!(rig.partition_spanning_tree().0.len(), 2);
    assert!(rig.joints.iter().all(|j| !j.is_loop_closure));
}

/// A clip goes when the rig it moves is replaced, so nothing looks up its bones in the new one (BONEDRY-0045).
#[test]
fn a_new_rig_drops_the_old_clip() {
    let chain = |name: &str, last: &str| format!("skeleton(\"{name}\") | bone(\"a\", head=(0,0,0), tail=(0,0,1)) | bone(\"{last}\", parent=\"a\", head=(0,0,1), tail=(0,0,2))");
    let hero = format!("c = {} | animate(duration=1) | idle_breathe()", chain("hero", "b"));
    let hero_2d = "c = biped_2d(\"hero\") | animate(duration=1) | idle_breathe()";
    let other = "r = skeleton(\"other\") | bone(\"z\", head=(0,0,0), tail=(0,0,1))";
    for (first, then, kept) in [
        (hero.as_str(), other.to_string(), false),
        (&hero, format!("r = {}", chain("hero", "c")), false),
        (&hero, format!("{other} | animate(duration=1)"), false),
        (&hero, format!("r = {}", chain("other", "b")), false),
        (&hero, format!("r = {} | turn(90)", chain("hero", "b")), false),
        (&hero, format!("r = {} | bake_twist_bones(limb=\"b\")", chain("hero", "b")), false),
        (&hero, format!("r = {}", chain("hero", "b")), true),
        (hero_2d, "r = skeleton_2d(\"other\") | bone(\"z\", head=(0,0), tail=(0,1))".into(), false),
        (hero_2d, "r = biped_2d(\"hero\")".into(), true),
    ] {
        let mut engine = BoneDryEngine::new_in_memory();
        engine.memory_only = true;
        engine.eval_script(first, false, &[], None).unwrap();
        engine.eval_script(&then, false, &[PathBuf::from("x.png")], None).expect(&then);
        let now = &engine.store.current;
        assert_eq!(now.active_clip.is_some() || now.active_clip_2d.is_some(), kept, "{then}");
    }
}

#[test]
fn a_name_cannot_put_code_in_a_python_export() {
    let evil = "x'''+boom()+r'''";
    let script = format!(
        "r = assembly() | part_box(\"a\", size=(1,1,1)) | part_box(\"{evil}\", size=(1,1,1), at=(0,0,2)) \
         | rig_from_parts(root=\"a\") | joint(\"j\", parent=\"a\", child=\"{evil}\", range=(-90, 90))"
    );
    let py = run_script(&script, "x.puffer.py").unwrap();
    let line = py.lines().find(|l| l.starts_with("RIG_SPEC_JSON = ")).unwrap();
    // One quoted string, holding the name as text.
    let spec: String = serde_json::from_str(line.trim_start_matches("RIG_SPEC_JSON = ")).expect(line);
    assert!(spec.contains(evil) && serde_json::from_str::<serde_json::Value>(&spec).is_ok());
    // And a name read from a file loses what could end a string, a tag or a line.
    let parts = import_glb_bytes(&triangle("a\"]\n<b\\", 3, 2)).unwrap();
    assert_eq!(parts[0].name, "a_]__b_");
}

#[test]
fn a_godot_scene_puts_its_resources_before_its_nodes() {
    let script = r#"
h = biped_2d("h", height=1.7)
a = h | animate(name="a", duration=0.6, fps=30, loop=false) | swing_attack(arm="right")
b = h | animate(name="b", duration=0.6, fps=30, loop=true) | run_cycle(speed=3.2)
p = pack_clips([a, b]) | state_machine(name="SM", entry="a", transitions=[("a", "b", 0.1, "go")])
"#;
    let scene = run_script(script, "x.godot2d.tscn").unwrap();
    let (last, first) = (scene.rfind("[sub_resource").unwrap(), scene.find("[node").unwrap());
    assert!(last < first, "a sub-resource stands after the first node");
    assert_eq!(scene.matches("id=\"StateMachine_1\"").count(), 1);
    assert!(scene.contains("tree_root = SubResource(\"StateMachine_1\")"));
}

/// MuJoCo refuses a file that names a body, joint, site or mesh it does not hold (BONEDRY-0048).
#[test]
fn a_mujoco_file_names_only_what_it_holds() {
    let boxes = r#"r = assembly() | part_box("a", size=(0.2,0.2,0.2)) | part_box("b", size=(0.2,0.2,0.2), at=(0,0,0.6)) | part_box("c", size=(0.1,0.1,0.1), at=(0.6,0,0.6))
  | rig_from_parts(root="a") | joint("j", parent="a", child="b", range=(-20, 20))"#;
    let of = |more: &str| run_script(&format!("{boxes}{more}\n"), "x.mjcf").unwrap();
    let piston = of(r#" | piston("p", base="a", target="b", base_anchor=(0.1,0,0), target_anchor=(0.1,0,0), stroke=(0.3, 0.9))"#);
    let loose = of(r#" | loop_connect("pin", a="b", b="c", at=(0.3,0,0.6)) | tendon("t", via=[("b", (0,0,0)), ("c", (0,0,0))])"#);
    let ring = of(r#" | joint("k", parent="b", child="c") | joint("back", parent="a", child="c") | gear_couple("g", master="j", slave="k", ratio=2)"#);
    let two = run_script("a = biped_rig(\"a\", res=12) | animate(name=\"i\", duration=0.2, fps=10, loop=false) | idle_breathe()\nb = biped_rig(\"b\", res=12) | animate(name=\"i\", duration=0.2, fps=10, loop=false) | idle_breathe()\np = pair_scene(a, b, name=\"p\")\n", "x.mjcf").unwrap();
    for (what, xml) in [("piston", &piston), ("loose part", &loose), ("ring", &ring), ("two figures", &two)] {
        let held = |tags: &[&str], name: &str| tags.iter().any(|t| xml.contains(&format!("<{t} name=\"{name}\"")));
        for line in xml.lines().filter(|l| !l.contains("<!--")) {
            let words: Vec<&str> = line.split('"').collect();
            for pair in words.chunks_exact(2) {
                let tags: &[&str] = match pair[0].rsplit(' ').next().unwrap() {
                    "body1=" | "body2=" => &["body"],
                    "joint=" | "joint1=" | "joint2=" => &["joint"],
                    "site=" => &["site"],
                    "mesh=" => &["mesh"],
                    _ => continue,
                };
                assert!(held(tags, pair[1]), "{what}: '{}' is not in the file: {line}", pair[1]);
            }
        }
    }
    // The piston's two halves slide in each other, and hold on to both parts.
    assert!(piston.contains("<body name=\"p_cyl\"") && piston.contains("<body name=\"p_rod\"") && piston.contains("type=\"slide\""));
    assert!(piston.contains("<connect name=\"p\" body1=\"p_rod\" body2=\"b\""));
    // A part held only by a pin can move; what cannot be driven is said.
    assert!(loose.contains("<body name=\"c\"") && loose.contains("<freejoint"));
    assert!(ring.contains("<!-- gear 'g' left out") && !ring.contains("joint=\"k\""));
    assert!(two.contains("<body name=\"b_head\"") || two.contains("<body name=\"B_head\""), "the second figure is missing");
}

/// Two figures in one scene have no loops, and a joint of the second one moves it.
#[test]
fn a_second_figure_is_a_tree_of_its_own() {
    use bonedry_core::*;
    let mut rig = RigGraph::new("two");
    let part = |name: &str, x: f64| bonedry_bind::PartInput { name: name.into(), mesh: std::sync::Arc::new(TriMesh::make_box(name, 0.1, 0.1, 0.1)), rest_world: Transform::from_pos(Vec3::new(x, 0.0, 0.0)), tags: vec![] };
    rig.links = bonedry_bind::bind_rigid_assembly("two", &[part("a", 0.0), part("b", 1.0), part("c", 2.0), part("d", 3.0)], Some("a"), 1000.0).unwrap().links;
    let hinge = JointKind::Hinge { axis: Vec3::Y, range: None };
    rig.add_joint_world("ab", LinkId(0), LinkId(1), hinge.clone(), Vec3::new(0.5, 0.0, 0.0), Vec3::Y, 0.1);
    rig.add_joint_world("cd", LinkId(2), LinkId(3), hinge, Vec3::new(2.5, 0.0, 0.0), Vec3::Y, 0.1);
    let (tree, loops) = rig.partition_spanning_tree();
    assert_eq!((tree.len(), loops.len()), (2, 0));
    let poses = bonedry_solve::evaluate_fk_chain(&rig, &[0.0, std::f64::consts::FRAC_PI_2]);
    assert!((poses[2].pos - rig.links[2].rest_world.pos).length() < 1e-12);
    assert!((poses[3].pos - Vec3::new(2.5, 0.0, -0.5)).length() < 1e-9, "{:?}", poses[3].pos);

    let mut flat = Rig2D::new("two");
    for (name, x, parent) in [("a", 0.0, None), ("b", 1.0, Some(LinkId(0))), ("c", 2.0, None), ("d", 3.0, Some(LinkId(2)))] {
        flat.add_bone_world(name, parent, Vec2::new(x, 0.0), Vec2::new(x + 1.0, 0.0), 0, None);
    }
    assert_eq!(flat.partition_spanning_tree().1.len(), 0);
    let turned = bonedry_solve::evaluate_fk_2d(&flat, None, &[(JointId(1), 1.0)].into_iter().collect());
    assert!((turned[3].rot.angle() - 1.0).abs() < 1e-9);
    // Its bones hang together in Godot too.
    assert!(bonedry_godot::emit_godot2d_tscn(&flat, None).contains("parent=\"Skeleton2D/c\""));
}

/// Parts joined in a ring that the root is no part of, and a part joined to itself (BONEDRY-0089).
#[test]
fn a_ring_of_joints_ends_somewhere() {
    let solid = |joints: &str| {
        let part = |n: &str, x: f64| format!("| part_box(\"{n}\", size=(0.1, 0.1, 0.1), at=({x}, 0, 1)) ");
        format!("r = assembly() {}{}{}{}| rig_from_parts(root=\"base\") {joints}| animate(duration=0.5, fps=10) | dodge_roll()", part("base", 0.0), part("a", 1.0), part("b", 2.0), part("c", 3.0))
    };
    let flat = |joints: &str| {
        let part = |n: &str, x: f64| format!("| part_rect(\"{n}\", size=(0.1, 0.1), at=({x}, 1)) ");
        format!("r = assembly_2d() {}{}{}{}| rig_2d(root=\"base\") {joints}| animate(duration=0.5, fps=10) | dodge_roll()", part("base", 0.0), part("a", 1.0), part("b", 2.0), part("c", 3.0))
    };
    let joint = |p: &str, c: &str| format!("| joint(\"{p}{c}\", parent=\"{p}\", child=\"{c}\") ");
    let ring = joint("a", "b") + &joint("b", "c") + &joint("c", "a");
    for joints in [ring, joint("a", "a")] {
        run_script(&solid(&joints), "x.glb").unwrap();
        run_script(&flat(&joints), "x.svg").unwrap();
    }
}

/// Small files that ask for much, and a depth no program stack holds (BONEDRY-0104).
#[test]
fn a_file_cannot_use_up_the_memory_the_stack_or_the_day() {
    // 40,000 meshes of the same 1,000 points.
    let primitive = serde_json::json!({"attributes": {"POSITION": 0}});
    let json = serde_json::json!({
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": vec![primitive; 40_000]}],
        "accessors": [{"bufferView": 0, "componentType": 5126, "count": 1000, "type": "VEC3"}],
        "bufferViews": [{"byteOffset": 0}]
    });
    assert!(import_glb_bytes(&glb(&json.to_string(), &[0; 12_000])).unwrap_err().contains("the limit"));

    let mut deep = RigGraph::new("deep");
    for i in 0..20_000usize {
        let at = Vec3::new(0.0, 0.0, i as f64);
        deep.add_bone_world(format!("b{i}"), i.checked_sub(1).map(LinkId), at, at + Vec3::Z, None);
    }
    let xml = bonedry_robotics::emit_mjcf_xml(&deep);
    assert_eq!((xml.matches("<body ").count(), xml.matches("</body>").count()), (20_000, 20_000));

    let circle: Vec<Vec2> = (0..1_000_000).map(|i| Vec2::new((i as f64 * std::f64::consts::TAU / 1e6).cos(), (i as f64 * std::f64::consts::TAU / 1e6).sin())).collect();
    let mesh = bonedry_core::Mesh2D::make_polygon("disc", &circle);
    let area: f64 = mesh.indices.iter().map(|t| t.map(|i| mesh.positions[i as usize])).map(|[a, b, c]| 0.5 * (b - a).cross(c - a)).sum();
    assert!((area - std::f64::consts::PI).abs() < 1e-3, "{area}");

    let piston = "r = car_2d(\"car\") | piston(\"p\", base=\"chassis\", target=\"wheel_front\", stroke=(0.5, 0.1))";
    assert!(run_script(piston, "x.svg").unwrap_err().contains("the lower limit comes first"));
}

/// A clip cut to the most frames allowed says how fast those play (BONEDRY-0105).
#[test]
fn a_clip_of_a_day_tells_its_true_rate() {
    let (solid, flat) = (Clip::new("day", 86_400.0, 30.0, true), Clip2D::new("day", 86_400.0, 30.0, true));
    for (fps, times) in [(solid.fps, &solid.times), (flat.fps, &flat.times)] {
        assert!((fps * times[1] - 1.0).abs() < 1e-9, "{fps} fps with {} s between frames", times[1]);
    }
}
