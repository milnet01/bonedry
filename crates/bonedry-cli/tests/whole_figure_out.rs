//! A 2D figure turned into 3D, or saved as .bd2d.json, keeps its skin, cape, props and packed clips (BONEDRY-0058).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, Clip2D, Rig2D, RigGraph, Transform2D, Vec2, Vec3};
use std::path::PathBuf;
use std::sync::Arc;

const HERO: &str = r##"
skin = assembly_2d() | part_capsule("sleeve", len=0.5, r=0.06, at=(0.25, 1.0))
r = skeleton_2d("h") | bone("body", head=(0,0.4), tail=(0,1.0), z_order=1) | bone("arm", parent="body", head=(0,1.0), tail=(0.3,1.0), z_order=2) | bone("hand", parent="arm", head=(0.3,1.0), tail=(0.5,1.0), z_order=3)
  | bind_skin(mesh="sleeve") | cloth_cape(attach="body") | socket("grip", parent="hand", at=(0.1, 0.02), angle=30) | equip("sword", socket="grip")
a = r | animate(name="wave", duration=0.6, fps=10, loop=false) | actuate("j_arm", from=0, to=60) | event("ding", at=0.3) | hitbox("cut", bone="hand", from=0.1, to=0.4, radius=0.1)
b = r | animate(name="nod", duration=0.4, fps=10, loop=false) | actuate("j_hand", from=0, to=30)
c = a | mirror_clip(name="turned")
p = pack_clips([a, b, c]) | state_machine(name="SM", entry="wave", transitions=[("wave", "nod", 0.1, "go")])
"##;

fn run(script: &str) -> BoneDryEngine {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(script, false, &[], None).unwrap_or_else(|e| panic!("{e}"));
    engine
}

fn flat() -> (Arc<Rig2D>, Arc<Clip2D>) {
    let now = run(HERO).store.current.clone();
    let clip = Arc::clone(&now.clips_2d[now.active_clip_2d.as_ref().unwrap()]);
    (now.rig_2d.unwrap(), clip)
}

fn solid() -> (Arc<RigGraph>, Arc<Clip>) {
    let now = run(&format!("{HERO}s = p | extrude_3d(depth=0.06)\n")).store.current.clone();
    let clip = Arc::clone(&now.clips[now.active_clip.as_ref().unwrap()]);
    (now.rig.unwrap(), clip)
}

fn front(v: Vec3) -> Vec2 {
    Vec2::new(v.x, v.z)
}

#[test]
fn the_skin_bends_in_3d_as_it_does_in_2d() {
    let ((flat, wave), (solid, wave3)) = (flat(), solid());
    let (s2, s3) = (&flat.skinned_meshes[0], solid.skinned_meshes.first().expect("the skin is gone"));
    let n = s2.mesh.positions.len();
    assert_eq!((s3.mesh.positions.len(), s3.weights.len(), s3.joints.len()), (2 * n, 2 * n, 2 * n));
    for t in [0.0, 0.3, 0.6] {
        let (p2, p3) = (wave.sample_all_links(&flat, t), wave3.sample_all_links(&solid, t));
        for v in 0..2 * n {
            let (mut a, mut b) = (Vec2::ZERO, Vec3::ZERO);
            for k in 0..4 {
                let (j, w) = (s2.joints[v % n][k] as usize, s2.weights[v % n][k] as f64);
                a += p2[s2.joint_links[j].0].compose(&s2.inverse_bind_transforms[j]).transform_point(s2.mesh.positions[v % n]) * w;
                let (j, w) = (s3.joints[v][k] as usize, s3.weights[v][k] as f64);
                b += p3[s3.joint_links[j].0].compose(&s3.inverse_bind_transforms[j]).transform_point(s3.mesh.positions[v]) * w;
            }
            assert!(front(b).distance(a) < 1e-6, "point {v} at {t} s is at {b:?}, not {a:?}");
        }
    }
}

#[test]
fn the_cape_moves_in_3d_as_it_does_in_2d() {
    let ((flat, wave), (solid, wave3)) = (flat(), solid());
    assert_eq!((flat.cloths.len(), solid.cloths.len()), (1, 1));
    for (c2, c3) in wave.all_clips().iter().zip(wave3.all_clips()) {
        for (k, frame) in c2.cloth_tracks[0].frames.iter().enumerate() {
            for (a, b) in frame.iter().zip(&c3.cloth_tracks[0].frames[k]) {
                assert!(front(*b).distance(*a) < 1e-9);
            }
        }
    }
    for pin in &solid.cloths[0].pins {
        let held = solid.links[pin.link.0].rest_world.transform_point(pin.local_offset);
        assert!((held - solid.cloths[0].rest_positions[pin.vertex]).length() < 1e-6);
    }
}

#[test]
fn sockets_props_and_every_clip_come_along() {
    let ((flat, wave), (solid, wave3)) = (flat(), solid());
    let (g2, g3) = (&flat.sockets[0], solid.sockets.first().expect("the socket is gone"));
    let clips = || wave.all_clips().into_iter().zip(wave3.all_clips());
    for ((c2, c3), t) in clips().flat_map(|c| [(c, 0.0), (c, 0.3)]) {
        let (p2, p3) = (c2.sample_all_links(&flat, t)[g2.parent.0], c3.sample_all_links(&solid, t)[g3.parent.0]);
        assert!(front(p3.transform_point(g3.local_offset)).distance(p2.transform_point(g2.local_offset)) < 1e-6);
        // The blade points the same way.
        let (b2, b3) = (&flat.equipped_props[0], &solid.equipped_props[0]);
        let held = Transform2D { pos: b2.local_offset, rot: bonedry_core::Rot2::from_angle(b2.local_angle), ..Transform2D::IDENTITY };
        let held3 = bonedry_core::Transform { pos: b3.local_offset, rot: b3.local_rot, scale: Vec3::new(1.0, 1.0, 1.0) };
        let (tip2, tip3) = (p2.compose(&held).transform_point(b2.tip_local), p3.compose(&held3).transform_point(b3.tip_local));
        assert!(front(tip3).distance(tip2) < 1e-6, "{} at {t}: {tip3:?} {tip2:?}", c2.name);
        assert!(b3.mesh.positions.len() >= 6);
    }
    let names = |c: &Clip| c.all_clips().iter().map(|c| c.name.clone()).collect::<Vec<_>>();
    assert_eq!(names(&wave3), ["wave", "nod", "turned"]);
    assert_eq!((wave3.events.len(), wave3.hitboxes.len()), (wave.events.len(), wave.hitboxes.len()));
    assert!(wave3.state_machine.is_some());
    assert_eq!(solid.contact_excludes, flat.contact_excludes);
}

#[test]
fn a_figure_with_gears_keeps_them() {
    let rig = run(r#"r = assembly_2d() | part_rect("base", size=(0.2,0.2)) | part_circle("a", r=0.1, at=(0.3,0)) | part_circle("b", r=0.1, at=(0.6,0)) | rig_from_parts(root="base", name="m")
  | joint("ja", parent="base", child="a") | joint("jb", parent="base", child="b") | gear_couple("g", master="ja", slave="jb", ratio=-1) | loop_connect("l", a="a", b="b", at=(0.45,0))
s = r | extrude_3d(depth=0.05)
"#).store.current.rig.clone().unwrap();
    assert_eq!(rig.equalities.len(), 2, "{:?}", rig.equalities);
}

#[test]
fn the_glb_of_a_2d_figure_has_it_all() {
    let mut engine = run(HERO);
    engine.eval_script(&format!("{HERO}p | export(out=[\"h.glb\"])\n"), false, &[], None).unwrap();
    let glb = engine.take_captured_outputs().into_iter().find(|a| a.path == PathBuf::from("h.glb")).unwrap().bytes;
    let len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let gltf: serde_json::Value = serde_json::from_slice(&glb[20..20 + len]).unwrap();
    assert_eq!(gltf["skins"].as_array().map(Vec::len), Some(1));
    assert_eq!(gltf["animations"].as_array().map(Vec::len), Some(3));
    assert!(gltf.to_string().contains("\"targets\""), "the cape has no movement");
}

/// The same data, but for the last digit of a number that went through text.
fn same(a: &serde_json::Value, b: &serde_json::Value) -> bool {
    use serde_json::Value::{Array, Number, Object};
    match (a, b) {
        (Number(x), Number(y)) => {
            let (x, y) = (x.as_f64().unwrap(), y.as_f64().unwrap());
            (x - y).abs() <= 1e-12 * x.abs().max(1.0)
        }
        (Array(x), Array(y)) => x.len() == y.len() && x.iter().zip(y).all(|(x, y)| same(x, y)),
        (Object(x), Object(y)) => x.len() == y.len() && x.iter().all(|(k, v)| y.get(k).is_some_and(|w| same(v, w))),
        _ => a == b,
    }
}

/// SKILL.md calls the file lossless: read back, it is the same figure.
#[test]
fn the_json_of_a_2d_figure_leaves_nothing_out() {
    let mut engine = run(HERO);
    engine.eval_script(&format!("{HERO}p | export(out=[\"h.bd2d.json\"])\n"), false, &[], None).unwrap();
    let doc: serde_json::Value = serde_json::from_slice(&engine.take_captured_outputs()[0].bytes).unwrap();
    let (rig, clip) = flat();
    let back: Rig2D = serde_json::from_value(doc["rig"].clone()).expect("the file does not hold a whole rig");
    assert!(same(&serde_json::to_value(&back).unwrap(), &serde_json::to_value(&*rig).unwrap()), "the rig comes back changed");
    let back: Clip2D = serde_json::from_value(doc["clip"].clone()).unwrap();
    assert!(same(&serde_json::to_value(&back).unwrap(), &serde_json::to_value(&*clip).unwrap()), "the clip comes back changed");
    // The shapes, which a rig does not write by itself.
    for (kind, count) in [("skinned_meshes", 1), ("equipped_props", 1)] {
        let list = doc["rig"][kind].as_array().unwrap();
        assert_eq!(list.len(), count);
        assert!(list.iter().all(|m| m["mesh"]["positions"].as_array().is_some_and(|p| p.len() > 2)), "{kind}");
    }
}

#[test]
fn an_svg_outline_is_no_slab_in_glb_and_clear_paint_is_clear() {
    let script = r##"a = load_svg("<svg viewBox='0 0 100 100'><rect id='ring' width='40' height='40' fill='none' stroke='#ff0000' stroke-width='2'/><rect id='glass' x='50' width='40' height='40' fill='#0000ff' opacity='0.5'/><rect id='wall' y='50' width='40' height='40' fill='#00ff00'/></svg>") | rig_from_parts(root="wall", name="s")
s = a | extrude_3d(depth=0.02)
"##;
    let mut engine = run(script);
    let rig = engine.store.current.rig.clone().unwrap();
    // How much of a part the eye sees from the front.
    let seen = |name: &str| {
        let mesh = rig.links[rig.link_id(name).unwrap().0].mesh.clone().unwrap();
        let area = |t: &[u32; 3]| {
            let [a, b, c] = t.map(|i| front(mesh.positions[i as usize]));
            (b - a).cross(c - a).max(0.0) * 0.5
        };
        (mesh.indices.iter().map(area).sum::<f64>(), mesh.material.base_color)
    };
    // A line 2 wide on the edge of a square 40 wide, at 100 to the metre.
    assert!((seen("ring").0 - 4.0 * 0.4 * 0.02).abs() < 1e-3, "{:?}", seen("ring"));
    assert_eq!(seen("ring").1, [1.0, 0.0, 0.0, 1.0]);
    assert!((seen("wall").0 - 0.16).abs() < 1e-9);
    engine.eval_script(script, false, &[PathBuf::from("s.glb")], None).unwrap();
    let glb = engine.take_captured_outputs().remove(0).bytes;
    let len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let gltf: serde_json::Value = serde_json::from_slice(&glb[20..20 + len]).unwrap();
    let modes: Vec<Option<&str>> = gltf["materials"].as_array().unwrap().iter().map(|m| m["alphaMode"].as_str()).collect();
    assert_eq!(modes, [None, Some("BLEND"), None]);
    // Read back, only paint that is marked as see-through is.
    let alphas = |glb: &[u8]| bonedry_export::glb_import::import_glb_bytes(glb).unwrap().iter().map(|p| p.mesh.material.base_color[3]).collect::<Vec<_>>();
    assert_eq!(alphas(&glb), [1.0, 0.5, 1.0]);
    let mut plain = glb.clone();
    let mark = plain.windows(9).position(|w| w == b"alphaMode").unwrap();
    plain[mark..mark + 9].copy_from_slice(b"alphaNone");
    assert_eq!(alphas(&plain), [1.0, 1.0, 1.0]);
}
