//! Two figures in one scene keep what each has, and a mirrored figure is mirrored with all it holds.

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, Clip2D, EqualityConstraint, EqualityConstraint2D, LinkId, Rig2D, RigGraph, Transform, Transform2D, Vec2, Vec3};
use std::path::PathBuf;

/// What the script leaves behind, the notes it gave, and the file it wrote.
fn run(script: &str, file: Option<&str>) -> (BoneDryEngine, Vec<String>, Vec<u8>) {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    let files: Vec<PathBuf> = file.iter().map(PathBuf::from).collect();
    let notes = engine.eval_script(script, false, &files, None).unwrap_or_else(|e| panic!("{e}\n{script}")).notes;
    let bytes = engine.take_captured_outputs().into_iter().next().map(|f| f.bytes).unwrap_or_default();
    (engine, notes, bytes)
}

fn solid(script: &str) -> (RigGraph, Clip) {
    let now = run(script, None).0.store.current.clone();
    (now.rig.as_deref().unwrap().clone(), (*now.clips[now.active_clip.as_ref().unwrap()]).clone())
}

fn flat(script: &str) -> (Rig2D, Clip2D) {
    let now = run(script, None).0.store.current.clone();
    (now.rig_2d.as_deref().unwrap().clone(), (*now.clips_2d[now.active_clip_2d.as_ref().unwrap()]).clone())
}

const FLAT: &str = "r = biped_2d(\"k\", height=1.75) | cloth_cape(\"cape\", attach=\"torso\", z_order=-3) | socket(\"grip\", parent=\"forearm_R\", at=(0.24, 0.01), angle=12) | equip(\"sword\", socket=\"grip\", z_order=1)";
const SOLID: &str = "r = biped_rig(\"hero\", res=12, cor=false) | socket(\"grip\", parent=\"forearm_R\", at=(0,0.02,0.25), rot=(0,75,10)) | equip(\"sword\", socket=\"grip\")";

/// BONEDRY-0120, BONEDRY-0128.
#[test]
fn a_2d_scene_keeps_the_gears_and_layers_of_both_figures() {
    let script = format!(
        "{FLAT} | gear_couple(\"g\", master=\"j_shin_L\", slave=\"j_shin_R\", ratio=2)\n\
         a = r | animate(name=\"a\", duration=1, fps=20) | idle_breathe() | draw_order(time=0.6, order=[\"head\", \"torso\"])\n\
         b = r | animate(name=\"b\", duration=1, fps=20) | idle_breathe() | draw_order(time=0.2, order=[\"head\", \"torso\"])\n"
    );
    let (one, a) = flat(&format!("{script}c = a | event(\"x\", time=0)\n"));
    let (rig, scene) = flat(&format!("{script}s = pair_scene(\"a\", \"b\", sync_hitbox=false)\n"));
    let tied: Vec<(usize, usize)> = rig
        .equalities
        .iter()
        .map(|eq| match eq {
            EqualityConstraint2D::GearCouple { master_joint, slave_joint, .. } => (master_joint.0, slave_joint.0),
            other => panic!("{other:?}"),
        })
        .collect();
    let (m, s) = (one.joint_id("j_shin_L").unwrap().0, one.joint_id("j_shin_R").unwrap().0);
    assert_eq!(tied, [(m, s), (m + one.joints.len(), s + one.joints.len())]);
    let n = one.links.len();
    let (still, moved) = (a.draw_order_at(&one, 0.0), a.draw_order_at(&one, 0.7));
    assert_ne!(still, moved);
    for (t, want_a, want_b) in [(0.1, &still, &still), (0.4, &still, &moved), (0.9, &moved, &moved)] {
        let order = scene.draw_order_at(&rig, t);
        let own = |first: usize| order.iter().filter(|l| (first..first + n).contains(&l.0)).map(|l| LinkId(l.0 - first)).collect::<Vec<_>>();
        assert_eq!((&own(0), &own(n)), (want_a, want_b), "at {t} s");
    }
}

/// BONEDRY-0128.
#[test]
fn a_3d_scene_keeps_the_gears_of_both_figures() {
    let robot = "r = assembly() | part_box(\"base\", size=(0.2,0.2,0.2)) | part_box(\"m\", size=(0.1,0.1,0.1), at=(0.3,0,0)) | part_box(\"s\", size=(0.1,0.1,0.1), at=(0.5,0,0)) | rig_from_parts(root=\"base\", name=\"bot\") \
         | joint(\"jm\", parent=\"base\", child=\"m\", type=\"hinge\", axis=(0,1,0)) | joint(\"js\", parent=\"base\", child=\"s\", type=\"hinge\", axis=(0,1,0)) | gear_couple(\"g\", master=\"jm\", slave=\"js\", ratio=-1)\n\
         a = r | animate(name=\"a\", duration=0.5, fps=20) | actuate(\"jm\", from=0, to=30)\ns = pair_scene(\"a\", \"a\", offset_b=(2,0,0))\n";
    let (rig, _) = solid(robot);
    let tied: Vec<(usize, usize)> = rig
        .equalities
        .iter()
        .map(|eq| match eq {
            EqualityConstraint::GearCouple { master_joint, slave_joint, .. } => (master_joint.0, slave_joint.0),
            other => panic!("{other:?}"),
        })
        .collect();
    assert_eq!(tied, [(0, 1), (2, 3)]);
}

/// A stage that moves the figures lets their capes hang anew, each in its own wind (BONEDRY-0128).
#[test]
fn each_figure_of_a_scene_keeps_its_own_wind() {
    let script = |stage: &str| {
        format!(
            "{FLAT}\na = r | animate(name=\"a\", duration=1, fps=20) | idle_breathe() | cloth_sim(wind=(-6,0), gust=0)\n\
             b = r | animate(name=\"b\", duration=1, fps=20) | idle_breathe() | cloth_sim(wind=(6,0), gust=0)\n\
             s = pair_scene(\"a\", \"b\", offset_a=(-2,0), offset_b=(2,0), sync_hitbox=false){stage}\n"
        )
    };
    let (_, before) = flat(&script(""));
    let (_, after) = flat(&script(" | keyframe(time=0.5, link=\"a_head\", angle=95)"));
    for (was, now) in before.cloth_tracks.iter().zip(&after.cloth_tracks) {
        assert_eq!(was.garment_name, now.garment_name);
        let gap = was.frames[20].iter().zip(&now.frames[20]).map(|(p, q)| p.distance(*q)).fold(0.0, f64::max);
        assert!(gap < 0.05, "{} hangs {gap:.2} m from where its own wind has it", was.garment_name);
    }
}

/// BONEDRY-0120.
#[test]
fn only_the_figure_that_blinks_blinks_in_a_scene() {
    let face = r#"face(eyes=[(0.087, 0.05, 1.635), (0.087, -0.05, 1.635)], eye_size=(0.05, 0.03), mouth=(0.1, 0.0, 1.55), mouth_size=(0.06, 0.02))"#;
    let script = format!(
        "r = biped_rig(\"hero\", res=16, cor=false) | {face}\n\
         a = r | animate(name=\"a\", duration=1, fps=30) | idle_breathe()\n\
         b = r | animate(name=\"b\", duration=1, fps=30) | idle_breathe() | blink_cycle(interval=0.5)\n\
         s = pair_scene(\"a\", \"b\", sync_hitbox=false)\n"
    );
    let glb = run(&script, Some("s.glb")).2;
    let len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let doc: serde_json::Value = serde_json::from_slice(&glb[20..20 + len]).unwrap();
    let channels = doc["animations"][0]["channels"].as_array().unwrap();
    let faces: Vec<&str> = channels
        .iter()
        .filter(|c| c["target"]["path"] == "weights")
        .map(|c| doc["nodes"][c["target"]["node"].as_u64().unwrap() as usize]["name"].as_str().unwrap())
        .collect();
    assert!(!faces.is_empty() && faces.iter().all(|n| n.starts_with("b_")), "{faces:?}");
}

/// The widest gap between a figure's bones and those of another clip of it, 0.1 m along each bone included.
fn apart_2d(rig: &Rig2D, a: &Clip2D, b: &Clip2D) -> f64 {
    let points = |c: &Clip2D, t: f64| c.sample_all_links(rig, t).into_iter().flat_map(|p| [Vec2::ZERO, Vec2::new(0.1, 0.05)].map(|v| p.transform_point(v))).collect::<Vec<_>>();
    a.times.iter().flat_map(|&t| points(a, t).into_iter().zip(points(b, t))).map(|(p, q)| p.distance(q)).fold(0.0, f64::max)
}

/// Mirrored first or last, a look and a grip come out the same (BONEDRY-0126).
#[test]
fn a_mirrored_2d_figure_looks_and_grips_as_the_figure_does() {
    let start = format!("{FLAT}\na = r | animate(name=\"a\", duration=0.6, fps=20) | swing_attack(arm=\"right\")");
    for (first, last) in [("look_at((3, 2.4))", "look_at((-3, 2.4))"), ("two_hand_grip()", "two_hand_grip()")] {
        let (rig, a) = flat(&format!("{start} | {first} | mirror_clip()\n"));
        let (_, b) = flat(&format!("{start} | mirror_clip() | {last}\n"));
        let gap = apart_2d(&rig, &a, &b);
        assert!(gap < 1e-6, "{last} after the mirror is {gap:.3} m off");
    }
}

#[test]
fn a_mirrored_3d_figure_grips_as_the_figure_does() {
    let start = format!("{SOLID}\na = r | animate(name=\"a\", duration=0.6, fps=20) | swing_attack(arm=\"right\")");
    let (rig, a) = solid(&format!("{start} | two_hand_grip() | mirror_clip()\n"));
    let (_, b) = solid(&format!("{start} | mirror_clip() | two_hand_grip()\n"));
    for &t in &a.times {
        for ((p, q), l) in a.sample_all_links(&rig, t).iter().zip(b.sample_all_links(&rig, t)).zip(&rig.links) {
            let gap = p.transform_point(Vec3::splat(0.1)).distance(q.transform_point(Vec3::splat(0.1)));
            assert!(gap < 1e-4, "{} is {gap:.4} m off at {t:.2} s", l.name);
        }
    }
}

/// BONEDRY-0127.
#[test]
fn the_sword_of_a_mirrored_clip_is_in_the_other_hand() {
    let moves = "a = r | animate(name=\"a\", duration=0.6, fps=20) | swing_attack(arm=\"right\")";
    let blade = |(rig, c): &(Rig2D, Clip2D), t: f64| {
        let p = &rig.equipped_props[0];
        let held = c.sample_link_pose(p.parent, t).unwrap().compose(&Transform2D::from_pos_angle(p.local_offset, p.local_angle));
        p.mesh.positions.iter().map(|&v| held.transform_point(v)).collect::<Vec<_>>()
    };
    let (plain, back) = (flat(&format!("{FLAT}\n{moves}\n")), flat(&format!("{FLAT}\n{moves} | mirror_clip()\n")));
    for &t in &plain.1.times {
        for (p, q) in blade(&plain, t).into_iter().zip(blade(&back, t)) {
            assert!(Vec2::new(-p.x, p.y).distance(q) < 1e-6, "2D: {p:?} and {q:?} at {t:.2} s");
        }
    }
    let blade = |(rig, c): &(RigGraph, Clip), t: f64| {
        let p = &rig.equipped_props[0];
        let held = c.sample_link_pose(p.parent, t).unwrap().compose(&Transform::from_pos_rot(p.local_offset, p.local_rot));
        p.mesh.positions.iter().chain([&p.tip_local]).map(|&v| held.transform_point(v)).collect::<Vec<_>>()
    };
    let (plain, back) = (solid(&format!("{SOLID}\n{moves}\n")), solid(&format!("{SOLID}\n{moves} | mirror_clip()\n")));
    for &t in &plain.1.times {
        for (p, q) in blade(&plain, t).into_iter().zip(blade(&back, t)) {
            assert!(Vec3::new(p.x, -p.y, p.z).distance(q) < 1e-6, "3D: {p:?} and {q:?} at {t:.2} s");
        }
    }
    // A pack has one figure, so there the sword cannot change hands; the script is told.
    for figure in [FLAT, SOLID] {
        let notes = run(&format!("{figure}\n{moves}\nb = a | mirror_clip()\np = pack_clips([a, b])\n"), None).1;
        assert!(notes.iter().any(|n| n.contains("sword") && n.contains("forearm_R")), "{notes:?}");
    }
}

/// BONEDRY-0122.
#[test]
fn a_hand_that_cannot_reach_its_path_is_reported() {
    let flat_arm = |to: &str| format!("r = biped_2d(\"k\", height=1.75)\na = r | animate(name=\"a\", duration=0.5, fps=20, loop=false) | ik_track(link=\"forearm_R\", path=[{to}])\n");
    let solid_arm = |to: &str| format!("r = biped_rig(\"hero\", res=12, cor=false)\na = r | animate(name=\"a\", duration=0.5, fps=20, loop=false) | ik_track(link=\"forearm_R\", path=[{to}])\n");
    // Each clip is told of.
    let both = flat_arm("(0.3,1.1),(5,1.2)") + "b = r | animate(name=\"b\", duration=0.5, fps=20, loop=false) | ik_track(link=\"forearm_R\", path=[(0.3,1.1),(3,1.2)])\n";
    let told = run(&both, None).1;
    assert!(["\"a\"", "\"b\""].iter().all(|clip| told.iter().any(|n| n.contains(clip))), "{told:?}");
    for (near, far) in [(flat_arm("(0.3,1.1),(0.3,1.2)"), flat_arm("(0.3,1.1),(5,1.2)")), (solid_arm("(0.05,-0.45,0.92),(0.1,-0.44,0.95)"), solid_arm("(0.05,-0.45,0.92),(5,-0.44,0.95)"))] {
        let quiet = run(&near, None).1;
        assert!(quiet.is_empty(), "{quiet:?}\n{near}");
        let told = run(&far, None).1;
        assert!(told.iter().any(|n| n.starts_with("ik_track(") && n.contains(" m away, at 0.50 s")), "{told:?}\n{far}");
    }
}

/// The leg a walking figure stands on is nearly straight as the other passes it (BONEDRY-0125).
#[test]
fn a_2d_walker_does_not_crouch_as_the_legs_pass() {
    let (rig, c) = flat("r = biped_2d(\"k\", height=1.75)\nw = r | animate(name=\"w\", duration=1, fps=40, loop=true) | walk_cycle(speed=1.4, stride=0.68, step_height=0.11, bounce=0.04)\n");
    let angle = |name: &str, t: f64| c.sample_link_pose(rig.link_id(name).unwrap(), t).unwrap().rot.angle();
    let bends = |t: f64| ["L", "R"].map(|s| bonedry_core::d2::angle_diff(angle(&format!("thigh_{s}"), t), angle(&format!("shin_{s}"), t)).abs().to_degrees());
    for t in [0.0, 0.5] {
        let bend = bends(t).into_iter().fold(f64::MAX, f64::min);
        assert!(bend < 50.0, "at {t} s the standing knee bends {bend:.0} degrees");
    }
}

/// BONEDRY-0132.
#[test]
fn unity_2d_counts_whole_turns() {
    let script = "r = assembly_2d() | part_rect(\"base\", size=(0.2,0.2)) | part_rect(\"wheel\", size=(0.4,0.1), at=(0,0.4)) | rig_from_parts(root=\"base\", name=\"w\") | joint(\"spin\", parent=\"base\", child=\"wheel\", type=\"revolute\", at=(0,0.4))\n\
         c = r | animate(name=\"c\", duration=1, fps=30, loop=false) | actuate(\"spin\", from=0, to=900)\n";
    let doc: serde_json::Value = serde_json::from_slice(&run(script, Some("w.unity2d.json")).2).unwrap();
    let track = doc["clip"]["link_tracks"].as_array().unwrap().iter().find(|t| t["link_name"] == "wheel").unwrap();
    let angles: Vec<f64> = track["angles"].as_array().unwrap().iter().map(|a| a.as_f64().unwrap()).collect();
    assert!((angles[angles.len() - 1] - angles[0] - 900f64.to_radians()).abs() < 0.05, "{angles:?}");
    assert!(angles.windows(2).all(|w| w[1] > w[0] - 1e-3), "{angles:?}");
}

/// A bone on a squashed one stands in Spine where BoneDry has it, as straight as there (BONEDRY-0123).
#[test]
fn a_squashed_bone_does_not_skew_its_children_in_spine() {
    let script = format!("{FLAT}\na = r | animate(name=\"a\", duration=0.5, fps=10, loop=false) | keyframe(time=0.2, link=\"torso\", scale=(1.5, 0.6)) | keyframe(time=0.2, link=\"upper_arm_R\", angle=-20)\n");
    let (rig, clip) = flat(&script);
    let doc: serde_json::Value = serde_json::from_slice(&run(&script, Some("a.spine.json")).2).unwrap();
    // World axes and place as Spine works them out: parent times local, sizes and skews included.
    let num = |v: &serde_json::Value, or: f64| v.as_f64().unwrap_or(or);
    let bones = doc["bones"].as_array().unwrap();
    let k = clip.times.iter().position(|&t| (t - 0.2).abs() < 1e-6).unwrap();
    let mut world: std::collections::HashMap<String, (Vec2, Vec2, Vec2)> = Default::default();
    for b in bones {
        let name = b["name"].as_str().unwrap();
        let Some(id) = rig.link_id(name) else { continue };
        let keys = &doc["animations"]["a"]["bones"][name];
        let key = |of: &str, axis: &str, or: f64| num(&keys[of][k][axis], or);
        let turn = num(&b["rotation"], 0.0) + key("rotate", "value", 0.0);
        let (sx, sy) = (num(&b["scaleX"], 1.0) * key("scale", "x", 1.0), num(&b["scaleY"], 1.0) * key("scale", "y", 1.0));
        let (hx, hy) = (num(&b["shearX"], 0.0) + key("shear", "x", 0.0), num(&b["shearY"], 0.0) + key("shear", "y", 0.0));
        let at = Vec2::new(num(&b["x"], 0.0) + key("translate", "x", 0.0), num(&b["y"], 0.0) + key("translate", "y", 0.0)) / rig.ppu;
        let (x, y) = (Vec2::from_angle((turn + hx).to_radians()) * sx, Vec2::from_angle((turn + 90.0 + hy).to_radians()) * sy);
        let (px, py, pp) = b["parent"].as_str().and_then(|p| world.get(p)).copied().unwrap_or((Vec2::X, Vec2::Y, Vec2::ZERO));
        let out = |v: Vec2| px * v.x + py * v.y;
        let now = (out(x), out(y), pp + out(at));
        let want = clip.link_tracks[id.0].clone();
        let want = Transform2D { scale: want.scales[k], shear: want.shears[k], ..Transform2D::from_pos_angle(want.positions[k], want.angles[k]) };
        for (point, got) in [(Vec2::ZERO, now.2), (Vec2::new(0.2, 0.0), now.2 + now.0 * 0.2), (Vec2::new(0.0, 0.2), now.2 + now.1 * 0.2)] {
            let gap = want.transform_point(point).distance(got);
            assert!(gap < 2e-3, "{name} is {gap:.4} m off in Spine");
        }
        world.insert(name.into(), now);
    }
}

/// BONEDRY-0123.
#[test]
fn a_squashed_figure_keeps_its_size_and_joints_in_usd() {
    let script = "r = biped_rig(\"hero\", res=12, cor=false)\na = r | animate(name=\"a\", duration=0.5, fps=10, loop=false) | idle_breathe() | squash_stretch(bones=[\"spine\"], amount=0.4, at=0.25)\n";
    let (rig, clip) = solid(script);
    let usd = String::from_utf8(run(script, Some("a.usda")).2).unwrap();
    let frames = |key: &str| -> Vec<Vec<f64>> {
        let from = usd.find(&format!("{key}.timeSamples")).unwrap_or_else(|| panic!("no {key}"));
        let body = &usd[from..from + usd[from..].find('}').unwrap()];
        body.lines().skip(1).filter_map(|l| l.split_once(": [")).map(|(_, l)| l.split(|c: char| !(c.is_ascii_digit() || "+-.e".contains(c))).filter_map(|n| n.parse().ok()).collect()).collect()
    };
    let (at, turn, size) = (frames("translations"), frames("rotations"), frames("scales"));
    let names: Vec<&str> = {
        let from = usd.find("def SkelAnimation").unwrap();
        let line = usd[from..].lines().find(|l| l.contains("uniform token[] joints")).unwrap();
        line.split('"').skip(1).step_by(2).collect()
    };
    let mut squashed = false;
    for (k, &t) in clip.times.iter().enumerate() {
        let want = clip.sample_all_links(&rig, t);
        let mut world: Vec<(bonedry_core::Mat3, Vec3)> = Vec::new();
        for (j, path) in names.iter().enumerate() {
            let q = bonedry_core::Quat { w: turn[k][4 * j], x: turn[k][4 * j + 1], y: turn[k][4 * j + 2], z: turn[k][4 * j + 3] };
            let s = &size[k][3 * j..3 * j + 3];
            let c = q.normalize().to_mat3().cols;
            let own = (bonedry_core::Mat3::from_cols(c[0] * s[0], c[1] * s[1], c[2] * s[2]), Vec3::new(at[k][3 * j], at[k][3 * j + 1], at[k][3 * j + 2]));
            let on = path.rsplit_once('/').and_then(|(up, _)| names.iter().position(|n| *n == up)).map(|p| world[p]);
            let (m, p) = on.map_or(own, |(m, p)| (m.mul_mat3(&own.0), p + m.cols[0] * own.1.x + m.cols[1] * own.1.y + m.cols[2] * own.1.z));
            world.push((m, p));
            let link = rig.link_id(path.rsplit('/').next().unwrap()).unwrap();
            squashed |= (want[link.0].scale - Vec3::ONE).length() > 0.02;
            let gap = p.distance(want[link.0].pos);
            assert!(gap < 2e-3, "{path} is {gap:.4} m off in USD at {t:.2} s");
        }
    }
    assert!(squashed, "nothing is squashed");
}

/// BONEDRY-0119.
#[test]
fn the_second_figure_of_a_scene_keeps_its_skeleton_in_spine() {
    let script = format!("{FLAT}\na = r | animate(name=\"a\", duration=0.5, fps=10) | idle_breathe()\ns = pair_scene(\"a\", \"a\", offset_b=(2,0), sync_hitbox=false)\n");
    let doc: serde_json::Value = serde_json::from_slice(&run(&script, Some("s.spine.json")).2).unwrap();
    let bones = doc["bones"].as_array().unwrap();
    let parent = |name: &str| bones.iter().find(|b| b["name"] == name).and_then(|b| b["parent"].as_str()).map(str::to_string);
    let (rig, _) = flat(&script);
    for j in rig.joints.iter().filter(|j| !j.is_loop_closure) {
        assert_eq!(parent(&rig.links[j.child.0].name).as_deref(), Some(&*rig.links[j.parent.0].name));
    }
    let known = |k: usize| bones[k]["parent"].as_str().is_none_or(|p| bones[..k].iter().any(|b| b["name"] == p));
    assert!((0..bones.len()).all(known), "a bone comes before its parent");
    assert_eq!(bones.iter().filter(|b| b.get("parent").is_none()).count(), 1, "Spine takes one root");
}

/// BONEDRY-0124.
#[test]
fn simulate_pushes_each_link_it_is_given() {
    let blocks = "r = assembly_2d() | part_rect(\"base\", size=(0.2,0.2)) | part_rect(\"a\", size=(0.2,0.2), at=(0,3)) | part_rect(\"b\", size=(0.2,0.2), at=(2,3)) | part_rect(\"c\", size=(0.2,0.2), at=(4,3)) | rig_2d(root=\"base\", name=\"w\", gravity=(0,0))\n";
    let script = |push: &str| format!("{blocks}c = r | animate(name=\"c\", duration=0.5, fps=20, loop=false) | simulate(damping=0, {push})\n");
    let (rig, c) = flat(&script("impulse=[(1,0),(0,2)], target=[\"a\",\"c\"]"));
    let went = |name: &str| { let p = &c.link_tracks[rig.link_id(name).unwrap().0].positions; p[p.len() - 1] - p[0] };
    for (name, want) in [("a", Vec2::new(0.5, 0.0)), ("b", Vec2::ZERO), ("c", Vec2::new(0.0, 1.0))] {
        assert!(went(name).distance(want) < 0.03, "{name} went {:?}", went(name));
    }
    let refusal = |push: &str| {
        let mut engine = BoneDryEngine::new_in_memory();
        engine.eval_script(&script(push), false, &[], None).map(|_| ()).unwrap_err()
    };
    assert!(refusal("impulse=[(1,0),(0,2)], target=\"a\"").contains("2 impulses"));
    assert!(refusal("impulse=(1,0), target=\"d\"").contains("'d'"));
}

/// BONEDRY-0129.
#[test]
fn see_through_paint_is_see_through_in_usd() {
    let made = run("r = assembly() | part_box(\"back\", size=(0.2,0.2,0.2)) | part_box(\"glass\", size=(1.2,1.2,1.2)) | rig_from_parts(root=\"back\", name=\"g\")\n", None).0;
    let rig = made.store.current.rig.as_deref().unwrap();
    let usd = |alpha: f32| {
        let mut rig = rig.clone();
        let mut mesh = (**rig.links[1].mesh.as_ref().unwrap()).clone();
        mesh.material.base_color[3] = alpha;
        rig.links[1].mesh = Some(std::sync::Arc::new(mesh));
        bonedry_usd::emit_usda(&rig, None, &bonedry_usd::UsdExportOptions::default())
    };
    assert!(usd(0.25).contains("displayOpacity = [0.250]"), "the glass is solid in USD");
    assert!(!usd(1.0).contains("displayOpacity"));
}

/// A bone that keeps its own direction is not turned when its parent turns (BONEDRY-0131).
#[test]
fn a_bone_that_keeps_its_direction_has_its_joint_at_rest() {
    let (mut rig, _) = flat(&format!("{FLAT}\na = r | animate(name=\"a\", duration=0.5, fps=10) | idle_breathe()\n"));
    let j = rig.joints[rig.joint_id("j_head").unwrap().0].clone();
    rig.links[j.child.0].inherit_rotation = false;
    let (mut parent, child) = (rig.links[j.parent.0].rest_world, rig.links[j.child.0].rest_world);
    parent.rot = parent.rot.mul(bonedry_core::Rot2::from_angle(0.5));
    assert!(j.value_at(&rig, &parent, &child).abs() < 1e-9, "{}", j.value_at(&rig, &parent, &child));
}

/// A joint that the clip had bent too far is back inside its limits soon after the fall starts (BONEDRY-0134).
#[test]
fn an_overbent_knee_comes_back_in_a_fall() {
    for angle in [-60.0, -35.0] {
        let (rig, c) = flat(&format!("h = biped_2d(\"h\", height=1.7)\nc = h | animate(name=\"c\", duration=0.5, fps=30, loop=false) | keyframe(time=0, link=\"shin_L\", angle={angle}) | ragdoll_death(at=0.1, duration=1.2)\n"));
        let knee = rig.joints.iter().find(|j| rig.links[j.child.0].name == "shin_L").unwrap();
        let bend = |t: f64| {
            let at = |l: bonedry_core::LinkId| c.sample_link_pose(l, t).unwrap();
            knee.value_at(&rig, &at(knee.parent), &at(knee.child)).to_degrees()
        };
        assert!(bend(0.05) > 25.0, "the test needs an overbent knee: {}", bend(0.05));
        for k in 0..20 {
            let t = 0.4 + 0.045 * f64::from(k);
            assert!(bend(t) < 5.0, "from {angle}: at {t:.2} s the knee bends {:.0} degrees the wrong way", bend(t));
        }
    }
}
