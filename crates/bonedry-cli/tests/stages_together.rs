//! What an earlier stage settles still counts after a later one: wind, holds, joint moves, keyframes, units.

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, Clip2D, Rig2D, RigGraph, Vec3};

fn run(script: &str) -> Result<BoneDryEngine, String> {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(script, false, &[], None).map(|_| engine)
}

fn solid(script: &str) -> (RigGraph, Clip) {
    let now = run(script).unwrap_or_else(|e| panic!("{e}\n{script}")).store.current.clone();
    let key = now.active_clip.as_ref().unwrap_or_else(|| panic!("no clip from {script}"));
    (now.rig.as_deref().unwrap().clone(), (*now.clips[key]).clone())
}

fn flat(script: &str) -> (Rig2D, Clip2D) {
    let now = run(script).unwrap_or_else(|e| panic!("{e}\n{script}")).store.current.clone();
    let key = now.active_clip_2d.as_ref().unwrap_or_else(|| panic!("no clip from {script}"));
    (now.rig_2d.as_deref().unwrap().clone(), (*now.clips_2d[key]).clone())
}

fn refusal(script: &str) -> String {
    run(script).err().unwrap_or_else(|| panic!("nobody complains about {script}"))
}

/// The farthest any part of one clip is from its place in the other, in metres, its ends included.
fn apart(rig: &RigGraph, a: &Clip, b: &Clip) -> f64 {
    assert_eq!(a.num_frames(), b.num_frames());
    let of = |c: &Clip, t: f64| {
        let ends = |p: bonedry_core::Transform| [p.pos, p.transform_point(Vec3::X * 0.1), p.transform_point(Vec3::Z * 0.1)];
        c.sample_all_links(rig, t).into_iter().flat_map(ends).collect::<Vec<_>>()
    };
    a.times.iter().flat_map(|&t| of(a, t).into_iter().zip(of(b, t))).map(|(p, q)| (p - q).length()).fold(0.0, f64::max)
}

fn apart_2d(a: &Clip2D, b: &Clip2D) -> f64 {
    assert_eq!(a.num_frames(), b.num_frames());
    let tracks = a.link_tracks.iter().zip(&b.link_tracks);
    tracks
        .flat_map(|(x, y)| {
            let turn = x.angles.iter().zip(&y.angles).map(|(p, q)| 0.1 * bonedry_core::d2::angle_diff(*p, *q).abs());
            x.positions.iter().zip(&y.positions).map(|(p, q)| p.distance(*q)).chain(turn).collect::<Vec<_>>()
        })
        .fold(0.0, f64::max)
}

/// The farthest any point of the capes and the hair of one clip is from its place in the other.
fn soft_gap(a: &Clip, b: &Clip) -> f64 {
    let points = |c: &Clip| c.cloth_tracks.iter().flat_map(|t| &t.frames).chain(c.groom_tracks.iter().flat_map(|t| &t.frames)).flatten().copied().collect::<Vec<_>>();
    let (a, b) = (points(a), points(b));
    assert!(!a.is_empty() && a.len() == b.len());
    a.iter().zip(&b).map(|(p, q)| (*p - *q).length()).fold(0.0, f64::max)
}

fn soft_gap_2d(a: &Clip2D, b: &Clip2D) -> f64 {
    let points = |c: &Clip2D| c.cloth_tracks.iter().flat_map(|t| &t.frames).flatten().copied().collect::<Vec<_>>();
    let (a, b) = (points(a), points(b));
    assert!(!a.is_empty() && a.len() == b.len());
    a.iter().zip(&b).map(|(p, q)| p.distance(*q)).fold(0.0, f64::max)
}

const HERO: &str = "hero = biped_rig(\"hero\", res=16, cor=false) | cloth_cape() | groom_curves(guides=4, strands=6)\n";

const WALK: &str = "hero | animate(name=\"walk\", duration=0.6, fps=30, loop=true) | walk_cycle()";

const HERO_2D: &str = "hero = biped_2d(\"hero\") | cloth_cape()\n";

const WALK_2D: &str = "hero | animate(name=\"walk\", duration=0.6, fps=30, loop=true) | walk_cycle()";

const FAN: &str = "r = assembly() | part_box(\"base\", size=(0.4,0.4,0.1)) | part_box(\"fan\", size=(0.3,0.04,0.02), at=(0.1,0,0.2)) | part_box(\"arm\", size=(0.1,0.1,0.1), at=(0,0,0.6)) | rig_from_parts(root=\"base\") | joint(\"spin\", parent=\"base\", child=\"fan\", anchor=(0,0,0.2), axis=(0,0,1))\n";

/// The arm that the example policy was trained on.
const ARM: &str = r#"rig = assembly() | part_box("base", size=(0.2,0.2,0.08), at=(0,0,0.04)) | part_box("turret", size=(0.1,0.1,0.12), at=(0,0,0.14)) | part_box("upper_arm", size=(0.05,0.05,0.28), at=(0,0,0.34)) | part_box("forearm", size=(0.26,0.04,0.04), at=(0.13,0,0.48)) | part_box("wrist_tool", size=(0.1,0.03,0.03), at=(0.31,0,0.48)) | rig_from_parts(root="base") | joint("j_yaw", parent="base", child="turret", anchor=(0,0,0.082), axis=(0,0,1), range=(-160,160)) | joint("j_shoulder", parent="turret", child="upper_arm", anchor=(0,0,0.2), axis=(0,1,0), range=(-65,85)) | joint("j_elbow", parent="upper_arm", child="forearm", anchor=(0,0,0.48), axis=(0,1,0), range=(-110,95)) | joint("j_wrist", parent="forearm", child="wrist_tool", anchor=(0.26,0,0.48), axis=(0,1,0), range=(-110,110))
"#;

#[test]
fn the_rollout_lines_of_the_reference_work() {
    let spec = bonedry_core::dsl::render_spec(bonedry_core::dsl::SpecTopic::Robotics);
    let lines: Vec<String> = spec.lines().filter(|l| l.trim_start().starts_with("policy_rollout(")).map(|l| l.split("//").next().unwrap().trim().to_string()).collect();
    let examples = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");
    let of = |line: &str, policy: &str| line.replace("policy.bdpol.json", &format!("{examples}/policies/{policy}.bdpol.json")).replace("(x,y,z),...", "(0.3,0.1,0.4)");
    let walker = "r = humanoid_balance_rig(\"walker\")\n";
    assert_eq!(lines.len(), 2, "one line for the balance rig, one for the others: {lines:?}");
    for line in lines {
        let script = if line.contains("shove_scale") {
            format!("{walker}c = r | animate(duration=1, fps=10) | {}\n", of(&line, "balance_ppo"))
        } else {
            format!("{ARM}c = rig | animate(duration=1, fps=10) | {}\n", of(&line, "forma_arm_reach_ppo"))
        };
        assert_eq!(run(&script).err(), None, "{line}");
    }
    let mixed = format!("{walker}c = r | animate(duration=1, fps=10) | policy_rollout(\"{examples}/policies/balance_ppo.bdpol.json\", end_effector=\"pelvis\")\n");
    assert!(refusal(&mixed).contains("'end_effector'"));
}

/// Five bars and two motors: neither motor alone says where the coupler goes.
const FIVE_BAR: &str = r#"r = assembly() | part_box("base", size=(0.5,0.05,0.02)) | part_box("c1", size=(0.02,0.02,0.3), at=(-0.2,0,0.15)) | part_box("c2", size=(0.02,0.02,0.3), at=(0.2,0,0.15)) | part_box("k1", size=(0.2,0.02,0.02), at=(-0.1,0,0.4)) | part_box("k2", size=(0.2,0.02,0.02), at=(0.1,0,0.4))
  | rig_from_parts(root="base") | joint("m1", parent="base", child="c1", anchor=(-0.2,0,0), axis=(0,1,0)) | joint("m2", parent="base", child="c2", anchor=(0.2,0,0), axis=(0,1,0)) | joint("e1", parent="c1", child="k1", anchor=(-0.2,0,0.3), axis=(0,1,0)) | joint("e2", parent="c2", child="k2", anchor=(0.2,0,0.3), axis=(0,1,0)) | loop_connect("top", a="k1", b="k2", at=(0,0,0.5))
"#;

const FIVE_BAR_2D: &str = r#"r = assembly_2d() | part_rect("base", size=(0.5,0.02)) | part_rect("c1", size=(0.02,0.3), at=(-0.2,0.15)) | part_rect("c2", size=(0.02,0.3), at=(0.2,0.15)) | part_rect("k1", size=(0.2,0.02), at=(-0.1,0.4)) | part_rect("k2", size=(0.2,0.02), at=(0.1,0.4))
  | rig_2d(root="base") | joint("m1", parent="base", child="c1", at=(-0.2,0)) | joint("m2", parent="base", child="c2", at=(0.2,0)) | joint("e1", parent="c1", child="k1", at=(-0.2,0.3)) | joint("e2", parent="c2", child="k2", at=(0.2,0.3)) | loop_pin("top", a="k1", b="k2", at=(0,0.5))
"#;

#[test]
fn two_motors_of_one_closed_machine_work_together() {
    let start = "r | animate(name=\"c\", duration=1, fps=10, loop=false)";
    let (one, two) = ("actuate(\"m1\", to=25)", "actuate(\"m2\", to=15)");
    let steps = [format!("c = {start} | {one}\nd = c | {two}\n"), format!("d = {start} | {one} | event(\"half\", at=0.5) | {two}\n")];
    let (rig, whole) = solid(&format!("{FIVE_BAR}d = {start} | {one} | {two}\n"));
    let (_, whole_2d) = flat(&format!("{FIVE_BAR_2D}d = {start} | {one} | {two}\n"));
    for step in steps {
        let gap = apart(&rig, &whole, &solid(&format!("{FIVE_BAR}{step}")).1);
        assert!(gap < 1e-3, "{step}: a bar is {gap} m from its place");
        let gap = apart_2d(&whole_2d, &flat(&format!("{FIVE_BAR_2D}{step}")).1);
        assert!(gap < 1e-3, "2D, {step}: a bar is {gap} m from its place");
    }
}

#[test]
fn a_driven_joint_moves_in_every_clip_of_a_pack() {
    let drive = "actuate(\"spin\", from=0, to=90)";
    for stages in [format!("{drive} | strafe_pack()"), format!("strafe_pack() | {drive}"), format!("walk_cycle() | pack_clips([\"w\"]) | {drive}")] {
        let (rig, pack) = solid(&format!("{FAN}w = r | animate(name=\"w\", duration=1, fps=10, loop=true) | walk_cycle()\nc = r | animate(name=\"p\", duration=1, fps=10, loop=true) | {stages}\n"));
        let fan = rig.link_id("fan").unwrap().0;
        assert!(pack.all_clips().len() > 1);
        for c in pack.all_clips() {
            let turned = c.link_tracks[fan].rotations.iter().map(|q| q.angle_between(rig.links[fan].rest_world.rot).to_degrees()).fold(0.0, f64::max);
            assert!((turned - 90.0).abs() < 6.0, "{stages}: in {} the fan turns {turned:.0} degrees", c.name);
        }
    }
    // In 2D the same.
    let drive = "actuate(\"j_head\", from=0, to=40)";
    let (rig, pack) = flat(&format!("hero = biped_2d(\"hero\")\nw = {WALK_2D}\nc = {WALK_2D} | pack_clips([\"w\"]) | {drive}\n"));
    let (_, plain) = flat(&format!("hero = biped_2d(\"hero\")\nw = {WALK_2D}\n"));
    let head = rig.link_id("head").unwrap().0;
    for c in pack.all_clips() {
        let most = c.link_tracks[head].angles.iter().zip(&plain.link_tracks[head].angles).map(|(a, b)| (a - b).abs().to_degrees()).fold(0.0, f64::max);
        assert!(most > 30.0, "in {} the head turns {most:.0} degrees", c.name);
    }
}

#[test]
fn the_wind_blows_on_in_a_clip_made_from_another() {
    let wind = "cloth_sim(wind=(1,5,0), gust=0)";
    let policy = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/policies/balance_ppo.bdpol.json");
    let walker = "hero = humanoid_balance_rig(\"hero\") | cloth_cape()\n";
    for (rig, before, after) in [
        (HERO, format!("c = {WALK} | {wind} | ragdoll_death()"), format!("c = {WALK} | ragdoll_death() | {wind}")),
        (HERO, format!("a = {WALK} | {wind}\nc = transition(\"a\", \"a\")"), format!("a = {WALK}\nc = transition(\"a\", \"a\") | {wind}")),
        (walker, format!("c = {WALK} | {wind} | policy_blend(\"{policy}\", duration=0.5)"), format!("c = {WALK} | policy_blend(\"{policy}\", duration=0.5) | {wind}")),
        (HERO, format!("c = {WALK} | {wind} | run_cycle()"), format!("c = {WALK} | run_cycle() | {wind}")),
    ] {
        let gap = soft_gap(&solid(&format!("{rig}{before}\n")).1, &solid(&format!("{rig}{after}\n")).1);
        assert!(gap < 1e-9, "{before}: the cape is {gap:.3} m from where the wind blows it");
    }
    let wind = "cloth_sim(wind=(-4,1), gust=0)";
    for (before, after) in [
        (format!("c = {WALK_2D} | {wind} | ragdoll_death()"), format!("c = {WALK_2D} | ragdoll_death() | {wind}")),
        (format!("a = {WALK_2D} | {wind}\nc = transition(\"a\", \"a\")"), format!("a = {WALK_2D}\nc = transition(\"a\", \"a\") | {wind}")),
        (format!("c = {WALK_2D} | {wind} | run_cycle()"), format!("c = {WALK_2D} | run_cycle() | {wind}")),
        (format!("c = {WALK_2D} | secondary_chain(bones=[\"cape_0\"], wind=(-4,1)) | look_at((2,1))"), format!("c = {WALK_2D} | look_at((2,1)) | secondary_chain(bones=[\"cape_0\"], wind=(-4,1))")),
    ] {
        let gap = soft_gap_2d(&flat(&format!("{HERO_2D}{before}\n")).1, &flat(&format!("{HERO_2D}{after}\n")).1);
        assert!(gap < 1e-9, "2D, {before}: the cape is {gap:.3} m from where the wind blows it");
    }
}

#[test]
fn the_wind_is_mirrored_and_turned_with_the_figure() {
    let clip = |stages: &str| solid(&format!("{HERO}c = {WALK} | {stages}\n")).1;
    let gap = soft_gap(&clip("cloth_sim(wind=(1,5,0), gust=0) | mirror_clip()"), &clip("mirror_clip() | cloth_sim(wind=(1,-5,0), gust=0)"));
    assert!(gap < 1e-9, "mirrored: {gap:.3} m");
    let gap = soft_gap(&clip("cloth_sim(wind=(5,0,0), gust=0) | turn(90) | look_at((0,2,1.2))"), &clip("turn(90) | cloth_sim(wind=(0,5,0), gust=0) | look_at((0,2,1.2))"));
    assert!(gap < 1e-6, "turned: {gap:.3} m");
    let clip = |stages: &str| flat(&format!("{HERO_2D}c = {WALK_2D} | {stages}\n")).1;
    let gap = soft_gap_2d(&clip("cloth_sim(wind=(-4,1), gust=0) | mirror_clip()"), &clip("mirror_clip() | cloth_sim(wind=(4,1), gust=0)"));
    assert!(gap < 1e-9, "mirrored in 2D: {gap:.3} m");
}

#[test]
fn a_cape_turned_solid_keeps_its_wind() {
    let of = |stages: &str| solid(&format!("{HERO_2D}c = {WALK_2D} | {stages} | extrude_3d()\n")).1;
    let gap = soft_gap(&of("cloth_sim(wind=(-3,0)) | squash_stretch(bones=[\"torso\"])"), &of("squash_stretch(bones=[\"torso\"]) | cloth_sim(wind=(-3,0))"));
    assert!(gap < 1e-9, "the cape is {gap:.3} m from where the wind blows it");
    let later = solid(&format!("{HERO_2D}c = {WALK_2D} | cloth_sim(wind=(-3,0), gust=0.25) | extrude_3d()\n")).1.cloth_sim.expect("a later stage hears nothing of the wind");
    assert_eq!((later.wind.x, later.wind.z, later.gust_amp), (-3.0, 0.0, 0.25));
}

#[test]
fn an_empty_animation_is_exported_as_a_clip() {
    let mut engine = run("r = biped_2d(\"b\") | cloth_cape()\nr | animate(name=\"c\", duration=2, fps=10) | export(out=[\"a.bd2d.json\"])\n").unwrap();
    let text = String::from_utf8(engine.take_captured_outputs()[0].bytes.clone()).unwrap();
    let file: serde_json::Value = serde_json::from_str(&text).unwrap();
    let times = file["clip"]["times"].as_array().map_or(0, Vec::len);
    assert_eq!(times, 21, "the 2D file has {times} frames");
    assert_eq!(file["clip"]["cloth_tracks"].as_array().map_or(0, Vec::len), 1, "the cape hangs still in it");
    let mut engine = run(&format!("{FAN}c = r | animate(name=\"c\", duration=2, fps=10)\nexport(r, c, out=[\"a.glb\"])\n")).unwrap();
    assert!(String::from_utf8_lossy(&engine.take_captured_outputs()[0].bytes).contains("\"animations\""), "the 3D file has no clip");
}

#[test]
fn keyframes_and_joint_moves_outlast_the_next_movement() {
    let key = "keyframe(time=0.3, link=\"head\", angle=140)";
    let start = "hero | animate(name=\"walk\", duration=0.6, fps=30, loop=true)";
    for (early, late) in [
        (format!("{key} | event(\"x\", at=0.1) | walk_cycle()"), format!("walk_cycle() | {key}")),
        (format!("actuate(\"j_head\", to=40) | event(\"x\", at=0.1) | walk_cycle()"), "walk_cycle() | actuate(\"j_head\", to=40)".into()),
        (format!("{key} | actuate(\"j_head\", to=40) | walk_cycle() | run_cycle()"), format!("run_cycle() | {key} | actuate(\"j_head\", to=40)")),
    ] {
        let (a, b) = (flat(&format!("{HERO_2D}c = {start} | {early}\n")).1, flat(&format!("{HERO_2D}c = {start} | {late}\n")).1);
        let gap = apart_2d(&a, &b);
        assert!(gap < 1e-6, "{early}: a bone is {gap} m from its place");
    }
    let order = flat(&format!("{HERO_2D}c = {start} | draw_order(time=0.4, order=[\"head\"]) | event(\"x\", at=0.1) | walk_cycle()\n")).1;
    assert_eq!(order.draw_order_events.len(), 1);
    let bend = "actuate(\"spin\", to=40)";
    let of = |stages: &str| solid(&format!("{FAN}c = r | animate(name=\"w\", duration=1, fps=10, loop=true) | {stages}\n"));
    let ((rig, a), (_, b)) = (of(&format!("{bend} | event(\"x\", at=0.1) | turntable()")), of(&format!("turntable() | {bend}")));
    assert!(apart(&rig, &a, &b) < 1e-6, "3D: {}", apart(&rig, &a, &b));
}

/// A joint goes there and back on a clip that loops, whatever the clip was called before it had a movement.
#[test]
fn a_joint_move_fits_the_clip_it_is_laid_on() {
    for (looped, movement) in [(false, "walk_cycle()"), (true, "jump_arc()")] {
        let of = |stages: String| solid(&format!("{FAN}c = r | animate(name=\"w\", duration=1, fps=10, loop={looped}) | {stages}\n"));
        let drive = "actuate(\"spin\", to=30)";
        let ((rig, before), (_, after)) = (of(format!("{drive} | {movement}")), of(format!("{movement} | {drive}")));
        assert!(apart(&rig, &before, &after) < 1e-9, "{movement}: {} m", apart(&rig, &before, &after));
        let fan = &after.link_tracks[rig.link_id("fan").unwrap().0].rotations;
        let ends = fan[0].angle_between(*fan.last().unwrap()).to_degrees();
        assert!((ends - if after.looped { 0.0 } else { 30.0 }).abs() < 2.0, "{movement}: the ends are {ends} degrees apart");
        let of = |stages: String| flat(&format!("{HERO_2D}c = hero | animate(name=\"w\", duration=1, fps=10, loop={looped}) | {stages}\n")).1;
        let drive = "actuate(\"j_head\", to=30)";
        let gap = apart_2d(&of(format!("{drive} | idle_breathe()")), &of(format!("idle_breathe() | {drive}")));
        assert!(gap < 1e-9, "2D: {gap} m");
    }
    // What the script asks for stands.
    let of = |ask: &str| solid(&format!("{FAN}c = r | animate(name=\"w\", duration=1, fps=10, loop=true) | actuate(\"spin\", to=30{ask}) | turntable()\n"));
    let ((rig, plain), (_, asked)) = (of(""), of(", cyclic=false"));
    assert!(apart(&rig, &plain, &asked) > 1e-3);
}

#[test]
fn a_setting_that_can_do_nothing_is_refused() {
    let walk = "r | animate(name=\"w\", duration=0.6, fps=10) | walk_cycle()";
    for (stages, want) in [
        ("avoid_collisions(mode=\"solver\")", "mode=\"project\""),
        ("avoid_collisions(mode=\"slover\")", "slover"),
        ("mirror_clip(\"walk_left\")", "mirror_clip(): too many arguments without a name"),
        ("mirror_clip(clip=\"walk_left\")", "'clip'"),
        ("squash_stretch(bones=3)", "expected"),
        ("squash_stretch(bones=[\"hed\"])", "'hed'"),
        ("squash_stretch(amount=\"big\")", "expected number"),
        ("squash_stretch(\"big\")", "expected number"),
        ("jiggle_bone(3)", "expected"),
        ("jiggle_bone([\"fan\", 3])", "expected"),
        ("jiggle_bone(\"hed\")", "'hed'"),
        ("state_machine(transitions=[\"w\"])", "transitions"),
        ("state_machine(transitions=[(\"w\", \"w\", \"soon\")])", "expected number"),
    ] {
        let script = format!("{FAN}c = {walk} | {stages}\n");
        assert!(refusal(&script).contains(want), "{stages}: {}", refusal(&script));
        if !stages.contains("mirror") && !stages.contains("avoid") {
            let script = format!("r = biped_2d(\"fan\")\nc = {walk} | {stages}\n");
            assert!(refusal(&script).contains(want), "2D, {stages}: {}", refusal(&script));
        }
    }
    for (via, want) in [("[\"base:(0,0,0.1)\"]", "via"), ("[(\"base\",)]", ""), ("[(\"base\", (0,0,0), 1)]", "via")] {
        assert!(refusal(&format!("{FAN}t = r | tendon(\"t\", via={via})\n")).contains(want));
    }
    let glb = run(&format!("{FAN}c = {walk}\nd = c | pack_clips([\"c\"])\nexport(r, d, out=[\"two.glb\"])\n")).unwrap().take_captured_outputs().remove(0).bytes;
    let load = |clip: usize| {
        let mut engine = BoneDryEngine::new_in_memory();
        engine.mount_file("two.glb", glb.clone());
        engine.eval_script(&format!("c = load_anim(\"two.glb\", clip={clip})\n"), false, &[], None).map(|_| ())
    };
    assert_eq!(load(1), Ok(()));
    assert!(load(7).unwrap_err().contains("2 clips"), "{:?}", load(7));
}

#[test]
fn one_name_is_a_list_of_one() {
    let walk = "hero | animate(name=\"w\", duration=0.6, fps=10) | walk_cycle()";
    for stage in ["squash_stretch(bones=B, amount=0.3)", "secondary_chain(bones=B)", "jiggle_bone(bones=B)"] {
        let of = |bones: &str| {
            let (rig, c) = solid(&format!("hero = biped_rig(\"hero\", res=16, cor=false)\nc = {walk} | {}\n", stage.replace('B', bones)));
            serde_json::to_string(&(c.link_tracks, rig.name)).unwrap()
        };
        assert!(of("\"head\"") == of("[\"head\"]"), "{stage}");
        assert!(of("\"head\"") != of("[\"chest\"]"), "{stage}");
    }
    run(&format!("hero = biped_2d(\"hero\")\na = {walk}\nb = a | pack_clips(\"a\") | additive_layer(\"a\", mask=\"head\") | squash_stretch(bones=\"head\") | export(out=\"x.bd2d.json\")\n")).unwrap();
}

#[test]
fn the_wind_reaches_every_clip_of_a_pack() {
    let pack = solid(&format!("{HERO}a = {WALK}\nc = {WALK} | pack_clips([\"a\"]) | cloth_sim(wind=(0,5,0))\n")).1;
    assert!(soft_gap(&pack, &pack.packed_clips[0]) < 1e-9);
    let pack = flat(&format!("{HERO_2D}a = {WALK_2D}\nc = {WALK_2D} | pack_clips([\"a\"]) | cloth_sim(wind=(-4,0))\n")).1;
    assert!(soft_gap_2d(&pack, &pack.packed_clips[0]) < 1e-9);
}
