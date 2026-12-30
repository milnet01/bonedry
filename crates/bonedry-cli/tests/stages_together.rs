//! What an earlier stage settles still counts after a later one: wind, holds, joint moves, keyframes, units.

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, Clip2D, Rig2D, RigGraph, Transform2D, Vec2, Vec3};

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

/// Defaults are metres whatever the script's units, and a speed is given in them as a length is.
#[test]
fn units_change_what_the_script_gives_and_no_default() {
    let of = |units: &str, script: &str| {
        let now = run(&format!("{units}\n{script}\n")).unwrap_or_else(|e| panic!("{e}\n{script}")).store.current.clone();
        let clip = now.active_clip.as_ref().map(|k| now.clips[k].clone());
        let clip_2d = now.active_clip_2d.as_ref().map(|k| now.clips_2d[k].clone());
        serde_json::to_value((now.rig.as_deref(), clip.as_deref(), now.rig_2d.as_deref(), clip_2d.as_deref())).unwrap()
    };
    fn same(a: &serde_json::Value, b: &serde_json::Value) -> bool {
        use serde_json::Value::{Array, Number, Object};
        match (a, b) {
            (Number(a), Number(b)) => (a.as_f64().unwrap() - b.as_f64().unwrap()).abs() < 1e-7,
            (Array(a), Array(b)) => a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same(a, b)),
            (Object(a), Object(b)) => a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same(a.1, b.1)),
            _ => a == b,
        }
    }
    let mut wrong = Vec::new();
    let mut check = |metres: &str, millimetres: &str| {
        if !same(&of("units(\"m\")", metres), &of("units(\"mm\")", millimetres)) {
            wrong.push(millimetres.to_string());
        }
    };
    let hero = "biped_rig(\"h\", res=12, cor=false)";
    for stage in ["cloth_cape()", "cloth_skirt()", "cloth_panel()", "cloth_hair()", "groom_curves()"] {
        check(&format!("r = {hero} | {stage}"), &format!("r = {hero} | {stage}"));
    }
    let gears = "assembly() | part_gear(\"g\", teeth=12, module=M) | rig_from_parts(root=\"g\")";
    check(&format!("r = {}", gears.replace('M', "0.01")), &format!("r = {}", gears.replace('M', "10")));
    for script in ["r = rope_3d(\"r\")", "r = rope_2d(\"r\")", "r = biped_2d(\"h\") | cloth_cape() | cloth_skirt() | cloth_panel() | cloth_hair()"] {
        check(script, script);
    }
    let start = "animate(name=\"c\", duration=0.6, fps=10)";
    for stage in ["walk_cycle()", "run_cycle()", "crouch_walk()", "strafe_pack()", "jump_arc()", "dodge_roll()", "swing_attack()", "hitbox(\"a\")", "hitstop(0.2)", "foot_lock()"] {
        for rig in [hero, "biped_2d(\"h\")"] {
            let script = format!("r = {rig} | {start} | walk_cycle(stride=N) | {stage}");
            check(&script.replace('N', "0.7"), &script.replace('N', "700"));
        }
    }
    for (metres, millimetres) in [
        ("H | S | run_cycle(speed=3, stride=1.25)", "H | S | run_cycle(speed=3000, stride=1250)"),
        ("H | S | crouch_walk(speed=0.5, stride=0.5)", "H | S | crouch_walk(speed=500, stride=500)"),
        ("H | S | strafe_pack(speed=1, stride=0.75)", "H | S | strafe_pack(speed=1000, stride=750)"),
        ("Q | S | quadruped_gait(speed=2)", "Q | S | quadruped_gait(speed=2000)"),
        ("W | S | walk_cycle(speed=1, stride=0.75)", "W | S | walk_cycle(speed=1000, stride=750)"),
        ("W | S | run_cycle(speed=3, stride=1.25)", "W | S | run_cycle(speed=3000, stride=1250)"),
        ("W | S | crouch_walk(speed=0.5, stride=0.5)", "W | S | crouch_walk(speed=500, stride=500)"),
        ("W | S | strafe_pack(speed=1, stride=0.75)", "W | S | strafe_pack(speed=1000, stride=750)"),
        ("D | S | quadruped_gait(speed=2)", "D | S | quadruped_gait(speed=2000)"),
        ("H | cloth_cape(width=0.36, length=0.95)", "H | cloth_cape(width=360, length=950)"),
        ("H | cloth_skirt(radius=0.17)", "H | cloth_skirt(radius=170)"),
        ("W | cloth_cape(width=0.08) | cloth_skirt(width=0.16) | cloth_panel(width=0.45)", "W | cloth_cape(width=80) | cloth_skirt(width=160) | cloth_panel(width=450)"),
    ] {
        let of = |s: &str| format!("r = {}", s.replace('S', start).replacen('H', hero, 1).replacen('Q', "quadruped_rig(\"q\")", 1).replacen('W', "biped_2d(\"h\")", 1).replacen('D', "quadruped_2d(\"q\")", 1));
        check(&of(metres), &of(millimetres));
    }
    assert!(wrong.is_empty(), "these differ in metres and millimetres:\n{}", wrong.join("\n"));
}

/// How far the points of the cape move from one frame to the next, for each pair of frames, seen from the bone it is
/// pinned to.
fn cape_steps(rig: &RigGraph, c: &Clip) -> Vec<f64> {
    let bone = &c.link_tracks[rig.cloths[0].pins[0].link.0];
    let seen = |k: usize| -> Vec<Vec3> {
        c.cloth_tracks[0].frames[k].iter().map(|&p| bone.rotations[k].inverse().rotate_vec3(p - bone.positions[k])).collect()
    };
    (1..c.num_frames()).map(|k| seen(k).iter().zip(&seen(k - 1)).map(|(a, b)| (*a - *b).length()).fold(0.0, f64::max)).collect()
}

#[test]
fn a_cape_holds_with_the_body_after_a_later_pose_stage() {
    let of = |stages: &str| solid(&format!("{HERO}c = {WALK} | cloth_sim(wind=(3,0,0)) | {stages}\n"));
    let (rig, c) = of("stepped(10) | look_at((2, 1, 1.2))");
    for (k, step) in cape_steps(&rig, &c).iter().enumerate().filter(|(k, _)| (k + 1) % 3 != 0).take_while(|(k, _)| k + 2 < c.num_frames()) {
        assert!(*step < 1e-6, "between frames {k} and {} the cape moves {step:.4} m while the body holds", k + 1);
    }
    let (rig, c) = of("stepped(10) | cloth_sim(wind=(3,0,0))");
    assert!(cape_steps(&rig, &c)[0] > 2e-3, "a cloth_sim() after the hold moves the cape at every frame");
    let (rig, c) = of("hitstop(0.2, frames=5, shake=0) | look_at((2, 1, 1.2))");
    let hit = c.times.partition_point(|&t| t < 0.2);
    for (k, step) in cape_steps(&rig, &c).iter().enumerate().skip(hit).take(3) {
        assert!(*step < 1e-6, "between frames {k} and {} the cape moves {step:.4} m while the body holds", k + 1);
    }
    for (stage, held) in [("stepped(10)", (0..17).filter(|k| (k + 1) % 3 != 0).collect::<Vec<_>>()), ("hitstop(0.2, frames=5, shake=0)", vec![6, 7, 8])] {
        let (rig, c) = flat(&format!("{HERO_2D}c = {WALK_2D} | {stage} | look_at((2, 1))\n"));
        let bone = &c.link_tracks[rig.cloths[0].pins[0].link.0];
        let seen = |k: usize| -> Vec<[f64; 2]> {
            let (sin, cos) = bone.angles[k].sin_cos();
            c.cloth_tracks[0].frames[k].iter().map(|&p| p - bone.positions[k]).map(|d| [cos * d.x + sin * d.y, cos * d.y - sin * d.x]).collect()
        };
        for k in held {
            let step = seen(k + 1).iter().zip(&seen(k)).map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1])).fold(0.0, f64::max);
            assert!(step < 1e-6, "2D, {stage}: between frames {k} and {} the cape moves {step:.4} m", k + 1);
        }
    }
}

#[test]
fn both_figures_of_a_pair_keep_their_hair() {
    let (rig, c) = solid(&format!("{HERO}a = {WALK}\nc = pair_scene(\"a\", \"a\")\n"));
    assert_eq!((rig.grooms.len(), c.groom_tracks.len()), (2, 2));
    for (groom, track) in rig.grooms.iter().zip(&c.groom_tracks) {
        assert_eq!(groom.name, track.groom_name);
        for (k, frame) in track.frames.iter().enumerate() {
            let root = c.sample_all_links(&rig, c.times[k])[groom.attach_link.0].transform_point(groom.guide_roots_local[0]);
            // A strand starts up to 3 cm beside its place on the head.
            assert!((frame[0] - root).length() < 0.032, "{}: the hair is {} m off the head", groom.name, (frame[0] - root).length());
        }
        let rest = rig.links[groom.attach_link.0].rest_world.transform_point(groom.guide_roots_local[0]);
        assert!((groom.guide_rest_cvs[0][0] - rest).length() < 0.032);
    }
    let one = solid(&format!("{HERO}a = {WALK}\n")).1;
    assert!((one.groom_tracks[0].frames[0][3] + Vec3::X * -0.55 - c.groom_tracks[0].frames[0][3]).length() < 1e-9);
}

#[test]
fn the_wind_reaches_every_clip_of_a_pack() {
    let pack = solid(&format!("{HERO}a = {WALK}\nc = {WALK} | pack_clips([\"a\"]) | cloth_sim(wind=(0,5,0))\n")).1;
    assert!(soft_gap(&pack, &pack.packed_clips[0]) < 1e-9);
    let pack = flat(&format!("{HERO_2D}a = {WALK_2D}\nc = {WALK_2D} | pack_clips([\"a\"]) | cloth_sim(wind=(-4,0))\n")).1;
    assert!(soft_gap_2d(&pack, &pack.packed_clips[0]) < 1e-9);
}

/// What hangs loose on a mirrored figure falls the mirrored way.
#[test]
fn a_loose_chain_on_a_mirrored_figure_swings_the_mirrored_way() {
    let rig = "r = skeleton_2d(\"m\") | bone(\"body\", head=(0,0), tail=(0,0.4)) | bone(\"tail\", parent=\"body\", head=(0,0.3), tail=(0.3,0.3)) | bone(\"tip\", parent=\"tail\", head=(0.3,0.3), tail=(0.5,0.35))\n";
    let of = |stages: &str| flat(&format!("{rig}c = r | animate(name=\"c\", duration=1, fps=20, loop=true) | actuate(\"j_tail\", to=60) | {stages}\n")).1;
    let (before, after) = (of("secondary_chain(bones=[\"tail\", \"tip\"]) | mirror_clip()"), of("mirror_clip() | secondary_chain(bones=[\"tail\", \"tip\"])"));
    let gap = apart_2d(&before, &after);
    assert!(gap < 0.01, "a bone is {gap:.3} m from its mirrored place");
}

/// A pair of geared wheels, and an arm with a hand that has nothing to do with them.
const GEARS_AND_ARM_2D: &str = r#"r = assembly_2d() | part_rect("base", size=(1,0.1)) | part_circle("w1", radius=0.1, at=(-0.4,0.2)) | part_circle("w2", radius=0.1, at=(-0.2,0.2)) | part_rect("arm", size=(0.3,0.04), at=(0.45,0.2)) | part_rect("hand", size=(0.1,0.04), at=(0.65,0.2))
  | rig_2d(root="base") | joint("j_drive", parent="base", child="w1", at=(-0.4,0.2)) | joint("j_slave", parent="base", child="w2", at=(-0.2,0.2)) | gear_couple("g", master="j_drive", slave="j_slave", ratio=-1) | joint("j_arm", parent="base", child="arm", at=(0.3,0.2)) | joint("j_hand", parent="arm", child="hand", at=(0.6,0.2))
"#;

const GEARS_AND_ARM: &str = r#"r = assembly() | part_box("base", size=(1,0.1,0.1)) | part_box("w1", size=(0.1,0.1,0.1), at=(-0.4,0,0.2)) | part_box("w2", size=(0.1,0.1,0.1), at=(-0.2,0,0.2)) | part_box("arm", size=(0.3,0.04,0.04), at=(0.45,0,0.2)) | part_box("hand", size=(0.1,0.04,0.04), at=(0.65,0,0.2))
  | rig_from_parts(root="base") | joint("j_drive", parent="base", child="w1", anchor=(-0.4,0,0.2), axis=(0,1,0)) | joint("j_slave", parent="base", child="w2", anchor=(-0.2,0,0.2), axis=(0,1,0)) | gear_couple("g", master="j_drive", slave="j_slave", ratio=-1) | joint("j_arm", parent="base", child="arm", anchor=(0.3,0,0.2), axis=(0,1,0)) | joint("j_hand", parent="arm", child="hand", anchor=(0.6,0,0.2), axis=(0,1,0))
"#;

#[test]
fn a_motor_leaves_the_limbs_of_other_machines_alone() {
    let start = "r | animate(name=\"c\", duration=1, fps=20, loop=false)";
    let drive = "actuate(\"j_drive\", to=100)";
    let part = |rig: &Rig2D, c: &Clip2D, name: &str| c.link_tracks[rig.link_id(name).unwrap().0].clone();
    for stages in ["keyframe(time=1, link=\"hand\", angle=45)", "keyframe(time=1, link=\"hand\", angle=45) | event(\"x\", at=0.1)", "secondary_chain(bones=[\"hand\"], wind=(3,0))", "stepped(5)"] {
        let of = |tail: &str| flat(&format!("{GEARS_AND_ARM_2D}c = {start} | actuate(\"j_arm\", to=90) | {stages}{tail}\n"));
        let ((rig, before), (_, after)) = (of(""), of(&format!(" | {drive}")));
        for name in ["arm", "hand"] {
            let (a, b) = (part(&rig, &before, name), part(&rig, &after, name));
            let gap = a.positions.iter().zip(&b.positions).map(|(p, q)| p.distance(*q)).chain(a.angles.iter().zip(&b.angles).map(|(p, q)| (p - q).abs())).fold(0.0, f64::max);
            assert!(gap < 1e-6, "2D, {stages}: the {name} is {gap:.3} off its place");
        }
        let slave = part(&rig, &after, "w2").angles;
        assert!((slave[20] + 100f64.to_radians()).abs() < 0.02, "2D, {stages}: the slave turns {}", slave[20].to_degrees());
    }
    for stages in ["secondary_chain(bones=[\"hand\"], halflife=0.2)", "stepped(5)"] {
        let of = |tail: &str| solid(&format!("{GEARS_AND_ARM}c = {start} | actuate(\"j_arm\", to=90) | {stages}{tail}\n"));
        let ((rig, before), (_, after)) = (of(""), of(&format!(" | {drive}")));
        for name in ["arm", "hand"] {
            let l = rig.link_id(name).unwrap().0;
            let (a, b) = (&before.link_tracks[l], &after.link_tracks[l]);
            let gap = a.positions.iter().zip(&b.positions).map(|(p, q)| (*p - *q).length()).chain(a.rotations.iter().zip(&b.rotations).map(|(p, q)| p.angle_between(*q))).fold(0.0, f64::max);
            assert!(gap < 1e-6, "{stages}: the {name} is {gap:.3} off its place");
        }
    }
}

/// The drive of one motor of a machine poses the whole machine again, and what is keyed on it stays keyed.
#[test]
fn a_keyframe_on_a_closed_machine_outlasts_its_next_motor() {
    let flag = FIVE_BAR_2D.replace(" | rig_2d(", " | part_rect(\"flag\", size=(0.02,0.1), at=(-0.1,0.45)) | rig_2d(").trim_end().to_string() + " | joint(\"j_flag\", parent=\"k1\", child=\"flag\", at=(-0.1,0.4))\n";
    let start = "r | animate(name=\"c\", duration=1, fps=10, loop=false) | actuate(\"m1\", to=25)";
    let key = "keyframe(time=1, link=\"flag\", angle=140)";
    let (_, whole) = flat(&format!("{flag}c = {start} | actuate(\"m2\", to=15) | {key}\n"));
    let (_, steps) = flat(&format!("{flag}c = {start} | {key}\nd = c | actuate(\"m2\", to=15)\n"));
    let gap = apart_2d(&whole, &steps);
    assert!(gap < 3e-3, "a part is {gap:.4} m from its place");
    // Packed or mirrored in between, too (BONEDRY-0133).
    let other = format!("{flag}b = r | animate(name=\"b\", duration=1, fps=10, loop=false) | actuate(\"m1\", to=10) | keyframe(time=1, link=\"flag\", angle=70)\n");
    let (_, packed) = flat(&format!("{other}c = {start} | {key}\nd = c | pack_clips([\"b\"]) | actuate(\"m2\", to=15)\n"));
    let gap = apart_2d(&whole, &packed);
    assert!(gap < 3e-3, "packed: a part is {gap:.4} m from its place");
    let flag_link = whole.link_tracks.iter().position(|t| t.link_name == "flag").unwrap();
    let turned = packed.packed_clips[0].link_tracks[flag_link].angles[10].to_degrees();
    assert!((turned - 70.0).abs() < 1e-6, "the flag of the second clip stands at {turned}");
    let (_, mirrored) = flat(&format!("{flag}c = {start} | {key} | mirror_clip() | actuate(\"m2\", to=15)\n"));
    let turned = mirrored.link_tracks[flag_link].angles[10].to_degrees();
    assert!((turned - 40.0).abs() < 1e-6, "mirrored: the flag stands at {turned}");
}

#[test]
fn the_motors_of_a_closed_machine_stay_put_in_a_pack() {
    let start = "r | animate(name=\"c\", duration=1, fps=10, loop=false)";
    let clips = format!("a = {start} | actuate(\"m1\", to=25)\nb = {start} | actuate(\"m1\", to=10)\n");
    for (pack, first, second) in [("a | pack_clips([\"b\"])", 25, 10), ("pack_clips([\"b\", \"a\"])", 10, 25), ("a | pack_clips([\"b\"]) | event(\"x\", at=0.1)", 25, 10)] {
        let alone = |to: i32| format!("{start} | actuate(\"m1\", to={to}) | actuate(\"m2\", to=15)\n");
        let (rig, c) = solid(&format!("{FIVE_BAR}{clips}c = {pack} | actuate(\"m2\", to=15)\n"));
        for (clip, to) in c.all_clips().into_iter().zip([first, second]) {
            let gap = apart(&rig, clip, &solid(&format!("{FIVE_BAR}c = {}", alone(to))).1);
            assert!(gap < 1e-3, "{pack}: a bar is {gap:.3} m from its place");
        }
        let (_, c) = flat(&format!("{FIVE_BAR_2D}{clips}c = {pack} | actuate(\"m2\", to=15)\n"));
        for (clip, to) in c.all_clips().into_iter().zip([first, second]) {
            let gap = apart_2d(clip, &flat(&format!("{FIVE_BAR_2D}c = {}", alone(to))).1);
            assert!(gap < 1e-3, "2D, {pack}: a bar is {gap:.3} m from its place");
        }
    }
    // One clip into the next: the first motor stands where the clips have it.
    let (rig, c) = solid(&format!("{FIVE_BAR}{clips}c = transition(\"a\", \"b\") | actuate(\"m2\", to=15)\n"));
    let bar = rig.joints[rig.joint_id("m1").unwrap().0].child;
    let turned = c.sample_link_pose(bar, 1.0).unwrap().rot.angle_between(rig.links[bar.0].rest_world.rot).to_degrees();
    assert!((turned - 25.0).abs() < 1.0, "in a transition the first motor stands at {turned:.1} degrees");
}

#[test]
fn the_motors_of_a_mirrored_machine_stay_put() {
    let start = "r | animate(name=\"c\", duration=1, fps=10, loop=false)";
    // The five bars in the plane of the mirror's left and right, with sides in their names.
    let sided = r#"r = assembly() | part_box("base", size=(0.05,0.5,0.02)) | part_box("c_L", size=(0.02,0.02,0.3), at=(0,0.2,0.15)) | part_box("c_R", size=(0.02,0.02,0.3), at=(0,-0.2,0.15)) | part_box("k_L", size=(0.02,0.2,0.02), at=(0,0.1,0.4)) | part_box("k_R", size=(0.02,0.2,0.02), at=(0,-0.1,0.4))
  | rig_from_parts(root="base") | joint("m_L", parent="base", child="c_L", anchor=(0,0.2,0), axis=(1,0,0)) | joint("m_R", parent="base", child="c_R", anchor=(0,-0.2,0), axis=(1,0,0)) | joint("e_L", parent="c_L", child="k_L", anchor=(0,0.2,0.3), axis=(1,0,0)) | joint("e_R", parent="c_R", child="k_R", anchor=(0,-0.2,0.3), axis=(1,0,0)) | loop_connect("top", a="k_L", b="k_R", at=(0,0,0.5))
"#;
    let (rig, whole) = solid(&format!("{sided}c = {start} | actuate(\"m_L\", to=25) | actuate(\"m_R\", to=15) | mirror_clip()\n"));
    let (_, steps) = solid(&format!("{sided}c = {start} | actuate(\"m_L\", to=25) | mirror_clip() | actuate(\"m_L\", to=-15)\n"));
    let gap = apart(&rig, &whole, &steps);
    assert!(gap < 1e-3, "a bar is {gap:.3} m from its place");
    let (_, whole) = flat(&format!("{FIVE_BAR_2D}c = {start} | actuate(\"m1\", to=25) | actuate(\"m2\", to=15) | mirror_clip()\n"));
    let (_, steps) = flat(&format!("{FIVE_BAR_2D}c = {start} | actuate(\"m1\", to=25) | mirror_clip() | actuate(\"m2\", to=15)\n"));
    let gap = apart_2d(&whole, &steps);
    assert!(gap < 1e-3, "2D: a bar is {gap:.3} m from its place");
}

/// A gear counts the whole turns of a motor, also of one that a later drive holds where it is.
#[test]
fn a_held_motor_does_not_turn_its_gear_over() {
    let geared = |rig: &str, crank: &str, joint: &str| rig.replacen(" | part_", &format!(" | {crank} | part_"), 1).trim_end().to_string() + " | " + joint + " | gear_couple(\"g\", master=\"m0\", slave=\"m1\", ratio=0.1)\n";
    let solid_rig = geared(FIVE_BAR, "part_box(\"w0\", size=(0.1,0.02,0.1), at=(0,0,0.1))", "joint(\"m0\", parent=\"base\", child=\"w0\", anchor=(0,0,0.1), axis=(0,1,0))");
    let flat_rig = geared(FIVE_BAR_2D, "part_circle(\"w0\", radius=0.05, at=(0,0.1))", "joint(\"m0\", parent=\"base\", child=\"w0\", at=(0,0.1))");
    for turn in ["from=0, to=300", "from=90, to=400", "from=-180, to=100", "from=180, to=-100", "from=270, to=400", "from=-300, to=0", "from=700, to=400", "from=1100, to=1200"] {
        let start = format!("c = r | animate(name=\"c\", duration=1, fps=20, loop=false) | actuate(\"m0\", {turn})");
        let steps = |rig: &str| format!("{rig}{start}\nd = c | actuate(\"m2\", to=15)\n");
        let whole = |rig: &str| format!("{rig}{start} | actuate(\"m2\", to=15)\n");
        // The torque of the motor, which a jump by a whole turn drives up.
        let torque = |all: &[(String, f64)]| all.iter().filter(|(name, _)| name == "m0").map(|t| t.1).fold(0.0, f64::max);
        let ((rig, a), (_, b)) = (solid(&whole(&solid_rig)), solid(&steps(&solid_rig)));
        let (gap, effort) = (apart(&rig, &a, &b), torque(&b.peak_joint_torques) / torque(&a.peak_joint_torques));
        assert!(gap < 1e-3 && effort < 1.1, "{turn}: a bar is {gap:.3} m from its place, at {effort:.1} times the torque");
        let (a, b) = (flat(&whole(&flat_rig)).1, flat(&steps(&flat_rig)).1);
        let (gap, effort) = (apart_2d(&a, &b), torque(&b.peak_joint_torques) / torque(&a.peak_joint_torques));
        assert!(gap < 1e-3 && effort < 1.1, "2D, {turn}: a bar is {gap:.3} m from its place, at {effort:.1} times the torque");
    }
}

#[test]
fn a_cape_moves_again_once_the_held_poses_are_smoothed() {
    let of = |stages: &str| solid(&format!("{HERO}c = {WALK} | cloth_sim(wind=(3,0,0)) | stepped(10) | {stages}\n"));
    for stage in ["polish_motion()", "clean_mocap()", "clean_mocap(denoise=0, loop_blend=true)"] {
        let (rig, c) = of(stage);
        let steps = cape_steps(&rig, &c);
        // The last frames, which every one of these changes.
        let held = steps.len() - 2;
        assert!(steps[held] > 1e-5, "{stage}: the cape holds still while the body moves");
    }
    let (_, c) = flat(&format!("{HERO_2D}c = {WALK_2D} | stepped(10) | polish_motion()\n"));
    assert!(c.holds.is_empty(), "2D: the cape holds still while the body moves");
}

#[test]
fn a_side_view_of_a_clip_keeps_its_wind_and_its_holds() {
    for turn in ["", " | turn(90)"] {
        let of = |stages: &str, after: &str| flat(&format!("{HERO}w = {WALK} | {stages}{turn}\nflat = biped_2d(\"f\") | cloth_cape()\nc = flat | retarget(\"w\"){after}\n")).1;
        let gap = soft_gap_2d(&of("cloth_sim(wind=(4,2,1), gust=0)", ""), &of("event(\"x\", at=0.1)", " | cloth_sim(wind=(4,1), gust=0)"));
        assert!(gap < 1e-9, "{turn}: the cape is {gap:.3} m from where the wind blows it");
        let held = of("stepped(10)", "").holds;
        assert!(held.len() > 4 && held[1] == held[0] && held[3] == held[4], "{held:?}");
    }
}

#[test]
fn an_empty_animation_is_packed_as_a_figure_that_stands() {
    let idle = "idle = hero | animate(name=\"idle\", duration=0.6, fps=30)\n";
    let names = |want: &[&str], got: Vec<(String, usize)>| {
        assert_eq!(got.iter().map(|(n, _)| n.as_str()).collect::<Vec<_>>(), want);
        assert!(got.iter().all(|(_, tracks)| *tracks > 3), "{got:?}");
    };
    for (pack, want) in [("idle | pack_clips([\"walk\"])", ["idle", "walk"]), ("walk | pack_clips([\"idle\"])", ["walk", "idle"]), ("pack_clips([\"idle\", \"walk\"])", ["idle", "walk"])] {
        let c = solid(&format!("{HERO}{idle}walk = {WALK}\nc = {pack}\n")).1;
        names(&want, c.all_clips().iter().map(|c| (c.name.clone(), c.link_tracks.len())).collect());
        assert!(c.all_clips().iter().all(|c| c.cloth_tracks.len() == 1 && c.groom_tracks.len() == 1), "{pack}: a clip has no cape");
        let c = flat(&format!("{HERO_2D}{idle}walk = {WALK_2D}\nc = {pack}\n")).1;
        names(&want, c.all_clips().iter().map(|c| (c.name.clone(), c.link_tracks.len())).collect());
        assert!(c.all_clips().iter().all(|c| c.cloth_tracks.len() == 1), "2D, {pack}: a clip has no cape");
    }
    for stage in ["transition(\"idle\", \"walk\")", "mirror_clip(\"idle\")", "pair_scene(\"idle\", \"walk\")"] {
        run(&format!("{HERO}{idle}walk = {WALK}\nc = {stage}\n")).unwrap_or_else(|e| panic!("{e}"));
        run(&format!("{HERO_2D}{idle}walk = {WALK_2D}\nc = {stage}\n")).unwrap_or_else(|e| panic!("2D: {e}"));
    }
    for hero in [HERO, HERO_2D] {
        assert!(refusal(&format!("{hero}walk = {WALK}\nc = walk | pack_clips([\"hero\"])\n")).contains("'hero' not found"));
        assert!(refusal(&format!("{hero}walk = {WALK}\nc = hero | pack_clips([\"hero\"])\n")).contains("'hero' not found"));
    }
}

/// A post with a part that slides on it, and one that turns.
fn post(axis: &str) -> String {
    format!("r = assembly_2d() | part_rect(\"base\", size=(0.1,0.1)) | part_rect(\"post\", size=(0.1,0.4), at=(0,0.3)) | part_rect(\"lift\", size=(0.1,0.1), at=(0.2,0.4)) | part_rect(\"arm\", size=(0.3,0.05), at=(-0.2,0.4)) | rig_2d(root=\"base\")
  | joint(\"j_post\", parent=\"base\", child=\"post\", at=(0,0.1)) | joint(\"slide\", type=\"slider\", parent=\"post\", child=\"lift\", at=(0.1,0.35), axis={axis}, range=(-0.1,0.5)) | joint(\"elbow\", parent=\"post\", child=\"arm\", at=(-0.05,0.4), range=(-10,60))\n")
}

#[test]
fn a_joint_reads_the_same_however_its_parent_is_turned_over() {
    let poses = |rig: &Rig2D, c: &Clip2D, j: usize, k: usize| {
        let j = &rig.joints[j];
        let at = |l: bonedry_core::LinkId| c.sample_link_pose(l, c.times[k]).unwrap();
        (at(j.parent), at(j.child))
    };
    for axis in ["(0,1)", "(1,0)", "(0.6,0.8)"] {
        for scale in ["(1,1)", "(-1,1)", "(1,-1)", "(-1,-1)"] {
            let moves = "actuate(\"slide\", to=0.4) | actuate(\"elbow\", to=50)";
            let (mut rig, c) = flat(&format!("{}c = r | animate(name=\"c\", duration=1, fps=10, loop=false) | {moves} | keyframe(time=0, link=\"post\", scale={scale})\n", post(axis)));
            for (j, want) in [(1, 0.4), (2, 50f64.to_radians())] {
                let (parent, child) = poses(&rig, &c, j, 10);
                let got = rig.joints[j].value_at(&rig, &parent, &child);
                assert!(bonedry_core::d2::angle_diff(got, want).abs() < 1e-3, "axis {axis}, scale {scale}: {} reads {got:.3}, not {want:.3}", rig.joints[j].name);
            }
            // The same figure drawn turned over from the start.
            let (parent, _) = poses(&rig, &c, 1, 10);
            let slide = rig.joints[1].clone();
            rig.links[slide.parent.0].rest_world.scale = parent.scale;
            assert!(slide.axis_world(&rig, &parent).distance(parent.rot.rotate(slide.axis_parent)) < 1e-9, "axis {axis}, rest scale {scale}");
        }
    }
    let report = run(&format!("{}c = r | animate(name=\"c\", duration=1, fps=10, loop=false) | actuate(\"slide\", to=0.4) | keyframe(time=0, link=\"post\", scale=(-1,1))\n", post("(0,1)"))).unwrap().last_lint.unwrap();
    assert!(!serde_json::to_string(&report).unwrap().contains("slide"), "{report:?}");
}

#[test]
fn a_mirrored_figure_falls_with_its_slides_on_their_lines() {
    for axis in ["(0,1)", "(0.6,0.8)"] {
        for over in ["event(\"x\", at=0.1)", "mirror_clip()", "keyframe(time=0, link=\"post\", scale=(-1,1))"] {
            let (rig, c) = flat(&format!("{}c = r | animate(name=\"c\", duration=0.3, fps=30, loop=false) | actuate(\"slide\", to=0.4, ease=\"linear\") | {over} | ragdoll_death(at=0.3)\n", post(axis)));
            let j = &rig.joints[1];
            for &t in &c.times {
                let (parent, child) = (c.sample_link_pose(j.parent, t).unwrap(), c.sample_link_pose(j.child, t).unwrap());
                let off = child.transform_point(j.anchor_child) - parent.transform_point(j.anchor_parent);
                let (along, across) = (off.dot(j.axis_world(&rig, &parent)), off.dot(j.axis_world(&rig, &parent).perp()));
                assert!((-0.13..0.53).contains(&along) && across.abs() < 0.03, "axis {axis}, {over}: at {t:.2} s the slide stands at {along:.2}, {across:.2} m off its line");
            }
        }
    }
}

#[test]
fn a_loose_bone_that_is_turned_over_stays_on_its_joint() {
    let of = |scale: &str| flat(&format!("{}c = r | animate(name=\"c\", duration=1, fps=20, loop=true) | keyframe(time=0, link=\"arm\", scale={scale}) | secondary_chain(bones=[\"arm\"])\n", post("(0,1)")));
    let ((rig, plain), arm) = (of("(1,1)"), 2);
    for scale in ["(-1,1)", "(1,-1)", "(1.5,1)"] {
        let (_, c) = of(scale);
        let j = &rig.joints[arm];
        for &t in &c.times {
            let at = |c: &Clip2D, l: bonedry_core::LinkId| -> Transform2D { c.sample_link_pose(l, t).unwrap() };
            let gap = at(&c, j.parent).transform_point(j.anchor_parent).distance(at(&c, j.child).transform_point(j.anchor_child));
            assert!(gap < 1e-6, "scale {scale}: the arm hangs {gap:.3} m off its joint");
        }
        let way = |c: &Clip2D| { let p = at_end(c, j.child); p.transform_point(Vec2::X) - p.transform_point(Vec2::ZERO) };
        if scale == "(-1,1)" {
            // Drawn the other way round it starts on the other side, and gravity still draws it down.
            assert!(way(&c).y < 0.0 && way(&plain).y < 0.0, "{:?} {:?}", way(&c), way(&plain));
        }
    }
}

fn at_end(c: &Clip2D, l: bonedry_core::LinkId) -> Transform2D {
    c.sample_link_pose(l, c.duration).unwrap()
}
