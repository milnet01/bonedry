//! A 2D script keeps its keyframes, its cape and its strict check whatever the order of its stages (BONEDRY-0055).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip2D, Rig2D};
use std::path::PathBuf;

fn run(script: &str, strict: bool) -> Result<BoneDryEngine, String> {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(script, strict, &[], None).map(|_| engine)
}

fn clip(script: &str) -> (Rig2D, Clip2D) {
    let now = run(script, false).unwrap_or_else(|e| panic!("{e}\n{script}")).store.current.clone();
    let key = now.active_clip_2d.as_ref().unwrap_or_else(|| panic!("no clip from {script}"));
    (now.rig_2d.as_deref().unwrap().clone(), (*now.clips_2d[key]).clone())
}

/// The most any joint of the figure comes apart, in metres.
fn worst_joint(rig: &Rig2D, clip: &Clip2D) -> f64 {
    let mut worst = 0.0f64;
    for &t in &clip.times {
        let poses = clip.sample_all_links(rig, t);
        for j in &rig.joints {
            let gap = poses[j.parent.0].transform_point(j.anchor_parent) - poses[j.child.0].transform_point(j.anchor_child);
            worst = worst.max(gap.length());
        }
    }
    worst
}

fn angle(rig: &Rig2D, clip: &Clip2D, link: &str, frame: usize) -> f64 {
    clip.link_tracks[rig.link_id(link).unwrap().0].angles[frame].to_degrees()
}

const HERO: &str = "h = biped_2d(\"h\", height=1.7)\n";
const WALK: &str = "h | animate(name=\"w\", duration=1, fps=10, loop=true)";

#[test]
fn a_keyframe_counts_before_and_after_a_generated_clip() {
    let key = "keyframe(time=0.5, link=\"head\", angle=140)";
    let (rig, plain) = clip(&format!("{HERO}c = {WALK} | walk_cycle()\n"));
    for stages in [
        format!("{key} | walk_cycle()"),
        format!("walk_cycle() | {key}"),
        format!("walk_cycle() | {key} | smooth(halflife=0.0001)"),
        format!("walk_cycle()\nd = c | {key}"),
    ] {
        let (_, c) = clip(&format!("{HERO}c = {WALK} | {stages}\n"));
        let got = angle(&rig, &c, "head", 5);
        assert!((got - 140.0).abs() < 1.0, "{stages}: the head is at {got}");
        // The head goes on riding the walk, and the rest of the figure is as it was.
        let head = rig.link_id("head").unwrap().0;
        for k in 0..11 {
            assert!(c.link_tracks[head].positions[k].distance(plain.link_tracks[head].positions[k]) < 0.01, "{stages}: frame {k}");
        }
    }
}

#[test]
fn what_hangs_on_a_keyed_bone_goes_with_it() {
    let (rig, c) = clip(&format!("{HERO}c = {WALK} | walk_cycle() | keyframe(time=0.5, link=\"torso\", angle=60)\n"));
    assert!((angle(&rig, &c, "torso", 5) - 60.0).abs() < 1e-6);
    let gap = worst_joint(&rig, &c);
    let (_, plain) = clip(&format!("{HERO}c = {WALK} | walk_cycle()\n"));
    let before = worst_joint(&rig, &plain);
    assert!(gap < before + 1e-6, "a joint comes {gap} m apart, {before} m without the keyframe");
}

#[test]
fn a_draw_order_counts_after_a_generated_clip() {
    let order = "draw_order(time=0.4, order=[\"head\", \"torso\"])";
    for stages in [format!("walk_cycle() | {order}"), format!("{order} | walk_cycle()"), format!("walk_cycle() | {order} | smooth()")] {
        let (_, c) = clip(&format!("{HERO}c = {WALK} | {stages}\n"));
        assert_eq!(c.draw_order_events.len(), 1, "{stages}");
    }
}

const ARM: &str = r#"r = skeleton_2d("arm") | bone("base", head=(0, -0.2), tail=(0, 0)) | bone("a", parent="base", head=(0, 0), tail=(1, 0))
  | bone("b", parent="a", head=(1, 0), tail=(2, 0)) | bone("grip", parent="b", head=(2, 0), tail=(2.2, 0))
"#;

#[test]
fn a_joint_is_driven_while_the_arm_reaches() {
    let reach = "ik_track(\"b\", path=[(1.2, 0.8), (0.8, 1.2)])";
    let turn = "actuate(\"j_grip\", from=0, to=60)";
    let start = "r | animate(name=\"c\", duration=1, fps=10, loop=false)";
    for stages in [format!("{reach} | {turn}"), format!("{turn} | {reach}")] {
        let (rig, c) = clip(&format!("{ARM}c = {start} | {stages}\n"));
        let b = rig.link_id("b").unwrap().0;
        let tip = c.sample_all_links(&rig, 1.0)[b].transform_point(bonedry_core::Vec2::new(1.0, 0.0));
        assert!(tip.distance(bonedry_core::Vec2::new(0.8, 1.2)) < 0.01, "{stages}: the arm ends at {tip:?}");
        let turned = angle(&rig, &c, "grip", 10) - angle(&rig, &c, "b", 10);
        assert!((turned - 60.0).abs() < 1.0, "{stages}: the grip turned {turned}");
        assert!(worst_joint(&rig, &c) < 0.01, "{stages}: {}", worst_joint(&rig, &c));
    }
}

/// The hand goes with an arm that two-bone IK moves.
#[test]
fn what_hangs_on_an_arm_moved_by_ik_goes_with_it() {
    for solver in ["two_bone", "fabrik", "sdls"] {
        let (rig, c) = clip(&format!("{ARM}c = r | animate(name=\"c\", duration=1, fps=10) | ik_track(\"b\", path=[(1.2, 0.8), (0.8, 1.2)], solver=\"{solver}\")\n"));
        let gap = worst_joint(&rig, &c);
        assert!(gap < 0.01, "{solver}: a joint comes {gap} m apart");
    }
}

#[test]
fn a_piped_export_has_the_cape_and_the_keyframes_and_is_checked() {
    let cape = "h = biped_2d(\"h\", height=1.7) | cloth_cape()\n";
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    let script = format!("{cape}{WALK} | walk_cycle() | draw_order(time=0.4, order=[\"head\"]) | export(out=[\"c.bd2d.json\"])\n");
    engine.eval_script(&script, false, &[], None).unwrap();
    let now = engine.store.current.clone();
    let c = &now.clips_2d[now.active_clip_2d.as_ref().expect("the clip is gone after export()")];
    assert_eq!((c.cloth_tracks.len(), c.draw_order_events.len()), (1, 1));
    let made = engine.take_captured_outputs();
    assert_eq!(made[0].path, PathBuf::from("c.bd2d.json"));
    assert!(String::from_utf8_lossy(&made[0].bytes).contains("draw_order_events"));
    // The strict check sees what is wrong with a clip that ends in export().
    let bad = "h | animate(name=\"w\", duration=1, fps=30, loop=true) | keyframe(time=0.5, link=\"pelvis\", at=(0, -3))";
    let alone = run(&format!("{HERO}c = {bad}\n"), true).err();
    let piped = run(&format!("{HERO}{bad} | export(out=[\"c.svg\"])\n"), true).err();
    assert!(alone.is_some(), "the check finds nothing wrong with this clip");
    assert_eq!(alone, piped);
}

fn clip_3d(script: &str) -> (bonedry_core::RigGraph, bonedry_core::Clip) {
    let now = run(script, false).unwrap_or_else(|e| panic!("{e}\n{script}")).store.current.clone();
    let key = now.active_clip.as_ref().unwrap_or_else(|| panic!("no clip from {script}"));
    (now.rig.as_deref().unwrap().clone(), (*now.clips[key]).clone())
}

/// How far the arm bends at the elbow on a frame, in degrees.
fn elbow(rig: &bonedry_core::RigGraph, clip: &bonedry_core::Clip, frame: usize) -> f64 {
    let turn = |n: &str| {
        let l = rig.link_id(n).unwrap().0;
        clip.link_tracks[l].rotations[frame].mul(rig.links[l].rest_world.rot.conjugate())
    };
    turn("upper_arm_L").angle_between(turn("forearm_L")).to_degrees()
}

/// In 3D too, a driven joint is laid over the movement, before or after the stage that makes it (BONEDRY-0108).
#[test]
fn a_3d_joint_is_driven_during_a_walk() {
    let start = "h = humanoid_balance_rig(\"h\")\nc = h | animate(name=\"w\", duration=1, fps=20, loop=true)";
    let bend = "actuate(\"elbow_L\", from=-70, to=-70)";
    let (rig, plain) = clip_3d(&format!("{start} | walk_cycle()\n"));
    for stages in [
        format!("walk_cycle() | {bend}"),
        format!("{bend} | walk_cycle()"),
        format!("walk_cycle() | {bend} | event(\"step\", time=0.2)"),
        format!("walk_cycle()\nd = c | {bend}"),
        format!("walk_cycle() | {bend} | avoid_collisions(mode=\"project\", swept=false)"),
    ] {
        let (_, c) = clip_3d(&format!("{start} | {stages}\n"));
        assert_eq!(c.num_frames(), plain.num_frames(), "{stages}");
        let last = c.num_frames() - 1;
        for frame in [0, last / 3, last] {
            let got = elbow(&rig, &c, frame);
            assert!((got - 70.0).abs() < 3.0, "{stages}: the elbow bends {got:.1} degrees on frame {frame}");
            for (moved, was) in c.link_tracks.iter().zip(&plain.link_tracks) {
                if moved.link_name != "forearm_L" && !stages.contains("avoid") {
                    let off = (moved.positions[frame] - was.positions[frame]).length();
                    assert!(off < 1e-9, "{stages}: {} is {off} m from its place in the walk", moved.link_name);
                }
            }
        }
        // The forearm hangs on its elbow.
        for j in rig.joints.iter().filter(|j| j.name == "elbow_L") {
            for frame in 0..=last {
                let at = |l: bonedry_core::LinkId, p| c.sample_link_pose(l, c.times[frame]).unwrap().transform_point(p);
                let gap = (at(j.parent, j.anchor_parent) - at(j.child, j.anchor_child)).length();
                assert!(gap < 5e-3, "{stages}: the elbow comes {gap} m apart on frame {frame}");
            }
        }
    }
}

#[test]
fn a_3d_joint_that_cannot_be_driven_is_refused() {
    let err = |joint: &str| run(&format!("c = humanoid_balance_rig(\"h\") | animate(name=\"w\") | actuate(\"{joint}\", to=40)\n"), false).err().unwrap_or_default();
    assert!(err("hip_L").contains("ball joint"), "{}", err("hip_L"));
    assert!(err("neck").contains("fixed"), "{}", err("neck"));
}

#[test]
fn an_export_of_a_clip_that_is_not_there_is_refused() {
    let script = |clip: &str| format!("h = humanoid_balance_rig(\"h\")\nwalk = h | animate(name=\"w\") | walk_cycle()\nexport(h, {clip}, out=[\"h.glb\"])\n");
    assert_eq!(run(&script("walk"), false).err(), None);
    for wrong in ["wlak", "h"] {
        let err = run(&script(wrong), false).err().unwrap_or_default();
        assert!(err.contains(&format!("'{wrong}' is not a clip")), "{err}");
    }
}

/// A figure or a clip may go straight into export(), in 3D as in 2D, and goes on from there (BONEDRY-0141).
#[test]
fn a_3d_clip_is_exported_at_the_end_of_a_pipe() {
    let start = "h = humanoid_balance_rig(\"h\") | cloth_cape()\n";
    let walk = "h | animate(name=\"w\", duration=1, fps=20, loop=true) | walk_cycle() | actuate(\"elbow_L\", from=-70, to=-70)";
    let files = |script: &str| run(&format!("{start}{script}\n"), false).unwrap_or_else(|e| panic!("{e}\n{script}")).take_captured_outputs();
    let named = files(&format!("c = {walk}\nexport(h, c, out=[\"a.glb\"])"));
    assert_eq!(named.len(), 1);
    for script in [format!("{walk} | export(out=[\"a.glb\"])"), format!("c = {walk} | export(out=\"a.glb\")\nd = c | event(\"x\", at=0.1)"), format!("c = {walk}\nc | export(out=[\"a.glb\"])")] {
        let piped = files(&script);
        assert_eq!(piped.len(), 1, "{script}");
        assert!(piped[0].bytes == named[0].bytes, "{script}: not the file that export(h, c) makes");
    }
    assert!(files("h | export(out=[\"a.glb\"])")[0].bytes == files("export(h, out=[\"a.glb\"])")[0].bytes);
    let still = "h | animate(name=\"w\", duration=1, fps=20)";
    assert!(files(&format!("{still} | export(out=[\"a.glb\"])"))[0].bytes == files(&format!("c = {still}\nexport(h, c, out=[\"a.glb\"])"))[0].bytes);
}

/// A cape follows a joint move that is laid on last, whether the clip gets a name or goes straight out.
#[test]
fn a_cape_follows_a_joint_move_laid_on_last() {
    let start = "h = assembly() | part_box(\"base\", size=(0.3,0.3,0.05)) | part_box(\"chest\", size=(0.2,0.3,0.4), at=(0,0,1.25)) | rig_from_parts(root=\"base\") \
                 | joint(\"waist\", parent=\"base\", child=\"chest\", anchor=(0,0,1), axis=(0,1,0)) | cloth_cape(attach=\"chest\")\n";
    let file = |script: &str| run(&format!("{start}{script}\n"), false).unwrap_or_else(|e| panic!("{e}\n{script}")).take_captured_outputs().remove(0).bytes;
    let (still, bend) = ("h | animate(name=\"w\", duration=1, fps=20)", "actuate(\"waist\", from=0, to=40)");
    let anew = file(&format!("d = {still} | {bend}\nexport(h, d, out=[\"a.glb\"])"));
    assert!(file(&format!("c = {still}\nd = c | {bend}\nexport(h, d, out=[\"a.glb\"])")) == anew, "named");
    assert!(file(&format!("c = {still}\nc | {bend} | export(out=[\"a.glb\"])")) == anew, "piped");
}

/// A misspelt setting is named, not passed over in silence.
#[test]
fn a_setting_that_no_stage_knows_is_refused() {
    for (script, want) in [
        ("h = biped_rig(\"h\") | animate(name=\"w\") | walk_cycle(stirde=0.7)\n", "walk_cycle(): nothing uses the argument 'stirde' here"),
        ("h = biped_2d(\"h\") | animate(name=\"w\") | walk_cycle(stirde=0.7)\n", "walk_cycle(): nothing uses the argument 'stirde' here"),
        ("h = biped_2d(\"h\") | animate(name=\"w\") | smooth(0.05, 3)\n", "smooth(): too many arguments without a name"),
    ] {
        let err = run(script, false).err().unwrap_or_default();
        assert!(err.contains(want), "{err}");
    }
    assert_eq!(run("h = biped_2d(\"h\") | animate(name=\"w\") | walk_cycle(stride=0.7) | smooth(halflife=0.05)\n", false).err(), None);
}

#[test]
fn a_2d_figure_is_as_tall_as_its_script_says() {
    let top = |make: &str| {
        let mut engine = BoneDryEngine::new_in_memory();
        engine.eval_script(&format!("h = {make}\n"), false, &[], None).expect(make);
        let rig = engine.store.current.rig_2d.as_deref().unwrap().clone();
        let points = |pick: fn(f64, f64) -> f64, from: f64| {
            rig.links.iter().flat_map(|l| l.mesh.iter().flat_map(|m| m.positions.iter().map(|&p| l.rest_world.transform_point(p).y))).fold(from, pick)
        };
        assert!(rig.joints.iter().all(|j| {
            let at = |l: bonedry_core::LinkId, p| rig.links[l.0].rest_world.transform_point(p);
            (at(j.parent, j.anchor_parent) - at(j.child, j.anchor_child)).length() < 1e-9
        }));
        (points(f64::max, f64::MIN), points(f64::min, f64::MAX))
    };
    assert!((top("biped_2d(\"h\")").0 - bonedry_bind::BIPED_2D_HEIGHT).abs() < 1e-3);
    assert!((top("biped_2d(\"h\", height=1.75)").0 - 1.75).abs() < 1e-3);
    let ((high, low), (high0, low0)) = (top("ragdoll_2d(\"h\", height=3.27)"), top("ragdoll_2d(\"h\")"));
    assert!((high - 2.0 * high0).abs() < 1e-3 && (low - 2.0 * low0).abs() < 1e-3);
    assert!(run("h = biped_2d(\"h\", height=0)\n", false).err().unwrap_or_default().contains("height must be"));
}

const LIMB: &str = r#"r = skeleton_2d("m") | bone("r", head=(0,0), tail=(0,0.3), radius=0.03) | bone("u", parent="r", head=(0,0.3), tail=(0,0.6), radius=0.03) | bone("f", parent="u", head=(0,0.6), tail=(0.3,0.6), radius=0.03) | bone("h", parent="f", head=(0.3,0.6), tail=(0.4,0.6), radius=0.02)
"#;

#[test]
fn a_joint_driven_after_a_mirror_stays_on_and_bends_the_mirrored_way() {
    let made = |stages: &str| clip(&format!("{LIMB}c = r | animate(name=\"w\", duration=1, fps=10, loop=false) | {stages}\n"));
    let (rig, after) = made("actuate(\"j_u\", from=0, to=40) | smooth(halflife=0.0001) | mirror_clip() | actuate(\"j_f\", from=0, to=30)");
    assert!(worst_joint(&rig, &after) < 1e-4, "a joint comes {} m apart", worst_joint(&rig, &after));
    let (_, before) = made("actuate(\"j_u\", from=0, to=40) | smooth(halflife=0.0001) | actuate(\"j_f\", from=0, to=30) | mirror_clip()");
    let (a, b) = (after.sample_all_links(&rig, 1.0), before.sample_all_links(&rig, 1.0));
    for l in &rig.links {
        assert!(a[l.id.0].pos.distance(b[l.id.0].pos) < 1e-3, "{}: {:?} or {:?}", l.name, a[l.id.0].pos, b[l.id.0].pos);
    }
}

#[test]
fn collisions_of_a_mirrored_clip_are_avoided_the_mirrored_way() {
    let made = |stages: &str| clip(&format!("{LIMB}c = r | animate(name=\"w\", duration=1, fps=10, loop=false) | actuate(\"j_u\", from=0, to=-70) | actuate(\"j_f\", from=0, to=-100) | smooth(halflife=0.0001) | {stages}\n"));
    let (rig, plain) = made("mirror_clip()");
    let (_, after) = made("mirror_clip() | avoid_collisions(margin=0.01)");
    let (_, before) = made("avoid_collisions(margin=0.01) | mirror_clip()");
    let end = |c: &Clip2D| c.sample_all_links(&rig, 1.0)[rig.link_id("h").unwrap().0].pos;
    assert!(end(&plain).distance(end(&before)) > 0.005, "nothing to avoid");
    assert!(end(&after).distance(end(&before)) < 1e-6, "{:?} or {:?}", end(&after), end(&before));
}

#[test]
fn avoiding_a_collision_leaves_the_second_figure_where_it_stands() {
    let script = |stage: &str| format!("{HERO}a = {WALK} | jump_cycle()\ns = pair_scene(\"a\", \"a\", offset_a=(-0.05,0), offset_b=(0.05,0)){stage}\n");
    let (rig, plain) = clip(&script(""));
    let (_, moved) = clip(&script(" | avoid_collisions()"));
    let mut changed = false;
    for (was, now) in plain.link_tracks.iter().zip(&moved.link_tracks) {
        changed |= was.angles.iter().zip(&now.angles).any(|(a, b)| (a - b).abs() > 1e-6);
        if !rig.joints.iter().any(|j| j.child == was.link_id) {
            for (a, b) in was.positions.iter().zip(&now.positions) {
                assert!(a.distance(*b) < 1e-9, "{} goes from {a:?} to {b:?}", was.link_name);
            }
        }
    }
    assert!(changed, "nothing collides");
}

#[test]
fn a_keyframe_after_a_roll_does_not_unwind_it() {
    let (rig, c) = clip(&format!("{HERO}c = h | animate(name=\"w\", duration=1, fps=30, loop=false) | dodge_roll(dir=1) | keyframe(time=0.9, link=\"torso\", angle=90)\n"));
    let torso = &c.link_tracks[rig.link_id("torso").unwrap().0].angles;
    assert!((torso[27].to_degrees() + 270.0).abs() < 1e-6 && (torso[30].to_degrees() + 270.0).abs() < 1e-6, "it ends at {}", torso[30].to_degrees());
    assert!(torso.windows(2).all(|w| (w[1] - w[0]).abs() < 0.6), "{torso:?}");
    // On a figure that stands still, a keyframe may ask for whole turns.
    let (rig, c) = clip(&format!("{HERO}c = {WALK} | keyframe(time=1, link=\"torso\", angle=450)\n"));
    assert!((angle(&rig, &c, "torso", 10) - 450.0).abs() < 1e-6);
}

#[test]
fn a_bone_turned_over_by_a_keyframe_takes_along_what_hangs_on_it() {
    let (rig, c) = clip(&format!("{LIMB}c = r | animate(name=\"w\", duration=1, fps=10, loop=false) | keyframe(time=1, link=\"f\", scale=(1,-1), angle=30)\n"));
    assert!((angle(&rig, &c, "h", 10) - 30.0).abs() < 1e-6);
    let (rig, c) = clip(&format!("{LIMB}c = r | animate(name=\"w\", duration=1, fps=10, loop=false) | keyframe(time=1, link=\"u\", scale=(1,-1))\n"));
    // The forearm stood to the right of the upper arm, so now it stands to the left.
    assert!((angle(&rig, &c, "f", 10).rem_euclid(360.0) - 180.0).abs() < 1e-6, "{}", angle(&rig, &c, "f", 10));
}
