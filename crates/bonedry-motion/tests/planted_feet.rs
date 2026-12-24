//! jump_arc and dodge_roll stand on their feet before lift-off and after landing (BONEDRY-0025).

use bonedry_bind::{build_biped_2d, build_standard_biped_rig, GvbConfig};
use bonedry_core::{Clip, Clip2D, LintReport, Rig2D, RigGraph, Rot2, Vec2, Vec3};
use bonedry_lint::{lint_rig_and_clip, lint_rig_and_clip_2d, LintConfig};
use bonedry_motion::{
    apply_additive_layer_2d, apply_additive_layer_3d, apply_foot_lock_2d, apply_squash_stretch_2d, apply_squash_stretch_3d, generate_crouch_walk_3d, generate_run_cycle_2d,
    generate_run_cycle_3d, generate_swing_attack_3d, generate_walk_cycle, StrideWheelConfig, generate_dodge_roll_2d, generate_dodge_roll_3d, generate_jump_arc_2d, generate_jump_arc_3d,
};

use std::f64::consts::PI;

const RATES: [f64; 3] = [30.0, 60.0, 120.0];
const LEGS: [[&str; 3]; 2] = [["thigh_L", "shin_L", "foot_L"], ["thigh_R", "shin_R", "foot_R"]];

fn config() -> LintConfig {
    LintConfig { check_swept_collision: false, ..LintConfig::default() }
}

/// No foot slides or sinks. At 30 fps, the rate the examples use, nothing jerks either; the jerk limit
/// is not made for higher rates, where any change of speed reads as a spike.
fn assert_clean(name: &str, fps: f64, report: &LintReport) {
    let bad = |code: &str| code.starts_with("FOOT_SLIDE") || code.starts_with("FLOOR") || (fps == 30.0 && code.starts_with("LDLJ"));
    let found: Vec<_> = report.issues.iter().filter(|i| bad(&i.code)).map(|i| &i.message).collect();
    assert!(found.is_empty(), "{name} at {fps} fps: {found:?}");
}

/// Bone `a` holds bone `b` at every frame; `gap(k)` is from where `a`, as turned at frame `k`, holds `b`, to `b`.
fn assert_joined(name: &str, a: &str, b: &str, frames: usize, gap: impl Fn(usize) -> Vec3) {
    for k in 0..frames {
        assert!(gap(k).length() < 1e-3, "{name}: {b} is {:.3} m off {a} at frame {k}", gap(k).length());
    }
}

/// Every leg keeps its bone lengths; each foot starts where it rests and ends `travel` from there.
fn assert_legs(name: &str, frames: usize, travel: Vec3, rest: impl Fn(&str) -> Vec3, at: impl Fn(&str, usize) -> Vec3) {
    for [thigh, shin, foot] in LEGS {
        for k in 0..frames {
            for (a, b) in [(thigh, shin), (shin, foot)] {
                let stretch = (at(b, k) - at(a, k)).length() - (rest(b) - rest(a)).length();
                assert!(stretch.abs() < 1e-3, "{name}: {a} to {b} is {stretch:.4} m off its length at frame {k}");
            }
        }
        assert!((at(foot, 0) - rest(foot)).length() < 1e-3, "{name}: {foot} does not start where it rests");
        let end = at(foot, frames - 1) - rest(foot) - travel;
        assert!(end.length() < 1e-3, "{name}: {foot} lands {:.3} m from its spot", end.length());
    }
}

#[test]
fn jump_and_dodge_stand_on_their_feet() {
    let rig: RigGraph =
        build_standard_biped_rig("hero", &GvbConfig { resolution: 16, compute_cor: false, ..GvbConfig::default() }).unwrap();
    let check = |clip: Clip, fps: f64, travel: Vec3| {
        assert_clean(&clip.name, fps, &lint_rig_and_clip(&rig, Some(&clip), &config(), &[]));
        let id = |n: &str| rig.link_id(n).unwrap().0;
        let rest = |n: &str| rig.links[id(n)].rest_world;
        let at = |n: &str, k: usize| clip.link_tracks[id(n)].positions[k];
        let carried = |a: &str, b: &str, k: usize| {
            let turn = clip.link_tracks[id(a)].rotations[k].mul(rest(a).rot.conjugate());
            at(a, k) + turn.rotate_vec3(rest(b).pos - rest(a).pos)
        };
        for j in rig.joints.iter().filter(|j| !j.is_loop_closure) {
            let (a, b) = (&rig.links[j.parent.0].name, &rig.links[j.child.0].name);
            assert_joined(&clip.name, a, b, clip.num_frames(), |k| carried(a, b, k) - at(b, k));
        }
        assert_legs(&clip.name, clip.num_frames(), travel, |n| rest(n).pos, at);
    };
    let back_left = Vec3::new(-0.6, 0.8, 0.0);
    for fps in RATES {
        check(generate_jump_arc_3d(&rig, "jump", 0.75, fps, 0.65, 0.6), fps, Vec3::X * 0.6);
        check(generate_dodge_roll_3d(&rig, "dodge", 0.65, fps, Vec3::X, 1.35), fps, Vec3::X * 1.35);
        check(generate_dodge_roll_3d(&rig, "dodge back-left", 0.65, fps, back_left, 1.35), fps, back_left * 1.35);
    }
}

#[test]
fn jump_and_dodge_2d_stand_on_their_feet() {
    let rig = build_biped_2d("hero", "side");
    let flat = |v: Vec2| Vec3::new(v.x, 0.0, v.y);
    let check = |clip: Clip2D, fps: f64, travel: f64| {
        assert_clean(&clip.name, fps, &lint_rig_and_clip_2d(&rig, Some(&clip), &config(), &[]));
        let id = |n: &str| rig.link_id(n).unwrap().0;
        let rest = |n: &str| rig.links[id(n)].rest_world;
        let at = |n: &str, k: usize| clip.link_tracks[id(n)].positions[k];
        let carried = |a: &str, b: &str, k: usize| {
            let turn = Rot2::from_angle(clip.link_tracks[id(a)].angles[k] - rest(a).rot.angle());
            flat(at(a, k) + turn.rotate(rest(b).pos - rest(a).pos))
        };
        for j in rig.joints.iter().filter(|j| !j.is_loop_closure) {
            let (a, b) = (&rig.links[j.parent.0].name, &rig.links[j.child.0].name);
            assert_joined(&clip.name, a, b, clip.num_frames(), |k| carried(a, b, k) - flat(at(b, k)));
        }
        // Playback blends the stored angles as plain numbers, so a jump of a whole turn swings the bone round.
        for tr in &clip.link_tracks {
            for (k, pair) in tr.angles.windows(2).enumerate() {
                let step = pair[1] - pair[0];
                assert!(step.abs() < PI, "{}: {} jumps {step:.2} rad after frame {k}", clip.name, tr.link_name);
            }
        }
        assert_legs(&clip.name, clip.num_frames(), Vec3::X * travel, |n| flat(rest(n).pos), |n, k| flat(at(n, k)));
    };
    for fps in RATES {
        check(generate_jump_arc_2d(&rig, "2D jump", 0.75, fps, 0.65, 0.6), fps, 0.6);
        check(generate_dodge_roll_2d(&rig, "2D dodge", 0.62, fps, 1.0, 1.35), fps, 1.35);
        check(generate_dodge_roll_2d(&rig, "2D dodge back", 0.62, fps, -1.0, 1.35), fps, -1.35);
    }
}

/// A crouching walk and a layered chest leave no bone behind (BONEDRY-0072, 0052).
#[test]
fn crouching_and_layered_bodies_stay_joined() {
    let rig: RigGraph =
        build_standard_biped_rig("hero", &GvbConfig { resolution: 16, compute_cor: false, ..GvbConfig::default() }).unwrap();
    let id = |n: &str| rig.link_id(n).unwrap();
    let crouch = generate_crouch_walk_3d(&rig, "crouch", 30.0, 0.8, 0.55);
    let run = generate_run_cycle_3d(&rig, "run", 30.0, 3.2, 1.25, Vec3::X);
    let swing = generate_swing_attack_3d(&rig, "swing", 0.6, 30.0, "right", 30.0, 0.24);
    let chest = apply_additive_layer_3d(&rig, &run, &swing, &[id("chest")], 1.0, "chest");
    for clip in [&crouch, &chest] {
        for j in &rig.joints {
            let (a, b) = (&clip.link_tracks[j.parent.0], &clip.link_tracks[j.child.0]);
            for k in 0..clip.num_frames() {
                let gap = a.positions[k] + a.rotations[k].rotate_vec3(j.anchor_parent) - b.positions[k] - b.rotations[k].rotate_vec3(j.anchor_child);
                // A walk itself leaves 2 mm at the chest, which turns against the hips.
                assert!(gap.length() < 4e-3, "{}: {} is {:.3} m off {} at frame {k}", clip.name, b.link_name, gap.length(), a.link_name);
            }
        }
    }
    let walk = generate_walk_cycle(&rig, "walk", 30.0, &StrideWheelConfig { speed_mps: 0.8, stride_length_m: 0.55, ..Default::default() });
    let hips = |c: &Clip| c.link_tracks[id("pelvis").0].positions.iter().map(|p| p.z).sum::<f64>() / c.num_frames() as f64;
    assert!(hips(&walk) - hips(&crouch) > 0.1, "a crouch lowers the hips from {} to {}", hips(&walk), hips(&crouch));
    assert_clean("crouch", 30.0, &lint_rig_and_clip(&rig, Some(&crouch), &config(), &[]));

    let flat = build_biped_2d("hero", "side");
    let torso = flat.link_id("torso").unwrap();
    let run = generate_run_cycle_2d(&flat, "run", 0.6, 30.0, 2.5, 1.0);
    let mut lean = run.clone();
    lean.link_tracks[torso.0].angles.iter_mut().for_each(|a| *a += 0.4);
    let layered = apply_additive_layer_2d(&flat, &run, &lean, &[torso], 1.0, "torso 2D");
    let gap = |clip: &Clip2D, a: usize, b: usize, k: usize| {
        let j = flat.joints.iter().find(|j| (j.parent.0, j.child.0) == (a, b)).unwrap();
        let (a, b) = (&clip.link_tracks[a], &clip.link_tracks[b]);
        (a.positions[k] + Rot2::from_angle(a.angles[k]).rotate(j.anchor_parent) - b.positions[k] - Rot2::from_angle(b.angles[k]).rotate(j.anchor_child)).length()
    };
    for j in &flat.joints {
        for k in 0..layered.num_frames() {
            let (now, before) = (gap(&layered, j.parent.0, j.child.0, k), gap(&run, j.parent.0, j.child.0, k));
            // The torso takes the other clip's place on the hips; every other joint is the run's own.
            assert!(j.child == torso || (now - before).abs() < 1e-3, "2D {}: {now:.3} m apart at frame {k}, {before:.3} before", j.name);
        }
    }
}

/// A layer that weighs nothing changes nothing, on a squashed body too (BONEDRY-0052).
#[test]
fn a_layer_of_no_weight_changes_nothing() {
    let rig = build_standard_biped_rig("hero", &GvbConfig { resolution: 16, compute_cor: false, ..GvbConfig::default() }).unwrap();
    let mut run = generate_run_cycle_3d(&rig, "run", 30.0, 3.2, 1.25, Vec3::X);
    apply_squash_stretch_3d(&rig, &mut run, &[], 0.4, None, 0.2);
    let same = apply_additive_layer_3d(&rig, &run, &run, &[rig.link_id("chest").unwrap()], 0.0, "same");
    for (a, b) in run.link_tracks.iter().zip(&same.link_tracks) {
        for k in 0..run.num_frames() {
            assert!((a.positions[k] - b.positions[k]).length() < 1e-9 && (a.scales[k] - b.scales[k]).length() < 1e-9, "{} at frame {k}", a.link_name);
        }
    }
    let flat = build_biped_2d("hero", "side");
    let mut run = generate_run_cycle_2d(&flat, "run", 0.6, 30.0, 2.5, 1.0);
    apply_squash_stretch_2d(&flat, &mut run, &[], 0.4);
    let same = apply_additive_layer_2d(&flat, &run, &run, &[flat.link_id("torso").unwrap()], 0.0, "same");
    for (a, b) in run.link_tracks.iter().zip(&same.link_tracks) {
        for k in 0..run.num_frames() {
            assert!((a.positions[k] - b.positions[k]).length() < 1e-9 && (a.scales[k] - b.scales[k]).length() < 1e-9, "2D {} at frame {k}", a.link_name);
        }
    }
}

/// Pinning a 2D foot takes along what hangs from it (BONEDRY-0042).
#[test]
fn a_pinned_2d_foot_keeps_its_toe() {
    let mut rig: Rig2D = build_biped_2d("hero", "side");
    let foot = rig.link_id("foot_L").unwrap();
    let head = rig.links[foot.0].rest_world.pos + Vec2::new(0.14, -0.02);
    let toe = rig.add_bone_world("toe_L", Some(foot), head, head + Vec2::new(0.05, 0.0), -2, None).0;
    let mut clip = generate_jump_arc_2d(&rig, "jump", 0.75, 30.0, 0.65, 0.6);
    // Raise the whole figure, so that the lock has to pull the feet down.
    for track in &mut clip.link_tracks {
        track.positions.iter_mut().for_each(|p| p.y += 0.03);
    }
    let rest = (rig.links[toe].rest_world.pos - rig.links[foot.0].rest_world.pos).length();
    apply_foot_lock_2d(&rig, &mut clip, 0.12);
    for k in 0..clip.num_frames() {
        let d = (clip.link_tracks[toe].positions[k] - clip.link_tracks[foot.0].positions[k]).length();
        assert!((d - rest).abs() < 1e-3, "toe_L is {d:.3} m from the foot at frame {k}, at rest {rest:.3}");
    }
}

/// Rolling back, the figure curls up as it does rolling forward: played backwards, one is the other.
#[test]
fn a_2d_roll_back_tucks_the_same_way() {
    let rig = build_biped_2d("hero", "side");
    let [forth, back] = [1.0, -1.0].map(|way| generate_dodge_roll_2d(&rig, "dodge", 0.62, 30.0, way, 1.35));
    let bend = |clip: &Clip2D, a: &str, b: &str, k: usize| {
        let angle = |n: &str| clip.link_tracks[rig.link_id(n).unwrap().0].angles[k];
        angle(b) - angle(a)
    };
    let last = forth.num_frames() - 1;
    for (a, b) in [("pelvis", "torso"), ("pelvis", "thigh_L"), ("thigh_L", "shin_L"), ("thigh_R", "shin_R")] {
        for k in 0..=last {
            let (f, r) = (bend(&forth, a, b, last - k), bend(&back, a, b, k));
            assert!((f - r).abs() < 1e-6, "{a} to {b}: {r:.2} rad at frame {k} rolling back, {f:.2} rolling forward");
        }
    }
}
