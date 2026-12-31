//! The 3D figure that falls keeps its limbs whole and lies on the ground (BONEDRY-0121).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, Clip2D, JointKind, RigGraph, Vec3};
use bonedry_motion::generate_ragdoll_death_3d;

/// Where the fall starts, in seconds.
const FALL: f64 = 0.1;

fn fall(start: &str, tail: &str) -> (RigGraph, Clip) {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    let script = format!("{start} | ragdoll_death(at={FALL}, {tail})\n");
    engine.eval_script(&script, false, &[], None).unwrap();
    let now = engine.store.current.clone();
    (now.rig.as_deref().unwrap().clone(), (*now.clips[now.active_clip.as_ref().unwrap()]).clone())
}

/// The widest gap of a joint on any frame, and the lowest corner of any part.
fn measure(rig: &RigGraph, c: &Clip) -> (f64, f64, String) {
    let (mut gap, mut low, mut name) = (0.0f64, f64::INFINITY, String::new());
    for (fi, _) in c.times.iter().enumerate().filter(|(_, t)| **t > FALL + 1e-6) {
        let at = |l: usize, p: Vec3| c.link_tracks[l].positions[fi] + c.link_tracks[l].rotations[fi].rotate_vec3(p);
        for j in rig.joints.iter().filter(|j| !j.is_loop_closure) {
            let d = (at(j.parent.0, j.anchor_parent) - at(j.child.0, j.anchor_child)).length();
            if d > gap {
                (gap, name) = (d, format!("{} on frame {fi}", j.name));
            }
        }
        for l in &rig.links {
            for v in l.mesh.iter().flat_map(|m| &m.positions) {
                low = low.min(at(l.id.0, *v).z);
            }
            low = low.min(at(l.id.0, l.bone_tail_local.unwrap_or(Vec3::ZERO)).z);
        }
    }
    (gap, low, name)
}

#[test]
fn the_limbs_stay_on_and_the_body_stays_above_the_ground() {
    let animate = "animate(name=\"c\", duration=0.4, fps=30, loop=false)";
    let starts = [
        format!("h = humanoid_balance_rig(\"h\")\nc = h | {animate} | idle_breathe()"),
        format!("h = biped_rig(\"h\", res=12, cor=false)\nc = h | {animate} | walk_cycle()"),
        format!("h = biped_rig(\"h\", res=12, cor=false)\nc = h | {animate} | run_cycle()"),
    ];
    let mut wrong = Vec::new();
    for (start, tail) in starts.iter().flat_map(|s| ["duration=2.4, impulse=(-3,0.2,1.5)", "duration=2.4, impulse=(2,1,0)", "duration=2.4, impulse=(0,0,0)"].map(|t| (s, t))) {
        let (rig, c) = fall(start, tail);
        let (gap, low, name) = measure(&rig, &c);
        let trunk = rig.link_id("chest").or_else(|| rig.link_id("pelvis")).unwrap().0;
        let p = &c.link_tracks[trunk].positions;
        let (end, still) = (p[p.len() - 1], p[p.len() - 1].distance(p[p.len() - 4]) * 10.0);
        println!("gap {gap:.4} at {name}, lowest {low:.3}, trunk ends at {:.2} going {still:.2} m/s: {start} {tail}", end.z);
        if gap > 0.01 || low < -0.03 || end.z > 0.45 {
            wrong.push(format!("{start} {tail}: {name} comes {gap:.3} m apart, the lowest part is at {low:.3} m, the trunk ends at {:.2} m", end.z));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// A knee that the clip bends past its limit does not snap back when the fall starts.
#[test]
fn an_overbent_knee_eases_back() {
    let start = "h = biped_rig(\"h\", res=12, cor=false)\nc = h | animate(name=\"c\", duration=0.4, fps=30, loop=false) | actuate(\"j_shin_L\", from=140, to=140)";
    let mut engine = BoneDryEngine::new_in_memory();
    engine.eval_script(&format!("{start}\n"), false, &[], None).unwrap();
    let now = engine.store.current.clone();
    let mut rig = now.rig.as_deref().unwrap().clone();
    let knee = rig.joint_id("j_shin_L").unwrap();
    // The clip bends it 140 degrees, and the figure that falls can bend it 86.
    let JointKind::Hinge { range, .. } = &mut rig.joints[knee.0].kind else { panic!("the knee is no hinge") };
    *range = Some((-0.05, 1.5));
    let c = generate_ragdoll_death_3d(&rig, &now.clips[now.active_clip.as_ref().unwrap()], FALL, 1.0, Vec3::ZERO, "f");
    let knee = rig.joint_by_name("j_shin_L").unwrap();
    let bend = |t: f64| knee.value_at(&c.sample_link_pose(knee.parent, t).unwrap(), &c.sample_link_pose(knee.child, t).unwrap()).to_degrees();
    let (before, after, end) = (bend(FALL), bend(FALL + 0.034), bend(1.0));
    assert!(before > 139.0 && (before - after).abs() < 20.0, "it goes from {before:.0} to {after:.0} degrees in one frame");
    assert!((-5.0..88.0).contains(&end), "it stays at {end:.0} degrees");
}

/// Each figure of a scene keeps its own wind when the scene falls, and when a flat scene is made solid.
#[test]
fn each_figure_keeps_its_wind() {
    let figure = |v: &str, x: i32| format!("{v} = biped_rig(\"{v}\", res=12, cor=false) | cloth_cape(\"cape_{v}\")\nc{v} = {v} | animate(name=\"c{v}\", duration=0.4, fps=20, loop=false) | idle_breathe() | cloth_sim(wind=({x},0,0))\n");
    // The second figure is turned to face the first, and its wind with it.
    let scene = format!("{}{}c = pair_scene(ca, cb)", figure("a", 3), figure("b", -2));
    let (rig, c) = fall(&scene, "duration=0.6, impulse=(0,0,0)");
    let winds: Vec<_> = c.figures.iter().map(|f| f.cloth_sim.as_ref().map(|s| s.wind.x)).collect();
    assert_eq!(winds, [Some(3.0), Some(2.0)]);
    assert!(rig.links.iter().all(|l| c.limp.iter().any(|s| s.link == l.id && s.start == FALL)));

    let flat = scene.replace("biped_rig", "biped_2d").replace(", res=12, cor=false", "").replace(",0,0))", ",0))");
    let mut engine = BoneDryEngine::new_in_memory();
    engine.eval_script(&format!("{flat}\n"), false, &[], None).unwrap();
    let now = engine.store.current.clone();
    let clip = &now.clips_2d[now.active_clip_2d.as_ref().unwrap()];
    let solid = bonedry_export::extrude_clip_2d_to_3d(now.rig_2d.as_deref().unwrap(), clip, 0.1);
    let winds: Vec<_> = solid.figures.iter().map(|f| f.cloth_sim.as_ref().map(|s| s.wind.x)).collect();
    assert_eq!(winds, [Some(3.0), Some(2.0)]);
}

/// A figure that glides before it falls is told of, and so is a foot that a fall pushes through the floor.
#[test]
fn a_fall_hides_no_slide_before_it() {
    let start = "h = biped_rig(\"h\", res=12, cor=false)\nc = h | animate(name=\"c\", duration=1, fps=30, loop=false) | idle_breathe()";
    let (rig, clip) = fall(start, "duration=1.0, impulse=(0,0,0)");
    let codes = |change: &dyn Fn(&mut Clip)| {
        let mut clip = clip.clone();
        change(&mut clip);
        let cfg = bonedry_lint::LintConfig { check_swept_collision: false, ..Default::default() };
        let issues = bonedry_lint::lint_rig_and_clip(&rig, Some(&clip), &cfg, &[]).issues;
        issues.into_iter().map(|i| i.code).filter(|c| c == "FOOT_SLIDE" || c == "FLOOR_PENETRATION").collect::<Vec<_>>()
    };
    assert!(codes(&|_| {}).is_empty());
    let twice = bonedry_motion::transition_inertial_quintic(&clip, &clip, 0.2, "twice");
    let starts: Vec<f64> = twice.limp.iter().filter(|s| s.link == rig.root).map(|s| s.start).collect();
    assert_eq!(starts, [FALL, clip.duration + FALL]);
    let mut flat = Clip2D::new("flat", 1.0, 10.0, false);
    flat.is_physics_sim = true;
    let solid = bonedry_export::extrude_clip_2d_to_3d(&bonedry_bind::build_biped_2d("k", "side"), &flat, 0.1);
    assert!(!solid.limp.is_empty());
    let shift = |c: &mut Clip, by: &dyn Fn(f64) -> Vec3| {
        let times = c.times.clone();
        c.link_tracks.iter_mut().for_each(|tr| tr.positions.iter_mut().zip(&times).for_each(|(p, t)| *p = *p + by(*t)));
    };
    assert!(codes(&|c| shift(c, &|t| Vec3::Y * (2.0 * t.min(FALL)))).contains(&"FOOT_SLIDE".to_string()));
    assert!(codes(&|c| shift(c, &|t| Vec3::Z * if t > 0.5 { -0.3 } else { 0.0 })).contains(&"FLOOR_PENETRATION".to_string()));
}

/// Nobody plants the feet of a figure that falls; the other figure's are checked as ever.
#[test]
fn only_the_feet_that_stand_are_checked_for_sliding() {
    let script = |a: &str| format!(
        "a = biped_rig(\"a\", res=12, cor=false)\nca = a | animate(name=\"ca\", duration=0.9, fps=30, loop=false) | {a}\n\
         b = biped_rig(\"b\", res=12, cor=false)\ncb = b | animate(name=\"cb\", duration=0.4, fps=30, loop=false) | idle_breathe() | ragdoll_death(at=0.05, duration=0.8, impulse=(-3,0.25,1.5))\n\
         c = pair_scene(ca, cb, offset_a=(-3,0,0))\n"
    );
    let slides = |a: &str| {
        let mut engine = BoneDryEngine::new_in_memory();
        engine.eval_script(&script(a), false, &[], None).unwrap();
        let now = engine.store.current.clone();
        let (rig, clip) = (now.rig.as_deref().unwrap(), &now.clips[now.active_clip.as_ref().unwrap()]);
        let mut clip = (**clip).clone();
        if a.contains("walk") {
            // Glide over the ground.
            for tr in clip.link_tracks.iter_mut().filter(|t| t.link_name.starts_with("a_")) {
                tr.positions.iter_mut().zip(&clip.times).for_each(|(p, t)| p.y += 2.0 * t);
            }
        }
        let report = bonedry_lint::lint_rig_and_clip(rig, Some(&clip), &bonedry_lint::LintConfig { check_swept_collision: false, ..Default::default() }, &[]);
        report.issues.iter().filter(|i| i.code == "FOOT_SLIDE").map(|i| i.message.clone()).collect::<Vec<_>>()
    };
    assert_eq!(slides("idle_breathe()"), Vec::<String>::new());
    let told = slides("walk_cycle()");
    assert!(!told.is_empty() && told.iter().all(|m| m.contains("'a_foot")), "{told:?}");
}

#[test]
fn a_fallen_figure_stays_fallen_while_the_scene_holds_it() {
    let mut engine = BoneDryEngine::new_in_memory();
    let fall_at = 0.05;
    let script = format!("a = biped_rig(\"a\", res=12, cor=false)\nca = a | animate(name=\"ca\", duration=1.5, fps=30, loop=false) | idle_breathe()\n\
                          b = biped_rig(\"b\", res=12, cor=false)\ncb = b | animate(name=\"cb\", duration=0.4, fps=30, loop=false) | idle_breathe() | ragdoll_death(at={fall_at}, duration=0.8, impulse=(-3,0.25,1.5))\n\
                          c = pair_scene(ca, cb, offset_a=(-3,0,0))\n");
    engine.eval_script(&script, false, &[], None).unwrap();
    let now = &engine.store.current;
    let (rig, clip) = (now.rig.as_deref().unwrap(), &now.clips[now.active_clip.as_ref().unwrap()]);
    let mut fallen = (*now.clips["cb"]).clone();
    assert!(clip.duration > fallen.duration + 0.5, "scene lasts {} s, fall lasts {} s", clip.duration, fallen.duration);
    for link in rig.links.iter().filter(|l| l.name.starts_with("b_")) {
        let spans: Vec<_> = clip.limp.iter().filter(|s| s.link == link.id).map(|s| (s.start, s.end)).collect();
        assert_eq!(spans, [(fall_at, clip.duration)], "fall span for {}", link.name);
    }
    let report = bonedry_lint::lint_rig_and_clip(rig, Some(clip), &bonedry_lint::LintConfig { check_swept_collision: false, ..Default::default() }, &[]);
    let issues: Vec<_> = report.issues.iter().filter(|i| matches!(i.code.as_str(), "FOOT_SLIDE" | "FLOOR_PENETRATION") && i.message.contains("'b_foot")).map(|i| &i.message).collect();
    assert!(issues.is_empty(), "{issues:?}");

    let early_end = fallen.duration - 0.2;
    let stale_end = fallen.duration + 0.2;
    let biped = bonedry_bind::build_standard_biped_rig("biped", &bonedry_bind::GvbConfig { resolution: 12, compute_cor: false, ..Default::default() }).unwrap();
    for (source_end, scene_end) in [(early_end, early_end), (stale_end, clip.duration)] {
        for span in &mut fallen.limp {
            span.end = source_end;
        }
        let (_, scene) = bonedry_motion::compose_pair_scene_3d(&biped, &now.clips["ca"], Vec3::ZERO, 0.0, &biped, &fallen, Vec3::ZERO, 0.0, false, "scene");
        let spans: Vec<_> = scene.limp.iter().map(|s| (s.start, s.end)).collect();
        assert_eq!(spans, vec![(fall_at, scene_end); fallen.limp.len()], "fall spans with source end {source_end}s");
    }
}

#[test]
fn hitstop_before_a_fall_moves_its_start_with_the_pose() {
    let start = "h = biped_rig(\"h\", res=12, cor=false)\nc = h | animate(name=\"c\", duration=0.4, fps=30, loop=false) | idle_breathe()";
    let (rig, clip) = fall(start, "duration=1.0, impulse=(-3,0.25,1.5)");
    let hold_frames = 2;
    let fall_frame = clip.times.partition_point(|&t| t < FALL);
    let moved_start = clip.times[fall_frame + hold_frames];
    let mut held = clip.clone();
    bonedry_motion::apply_hitstop_3d(&mut held, clip.times[1], hold_frames, 0.0);
    assert_eq!(held.sample_all_links(&rig, moved_start), clip.sample_all_links(&rig, FALL), "poses at the start of the fall");
    assert_eq!(held.limp.len(), rig.links.len(), "one fall span per link");
    for span in &held.limp {
        assert!((span.start - moved_start).abs() < 1e-9, "link {:?} starts falling at {}s, expected {moved_start}s", span.link, span.start);
    }
}

/// Two machines differ in the last digit of a sine, so a push that differs as little must give the same fall.
#[test]
fn a_last_digit_does_not_change_the_fall() {
    let mut engine = BoneDryEngine::new_in_memory();
    let script = "h = biped_rig(\"h\", res=12, cor=false)\nc = h | animate(name=\"c\", duration=0.4, fps=30, loop=false) | run_cycle()\n";
    engine.eval_script(script, false, &[], None).unwrap();
    let now = engine.store.current.clone();
    let (rig, clip) = (now.rig.as_deref().unwrap(), &now.clips[now.active_clip.as_ref().unwrap()]);
    let fall = |nudge: f64| {
        let mut clip = (**clip).clone();
        clip.link_tracks.iter_mut().flat_map(|t| &mut t.positions).for_each(|p| p.x += nudge);
        generate_ragdoll_death_3d(rig, &clip, FALL + nudge, 1.6, Vec3::new(-3.0, 0.2, 1.5), "f")
    };
    let first = fall(0.0);
    let others = (1..=12).filter(|k| {
        let other = fall(f64::from(*k) * 1e-15);
        first.link_tracks.iter().zip(&other.link_tracks).any(|(a, b)| a.positions.last().unwrap().distance(*b.positions.last().unwrap()) > 1e-9)
    });
    // A number may stand just between two roundings, but seldom does.
    assert!(others.count() <= 2);
}
