//! The 3D figure that falls keeps its limbs whole and lies on the ground (BONEDRY-0121).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, JointKind, RigGraph, Vec3};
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
    let (_, c) = fall(&scene, "duration=0.6, impulse=(0,0,0)");
    let winds: Vec<_> = c.figures.iter().map(|f| f.cloth_sim.as_ref().map(|s| s.wind.x)).collect();
    assert_eq!(winds, [Some(3.0), Some(2.0)]);

    let flat = scene.replace("biped_rig", "biped_2d").replace(", res=12, cor=false", "").replace(",0,0))", ",0))");
    let mut engine = BoneDryEngine::new_in_memory();
    engine.eval_script(&format!("{flat}\n"), false, &[], None).unwrap();
    let now = engine.store.current.clone();
    let clip = &now.clips_2d[now.active_clip_2d.as_ref().unwrap()];
    let solid = bonedry_export::extrude_clip_2d_to_3d(now.rig_2d.as_deref().unwrap(), clip, 0.1);
    let winds: Vec<_> = solid.figures.iter().map(|f| f.cloth_sim.as_ref().map(|s| s.wind.x)).collect();
    assert_eq!(winds, [Some(3.0), Some(2.0)]);
}
