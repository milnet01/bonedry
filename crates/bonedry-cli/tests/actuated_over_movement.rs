//! A joint driven over a movement takes with it the parts that no joint holds.

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Axis, EqualityConstraint, LinkId, Quat, RigGraph, Transform, Vec3};
use bonedry_motion::{apply_actuate, generate_turntable, ActuateTarget, EaseMode};

fn machine() -> RigGraph {
    let script = r#"r = assembly() | part_box("base", size=(0.5,0.2,0.1), at=(0,0,0.05)) | part_box("arm", size=(0.05,0.05,0.5), at=(0.2,0,0.35)) | part_box("lamp", size=(0.05,0.05,0.05), at=(0.2,0,0.65)) | part_box("shade", size=(0.1,0.1,0.02), at=(0.2,0,0.7))
  | rig_from_parts(root="base", name="m") | joint("hinge", parent="base", child="arm", type="hinge", anchor=(0.2,0,0.1), axis=(0,1,0), range=(-60,60))
  | piston("ram", base="base", base_anchor=(-0.2,0,0.05), target="arm", target_anchor=(0,0,0.05), stroke=(0.1,0.9))
"#;
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(script, false, &[], None).unwrap();
    let mut rig = RigGraph::clone(engine.store.current.rig.as_deref().unwrap());
    // The shade is welded to the lamp and the lamp to the arm; neither has a joint.
    for (a, b) in [("shade", "lamp"), ("lamp", "arm")] {
        let [a, b] = [a, b].map(|n| rig.link_id(n).unwrap());
        let [pa, pb] = [a, b].map(|l: LinkId| rig.links[l.0].rest_world);
        rig.equalities.push(EqualityConstraint::Weld {
            name: format!("weld{}", a.0),
            link_a: a,
            anchor_a: Vec3::ZERO,
            link_b: b,
            anchor_b: pb.inverse_rigid().transform_point(pa.pos),
            rel_rot: Quat::IDENTITY,
            compliance: 0.0,
        });
    }
    rig
}

#[test]
fn a_piston_and_welded_parts_go_with_the_arm_they_are_on() {
    let rig = machine();
    let mut clip = generate_turntable(&rig, "t", 1.0, 10.0, 0.25, Axis::Z);
    let hinge = rig.joint_id("hinge").unwrap();
    let drive = ActuateTarget { joint_id: hinge, from: 0.0, to: 40f64.to_radians(), ease: EaseMode::Linear, cyclic: false, continuous: false };
    apply_actuate(&rig, &mut clip, &[drive]);

    let rest = |l: LinkId| rig.links[l.0].rest_world;
    let [arm, lamp, shade] = ["arm", "lamp", "shade"].map(|n| rig.link_id(n).unwrap());
    let ram = &rig.pistons[0];
    let foot = |p: Transform| p.transform_point(ram.base_anchor);
    let top = |p: Transform| p.transform_point(ram.target_anchor);
    let half = (rest(ram.cylinder_link).pos - foot(rest(ram.base_link))).length();
    for &t in &clip.times {
        let pose = |l: LinkId| clip.sample_link_pose(l, t).unwrap();
        let (from, to) = (foot(pose(ram.base_link)), top(pose(ram.target_link)));
        let along = (to - from).normalize_or_zero();
        for (part, at) in [(ram.cylinder_link, from + along * half), (ram.rod_link, to - along * half)] {
            let p = pose(part);
            assert!((p.pos - at).length() < 1e-6, "{} is at {:?} at {t} s, wanted {at:?}", rig.links[part.0].name, p.pos);
            assert!(p.rot.rotate_vec3(Vec3::Z).dot(along) > 1.0 - 1e-9, "{} points elsewhere at {t} s", rig.links[part.0].name);
        }
        for part in [lamp, shade] {
            let want = pose(arm).transform_point(rest(arm).inverse_rigid().transform_point(rest(part).pos));
            assert!((pose(part).pos - want).length() < 5e-3, "{} is {:.4} m off the arm at {t} s", rig.links[part.0].name, (pose(part).pos - want).length());
        }
    }
    let last = clip.sample_link_pose(arm, 1.0).unwrap().rot.rotate_vec3(Vec3::Z);
    assert!((last.z - 40f64.to_radians().cos()).abs() < 1e-3, "the arm leans to {last:?}");
}
