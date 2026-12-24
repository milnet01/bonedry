//! A URDF is one tree with every part in its place, and its loss report tells what is not exact (BONEDRY-0065).

use bonedry_cli::BoneDryEngine;
use bonedry_core::RigGraph;
use bonedry_robotics::{emit_urdf_with_loss_report, UrdfLossReport};
use std::collections::HashMap;

fn robot(script: &str) -> (RigGraph, String, UrdfLossReport) {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(script, false, &[], None).unwrap_or_else(|e| panic!("{e}"));
    let rig = RigGraph::clone(engine.store.current.rig.as_deref().unwrap());
    let (xml, report) = emit_urdf_with_loss_report(&rig);
    (rig, xml, report)
}

fn between<'a>(s: &'a str, a: &str, b: &str) -> &'a str {
    let from = &s[s.find(a).unwrap_or_else(|| panic!("no {a} in {s}")) + a.len()..];
    &from[..from.find(b).unwrap()]
}

/// Every joint of the file: its name, its type, its two links and its lines.
fn joints(xml: &str) -> Vec<(String, String, String, String, &str)> {
    xml.split("<joint name=").skip(1).filter(|j| j.contains("<parent")).map(|j| {
        let j = j.split("</joint>").next().unwrap();
        (between(j, "\"", "\"").into(), between(j, "type=\"", "\"").into(), between(j, "parent link=\"", "\"").into(), between(j, "child link=\"", "\"").into(), j)
    }).collect()
}

/// One root, and nothing with two parents.
fn assert_one_tree(rig: &RigGraph, xml: &str) {
    let mut parent = HashMap::new();
    for (name, _, p, c, _) in joints(xml) {
        assert!(parent.insert(c.clone(), p).is_none(), "{c} has two parents, one by {name}");
    }
    let roots: Vec<&str> = rig.links.iter().map(|l| l.name.as_str()).filter(|n| !parent.contains_key(*n)).collect();
    assert_eq!(roots, [rig.links[rig.root.0].name.as_str()]);
    for l in &rig.links {
        let mut at = l.name.clone();
        for _ in 0..=rig.links.len() {
            at = parent.get(&at).cloned().unwrap_or(at);
        }
        assert_eq!(at, roots[0], "{} hangs in a ring", l.name);
    }
}

const DIGGER: &str = r#"r = assembly() | part_box("base", size=(0.4,0.4,0.1)) | part_box("boom", size=(0.8,0.1,0.1), at=(0.4,0,0.3)) | part_box("crate", size=(0.1,0.1,0.1), at=(1,1,0.05)) | part_box("rail", size=(0.1,0.1,0.1), at=(0,0.4,0.05)) | part_box("shuttle", size=(0.05,0.05,0.05), at=(0,0.4,0.2))
  | rig_from_parts(root="base", name="digger")
  | joint("lift", parent="base", child="boom", axis=(0,-1,0), anchor=(0,0,0.3), range=(-10,40))
  | joint("run", parent="rail", child="shuttle", type="slider", axis=(1,0,0), anchor=(0,0.4,0.2))
  | piston("ram", base="base", target="boom", base_anchor=(0.1,0,0.05), target_anchor=(0,0,-0.05), stroke=(0.1,0.6))
"#;

#[test]
fn a_robot_with_a_piston_and_loose_parts_is_one_tree() {
    let (rig, xml, report) = robot(DIGGER);
    assert_one_tree(&rig, &xml);
    let by: HashMap<String, (String, String)> = joints(&xml).into_iter().map(|(_, kind, p, c, _)| (c, (kind, p))).collect();
    let is = |c: &str| (by[c].0.as_str(), by[c].1.as_str());
    // The two halves of the piston stay with what they are mounted on. What nothing holds is free.
    assert_eq!((is("ram_cyl"), is("ram_rod")), (("fixed", "base"), ("fixed", "boom")));
    assert_eq!((is("crate"), is("rail"), is("shuttle")), (("floating", "base"), ("floating", "base"), ("prismatic", "rail")));
    for name in ["crate", "rail"] {
        assert!(report.approximated_features.iter().any(|e| e.kind == "loose_link" && e.links == [name]), "{name}");
    }
    assert!(report.dropped_features.iter().any(|e| e.kind == "closed_loop_piston"));
}

/// URDF asks for limits on every slide; without them a reader refuses the file.
#[test]
fn a_slide_without_limits_gets_wide_ones() {
    let (_, xml, report) = robot(DIGGER);
    let list = joints(&xml);
    let run = list.iter().find(|j| j.0 == "run").unwrap().4;
    assert!(between(run, "lower=\"", "\"").parse::<f64>().unwrap() <= -100.0 && between(run, "upper=\"", "\"").parse::<f64>().unwrap() >= 100.0);
    assert!(report.approximated_features.iter().any(|e| e.kind == "slider_without_limits" && e.name == "run"));
}

#[test]
fn the_report_names_every_shape_that_became_a_box() {
    let (_, _, report) = robot(DIGGER);
    let mut boxed: Vec<&str> = report.approximated_features.iter().filter(|e| e.kind == "shape_as_box").map(|e| e.name.as_str()).collect();
    boxed.sort_unstable();
    assert_eq!(boxed, ["ram_cyl", "ram_rod"]);
    let (_, _, report) = robot(r#"r = assembly() | part_box("a", size=(0.4,0.4,0.1)) | part_box("b", size=(0.1,0.1,0.3), at=(0,0,0.2)) | rig_from_parts(root="a", name="m") | joint("j", parent="a", child="b", anchor=(0,0,0.05), range=(-10,40))
"#);
    assert!(report.lossless, "{:?}", report.approximated_features);
}

#[test]
fn the_report_names_what_a_urdf_cannot_hold() {
    let (_, _, report) = robot(r#"r = biped_rig("hero", res=8) | cloth_cape("cape", attach="chest") | socket("grip", parent="forearm_R", at=(0,0,0.25)) | equip("sword", socket="grip")
"#);
    let kinds: Vec<&str> = report.dropped_features.iter().map(|e| e.kind.as_str()).collect();
    for kind in ["skinned_mesh", "cloth", "socket", "held_item"] {
        assert!(kinds.contains(&kind), "{kind} is not in {kinds:?}");
    }
}

#[test]
fn the_report_names_motors_and_pairs_across_a_loop_joint() {
    use bonedry_core::{ActuatorSpec, JointKind, Vec3};
    let (mut rig, _, report) = robot(r#"r = assembly() | part_box("a", size=(0.4,0.4,0.1)) | part_box("b", size=(0.1,0.1,0.3), at=(0,0,0.2)) | part_box("c", size=(0.1,0.1,0.3), at=(0.2,0,0.2)) | rig_from_parts(root="a", name="m")
  | joint("j", parent="a", child="b", anchor=(0,0,0.05), range=(-10,40)) | joint("k", parent="b", child="c", anchor=(0.1,0,0.3), range=(-10,40))
"#);
    assert!(report.lossless, "{:?}", report.dropped_features);
    let [a, c] = ["a", "c"].map(|n| rig.link_id(n).unwrap());
    rig.add_joint_world("close", a, c, JointKind::Hinge { axis: Vec3::Y, range: None }, Vec3::new(0.2, 0.0, 0.05), Vec3::Y, 0.0);
    rig.actuators.push(ActuatorSpec { name: "drive".into(), joint: rig.joint_id("j").unwrap(), gear: 1.0, ctrl_range: None, kp: 50.0 });
    let (_, report) = emit_urdf_with_loss_report(&rig);
    let has = |kind: &str, name: &str| report.dropped_features.iter().any(|e| e.kind == kind && e.name == name);
    assert!(has("actuator", "drive") && has("contact_exclude", "b/c") && !has("contact_exclude", "a/b"), "{:?}", report.dropped_features);
}
