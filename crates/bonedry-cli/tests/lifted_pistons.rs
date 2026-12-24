//! A piston lifted from 2D has no halves of its own: its cylinder is its base and its rod its target.

use bonedry_cli::BoneDryEngine;
use bonedry_core::RigGraph;
use bonedry_robotics::{emit_mjcf_xml, emit_urdf_with_loss_report};
use bonedry_solve::{XpbdConfig, XpbdSolver};
use std::collections::HashMap;

/// A post, a jointed arm on it and a second bone, with a piston from `base` to `target`.
fn lifted(second: &str, base: &str, target: &str) -> RigGraph {
    let script = format!(
        r#"r = skeleton_2d("p") | bone("post", head=(0,0), tail=(0,0.3), radius=0.04) | bone("upper", parent="post", head=(0,0.3), tail=(0,0.6), radius=0.03)
  | bone("lower"{second}, head=(0,0.6), tail=(0.3,0.6), radius=0.03) | piston("ram", base="{base}", base_anchor=(0,0.1), target="{target}", target_anchor=(0.1,0), stroke=(0.05,0.6))
s = r | extrude_3d(depth=0.05)
"#
    );
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(&script, false, &[], None).unwrap_or_else(|e| panic!("{e}\n{script}"));
    RigGraph::clone(engine.store.current.rig.as_deref().unwrap())
}

const JOINED: &str = ", parent=\"upper\"";

#[test]
fn an_mjcf_holds_every_part_once_and_the_stroke() {
    for (base, target) in [("upper", "lower"), ("post", "upper"), ("lower", "post")] {
        let rig = lifted(JOINED, base, target);
        let xml = emit_mjcf_xml(&rig);
        for l in &rig.links {
            assert_eq!(xml.matches(&format!("<body name=\"{}\"", l.name)).count(), 1, "{} in\n{xml}", l.name);
        }
        // The two ends stay between 0.05 and 0.6 m apart, and nothing pins them together.
        assert!(xml.contains("<spatial name=\"ram\" limited=\"true\" range=\"0.05 0.6\">"), "{xml}");
        assert_eq!(xml.matches("<site name=\"ram_site_").count(), 2, "{xml}");
        assert!(!xml.contains("<connect") && !xml.contains("ram_mount") && !xml.contains("ram_slide"), "{xml}");
    }
}

#[test]
fn a_urdf_report_tells_what_became_of_the_piston_and_of_a_loose_part() {
    let (_, report) = emit_urdf_with_loss_report(&lifted("", "post", "lower"));
    assert!(report.approximated_features.iter().any(|e| e.kind == "loose_link" && e.links == ["lower"]), "{:?}", report.approximated_features);
    let ram = report.dropped_features.iter().find(|e| e.kind == "closed_loop_piston").unwrap();
    assert!(ram.reason.contains("0.05 to 0.6 m") && !ram.reason.contains("cylinder"), "{}", ram.reason);
}

#[test]
fn the_solver_leaves_the_ends_of_such_a_piston_in_their_joints() {
    let rig = lifted(JOINED, "post", "upper");
    let mut solver = XpbdSolver::from_rig(&rig, XpbdConfig { gravity: bonedry_core::Vec3::ZERO, ..XpbdConfig::default() });
    solver.step(&rig, 1.0 / 60.0, &HashMap::new());
    for (l, now) in rig.links.iter().zip(solver.link_world_transforms()) {
        assert!((now.pos - l.rest_world.pos).length() < 1e-6 && now.rot.angle_between(l.rest_world.rot) < 1e-6, "{} went to {now:?}", l.name);
    }
}
