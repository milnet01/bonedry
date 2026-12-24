//! USD files hold joints that fit their parts, gravity in the file's own unit, and characters that move (BONEDRY-0063).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Quat, RigGraph, Vec3};

const MACHINE: &str = r#"r = assembly() | part_box("base", size=(0.4,0.4,0.1), rot=(0,0,30)) | part_box("arm", size=(0.6,0.1,0.1), at=(0.35,0,0.2), rot=(0,-30,0)) | part_box("rail", size=(0.1,0.1,0.3), at=(0,0.4,0.2), rot=(20,0,0)) | part_box("ball", size=(0.1,0.1,0.3), at=(-0.4,0,0.2), rot=(0,40,10)) | part_box("lid", size=(0.1,0.1,0.02), at=(0,-0.4,0.1), rot=(0,0,45))
  | rig_from_parts(root="base", name="m")
  | joint("back", parent="base", child="arm", axis=(0,-1,0), anchor=(0.05,0,0.05), range=(-20,70))
  | joint("tilt", parent="base", child="rail", type="slider", axis=(0,0.6,0.8), anchor=(0,0.4,0.05), range=(-0.05,0.2))
  | joint("socket", parent="base", child="ball", type="ball", axis=(0,0,1), anchor=(-0.4,0,0.05), swing=30, twist=(-10,20))
  | joint("glue", parent="base", child="lid", type="fixed", anchor=(0,-0.4,0.1))
  | loop_connect("stay", a="rail", b="ball", at=(-0.2,0.2,0.3))
c = r | animate(name="go", duration=1, fps=10, loop=false)
"#;

fn files(script: &str, names: &[&str]) -> (RigGraph, Vec<String>) {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    let list: Vec<String> = names.iter().map(|n| format!("\"{n}\"")).collect();
    engine.eval_script(&format!("{script}export(r, c, out=[{}])\n", list.join(",")), false, &[], None).unwrap_or_else(|e| panic!("{e}"));
    let rig = engine.store.current.rig.as_deref().unwrap().clone();
    let made = engine.take_captured_outputs();
    let text = |n: &&str| String::from_utf8(made.iter().find(|a| a.path.ends_with(n)).unwrap_or_else(|| panic!("no {n}")).bytes.clone()).unwrap();
    (rig, names.iter().map(text).collect())
}

/// The lines of the thing called `name`.
fn block<'a>(usd: &'a str, name: &str) -> &'a str {
    let from = &usd[usd.find(&format!("\"{name}\"")).unwrap_or_else(|| panic!("no {name}"))..];
    &from[..from.find("\n        }\n").unwrap_or(from.len())]
}

fn numbers(block: &str, key: &str) -> Vec<f64> {
    let line = block.lines().find(|l| l.contains(&format!(" physics:{key} ="))).unwrap_or_else(|| panic!("no {key} in {block}"));
    line.split('=').nth(1).unwrap().trim().trim_matches(['(', ')']).split(',').map(|n| n.trim().parse().unwrap()).collect()
}

fn turn(block: &str, key: &str) -> Quat {
    let n = numbers(block, key);
    Quat { w: n[0], x: n[1], y: n[2], z: n[3] }
}

#[test]
fn both_halves_of_a_joint_meet_at_rest_and_turn_about_its_real_axis() {
    let (rig, usd) = files(MACHINE, &["m.usda"]);
    assert_eq!(rig.joints.len(), 4);
    for j in &rig.joints {
        let b = block(&usd[0], &j.name);
        let (parent, child) = (&rig.links[j.parent.0].rest_world, &rig.links[j.child.0].rest_world);
        let (a, c) = (parent.rot.mul(turn(b, "localRot0")), child.rot.mul(turn(b, "localRot1")));
        for v in [Vec3::X, Vec3::Y, Vec3::Z] {
            assert!((a.rotate_vec3(v) - c.rotate_vec3(v)).length() < 1e-4, "{}: the halves do not meet", j.name);
        }
        if j.name != "glue" {
            assert!(b.contains("physics:axis = \"X\""), "{b}");
            let (real, got) = (parent.transform_dir(j.axis_parent), a.rotate_vec3(Vec3::X));
            assert!((real - got).length() < 1e-4, "{} turns about {got:?}, not {real:?}", j.name);
        }
    }
    let limits = |name: &str| [numbers(block(&usd[0], name), "lowerLimit")[0], numbers(block(&usd[0], name), "upperLimit")[0]];
    assert_eq!((limits("back"), limits("tilt")), ([-20.0, 70.0], [-0.05, 0.2]));
    // A ball joint has a cone in USD, and no lower or upper limit.
    let ball = block(&usd[0], "socket");
    assert_eq!((numbers(ball, "coneAngle0Limit"), numbers(ball, "coneAngle1Limit")), (vec![30.0], vec![30.0]));
    assert!(!ball.contains("lowerLimit") && ball.contains("bonedry:twistLimit = (-10.0"));
    // A physics program builds a tree of joints, and closes the loop apart from it.
    assert!(block(&usd[0], "eq_stay").contains("physics:excludeFromArticulation = true"));
}

#[test]
fn gravity_is_in_the_unit_of_the_file() {
    let (_, usd) = files(MACHINE, &["m.usda", "m.ue.usda"]);
    let g = |s: &str| numbers(s, "gravityMagnitude")[0];
    assert!((g(&usd[0]) - 9.81).abs() < 1e-6 && (g(&usd[1]) - 981.0).abs() < 1e-3, "{} {}", g(&usd[0]), g(&usd[1]));
}

/// OpenUSD ignores `skel:animationSource` on a skeleton without this API.
#[test]
fn a_skeleton_says_that_it_has_an_animation() {
    let (_, usd) = files("r = biped_rig(\"hero\", res=8)\nc = r | animate(name=\"walk\", duration=0.5, fps=10, loop=true) | walk_cycle()\n", &["h.usda"]);
    let head = &usd[0][usd[0].find("def Skeleton \"Skeleton_0\"").unwrap()..];
    assert!(head[..head.find('{').unwrap()].contains("prepend apiSchemas = [\"SkelBindingAPI\"]"));
}
