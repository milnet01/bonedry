//! A 3D figure turned into 2D keeps the directions of its bones and the way its joints bend (BONEDRY-0057).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{JointId, JointKind, JointKind2D, Quat, Rig2D, RigGraph, Vec2, Vec3};
use std::collections::HashMap;

/// The 3D figure of the script, and what `project_2d` makes of it.
fn both(script: &str, plane: &str) -> (RigGraph, Rig2D) {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.eval_script(&format!("{script}\nf = r | project_2d(plane=\"{plane}\")\n"), false, &[], None).unwrap_or_else(|e| panic!("{e}"));
    let now = engine.store.current.clone();
    (now.rig.as_deref().unwrap().clone(), now.rig_2d.as_deref().unwrap().clone())
}

fn seen(v: Vec3, plane: &str) -> Vec2 {
    if plane == "xy" { Vec2::new(v.x, v.y) } else { Vec2::new(v.x, v.z) }
}

#[test]
fn bones_point_where_the_eye_sees_them() {
    for script in ["r = biped_rig(\"h\", res=8)", "r = skeleton(\"s\") | bone(\"a\", head=(0,0,0), tail=(0.3,0.2,0.4)) | bone(\"b\", parent=\"a\", head=(0.3,0.2,0.4), tail=(0.1,0.6,0.7)) | bone(\"c\", parent=\"b\", head=(0.1,0.6,0.7), tail=(-0.4,0.2,0.1))"] {
        for plane in ["xz", "xy"] {
            let (solid, flat) = both(script, plane);
            let mut checked = 0;
            for (l, f) in solid.links.iter().zip(&flat.links) {
                let Some(tail) = l.bone_tail_local else { continue };
                let head = seen(l.rest_world.pos, plane);
                let want = seen(l.rest_world.transform_point(tail), plane);
                // A bone that points at the eye has no direction in the picture.
                if want.distance(head) < 0.03 {
                    continue;
                }
                let got = f.rest_world.transform_point(Vec2::new(f.bone_length.unwrap(), 0.0));
                assert!(got.distance(want) < 1e-6, "{} in {plane}: ends at {got:?}, not {want:?}", l.name);
                checked += 1;
            }
            assert!(checked > 2, "{script} in {plane}: {checked}, {} bones", solid.links.iter().filter(|l| l.bone_tail_local.is_some()).count());
        }
    }
}

const ARM: &str = r#"r = assembly() | part_box("base", size=(0.1,0.1,0.4)) | part_box("arm", size=(0.6,0.1,0.1), at=(0.35,0,0.2), rot=(0,-30,0)) | rig_from_parts(root="base", name="m")
"#;

/// Where the middle of the arm goes when its joint stands at `q`, seen from the front, in 3D and in 2D.
fn arm_at(solid: &RigGraph, flat: &Rig2D, plane: &str, q: f64) -> [Vec2; 2] {
    let arm = solid.link_id("arm").unwrap();
    let part = solid.links[arm.0].mesh.as_ref().unwrap().aabb();
    let mid = (part.min + part.max) * 0.5;
    let at = HashMap::from([(JointId(0), q)]);
    let (j, base) = (&solid.joints[0], solid.links[0].rest_world);
    let pin = base.transform_point(j.anchor_parent);
    let turn = Quat::from_axis_angle(base.transform_dir(j.axis_parent), q);
    let s = seen(pin + turn.rotate_vec3(solid.links[arm.0].rest_world.transform_point(mid) - pin), plane);
    let area = flat.links[arm.0].mesh.as_ref().unwrap().aabb();
    let f = bonedry_solve::evaluate_fk_2d(flat, None, &at)[arm.0].transform_point((area.min + area.max) * 0.5);
    [s, f]
}

#[test]
fn a_joint_bends_the_same_way_and_as_far() {
    for (plane, axis) in [("xz", "(0,1,0)"), ("xz", "(0,-1,0)"), ("xy", "(0,0,1)"), ("xy", "(0,0,-1)")] {
        let (solid, flat) = both(&format!("{ARM} | joint(\"j\", parent=\"base\", child=\"arm\", axis={axis}, anchor=(0,0,0.2), range=(-20, 70))"), plane);
        let JointKind2D::Revolute { range: Some((lo, hi)) } = flat.joints[0].kind else { panic!("{:?}", flat.joints[0].kind) };
        let ends = [(-20.0f64).to_radians(), 70.0f64.to_radians()];
        // Turning the other way in the picture swaps the ends.
        let (a, b) = if lo.abs() < hi.abs() { (lo, hi) } else { (hi, lo) };
        assert!((a.abs() - ends[0].abs()).abs() < 1e-9 && (b.abs() - ends[1].abs()).abs() < 1e-9, "{lo} to {hi}");
        for (q3, q2) in ends.into_iter().zip([a, b]) {
            let (s, f) = (arm_at(&solid, &flat, plane, q3)[0], arm_at(&solid, &flat, plane, q2)[1]);
            assert!(s.distance(f) < 1e-6, "{plane} {axis} at {q3}: the arm is at {f:?}, not {s:?}");
        }
    }
}

#[test]
fn what_the_picture_cannot_show_does_not_move() {
    for joint in ["joint(\"j\", parent=\"base\", child=\"arm\", axis=(1,0,0))", "joint(\"j\", type=\"slider\", parent=\"base\", child=\"arm\", axis=(0,1,0))"] {
        let (solid, flat) = both(&format!("{ARM} | {joint}"), "xz");
        assert!(!matches!(solid.joints[0].kind, JointKind::Fixed));
        assert!(matches!(flat.joints[0].kind, JointKind2D::Fixed), "{joint}: {:?}", flat.joints[0].kind);
    }
    let (_, flat) = both(&format!("{ARM} | joint(\"j\", type=\"slider\", parent=\"base\", child=\"arm\", axis=(0,0,1), range=(0, 0.3))"), "xz");
    let up = bonedry_solve::evaluate_fk_2d(&flat, None, &HashMap::from([(JointId(0), 0.2)]))[1].pos - flat.links[1].rest_world.pos;
    assert!(up.distance(Vec2::new(0.0, 0.2)) < 1e-9, "{up:?}");
}

#[test]
fn a_leaning_part_keeps_its_size_and_its_place() {
    let (solid, flat) = both(&format!("{ARM} | joint(\"j\", parent=\"base\", child=\"arm\", axis=(0,1,0))"), "xz");
    let area = flat.links[1].mesh.as_ref().unwrap().aabb();
    let size = area.max - area.min;
    let (long, thin) = (size.x.max(size.y), size.x.min(size.y));
    assert!((long - 0.6).abs() < 1e-6 && (thin - 0.1).abs() < 1e-6, "{size:?}");
    let [s, f] = arm_at(&solid, &flat, "xz", 0.0);
    assert!(s.distance(f) < 1e-9);
}

#[test]
fn gears_and_closed_loops_come_along() {
    let (_, flat) = both(r#"r = assembly() | part_box("base", size=(0.1,0.1,0.4)) | part_box("a", size=(0.1,0.1,0.1), at=(0.3,0,0)) | part_box("b", size=(0.1,0.1,0.1), at=(0.6,0,0)) | rig_from_parts(root="base", name="m")
  | joint("ja", parent="base", child="a", axis=(0,1,0)) | joint("jb", parent="base", child="b", axis=(0,-1,0)) | gear_couple("g", master="ja", slave="jb", ratio=2) | loop_connect("l", a="a", b="b", at=(0.45,0,0))"#, "xz");
    assert_eq!(flat.equalities.len(), 2, "{:?}", flat.equalities);
    let ratio = flat.equalities.iter().find_map(|e| match e {
        bonedry_core::EqualityConstraint2D::GearCouple { ratio, .. } => Some(*ratio),
        _ => None,
    });
    // The two axes point opposite ways, so in the picture the wheels turn opposite ways.
    assert_eq!(ratio, Some(-2.0));
}

#[test]
fn a_leaning_slide_goes_as_far_as_the_eye_sees() {
    let (_, flat) = both(&format!("{ARM} | joint(\"j\", type=\"slider\", parent=\"base\", child=\"arm\", axis=(0.6,0.8,0), range=(-0.5, 1))"), "xz");
    let JointKind2D::Prismatic { range: Some((lo, hi)), .. } = flat.joints[0].kind else { panic!("{:?}", flat.joints[0].kind) };
    assert!((lo + 0.3).abs() < 1e-9 && (hi - 0.6).abs() < 1e-9, "{lo} to {hi}");
}

/// A wheel geared to one the picture cannot turn would stand still for good.
#[test]
fn a_gear_on_a_wheel_seen_edge_on_is_left_out_and_said_so() {
    let mut engine = BoneDryEngine::new_in_memory();
    let out = engine.eval_script(r#"r = assembly() | part_box("base", size=(0.1,0.1,0.4)) | part_box("a", size=(0.1,0.1,0.1), at=(0.3,0,0)) | part_box("b", size=(0.1,0.1,0.1), at=(0.6,0,0)) | rig_from_parts(root="base", name="m")
  | joint("ja", parent="base", child="a", axis=(1,0,0)) | joint("jb", parent="base", child="b", axis=(0,-1,0)) | gear_couple("bevel", master="ja", slave="jb", ratio=2)
c = r | project_2d() | animate(duration=1, fps=10, loop=false) | actuate("jb", from=0, to=90)
"#, false, &[], None).unwrap();
    let now = engine.store.current.clone();
    let clip = &now.clips_2d[now.active_clip_2d.as_ref().unwrap()];
    let turned = clip.link_tracks.iter().find(|t| t.link_name == "b").unwrap().angles[10];
    assert!((turned.abs().to_degrees() - 90.0).abs() < 1.0, "b turned by {}", turned.to_degrees());
    assert!(serde_json::to_string(&out).unwrap().contains("bevel"));
}

/// The stroke range of a piston in the picture and how far apart its ends are there at rest.
fn stroke(base: &str, target: &str) -> Option<((f64, f64), f64)> {
    let (_, flat) = both(&format!("{ARM} | joint(\"j\", parent=\"base\", child=\"arm\", axis=(0,1,0)) | piston(\"ram\", base=\"base\", base_anchor={base}, target=\"arm\", target_anchor={target}, stroke=(0.3,0.8))"), "xz");
    flat.equalities.iter().find_map(|e| match e {
        bonedry_core::EqualityConstraint2D::Piston { base_link, base_anchor, target_link, target_anchor, stroke_range, .. } => {
            let at = |l: bonedry_core::LinkId, p| flat.links[l.0].rest_world.transform_point(p);
            Some((*stroke_range, at(*base_link, *base_anchor).distance(at(*target_link, *target_anchor))))
        }
        _ => None,
    })
}

#[test]
fn a_leaning_piston_is_as_long_as_the_eye_sees() {
    let ((lo, hi), rest) = stroke("(0,0,0)", "(0,0.3,0)").expect("a piston in the picture");
    // Solid, it is 0.3 m longer towards the eye.
    let ratio = rest / rest.hypot(0.3);
    assert!(ratio < 0.9 && (lo - 0.3 * ratio).abs() < 1e-9 && (hi - 0.8 * ratio).abs() < 1e-9, "{lo} to {hi}, {rest} at rest");
    assert!((lo..hi).contains(&rest));
    // Seen end-on, its ends would be pinned together in the picture.
    assert_eq!(stroke("(0.35,0,0.2)", "(0,0.4,0)"), None);
}
