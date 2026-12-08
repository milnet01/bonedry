//! walk_cycle / run_cycle on a figure laid out like Vestige's RiggedFigure: faces -Y,
//! has hands and toes, and its feet carry the foot_L / foot_R tags (BONEDRY-0015, 0017).

use bonedry_core::{Clip, RigGraph, Vec3};
use bonedry_lint::{lint_rig_and_clip, LintConfig};
use bonedry_motion::{generate_run_cycle_3d, generate_walk_cycle, StrideWheelConfig};

const FWD: Vec3 = Vec3 { x: 0.0, y: -1.0, z: 0.0 };

fn figure() -> RigGraph {
    let mut r = RigGraph::new("figure");
    let v = Vec3::new;
    let mut b = |name: &str, parent: Option<&str>, h: Vec3, t: Vec3, tag: &str| {
        let p = parent.map(|n| r.link_id(n).expect("parent bone"));
        r.add_bone_world(name, p, h, t, Some(tag.to_string()));
    };
    b("hips", None, v(0.0, 0.0, 0.686), v(0.0, 0.013, 0.857), "spine");
    b("spine", Some("hips"), v(0.0, 0.013, 0.857), v(0.0, 0.01, 1.075), "spine");
    b("chest", Some("spine"), v(0.0, 0.01, 1.075), v(0.0, -0.0005, 1.1265), "spine");
    for (s, x) in [("L", 1.0), ("R", -1.0)] {
        let ua = format!("upperarm_{s}");
        let fa = format!("forearm_{s}");
        let arm = format!("arm_{s}");
        b(&ua, Some("chest"), v(0.088 * x, 0.01, 1.074), v(0.306 * x, 0.023, 0.964), &arm);
        b(&fa, Some(&ua), v(0.306 * x, 0.023, 0.964), v(0.447 * x, -0.065, 0.8816), &arm);
        b(&format!("hand_{s}"), Some(&fa), v(0.447 * x, -0.065, 0.8816), v(0.589 * x, -0.1, 0.8), &arm);
        let th = format!("thigh_{s}");
        let sh = format!("shin_{s}");
        let ft = format!("foot_{s}");
        let leg = format!("leg_{s}");
        b(&th, Some("hips"), v(0.068 * x, -0.001, 0.614), v(0.0771 * x, -0.058, 0.3542), &leg);
        b(&sh, Some(&th), v(0.0771 * x, -0.058, 0.3542), v(0.0785 * x, 0.002, 0.085), &leg);
        b(&ft, Some(&sh), v(0.0785 * x, 0.002, 0.085), v(0.0796 * x, -0.0325, 0.022), &ft);
        b(&format!("toe_{s}"), Some(&ft), v(0.0796 * x, -0.0325, 0.022), v(0.08 * x, -0.19, 0.0), &format!("toe_{s}"));
    }
    r
}

fn walk(rig: &RigGraph) -> Clip {
    let cfg = StrideWheelConfig { stride_length_m: 0.5, speed_mps: 0.6, forward: FWD, ..StrideWheelConfig::default() };
    generate_walk_cycle(rig, "walk", 120.0, &cfg)
}

fn run(rig: &RigGraph) -> Clip {
    generate_run_cycle_3d(rig, "run", 120.0, 2.5, 1.0, FWD)
}

/// A stride longer than the legs can take.
fn long_run(rig: &RigGraph) -> Clip {
    generate_run_cycle_3d(rig, "long_run", 120.0, 2.5, 1.6, FWD)
}

/// How far the knee sits in front of the hip-ankle line; 0 for a straight leg.
fn knee_bend_forward(hip: Vec3, knee: Vec3, ankle: Vec3) -> f64 {
    let along = (ankle - hip).normalize_or_zero();
    let v = knee - hip;
    (v - along * v.dot(along)).dot(FWD)
}

fn pos(c: &Clip, rig: &RigGraph, name: &str, k: usize) -> Vec3 {
    c.link_tracks[rig.link_id(name).unwrap().0].positions[k]
}

/// Every bone keeps its length: no joint drifts away from its parent.
#[test]
fn walk_and_run_keep_every_bone_length() {
    let rig = figure();
    for clip in [walk(&rig), run(&rig)] {
        for j in &rig.joints {
            let rest = (rig.links[j.child.0].rest_world.pos - rig.links[j.parent.0].rest_world.pos).length();
            for k in 0..clip.num_frames() {
                let d = (clip.link_tracks[j.child.0].positions[k] - clip.link_tracks[j.parent.0].positions[k]).length();
                assert!(
                    (d - rest).abs() < 1e-3,
                    "{}: {} -> {} is {d:.3} m at frame {k}, rest {rest:.3}",
                    clip.name, rig.links[j.parent.0].name, rig.links[j.child.0].name
                );
            }
        }
    }
}

/// The feet step along the way the figure faces, and the knees bend forward.
#[test]
fn walk_and_run_step_along_forward() {
    let rig = figure();
    let left = Vec3::Z.cross(FWD);
    for clip in [walk(&rig), run(&rig)] {
        let n = clip.num_frames();
        let along: Vec<f64> = (0..n).map(|k| pos(&clip, &rig, "foot_L", k).dot(FWD)).collect();
        let side: Vec<f64> = (0..n).map(|k| pos(&clip, &rig, "foot_L", k).dot(left)).collect();
        let span = |v: &[f64]| v.iter().cloned().fold(f64::MIN, f64::max) - v.iter().cloned().fold(f64::MAX, f64::min);
        assert!(span(&along) > 0.2, "{}: ankle travels {:.3} m forward", clip.name, span(&along));
        assert!(span(&side) < 0.02, "{}: ankle travels {:.3} m sideways", clip.name, span(&side));
        for k in 0..n {
            let hip = pos(&clip, &rig, "thigh_L", k);
            let knee = pos(&clip, &rig, "shin_L", k);
            let ankle = pos(&clip, &rig, "foot_L", k);
            assert!(knee_bend_forward(hip, knee, ankle) > 0.0, "{}: knee bends backward at frame {k}", clip.name);
        }
    }
}

/// The foot-slide lint cancels travel along the clip's own forward, not +X.
#[test]
fn walk_and_run_facing_minus_y_pass_foot_slide_lint() {
    let rig = figure();
    for clip in [walk(&rig), run(&rig)] {
        let rep = lint_rig_and_clip(&rig, Some(&clip), &LintConfig { check_swept_collision: false, ..LintConfig::default() }, &[]);
        assert!(!rep.issues.iter().any(|i| i.code == "FOOT_SLIDE"), "{}:\n{}", clip.name, rep.format_compact());
    }
}

/// Too long a stride must not drag the hips to the ground and flip the knees backward.
#[test]
fn long_stride_keeps_hips_up_and_knees_forward() {
    let rig = figure();
    let clip = long_run(&rig);
    let rest = |n: &str| rig.links[rig.link_id(n).unwrap().0].rest_world.pos;
    let leg = (rest("shin_L") - rest("thigh_L")).length() + (rest("foot_L") - rest("shin_L")).length();
    for k in 0..clip.num_frames() {
        let hip = pos(&clip, &rig, "thigh_L", k);
        assert!(rest("thigh_L").z - hip.z < 0.45 * leg, "hips {:.3} m below rest at frame {k}", rest("thigh_L").z - hip.z);
        let knee = pos(&clip, &rig, "shin_L", k);
        let ankle = pos(&clip, &rig, "foot_L", k);
        assert!(knee_bend_forward(hip, knee, ankle) > -1e-6, "knee bends backward at frame {k}");
    }
    // 25.5 degrees per step measured; the uncapped drop flipped knees at 70-170.
    assert_leg_turns_under(&rig, &clip, 30.0);
}

/// No leg is pulled straight: near full extension the knee snaps (BONEDRY-0017).
#[test]
fn walk_and_run_never_pull_a_leg_straight() {
    let rig = figure();
    for clip in [walk(&rig), run(&rig)] {
        for s in ["L", "R"] {
            let rest = |n: &str| rig.links[rig.link_id(n).unwrap().0].rest_world.pos;
            let (th, sh, ft) = (format!("thigh_{s}"), format!("shin_{s}"), format!("foot_{s}"));
            let full = (rest(&sh) - rest(&th)).length() + (rest(&ft) - rest(&sh)).length();
            for k in 0..clip.num_frames() {
                let reach = (pos(&clip, &rig, &ft, k) - pos(&clip, &rig, &th, k)).length() / full;
                assert!(reach < 0.951, "{}: leg {s} at {reach:.3} of full length at frame {k}", clip.name);
            }
        }
    }
}

/// Largest turn of any leg joint in one 1/120 s step stays under `limit` degrees.
fn assert_leg_turns_under(rig: &RigGraph, clip: &Clip, limit: f64) {
    for name in ["thigh_L", "shin_L", "foot_L", "thigh_R", "shin_R", "foot_R"] {
        let rots = &clip.link_tracks[rig.link_id(name).unwrap().0].rotations;
        for k in 1..rots.len() {
            let deg = rots[k].angle_between(rots[k - 1]).to_degrees();
            assert!(deg < limit, "{}: {name} turns {deg:.1} deg at frame {k}", clip.name);
        }
    }
}

#[test]
fn walk_has_no_knee_snap() {
    let rig = figure();
    assert_leg_turns_under(&rig, &walk(&rig), 10.0);
}

/// Bounds the run's mid-swing thigh whip (about 21 degrees per step, BONEDRY-0018);
/// the straight-leg lock itself is `walk_and_run_never_pull_a_leg_straight`'s.
#[test]
fn run_leg_turn_is_bounded() {
    let rig = figure();
    assert_leg_turns_under(&rig, &run(&rig), 25.0);
}
