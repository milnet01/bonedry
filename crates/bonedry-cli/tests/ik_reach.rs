//! `ik_track` moves what can move, holds the limits, uses the solver asked for, and says when nothing can move
//! (BONEDRY-0073).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, JointKind, LinkId, RigGraph, Transform, Vec3};
use bonedry_lint::{lint_rig_and_clip, LintConfig};
use bonedry_motion::{generate_ik_track, IkSolver3DKind, IkTrackSpec};
use bonedry_solve::{solve_sdls_ik, EffectorTarget, SdlsConfig};

/// A chain of upright bones 0.3 m long, each on the one below; `kinds` are its joints from the bottom.
fn chain(kinds: &[JointKind]) -> RigGraph {
    let mut rig = RigGraph::new("chain");
    let at = |k: usize| Vec3::new(0.0, 0.0, 0.3 * k as f64);
    rig.add_bone_world("b0", None, at(0), at(1), None);
    for (k, kind) in kinds.iter().enumerate() {
        rig.add_bone_world(format!("b{}", k + 1), Some(LinkId(k)), at(k + 1), at(k + 2), None);
        rig.joints.pop();
        let axis = if let JointKind::Hinge { axis, .. } = kind { *axis } else { Vec3::Z };
        rig.add_joint_world(format!("j{}", k + 1), LinkId(k), LinkId(k + 1), kind.clone(), at(k + 1), axis, 0.1);
    }
    rig
}

const BALL: JointKind = JointKind::Ball { swing_limit: None, twist_limit: None };

fn reach(rig: &RigGraph, solver: IkSolver3DKind, waypoints: &[Vec3]) -> Clip {
    let spec = IkTrackSpec {
        solver,
        link_id: LinkId(rig.links.len() - 1),
        local_tip: Vec3::new(0.0, 0.0, 0.3),
        waypoints: waypoints.to_vec(),
        posture_weight: 0.05,
        sdls_config: SdlsConfig::default(),
    };
    generate_ik_track(rig, "reach", 1.0, 20.0, false, &spec)
}

/// How far the tip ends from `goal`, and how far each bone has turned by then.
fn ending(rig: &RigGraph, clip: &Clip, goal: Vec3) -> (f64, Vec<f64>) {
    let pose = |l: usize| clip.sample_link_pose(LinkId(l), clip.duration).unwrap();
    let last = pose(rig.links.len() - 1);
    let turned = |l: usize| pose(l).rot.angle_between(rig.links[l].rest_world.rot);
    ((last.transform_point(Vec3::new(0.0, 0.0, 0.3)) - goal).length(), (0..rig.links.len()).map(turned).collect())
}

#[test]
fn a_limb_on_ball_joints_reaches_and_keeps_its_limits() {
    let goal = Vec3::new(0.35, 0.25, 0.75);
    let path = [Vec3::new(0.0, 0.0, 1.2), goal];
    for solver in [IkSolver3DKind::Sdls, IkSolver3DKind::TwoBone, IkSolver3DKind::Fabrik] {
        let rig = chain(&[BALL, BALL, BALL]);
        let clip = reach(&rig, solver, &path);
        let (miss, turned) = ending(&rig, &clip, goal);
        assert!(miss < 1e-3, "{solver:?} ends {miss:.3} m away");
        assert_eq!(turned[1] > 1e-6, solver != IkSolver3DKind::TwoBone, "{solver:?} turns the first joint by {}", turned[1]);
        // No bone jumps, and the bones stay joined.
        for tr in &clip.link_tracks {
            assert!(tr.rotations.windows(2).all(|w| w[0].angle_between(w[1]) < 0.7), "{solver:?}: {} jumps", tr.link_name);
        }
        for &t in &clip.times {
            for j in &rig.joints {
                let pose = |l: LinkId| clip.sample_link_pose(l, t).unwrap();
                let gap = pose(j.parent).transform_point(j.anchor_parent) - pose(j.child).transform_point(j.anchor_child);
                assert!(gap.length() < 1e-9, "{solver:?}: {} comes apart", j.name);
            }
        }
        // With narrow joints it bends no farther than they allow, and gets as near as they let it.
        let narrow = JointKind::Ball { swing_limit: Some(0.5), twist_limit: Some((-0.1, 0.2)) };
        let rig = chain(&[narrow.clone(), narrow.clone(), narrow]);
        let clip = reach(&rig, solver, &path);
        let cfg = LintConfig { check_swept_collision: false, ..LintConfig::default() };
        let issues = lint_rig_and_clip(&rig, Some(&clip), &cfg, &[]).issues;
        assert!(issues.iter().all(|i| i.code != "JOINT_LIMIT_VIOLATION"), "{solver:?}: {issues:?}");
        assert!(ending(&rig, &clip, goal).1[3] > 0.5, "{solver:?} hardly bends");
    }
}

#[test]
fn a_leg_with_a_ball_hip_and_a_hinge_knee_reaches() {
    let knee = JointKind::Hinge { axis: Vec3::Y, range: Some((0.0, 2.4)) };
    for solver in [IkSolver3DKind::Sdls, IkSolver3DKind::TwoBone, IkSolver3DKind::Fabrik] {
        let rig = chain(&[BALL, knee.clone()]);
        for goal in [Vec3::new(0.2, 0.2, 0.6), Vec3::new(-0.3, 0.1, 0.5)] {
            let clip = reach(&rig, solver, &[Vec3::new(0.05, 0.0, 0.85), goal]);
            let (miss, _) = ending(&rig, &clip, goal);
            assert!(miss < 2e-3, "{solver:?} ends {miss:.3} m from {goal:?}");
            let bend = clip.joint_tracks.iter().find(|t| t.joint_name == "j2").unwrap();
            assert!(bend.values.iter().all(|v| (-1e-9..=2.4).contains(v)), "{solver:?}: {:?}", bend.values);
        }
    }
}

#[test]
fn a_solver_with_nothing_to_move_says_how_far_off_it_is() {
    let rig = chain(&[JointKind::Fixed]);
    let target = EffectorTarget { link_id: LinkId(1), local_tip: Vec3::ZERO, target_world: Vec3::new(1.0, 0.0, 0.3), weight: 1.0 };
    let res = solve_sdls_ik(&rig, &[], &[target], None, &SdlsConfig::default());
    assert!(!res.converged && (res.final_error_m - 1.0).abs() < 1e-9, "{} {}", res.converged, res.final_error_m);
    let rest: Vec<Transform> = rig.links.iter().map(|l| l.rest_world).collect();
    assert_eq!(res.link_transforms, rest);
}

fn run(script: &str) -> Result<BoneDryEngine, String> {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(script, false, &[], None).map(|_| engine)
}

#[test]
fn a_script_picks_the_solver_and_hears_when_nothing_moves() {
    let arm = |solver: &str| {
        format!(
            "h = biped_rig(\"h\", res=8)\nc = h | animate(name=\"r\", duration=0.5, fps=10, loop=false) | \
             ik_track(\"forearm_L\", path=[(0.4, 0.2, 1.2), (0.45, 0.25, 1.3)]{solver})\n"
        )
    };
    let hand = |solver: &str| {
        let now = run(&arm(solver)).unwrap_or_else(|e| panic!("{e}")).store.current.clone();
        let clip = now.clips[now.active_clip.as_ref().unwrap()].clone();
        let rig = now.rig.as_deref().unwrap().clone();
        let end = |name: &str| clip.sample_link_pose(rig.link_id(name).unwrap(), clip.duration).unwrap();
        (end("forearm_L").pos, end("chest").rot.angle_between(rig.links[rig.link_id("chest").unwrap().0].rest_world.rot))
    };
    let all = hand("");
    assert_eq!(all, hand(", solver=\"sdls\""));
    assert!(all.1 > 1e-4, "the chest helps by {} rad", all.1);
    assert!(hand(", solver=\"2bone\"").1 < 1e-9, "with two bones the chest stays");
    let err = run(&arm(", solver=\"magic\"")).err().expect("an unknown solver is refused");
    assert!(err.contains("magic"), "{err}");
    for script in [
        "r = assembly() | part_box(\"a\", size=(1,1,1)) | part_box(\"b\", size=(1,1,1), at=(0,0,1)) | rig_from_parts(root=\"a\", name=\"r\") | joint(\"j\", parent=\"a\", child=\"b\", type=\"fixed\")\n\
         c = r | animate(name=\"c\", duration=1, fps=10) | ik_track(\"b\", path=[(0,0,2)])\n",
        "r = assembly_2d() | part_rect(\"a\", size=(1,1)) | part_rect(\"b\", size=(1,1), at=(0,1)) | rig_2d(root=\"a\", name=\"r\") | joint(\"j\", parent=\"a\", child=\"b\", type=\"fixed\")\n\
         c = r | animate(name=\"c\", duration=1, fps=10) | ik_track(\"b\", path=[(0,2)])\n",
    ] {
        let err = run(script).err().unwrap_or_else(|| panic!("nothing moves, and nobody hears: {script}"));
        assert!(err.contains("can move"), "{err}");
    }
}

/// The knees of the ready-made figure bend forward only (BONEDRY-0112).
#[test]
fn a_ready_made_leg_never_bends_backwards() {
    for solver in ["sdls", "2bone", "fabrik"] {
        for path in ["(0, 0.11, 0.05), (0.35, 0.11, 0.5)", "(0, 0.11, 0.05), (-0.3, 0.11, 0.4)", "(0, 0.11, 0.05), (0, 0.11, 0.45)"] {
            let mut engine = BoneDryEngine::new_in_memory();
            let script = format!("b = biped_rig(\"b\", res=12)\nc = b | animate(name=\"c\", duration=1, fps=20) | ik_track(\"foot_L\", path=[{path}], solver=\"{solver}\")");
            engine.eval_script(&script, false, &[], None).unwrap();
            let state = &engine.store.current;
            let (rig, clip) = (state.rig.as_ref().unwrap(), state.clips.values().next().unwrap());
            let knee = rig.joints.iter().find(|j| j.name == "j_shin_L").unwrap();
            for &t in &clip.times {
                let [thigh, shin] = [knee.parent, knee.child].map(|l| clip.sample_link_pose(l, t).unwrap().rot);
                let turn = thigh.conjugate().mul(shin).mul(knee.rest_rel_rot.conjugate()).normalize().align_hemisphere(bonedry_core::Quat::IDENTITY);
                let bend = turn.log_so3().dot(knee.axis_parent);
                assert!(bend > -0.06, "{solver} to {path}: the knee is bent {bend:.2} rad at {t:.2} s");
            }
        }
    }
}
