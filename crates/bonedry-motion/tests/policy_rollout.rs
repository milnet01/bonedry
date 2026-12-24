//! What a rolled-out policy did in training is what its clip shows (BONEDRY-0061).

use bonedry_core::*;
use bonedry_motion::*;
use std::sync::Arc;

/// Pushes every joint the same way at all times.
fn push(obs_dim: usize, act_dim: usize) -> PolicyMlp {
    let layer = PolicyLayer { in_dim: obs_dim, out_dim: act_dim, weights: vec![0.0; obs_dim * act_dim], bias: vec![0.3; act_dim], activation: "linear".into() };
    PolicyMlp { format: "bonedry-policy-v1".into(), obs_dim, act_dim, obs_mean: vec![], obs_std: vec![], layers: vec![layer], metadata: PolicyMetadata::default() }
}

fn arm_3d(shoulder: JointKind) -> RigGraph {
    let part = |name: &str, x: f64| bonedry_bind::PartInput {
        name: name.into(),
        mesh: Arc::new(TriMesh::make_box(name, 0.3, 0.05, 0.05)),
        rest_world: Transform::from_pos(Vec3::new(x, 0.0, 1.0)),
        tags: vec![],
    };
    let mut rig = bonedry_bind::bind_rigid_assembly("arm", &[part("base", 0.0), part("upper", 0.3), part("tool", 0.6)], Some("base"), 2700.0).unwrap();
    let [base, upper, tool] = ["base", "upper", "tool"].map(|n| rig.link_id(n).unwrap());
    // A ball joint has its axis along the arm.
    let axis = if matches!(shoulder, JointKind::Ball { .. }) { Vec3::X } else { Vec3::Y };
    rig.add_joint_world("shoulder", base, upper, shoulder, Vec3::new(0.15, 0.0, 1.0), axis, 0.2);
    rig.add_joint_world("grip", upper, tool, JointKind::Fixed, Vec3::new(0.45, 0.0, 1.0), Vec3::Y, 0.2);
    rig
}

fn roll_3d(shoulder: JointKind, fps: f64) -> (Clip, RigEpisodeTelemetry, RigRlSpec) {
    let rig = arm_3d(shoulder);
    let spec = RigRlSpec::from_rig(&rig, Some("tool"), Some("reach")).unwrap();
    let cfg = RigRolloutConfig { fps, duration: 0.5, q_init: Some(vec![0.0]), ..RigRolloutConfig::default() };
    let (clip, tel) = rollout_rig_policy(&rig, &push(spec.obs_dim(), spec.act_dim()), &cfg).unwrap();
    (clip, tel, spec)
}

#[test]
fn a_ball_joint_moves_in_the_clip() {
    let (clip, tel, spec) = roll_3d(JointKind::Ball { swing_limit: None, twist_limit: None }, 30.0);
    let tip = Vec3::from_array(spec.ee_tip_local);
    for (k, f) in tel.frames.iter().enumerate() {
        let tool = &clip.link_tracks[spec.ee_link];
        let shown = tool.positions[k] + tool.rotations[k].rotate_vec3(tip);
        assert!((shown - Vec3::from_array(f.ee_pos)).length() < 1e-6, "frame {k}: {shown:?}, but trained at {:?}", f.ee_pos);
    }
    assert!((clip.link_tracks[spec.ee_link].positions[0] - *clip.link_tracks[spec.ee_link].positions.last().unwrap()).length() > 0.05);
}

/// The figure is in the same place at the same time, whatever the frame rate.
#[test]
fn a_3d_rollout_keeps_its_speed_at_any_frame_rate() {
    let end = |fps: f64| roll_3d(JointKind::Hinge { axis: Vec3::Y, range: None }, fps).0.sample_link_pose(LinkId(2), 0.5).unwrap().pos;
    let at_60 = end(60.0);
    for fps in [24.0, 30.0, 50.0, 120.0] {
        assert!((end(fps) - at_60).length() < 0.002, "{fps} fps ends at {:?}, 60 fps at {at_60:?}", end(fps));
    }
}

fn arm_2d() -> Rig2D {
    let mut rig = Rig2D::new("arm");
    let mut last = None;
    for (name, x) in [("base", 0.0), ("upper", 0.3), ("tool", 0.6)] {
        last = Some(rig.add_bone_world(name, last, Vec2::new(x, 1.0), Vec2::new(x + 0.3, 1.0), 0, None));
    }
    rig.joints[1].kind = JointKind2D::Fixed;
    rig
}

#[test]
fn a_tool_fixed_to_a_moving_bone_moves_in_2d_training() {
    let rig = arm_2d();
    let mut env = RigRl2DEnv::new(RigRl2DSpec::from_rig(&rig, None), 7);
    env.step(&[1.0]);
    let q = [(JointId(0), env.q[0])].into_iter().collect();
    let shown = bonedry_solve::evaluate_fk_2d(&rig, None, &q)[2].transform_point(Vec2::new(0.3, 0.0));
    let trained = env.end_effector_pos();
    assert!(shown.distance(trained) < 1e-9, "trained with the tool at {trained:?}, shown at {shown:?}");
}

#[test]
fn a_2d_rollout_keeps_its_speed_at_any_frame_rate() {
    let rig = arm_2d();
    let spec = RigRl2DSpec::from_rig(&rig, None);
    let policy = push(spec.obs_dim(), spec.act_dim());
    let end = |fps: f64| {
        let clip = rollout_rig2d_policy(&rig, &policy, "r", 0.5, fps, 3, None, &[]);
        *clip.link_tracks[2].positions.last().unwrap()
    };
    let at_60 = end(60.0);
    for fps in [24.0, 30.0, 50.0, 120.0] {
        assert!(end(fps).distance(at_60) < 0.002, "{fps} fps ends at {:?}, 60 fps at {at_60:?}", end(fps));
    }
}

/// The one motor of a ball joint swings the limb, whichever way the limb points and whatever axis the joint has.
#[test]
fn a_ball_joint_is_trained_about_an_axis_across_its_limb() {
    for dir in [Vec3::Z, -Vec3::Z, Vec3::X, Vec3::Y, -Vec3::Y, Vec3::new(0.3, 0.8, -0.5), Vec3::new(0.6, 0.6, 0.2)] {
        let dir = dir.normalize_or_zero();
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            // With a tail, with a next bone instead, and with neither.
            for ends in 0..3 {
                let mut rig = RigGraph::new("limb");
                let base = rig.add_bone_world("base", None, Vec3::ZERO, Vec3::new(0.1, 0.0, 0.2), None);
                let limb = rig.add_bone_world("limb", Some(base), Vec3::ZERO, dir * 0.5, None);
                rig.joints.clear();
                rig.add_joint_world("ball", base, limb, JointKind::Ball { swing_limit: None, twist_limit: None }, Vec3::ZERO, axis, 0.1);
                if ends > 0 {
                    rig.links[limb.0].bone_tail_local = None;
                }
                if ends == 1 {
                    rig.add_bone_world("next", Some(limb), dir * 0.5, dir * 0.6, None);
                    rig.joints[1].kind = JointKind::Fixed;
                    rig.links[limb.0].inertial.com_local = Vec3::ZERO;
                }
                let spec = RigRlSpec::from_rig(&rig, Some("limb"), None).unwrap();
                let turned = rig.links[base.0].rest_world.rot.rotate_vec3(Vec3::from_array(spec.tree_joints[0].axis_parent));
                assert!((turned.length() - 1.0).abs() < 1e-9 && turned.dot(dir).abs() < 1e-9, "limb {dir:?}, joint axis {axis:?}, ends {ends}: turned about {turned:?}");
            }
        }
    }
}

#[test]
fn the_balance_figure_still_turns_about_the_side_to_side_axis() {
    let rig = build_humanoid_balance_rig("h");
    let spec = RigRlSpec::from_rig(&rig, None, None).unwrap();
    for tj in spec.tree_joints.iter().filter(|j| j.dof_index.is_some()) {
        let axis = rig.links[tj.parent].rest_world.rot.rotate_vec3(Vec3::from_array(tj.axis_parent));
        assert!((axis - Vec3::Y).length() < 1e-9, "{} turns about {axis:?}", tj.name);
    }
}
