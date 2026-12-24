//! FABRIK for a chain of real joints: the point solver says where the joints go, and each joint turns as near to that
//! as its kind and limits allow.

use crate::fabrik::{solve_fabrik_chain, FabrikConfig};
use crate::fk::evaluate_fk_with_balls;
use crate::ik_sdls::{limit_ball_turn, movable_joints_above, EffectorTarget};
use bonedry_core::{JointKind, Quat, RigGraph, Vec3};

/// Turn the joints above `target.link_id` towards the pose that FABRIK finds. Hinges and joint limits can keep the tip
/// off the target; follow with `solve_sdls_ik_with_balls` to close the gap.
pub fn fabrik_pose(rig: &RigGraph, joint_values: &mut [f64], ball_turns: &mut [Quat], target: &EffectorTarget) {
    let start = evaluate_fk_with_balls(rig, joint_values, ball_turns);
    let mut chain = movable_joints_above(rig, target.link_id);
    chain.reverse();
    let tip = |poses: &[bonedry_core::Transform]| poses[target.link_id.0].transform_point(target.local_tip);
    let anchor = |poses: &[bonedry_core::Transform], k: usize| {
        let j = &rig.joints[chain[k].0];
        poses[j.child.0].transform_point(j.anchor_child)
    };
    // Joints that share a place, as in a wrist, share a point.
    let mut points: Vec<Vec3> = Vec::new();
    let mut point_of = Vec::new();
    for k in 0..chain.len() {
        let p = anchor(&start, k);
        if points.last().is_none_or(|last| (*last - p).length() > 1e-6) {
            points.push(p);
        }
        point_of.push(points.len() - 1);
    }
    if points.last().is_some_and(|last| (*last - tip(&start)).length() <= 1e-6) {
        points.pop();
    }
    points.push(tip(&start));
    let wanted = solve_fabrik_chain(&points, target.target_world, &FabrikConfig::default()).positions;

    for (k, jid) in chain.iter().enumerate() {
        let Some(&next) = wanted.get(point_of[k] + 1) else { continue };
        let poses = evaluate_fk_with_balls(rig, joint_values, ball_turns);
        let here = anchor(&poses, k);
        let now = match (k + 1..chain.len()).find(|&m| point_of[m] > point_of[k] && point_of[m] < points.len() - 1) {
            Some(m) => anchor(&poses, m),
            None => tip(&poses),
        };
        let (from, to) = (now - here, next - here);
        let j = &rig.joints[jid.0];
        let parent = poses[j.parent.0].rot;
        match j.kind {
            JointKind::Ball { swing_limit, twist_limit } => {
                let turn = Quat::from_rotation_arc(from.normalize_or_zero(), to.normalize_or_zero());
                let in_parent = parent.conjugate().mul(turn).mul(parent).mul(ball_turns[jid.0]).normalize();
                ball_turns[jid.0] = limit_ball_turn(in_parent, j.axis_parent, swing_limit, twist_limit);
            }
            JointKind::Hinge { range, .. } => {
                let axis = parent.rotate_vec3(j.axis_parent).normalize_or_zero();
                let (from, to) = (from - axis * from.dot(axis), to - axis * to.dot(axis));
                let (lo, hi) = range.unwrap_or((f64::NEG_INFINITY, f64::INFINITY));
                let turn = from.cross(to).dot(axis).atan2(from.dot(to));
                joint_values[jid.0] = (joint_values[jid.0] + turn).clamp(lo, hi);
            }
            JointKind::Slider { .. } | JointKind::Fixed => {}
        }
    }
}
