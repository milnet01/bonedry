use bonedry_core::{JointId, JointKind, Quat, RigGraph, Transform, Vec3};

#[derive(Debug, Clone)]
pub struct ChainDof {
    pub joint_id: JointId,
    pub is_prismatic: bool,
    pub range: Option<(f64, f64)>,
}

/// Evaluate exact Forward Kinematics along the spanning tree of `rig` given joint values
/// (indexed by `JointId.0`, angles in radians for hinges or displacements in meters for sliders).
pub fn evaluate_fk_chain(rig: &RigGraph, joint_values: &[f64]) -> Vec<Transform> {
    evaluate_fk_with_balls(rig, joint_values, &[])
}

/// [`evaluate_fk_chain`] with each ball joint turned as `ball_turns` says, by joint id: the turn from rest, in the
/// parent's space. A ball joint past the end of the list is at rest.
pub fn evaluate_fk_with_balls(rig: &RigGraph, joint_values: &[f64], ball_turns: &[Quat]) -> Vec<Transform> {
    let mut world: Vec<Option<Transform>> = vec![None; rig.links.len()];
    if rig.links.is_empty() {
        return Vec::new();
    }
    let (tree_joints, _) = rig.partition_spanning_tree();
    // What no joint holds stands where it rests: the root, and the root of any further figure.
    let mut held = vec![false; rig.links.len()];
    tree_joints.iter().for_each(|j| held[rig.joints[j.0].child.0] = true);
    for l in rig.links.iter().filter(|l| !held[l.id.0]) {
        world[l.id.0] = Some(l.rest_world);
    }
    // Iterate until all reachable links are resolved (handles arbitrary joint ordering).
    let mut changed = true;
    while changed {
        changed = false;
        for &jid in &tree_joints {
            let j = &rig.joints[jid.0];
            if world[j.child.0].is_some() {
                continue;
            }
            let Some(p_tf) = world[j.parent.0] else {
                continue;
            };
            let q_val = joint_values.get(jid.0).copied().unwrap_or(0.0);

            let anchor_world = p_tf.transform_point(j.anchor_parent);
            let axis_world = p_tf.transform_dir(j.axis_parent).normalize_or_zero();

            let base_child_rot = p_tf.rot.mul(j.rest_rel_rot).normalize();
            let (child_rot, disp_world) = match j.kind {
                JointKind::Fixed => (base_child_rot, Vec3::ZERO),
                JointKind::Hinge { .. } => {
                    let rot_delta = Quat::from_axis_angle(axis_world, q_val);
                    (rot_delta.mul(base_child_rot).normalize(), Vec3::ZERO)
                }
                JointKind::Slider { .. } => (base_child_rot, axis_world * q_val),
                JointKind::Ball { .. } => {
                    let turn = ball_turns.get(jid.0).copied().unwrap_or(Quat::IDENTITY);
                    (p_tf.rot.mul(turn).mul(j.rest_rel_rot).normalize(), Vec3::ZERO)
                }
            };
            // anchor_world + disp_world = child_pos + child_rot * anchor_child
            let child_pos = anchor_world + disp_world - child_rot.rotate_vec3(j.anchor_child);
            world[j.child.0] = Some(Transform {
                pos: child_pos,
                rot: child_rot,
                scale: rig.links[j.child.0].rest_world.scale,
            });
            changed = true;
        }
    }

    world
        .into_iter()
        .enumerate()
        .map(|(i, opt)| opt.unwrap_or(rig.links[i].rest_world))
        .collect()
}
