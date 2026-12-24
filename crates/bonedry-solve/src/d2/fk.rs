use bonedry_core::d2::wrap_angle_pi;
use bonedry_core::{JointId, JointKind2D, LinkId, Rig2D, Rot2, Transform2D, Vec2};
use std::collections::{HashMap, VecDeque};

/// Active 1-DOF joint coordinate along a 2D kinematic tree.
#[derive(Debug, Clone, Copy)]
pub struct ChainDof2D {
    pub joint_id: JointId,
    pub parent: LinkId,
    pub child: LinkId,
    pub is_prismatic: bool,
    pub range: Option<(f64, f64)>,
}

/// Evaluate exact spanning-tree Forward Kinematics in `SE(2)` for a [`Rig2D`].
/// `joint_values` maps `JointId -> f64` (radians for revolute, meters for prismatic).
#[must_use]
pub fn evaluate_fk_2d(
    rig: &Rig2D,
    root_pose: Option<Transform2D>,
    joint_values: &HashMap<JointId, f64>,
) -> Vec<Transform2D> {
    let mut poses: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
    if let (Some(rp), Some(root)) = (root_pose, poses.get_mut(rig.root.0)) {
        *root = rp;
    }
    evaluate_fk_2d_from(rig, poses, joint_values)
}

/// [`evaluate_fk_2d`] with the root of every figure where `poses` has it.
#[must_use]
pub fn evaluate_fk_2d_from(rig: &Rig2D, mut poses: Vec<Transform2D>, joint_values: &HashMap<JointId, f64>) -> Vec<Transform2D> {
    let n = rig.links.len();
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut children_of: Vec<Vec<JointId>> = vec![Vec::new(); n];
    let mut held = vec![false; n];
    for jid in tree_joints {
        let j = &rig.joints[jid.0];
        children_of[j.parent.0].push(jid);
        held[j.child.0] = true;
    }

    // The root, and the root of any further figure.
    let mut queue: VecDeque<LinkId> = rig.links.iter().map(|l| l.id).filter(|l| !held[l.0]).collect();

    while let Some(u) = queue.pop_front() {
        let p_pose = poses[u.0];
        for &jid in &children_of[u.0] {
            let j = &rig.joints[jid.0];
            let link = &rig.links[j.child.0];
            let side = j.side(rig, &p_pose);
            let rest = if side < 0.0 { link.rest_world.mirrored() } else { link.rest_world };
            let mut q = joint_values.get(&jid).copied().unwrap_or(0.0);
            if let Some((lo, hi)) = j.range() {
                q = q.clamp(lo, hi);
            }
            // The parts of a spring or a rope take no scale from each other.
            let loose = matches!(j.kind, JointKind2D::Distance { .. } | JointKind2D::Spring { .. });
            let turn = if j.slides() || matches!(j.kind, JointKind2D::Fixed | JointKind2D::Weld { .. }) { 0.0 } else { q };
            let base = if loose || link.inherit_rotation { p_pose.rot.mul(Rot2::from_angle(side * j.rest_rel_angle)) } else { rest.rot };
            let rot = base.mul(Rot2::from_angle(side * turn)).normalize();
            let scale = if link.inherit_scale && !loose { p_pose.scale.comp_mul(link.rest_world.scale) } else { rest.scale };
            let slid = if j.slides() { j.axis_world(rig, &p_pose) * q } else { Vec2::ZERO };
            let pos = p_pose.transform_point(j.anchor_parent) + slid - rot.rotate(j.anchor_child.comp_mul(scale));
            poses[j.child.0] = Transform2D { pos, rot, scale, shear: if loose { Vec2::ZERO } else { rest.shear } };
            queue.push_back(j.child);
        }
    }

    poses
}

/// Extract current scalar joint values from a full set of world `poses` relative to rest pose.
#[must_use]
pub fn extract_joint_values_2d(rig: &Rig2D, poses: &[Transform2D]) -> HashMap<JointId, f64> {
    let mut map = HashMap::with_capacity(rig.joints.len());
    for j in &rig.joints {
        let value = || j.value_at(rig, &poses[j.parent.0], &poses[j.child.0]);
        let val = match j.kind {
            JointKind2D::Revolute { .. } => wrap_angle_pi(value()),
            JointKind2D::Prismatic { .. } | JointKind2D::Wheel { .. } => value(),
            _ => 0.0,
        };
        map.insert(j.id, val);
    }
    map
}

/// Every spanning-tree joint on the path from `rig.root` to `target_link`, in that order.
#[must_use]
pub fn chain_joints_2d(rig: &Rig2D, target_link: LinkId) -> Vec<JointId> {
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_joint: HashMap<LinkId, JointId> = HashMap::new();
    for jid in tree_joints {
        parent_joint.insert(rig.joints[jid.0].child, jid);
    }

    let mut path_joints = Vec::new();
    let mut cur = target_link;
    let mut guard = rig.links.len() + 2;
    while cur != rig.root && guard > 0 {
        guard -= 1;
        if let Some(&jid) = parent_joint.get(&cur) {
            path_joints.push(jid);
            cur = rig.joints[jid.0].parent;
        } else {
            break;
        }
    }
    path_joints.reverse();
    path_joints
}

/// Collect active 1-DOF spanning-tree joints on the path from `rig.root` to `target_link`.
#[must_use]
pub fn active_chain_dofs_2d(rig: &Rig2D, target_link: LinkId) -> Vec<ChainDof2D> {
    let mut dofs = Vec::new();
    for jid in chain_joints_2d(rig, target_link) {
        let j = &rig.joints[jid.0];
        match j.kind {
            JointKind2D::Revolute { range } => dofs.push(ChainDof2D {
                joint_id: jid,
                parent: j.parent,
                child: j.child,
                is_prismatic: false,
                range,
            }),
            JointKind2D::Prismatic { range, .. } => dofs.push(ChainDof2D {
                joint_id: jid,
                parent: j.parent,
                child: j.child,
                is_prismatic: true,
                range,
            }),
            _ => {}
        }
    }
    dofs
}
