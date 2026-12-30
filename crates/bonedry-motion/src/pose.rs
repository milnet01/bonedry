//! Poses a figure from how far each bone moves away from its rest, for every clip generator.

use bonedry_core::{LinkId, Quat, Rig2D, RigGraph, Rot2, Transform, Transform2D, Vec2, Vec3};
use std::collections::HashMap;

/// The axes a bone's turn is given in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum TurnAxes {
    /// The bone's own, at rest.
    Bone,
    /// Those of the bone above; the world's for a bone with none.
    Above,
}

/// Where every bone is once each in `moves` has shifted and turned from its rest on the bone above it, about the joint
/// between them.
pub(crate) fn pose_figure_3d(rig: &RigGraph, moves: &HashMap<LinkId, (Vec3, Quat)>, axes: TurnAxes) -> Vec<Transform> {
    let moved = |id: LinkId, rest: Transform, held: Vec3| {
        let (shift, turn) = moves.get(&id).copied().unwrap_or((Vec3::ZERO, Quat::IDENTITY));
        let rot = match axes {
            TurnAxes::Bone => rest.rot.mul(turn),
            TurnAxes::Above => turn.mul(rest.rot),
        };
        let rot = rot.normalize();
        Transform { pos: rest.pos + shift + rest.rot.rotate_vec3(held) - rot.rotate_vec3(held), rot, scale: rest.scale }
    };
    let mut poses: Vec<Transform> = rig.links.iter().map(|l| moved(l.id, l.rest_world, Vec3::ZERO)).collect();
    // From the root outwards, so the bone above is always in place.
    for jid in rig.partition_spanning_tree().0 {
        let (above, id) = (rig.joints[jid.0].parent, rig.joints[jid.0].child);
        let rest = rig.links[above.0].rest_world.inverse_rigid().compose(&rig.links[id.0].rest_world);
        poses[id.0] = poses[above.0].compose(&moved(id, rest, rig.joints[jid.0].anchor_child));
    }
    poses
}

/// [`pose_figure_3d`] on a plane, where a turn is the same in any axes.
pub(crate) fn pose_figure_2d(rig: &Rig2D, moves: &HashMap<LinkId, (Vec2, f64)>) -> Vec<Transform2D> {
    let moved = |id: LinkId, rest: Transform2D| {
        let (shift, turn) = moves.get(&id).copied().unwrap_or((Vec2::ZERO, 0.0));
        Transform2D { pos: rest.pos + shift, rot: rest.rot.mul(Rot2::from_angle(turn)).normalize(), ..rest }
    };
    let mut poses: Vec<Transform2D> = rig.links.iter().map(|l| moved(l.id, l.rest_world)).collect();
    for jid in rig.partition_spanning_tree().0 {
        let (above, id) = (rig.joints[jid.0].parent, rig.joints[jid.0].child);
        let rest = rig.links[above.0].rest_world.local_of(&rig.links[id.0].rest_world);
        poses[id.0] = poses[above.0].compose(&moved(id, rest));
    }
    poses
}
