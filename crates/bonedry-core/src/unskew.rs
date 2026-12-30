//! Poses for the file formats that place each bone on its parent, size and all.

use crate::math::{Mat3, Quat, Transform, Vec3};

/// The way the bone of each of `links` runs, in the link's own axes: along Z where the rig does not say.
#[must_use]
pub fn bone_ways<'a>(links: impl Iterator<Item = &'a crate::rig::Link>) -> Vec<Vec3> {
    links.map(|l| l.bone_tail_local.map_or(Vec3::Z, Vec3::normalize_or_zero)).collect()
}

/// Each link's pose in its parent's frame, for one frame of a clip that resizes links unevenly.
///
/// A squashed parent skews what hangs on it, and the nodes of a file format hold no skew. So each link keeps its place, the
/// direction of its bone, given in the link's own axes, and its size along it; only the skew across
/// it is lost.
#[must_use]
pub fn unskewed_locals(bones: &[Vec3], parents: &[Option<usize>], world: &[Transform]) -> Vec<Transform> {
    // How a viewer will turn and stretch each link, from its parents' written poses.
    let mut shown: Vec<Option<Mat3>> = vec![None; parents.len()];
    let mut locals = vec![Transform::IDENTITY; parents.len()];
    for start in 0..parents.len() {
        let mut line = Vec::new();
        let mut up = Some(start);
        while let Some(l) = up.filter(|&l| shown[l].is_none()) {
            line.push(l);
            up = parents[l];
        }
        for &l in line.iter().rev() {
            let (held, from) = match parents[l] {
                Some(p) => (shown[p].unwrap_or(Mat3::IDENTITY), world[p].pos),
                None => (Mat3::IDENTITY, Vec3::ZERO),
            };
            let to = &world[l];
            let turn = to.rot.to_mat3();
            // Solve `held * x = v`.
            let [a, b, c] = held.cols;
            let size = held.det();
            let inside = |v: Vec3| if size.abs() > 1e-12 { Vec3::new(v.dot(b.cross(c)), v.dot(c.cross(a)), v.dot(a.cross(b))) / size } else { v };
            let axes = [turn.cols[0] * to.scale.x, turn.cols[1] * to.scale.y, turn.cols[2] * to.scale.z].map(inside);
            let bone = bones[l];
            // The axis nearest to the bone keeps its direction, the next one its side, and the last is square to both.
            let size = bone.abs();
            let k = if size.x > size.z && size.x >= size.y { 0 } else if size.y > size.z { 1 } else { 2 };
            let along = axes[k].normalize_or_zero();
            let side = (axes[(k + 1) % 3] - along * axes[(k + 1) % 3].dot(along)).normalize_or_zero();
            let mut square = [Vec3::ZERO; 3];
            (square[k], square[(k + 1) % 3], square[(k + 2) % 3]) = (along, side, along.cross(side));
            let [x, y, z] = square;
            let flat = along.length_sq() < 0.5 || side.length_sq() < 0.5;
            locals[l] = Transform {
                pos: inside(to.pos - from),
                rot: if flat { Quat::IDENTITY } else { Quat::from_mat3(&Mat3::from_cols(x, y, z)).normalize() },
                scale: Vec3::new(axes[0].dot(x), axes[1].dot(y), axes[2].dot(z)),
            };
            // A bone that runs between the axes is turned and sized the little that is left.
            let want = axes[0] * bone.x + axes[1] * bone.y + axes[2] * bone.z;
            let got = locals[l].rot.rotate_vec3(locals[l].scale.comp_mul(bone));
            if !flat && (want - got).length() > 1e-9 * want.length() {
                locals[l].rot = Quat::from_rotation_arc(got, want).mul(locals[l].rot).normalize();
                locals[l].scale *= want.length() / got.length();
            }
            let now = locals[l].rot.to_mat3().cols;
            let s = locals[l].scale;
            shown[l] = Some(held.mul_mat3(&Mat3::from_cols(now[0] * s.x, now[1] * s.y, now[2] * s.z)));
        }
    }
    locals
}
