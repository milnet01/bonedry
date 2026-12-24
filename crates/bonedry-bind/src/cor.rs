use bonedry_core::sort::sort_items;
use bonedry_core::{DeformMode, Quat, SkinnedMesh, Transform, Vec3};
use std::collections::{HashMap, VecDeque};

const COR_SIGMA_SQ: f64 = 0.1 * 0.1;

/// Exact Le & Hodgins (SIGGRAPH 2016) pairwise weight similarity kernel `s(w_p, w_v)`
/// evaluated over sparse up-to-4-influence skin weight vectors.
#[inline]
pub fn weight_similarity(
    jp: &[u16; 4],
    wp: &[f32; 4],
    jv: &[u16; 4],
    wv: &[f32; 4],
) -> f64 {
    // Collect shared non-zero bone weights between p and v (at most 4 shared bones!)
    let mut shared: [(f64, f64); 4] = [(0.0, 0.0); 4];
    let mut n_shared = 0usize;
    for a in 0..4 {
        let wpa = wp[a] as f64;
        if wpa <= 1e-6 {
            continue;
        }
        let bone = jp[a];
        for b in 0..4 {
            if jv[b] == bone && wv[b] > 1e-6 {
                shared[n_shared] = (wpa, wv[b] as f64);
                n_shared += 1;
                break;
            }
        }
    }
    if n_shared < 2 {
        return 0.0;
    }

    let mut sum = 0.0f64;
    for j in 0..n_shared {
        let (wpj, wvj) = shared[j];
        for k in (j + 1)..n_shared {
            let (wpk, wvk) = shared[k];
            let diff = wpj * wvk - wpk * wvj;
            let term = wpj * wpk * wvj * wvk * (-(diff * diff) / COR_SIGMA_SQ).exp();
            // Symmetric sum over j != k counts both (j,k) and (k,j)
            sum += 2.0 * term;
        }
    }
    sum
}

/// Meshes with more triangles than this share centres of rotation between vertices of nearly equal weights, and are
/// searched by the patch.
const SHARE_CENTERS_ABOVE: usize = 24_000;
/// About how many patches a large mesh is cut into. The search looks at each for every vertex.
const PATCHES: usize = 4_000;

/// For each vertex, a number that is the same all over its connected piece of the mesh.
fn mesh_pieces(n_verts: usize, faces: &[[u32; 3]]) -> Vec<usize> {
    fn top(up: &mut [usize], mut v: usize) -> usize {
        while up[v] != v {
            up[v] = up[up[v]];
            v = up[v];
        }
        v
    }
    let mut up: Vec<usize> = (0..n_verts).collect();
    for &[a, b, c] in faces {
        for next in [b, c] {
            let (x, y) = (top(&mut up, a as usize), top(&mut up, next as usize));
            up[x.max(y)] = x.min(y);
        }
    }
    (0..n_verts).map(|v| top(&mut up, v)).collect()
}

/// For each vertex the first one that is at its place with its weights: the two sides of a UV or normal seam are one
/// point of the skin. Vertices at one place with different weights stay apart.
pub fn seam_twins(skinned: &SkinnedMesh) -> Vec<usize> {
    let mut first = HashMap::new();
    let positions = &skinned.mesh.positions;
    (0..positions.len())
        .map(|v| {
            // Adding zero makes the two zeros one.
            let p = positions[v];
            let place = [p.x, p.y, p.z].map(|c| (c + 0.0).to_bits());
            let mut held: Vec<(u16, u32)> = skinned.joints[v]
                .iter()
                .zip(&skinned.weights[v])
                .filter(|(_, w)| **w > 0.0)
                .map(|(&j, w)| (j, w.to_bits()))
                .collect();
            sort_items(&mut held, Ord::cmp);
            *first.entry((place, held)).or_insert(v)
        })
        .collect()
}

/// The faces of `skinned` with each vertex replaced by its [`seam_twins`] one.
pub fn seamless_faces(skinned: &SkinnedMesh, twins: &[usize]) -> Vec<[u32; 3]> {
    skinned.mesh.indices.iter().map(|f| f.map(|i| twins[i as usize] as u32)).collect()
}

/// The four strongest bones of a blend, each given once or more with its share, and their shares of the whole.
fn blend(held: &[(u16, f32)]) -> ([u16; 4], [f32; 4]) {
    let mut accum: Vec<(u16, f32)> = Vec::with_capacity(12);
    for &(j, w) in held.iter().filter(|h| h.1 > 3e-7) {
        if let Some(slot) = accum.iter_mut().find(|(bj, _)| *bj == j) {
            slot.1 += w;
        } else {
            accum.push((j, w));
        }
    }
    sort_items(&mut accum, |a, b| b.1.total_cmp(&a.1));
    let mut tj = [0u16; 4];
    let mut tw = [0.0f32; 4];
    let mut s = 0.0f32;
    for (k, &(bj, bw)) in accum.iter().take(4).enumerate() {
        tj[k] = bj;
        tw[k] = bw;
        s += bw;
    }
    if s > 1e-6 {
        for w in &mut tw {
            *w /= s;
        }
    }
    (tj, tw)
}

/// Connected patches of about `size` triangles each.
fn patches(tri_adj: &[Vec<usize>], size: usize) -> Vec<Vec<usize>> {
    let mut taken = vec![false; tri_adj.len()];
    let mut out = Vec::new();
    for seed in 0..tri_adj.len() {
        if std::mem::replace(&mut taken[seed], true) {
            continue;
        }
        let mut patch = vec![seed];
        let mut at = 0;
        while at < patch.len() && patch.len() < size {
            for &nb in &tri_adj[patch[at]] {
                if !std::mem::replace(&mut taken[nb], true) {
                    patch.push(nb);
                }
            }
            at += 1;
        }
        out.push(patch);
    }
    out
}

/// Precompute Le & Hodgins (SIGGRAPH 2016) area-weighted optimal Centers of Rotation `p_i*`
/// once at bind time, accelerated via weight-pair seeding + triangle-adjacency BFS.
pub fn compute_cor_centers(skinned: &SkinnedMesh) -> Vec<Vec3> {
    let mesh = &skinned.mesh;
    let n_verts = mesh.positions.len();
    let n_tris = mesh.indices.len();
    if n_verts == 0 || n_tris == 0 {
        return Vec::new();
    }

    // 1. Precompute per-triangle centroid, area, and averaged top-4 weight vector
    let mut tri_centroids = Vec::with_capacity(n_tris);
    let mut tri_areas = Vec::with_capacity(n_tris);
    let mut tri_joints: Vec<[u16; 4]> = Vec::with_capacity(n_tris);
    let mut tri_weights: Vec<[f32; 4]> = Vec::with_capacity(n_tris);

    // Vertex -> incident triangles & triangle -> adjacent triangles for fast local BFS
    let mut vert_tris: Vec<Vec<usize>> = vec![Vec::new(); n_verts];
    let twins = seam_twins(skinned);
    let faces = seamless_faces(skinned, &twins);

    for (ti, &[i0, i1, i2]) in faces.iter().enumerate() {
        let a = mesh.positions[i0 as usize];
        let b = mesh.positions[i1 as usize];
        let c = mesh.positions[i2 as usize];
        tri_centroids.push((a + b + c) * (1.0 / 3.0));
        tri_areas.push(0.5 * (b - a).cross(c - a).length());
        vert_tris[i0 as usize].push(ti);
        vert_tris[i1 as usize].push(ti);
        vert_tris[i2 as usize].push(ti);

        let mut held = [(0, 0.0); 12];
        for (k, h) in held.iter_mut().enumerate() {
            let vi = [i0, i1, i2][k / 4] as usize;
            *h = (skinned.joints[vi][k % 4], skinned.weights[vi][k % 4] / 3.0);
        }
        let (tj, tw) = blend(&held);
        tri_joints.push(tj);
        tri_weights.push(tw);
    }

    // Build triangle adjacency list via shared edges
    let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(n_tris * 3);
    for (ti, &[a, b, c]) in faces.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let key = if u < v { (u, v) } else { (v, u) };
            edge_to_tris.entry(key).or_default().push(ti);
        }
    }
    // By face, not in the map's own order, which changes from run to run: the patches below depend on it.
    let mut tri_adj: Vec<Vec<usize>> = vec![Vec::new(); n_tris];
    for (t1, &[a, b, c]) in faces.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            for &t2 in &edge_to_tris[&(u.min(v), u.max(v))] {
                if t1 != t2 && !tri_adj[t1].contains(&t2) {
                    tri_adj[t1].push(t2);
                }
            }
        }
    }

    // Where the weights of every vertex differ, a search over all triangles of a large mesh for each takes minutes.
    // A patch is small beside the reach of a blend, so it stands in for its triangles.
    let share = n_tris > SHARE_CENTERS_ABOVE;
    if share {
        let patches = patches(&tri_adj, n_tris.div_ceil(PATCHES));
        let mut patch_of = vec![0; n_tris];
        for (pi, patch) in patches.iter().enumerate() {
            patch.iter().for_each(|&t| patch_of[t] = pi);
        }
        let mut near = vec![Vec::new(); patches.len()];
        // Each patch is written over the triangle of its own number, which no later patch holds.
        for (pi, patch) in patches.iter().enumerate() {
            let area = patch.iter().map(|&t| tri_areas[t]).sum::<f64>().max(1e-30);
            let (mut centre, mut held) = (Vec3::ZERO, Vec::new());
            for &t in patch {
                let part = tri_areas[t] / area;
                centre += tri_centroids[t] * part;
                held.extend((0..4).map(|k| (tri_joints[t][k], tri_weights[t][k] * part as f32)));
                for &nb in &tri_adj[t] {
                    if patch_of[nb] != pi && !near[pi].contains(&patch_of[nb]) {
                        near[pi].push(patch_of[nb]);
                    }
                }
            }
            (tri_centroids[pi], tri_areas[pi]) = (centre, area);
            (tri_joints[pi], tri_weights[pi]) = blend(&held);
        }
        tri_adj = near;
        vert_tris.iter_mut().flatten().for_each(|t| *t = patch_of[*t]);
    }

    // On a large mesh, vertices of one piece whose weights agree to 1/256 share a centre; it moves about a millimetre
    // over that much weight.
    let piece = if share { mesh_pieces(n_verts, &faces) } else { Vec::new() };
    let mut shared: HashMap<(usize, Vec<(u16, u8)>), usize> = HashMap::new();

    // 2. Per-vertex area-weighted CoR center via similarity-pruned BFS
    let mut centers: Vec<Vec3> = Vec::with_capacity(n_verts);
    // The last vertex whose search came past each triangle.
    let mut visited = vec![usize::MAX; n_tris];
    let mut queue = VecDeque::new();

    for vi in 0..n_verts {
        let jp = &skinned.joints[vi];
        let wp = &skinned.weights[vi];
        // Rigidly bound vertex (dominant weight >= 0.999) has zero blend ambiguity -> p* = v_i
        if wp[0] >= 0.999 || wp[1] <= 1e-4 {
            centers.push(mesh.positions[vi]);
            continue;
        }
        if twins[vi] < vi {
            centers.push(centers[twins[vi]]);
            continue;
        }
        if share {
            let mut near: Vec<(u16, u8)> =
                jp.iter().zip(wp).map(|(&j, w)| (j, (w * 256.0).round() as u8)).filter(|&(_, w)| w > 0).collect();
            sort_items(&mut near, Ord::cmp);
            let first = *shared.entry((piece[vi], near)).or_insert(vi);
            if first < vi {
                centers.push(centers[first]);
                continue;
            }
        }

        queue.clear();
        for &seed_t in &vert_tris[vi] {
            if std::mem::replace(&mut visited[seed_t], vi) != vi {
                queue.push_back(seed_t);
            }
        }

        let mut num = Vec3::ZERO;
        let mut den = 0.0f64;

        while let Some(ti) = queue.pop_front() {
            let sim = weight_similarity(jp, wp, &tri_joints[ti], &tri_weights[ti]);
            if sim > 1e-5 {
                let w_tri = sim * tri_areas[ti];
                num += tri_centroids[ti] * w_tri;
                den += w_tri;
                // Expand neighbors while similarity remains significant (Le & Hodgins pruning)
                if sim > 1e-4 {
                    for &nb in &tri_adj[ti] {
                        if std::mem::replace(&mut visited[nb], vi) != vi {
                            queue.push_back(nb);
                        }
                    }
                }
            }
        }

        if den > 1e-12 {
            centers.push(num / den);
        } else {
            centers.push(mesh.positions[vi]);
        }
    }

    centers
}

/// Compute per-bone skinning transforms `M_j = bone_world_j * inverse_bind_j`.
fn skin_matrices(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Transform> {
    skinned
        .joint_links
        .iter()
        .zip(skinned.inverse_bind_transforms.iter())
        .map(|(&lid, ibm)| {
            let bw = bone_world_tfs.get(lid.0).copied().unwrap_or(Transform::IDENTITY);
            bw.compose(ibm)
        })
        .collect()
}

/// Standard Linear Blend Skinning (LBS) evaluator (matches glTF / GPU vertex shaders).
pub fn deform_lbs(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Vec3> {
    let mats = skin_matrices(skinned, bone_world_tfs);
    let n = skinned.mesh.positions.len();
    let mut out = Vec::with_capacity(n);
    for vi in 0..n {
        let p = skinned.mesh.positions[vi];
        let mut acc = Vec3::ZERO;
        for k in 0..4 {
            let w = skinned.weights[vi][k] as f64;
            if w > 0.0 {
                let m = &mats[skinned.joints[vi][k] as usize];
                acc += m.transform_point(p) * w;
            }
        }
        out.push(acc);
    }
    out
}

/// Dual Quaternion Skinning (DQS) evaluator with shortest-arc hemisphere alignment.
pub fn deform_dqs(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Vec3> {
    let mats = skin_matrices(skinned, bone_world_tfs);
    // Convert rigid transform (R, t) to unit dual quaternion (q_r, q_d = 0.5 * [t, 0] * q_r)
    let dqs: Vec<(Quat, Quat)> = mats
        .iter()
        .map(|tf| {
            let qr = tf.rot.normalize();
            let tq = Quat::from_xyzw(tf.pos.x, tf.pos.y, tf.pos.z, 0.0);
            let qd = tq.mul(qr);
            let qd = Quat::from_xyzw(0.5 * qd.x, 0.5 * qd.y, 0.5 * qd.z, 0.5 * qd.w);
            (qr, qd)
        })
        .collect();

    let n = skinned.mesh.positions.len();
    let mut out = Vec::with_capacity(n);
    for vi in 0..n {
        let p = skinned.mesh.positions[vi];
        let mut br = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
        let mut bd = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
        let ref_q = dqs[skinned.joints[vi][0] as usize].0;
        for k in 0..4 {
            let w = skinned.weights[vi][k] as f64;
            if w <= 0.0 {
                continue;
            }
            let (qr, qd) = dqs[skinned.joints[vi][k] as usize];
            let s = if qr.dot(ref_q) < 0.0 { -w } else { w };
            br.x += s * qr.x;
            br.y += s * qr.y;
            br.z += s * qr.z;
            br.w += s * qr.w;
            bd.x += s * qd.x;
            bd.y += s * qd.y;
            bd.z += s * qd.z;
            bd.w += s * qd.w;
        }
        let norm = br.norm().max(1e-12);
        let qr = Quat::from_xyzw(br.x / norm, br.y / norm, br.z / norm, br.w / norm);
        let qd = Quat::from_xyzw(bd.x / norm, bd.y / norm, bd.z / norm, bd.w / norm);
        // Extract translation t = 2 * q_d * q_r^*
        let tq = qd.mul(qr.conjugate());
        let t = Vec3::new(2.0 * tq.x, 2.0 * tq.y, 2.0 * tq.z);
        out.push(qr.rotate_vec3(p) + t);
    }
    out
}

/// Le & Hodgins (SIGGRAPH 2016) Optimized Centers of Rotation (CoR) skinning runtime evaluator.
/// Eliminates BOTH LBS candy-wrapper twist collapse AND DQS joint bulging.
pub fn deform_cor(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Vec3> {
    let mats = skin_matrices(skinned, bone_world_tfs);
    let n = skinned.mesh.positions.len();
    let centers = skinned.cor_centers.as_deref();
    let mut out = Vec::with_capacity(n);

    for vi in 0..n {
        let p = skinned.mesh.positions[vi];
        let p_star = centers.and_then(|c| c.get(vi).copied()).unwrap_or(p);

        // 1. Hemisphere-aligned QLERP blended rotation q_p
        let ref_q = mats[skinned.joints[vi][0] as usize].rot.normalize();
        let mut q_acc = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
        let mut p_star_lbs = Vec3::ZERO;

        for k in 0..4 {
            let w = skinned.weights[vi][k] as f64;
            if w <= 0.0 {
                continue;
            }
            let m = &mats[skinned.joints[vi][k] as usize];
            let qj = m.rot.normalize();
            let sign = if qj.dot(ref_q) < 0.0 { -1.0 } else { 1.0 };
            q_acc.x += w * sign * qj.x;
            q_acc.y += w * sign * qj.y;
            q_acc.z += w * sign * qj.z;
            q_acc.w += w * sign * qj.w;

            // LBS-displaced center of rotation
            p_star_lbs += m.transform_point(p_star) * w;
        }
        let q_p = q_acc.normalize();
        // Rigid translation around p_star: t_i = p_star_lbs - R_p * p_star
        let t_i = p_star_lbs - q_p.rotate_vec3(p_star);
        out.push(q_p.rotate_vec3(p) + t_i);
    }
    out
}

/// Dispatch deformation using `skinned.deform_mode` (`Cor`, `Dqs`, or `Lbs`).
pub fn deform_skinned_mesh(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Vec3> {
    match skinned.deform_mode {
        DeformMode::Cor => deform_cor(skinned, bone_world_tfs),
        DeformMode::Dqs => deform_dqs(skinned, bone_world_tfs),
        DeformMode::Lbs => deform_lbs(skinned, bone_world_tfs),
    }
}
