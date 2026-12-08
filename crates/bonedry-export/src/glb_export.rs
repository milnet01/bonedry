use crate::coords::{z_up_to_gltf_quat, z_up_to_gltf_transform, z_up_to_gltf_vec3};
use bonedry_core::{
    Clip, ExportArtifact, ExportContext, ExporterAddon, LinkTrack, Quat, RigGraph, Transform, Vec3,
};
use serde_json::{json, Value};

struct BinBuilder {
    data: Vec<u8>,
    buffer_views: Vec<Value>,
    accessors: Vec<Value>,
}

impl BinBuilder {
    fn new() -> Self {
        Self { data: Vec::new(), buffer_views: Vec::new(), accessors: Vec::new() }
    }

    fn align4(&mut self) {
        while self.data.len() % 4 != 0 {
            self.data.push(0);
        }
    }

    fn push_f32_scalars(&mut self, vals: &[f32], include_minmax: bool) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        let mut min_v = f32::INFINITY;
        let mut max_v = f32::NEG_INFINITY;
        for &v in vals {
            min_v = min_v.min(v);
            max_v = max_v.max(v);
            self.data.extend_from_slice(&v.to_le_bytes());
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        self.buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        }));
        let acc_idx = self.accessors.len();
        let mut acc = json!({
            "bufferView": bv_idx,
            "componentType": 5126,
            "count": vals.len(),
            "type": "SCALAR"
        });
        if include_minmax && !vals.is_empty() {
            acc["min"] = json!([min_v]);
            acc["max"] = json!([max_v]);
        }
        self.accessors.push(acc);
        acc_idx
    }

    fn push_vec3_f32(&mut self, vals: &[[f32; 3]], target: Option<u32>, include_minmax: bool) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        let mut min_v = [f32::INFINITY; 3];
        let mut max_v = [f32::NEG_INFINITY; 3];
        for v in vals {
            for k in 0..3 {
                min_v[k] = min_v[k].min(v[k]);
                max_v[k] = max_v[k].max(v[k]);
                self.data.extend_from_slice(&v[k].to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        let mut bv = json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        });
        if let Some(t) = target {
            bv["target"] = json!(t);
        }
        self.buffer_views.push(bv);
        let acc_idx = self.accessors.len();
        let mut acc = json!({
            "bufferView": bv_idx,
            "componentType": 5126,
            "count": vals.len(),
            "type": "VEC3"
        });
        if include_minmax && !vals.is_empty() {
            acc["min"] = json!(min_v);
            acc["max"] = json!(max_v);
        }
        self.accessors.push(acc);
        acc_idx
    }

    fn push_vec4_f32(&mut self, vals: &[[f32; 4]], target: Option<u32>) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        for v in vals {
            for &c in v {
                self.data.extend_from_slice(&c.to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        let mut bv = json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        });
        if let Some(t) = target {
            bv["target"] = json!(t);
        }
        self.buffer_views.push(bv);
        let acc_idx = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": bv_idx,
            "componentType": 5126,
            "count": vals.len(),
            "type": "VEC4"
        }));
        acc_idx
    }

    fn push_vec4_u16(&mut self, vals: &[[u16; 4]], target: Option<u32>) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        for v in vals {
            for &c in v {
                self.data.extend_from_slice(&c.to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        let mut bv = json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        });
        if let Some(t) = target {
            bv["target"] = json!(t);
        }
        self.buffer_views.push(bv);
        let acc_idx = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": bv_idx,
            "componentType": 5123,
            "count": vals.len(),
            "type": "VEC4"
        }));
        acc_idx
    }

    fn push_mat4_f32(&mut self, mats: &[[f32; 16]]) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        for m in mats {
            for &c in m {
                self.data.extend_from_slice(&c.to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        self.buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length
        }));
        let acc_idx = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": bv_idx,
            "componentType": 5126,
            "count": mats.len(),
            "type": "MAT4"
        }));
        acc_idx
    }

    fn push_indices_u32(&mut self, tris: &[[u32; 3]]) -> usize {
        self.align4();
        let byte_offset = self.data.len();
        for tri in tris {
            for &idx in tri {
                self.data.extend_from_slice(&idx.to_le_bytes());
            }
        }
        let byte_length = self.data.len() - byte_offset;
        let bv_idx = self.buffer_views.len();
        self.buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": byte_offset,
            "byteLength": byte_length,
            "target": 34963
        }));
        let acc_idx = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": bv_idx,
            "componentType": 5125,
            "count": tris.len() * 3,
            "type": "SCALAR"
        }));
        acc_idx
    }
}

/// Each link's parent in the exported node tree: the parent link of the first
/// non-loop-closure joint naming it as child. `None` keeps the link under the
/// rig root with world values: the root, a link no joint reaches, a joint that
/// would close a cycle, and a parent with non-uniform scale (glTF cannot store
/// the shear the child's local transform would need).
fn tree_parents(rig: &RigGraph) -> Vec<Option<usize>> {
    let n = rig.links.len();
    let mut parent: Vec<Option<usize>> = vec![None; n];
    for j in &rig.joints {
        let (p, c) = (j.parent.0, j.child.0);
        if j.is_loop_closure || c == rig.root.0 || p >= n || c >= n || parent[c].is_some() {
            continue;
        }
        let s = rig.links[p].rest_world.scale;
        // Relative: scales read from f32 data differ by ~1e-7 per axis.
        let tol = 1e-6 * s.x.abs().max(s.y.abs()).max(s.z.abs());
        if (s.x - s.y).abs() > tol || (s.x - s.z).abs() > tol {
            continue;
        }
        let mut up = Some(p);
        let mut closes_cycle = false;
        while let Some(a) = up {
            if a == c {
                closes_cycle = true;
                break;
            }
            up = parent[a];
        }
        if !closes_cycle {
            parent[c] = Some(p);
        }
    }
    parent
}

/// `child_world` expressed in `parent_world`'s frame (exact for uniform scale).
fn local_in(parent_world: &Transform, child_world: &Transform) -> Transform {
    parent_world.inverse_rigid().compose(child_world)
}

/// A link's world transform at frame `f` of its track, or its rest pose with no track.
/// Scale stays at rest: clip export writes no scale channels.
fn track_world(track: Option<&LinkTrack>, rest: Transform, f: usize) -> Transform {
    let Some(tr) = track else { return rest };
    Transform {
        pos: tr.positions.get(f).or(tr.positions.last()).copied().unwrap_or(rest.pos),
        rot: tr.rotations.get(f).or(tr.rotations.last()).copied().unwrap_or(rest.rot),
        scale: rest.scale,
    }
}

/// Largest distance (m) a still point may stray, halfway between two keys, before
/// the exporter adds a key there.
const KEY_TOLERANCE_M: f64 = 0.002;
/// A joint origin or bone tip that moves less than this (m) between two frames counts
/// as still for that interval (a planted foot, a fixed handle).
const STILL_M: f64 = 0.005;
/// Each frame interval is halved at most this many times (up to 16 keys per frame).
const MAX_KEY_SPLITS: u32 = 4;

/// One key of a clip's link channels: its place between frames `f` and `f + 1`, and
/// the parent-local pose written for every link there.
struct LinkKey {
    f: usize,
    u: f64,
    locals: Vec<Transform>,
}

/// One clip's link poses, for writing parent-local channels.
///
/// Tracks hold world poses per frame. An engine blends each joint's parent-local keys
/// and composes the chain, so between keys a joint swings through an arc. That arc is
/// right for a limb that turns with its parent, and wrong for a point the clip holds
/// still, such as a planted foot, which would dip or slide. `keys` adds keys where a
/// still point would stray, and at those keys poses only the still links onto their
/// held place; every other link keeps the engine's own blend, so nothing else changes.
struct ClipPoses<'a> {
    rig: &'a RigGraph,
    parent_link: &'a [Option<usize>],
    track_of: Vec<Option<&'a LinkTrack>>,
    /// Links that get channels: they have a track, or an ancestor does. A link with no
    /// track under a moving ancestor needs channels to hold its rest pose.
    animated: Vec<bool>,
    /// Link indices, every parent before its children.
    order: Vec<usize>,
    nf: usize,
}

impl<'a> ClipPoses<'a> {
    fn new(rig: &'a RigGraph, parent_link: &'a [Option<usize>], c: &'a Clip) -> Self {
        let n = rig.links.len();
        let mut track_of: Vec<Option<&LinkTrack>> = vec![None; n];
        for tr in &c.link_tracks {
            if let Some(slot) = track_of.get_mut(tr.link_id.0) {
                *slot = Some(tr);
            }
        }
        let ancestors = |li: usize| std::iter::successors(Some(li), |&a| parent_link[a]);
        let animated = (0..n).map(|li| ancestors(li).any(|a| track_of[a].is_some())).collect();
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by_key(|&li| ancestors(li).count());
        Self { rig, parent_link, track_of, animated, order, nf: c.times.len() }
    }

    /// BoneDry's world pose of link `li` at fraction `u` of the way from frame `f` to `f + 1`.
    fn world(&self, li: usize, f: usize, u: f64) -> Transform {
        let rest = self.rig.links[li].rest_world;
        let a = track_world(self.track_of[li], rest, f);
        if u <= 0.0 || f + 1 >= self.nf {
            return a;
        }
        a.lerp_slerp(&track_world(self.track_of[li], rest, f + 1), u)
    }

    /// The link's origin and bone tip, in its own frame.
    fn points(&self, li: usize) -> [Vec3; 2] {
        [Vec3::ZERO, self.rig.links[li].bone_tail_local.unwrap_or(Vec3::ZERO)]
    }

    /// The points of link `li` that stay still from frame `f` to `f + 1`.
    fn still_points(&self, li: usize, f: usize) -> Vec<Vec3> {
        if !self.animated[li] || f + 1 >= self.nf {
            return Vec::new();
        }
        let (a, b) = (self.world(li, f, 0.0), self.world(li, f + 1, 0.0));
        self.points(li)
            .into_iter()
            .filter(|&p| (a.transform_point(p) - b.transform_point(p)).length() <= STILL_M)
            .collect()
    }

    fn compose_up(&self, li: usize, local: &[Transform], memo: &mut [Option<Transform>]) -> Transform {
        if let Some(w) = memo[li] {
            return w;
        }
        let w = match self.parent_link[li] {
            Some(p) => self.compose_up(p, local, memo).compose(&local[li]),
            None => local[li],
        };
        memo[li] = Some(w);
        w
    }

    /// The key at frame `f`: every link's world pose there, made parent-local.
    fn frame_key(&self, f: usize) -> LinkKey {
        let locals = (0..self.rig.links.len())
            .map(|li| match self.parent_link[li] {
                Some(p) => local_in(&self.world(p, f, 0.0), &self.world(li, f, 0.0)),
                None => self.world(li, f, 0.0),
            })
            .collect();
        LinkKey { f, u: 0.0, locals }
    }

    /// Keys in time order: every frame, plus halfway keys wherever a still point
    /// strays past KEY_TOLERANCE_M under the engine's blend.
    fn keys(&self) -> Vec<LinkKey> {
        let mut keys: Vec<LinkKey> = Vec::with_capacity(self.nf);
        for f in 0..self.nf {
            let start = self.frame_key(f);
            if f + 1 < self.nf {
                let still: Vec<(usize, Vec<Vec3>)> = (0..self.rig.links.len())
                    .map(|li| (li, self.still_points(li, f)))
                    .filter(|(_, pts)| !pts.is_empty())
                    .collect();
                if !still.is_empty() {
                    // The next frame's key, placed as the end (u = 1) of this interval.
                    let end = LinkKey { f, u: 1.0, ..self.frame_key(f + 1) };
                    let mut between = Vec::new();
                    self.split(&still, &start, &end, 0, &mut between);
                    keys.push(start);
                    keys.extend(between);
                    continue;
                }
            }
            keys.push(start);
        }
        keys
    }

    /// Adds the keys strictly between `a` and `b` (same frame interval) to `out`, in order.
    fn split(&self, still: &[(usize, Vec<Vec3>)], a: &LinkKey, b: &LinkKey, depth: u32, out: &mut Vec<LinkKey>) {
        if depth >= MAX_KEY_SPLITS {
            return;
        }
        let (f, um) = (a.f, 0.5 * (a.u + b.u));
        let n = self.rig.links.len();
        // What the engine plays halfway: each link's local keys blended.
        let blended: Vec<Transform> = (0..n).map(|li| a.locals[li].lerp_slerp(&b.locals[li], 0.5)).collect();
        let mut engine_world = vec![None; n];
        let mut worst = 0.0_f64;
        for (li, pts) in still {
            let got = self.compose_up(*li, &blended, &mut engine_world);
            let want = self.world(*li, f, um);
            for &p in pts {
                worst = worst.max((got.transform_point(p) - want.transform_point(p)).length());
            }
        }
        if worst <= KEY_TOLERANCE_M {
            return;
        }
        // The new key: still links posed at their held place under their parent's new
        // pose; every other link keeps the blend, so its motion is unchanged.
        let mut locals = blended;
        let mut world = vec![None; n];
        for &li in &self.order {
            if still.iter().any(|(s, _)| *s == li) {
                let want = self.world(li, f, um);
                locals[li] = match self.parent_link[li] {
                    Some(p) => local_in(&self.compose_up(p, &locals, &mut world), &want),
                    None => want,
                };
            }
        }
        let mid = LinkKey { f, u: um, locals };
        self.split(still, a, &mid, depth + 1, out);
        let right = LinkKey { f, u: um, locals: mid.locals.clone() };
        out.push(mid);
        self.split(still, &right, b, depth + 1, out);
    }
}

fn push_child(nodes: &mut [Value], parent: usize, child: usize) {
    if let Some(arr) = nodes[parent].get_mut("children").and_then(|v| v.as_array_mut()) {
        arr.push(json!(child));
    } else {
        nodes[parent]["children"] = json!([child]);
    }
}

/// Export `rig` + optional baked `clip` to a self-contained glTF 2.0 `.glb` binary.
/// Automatically converts Z-up -> glTF RH Y-up and enforces quaternion hemisphere continuity.
/// Links are written as a node tree following the rig's joints, with local transforms
/// and local animation channels, so engines can rotate a parent and move its chain.
pub fn export_glb_bytes(rig: &RigGraph, clip: Option<&Clip>) -> Result<Vec<u8>, String> {
    let mut bin = BinBuilder::new();
    let mut nodes: Vec<Value> = Vec::new();
    let mut meshes: Vec<Value> = Vec::new();
    let mut materials: Vec<Value> = Vec::new();
    let mut root_children: Vec<usize> = Vec::new();

    // Node 0: assembly root
    nodes.push(json!({
        "name": rig.name,
        "children": []
    }));

    let mut link_node_idx: Vec<usize> = Vec::with_capacity(rig.links.len());
    let parent_link = tree_parents(rig);

    for (li, link) in rig.links.iter().enumerate() {
        let local = match parent_link[li] {
            Some(p) => local_in(&rig.links[p].rest_world, &link.rest_world),
            None => link.rest_world,
        };
        let local_y = z_up_to_gltf_transform(&local);

        let mut node = json!({
            "name": link.name,
            "translation": local_y.pos.to_f32_array(),
            "rotation": local_y.rot.to_xyzw_f32(),
            "scale": [local_y.scale.x as f32, local_y.scale.y as f32, local_y.scale.z as f32]
        });

        if let Some(ref mesh) = link.mesh {
            let pos_data: Vec<[f32; 3]> = mesh
                .positions
                .iter()
                .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
                .collect();
            let nrm_data: Vec<[f32; 3]> = mesh
                .normals
                .iter()
                .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
                .collect();
            let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
            let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
            let idx_acc = bin.push_indices_u32(&mesh.indices);

            let mat_idx = materials.len();
            materials.push(json!({
                "name": mesh.material.name,
                "pbrMetallicRoughness": {
                    "baseColorFactor": mesh.material.base_color,
                    "metallicFactor": mesh.material.metallic,
                    "roughnessFactor": mesh.material.roughness
                }
            }));

            let mesh_idx = meshes.len();
            meshes.push(json!({
                "name": mesh.name,
                "primitives": [{
                    "attributes": {
                        "POSITION": pos_acc,
                        "NORMAL": nrm_acc
                    },
                    "indices": idx_acc,
                    "material": mat_idx
                }]
            }));
            node["mesh"] = json!(mesh_idx);
        }

        let ni = nodes.len();
        nodes.push(node);
        link_node_idx.push(ni);

        // Preserve Hullyeah / UE `UCX_<link>_<idx>` convex collision hulls as rigid child nodes
        if !link.collision_hulls.is_empty() {
            let mut ucx_children: Vec<usize> = Vec::with_capacity(link.collision_hulls.len());
            for (hi, hull) in link.collision_hulls.iter().enumerate() {
                let h_name = format!("UCX_{}_{:02}", link.name, hi);
                let pos_data: Vec<[f32; 3]> = hull
                    .positions
                    .iter()
                    .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
                    .collect();
                let nrm_data: Vec<[f32; 3]> = hull
                    .normals
                    .iter()
                    .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
                    .collect();
                let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
                let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
                let idx_acc = bin.push_indices_u32(&hull.indices);

                let hull_mesh_idx = meshes.len();
                meshes.push(json!({
                    "name": h_name,
                    "primitives": [{
                        "attributes": {
                            "POSITION": pos_acc,
                            "NORMAL": nrm_acc
                        },
                        "indices": idx_acc
                    }]
                }));
                let h_node_idx = nodes.len();
                nodes.push(json!({
                    "name": h_name,
                    "mesh": hull_mesh_idx
                }));
                ucx_children.push(h_node_idx);
            }
            nodes[ni]["children"] = json!(ucx_children);
        }
    }
    for (li, parent) in parent_link.iter().enumerate() {
        match parent {
            Some(p) => push_child(&mut nodes, link_node_idx[*p], link_node_idx[li]),
            None => root_children.push(link_node_idx[li]),
        }
    }

    // Milestone 2: Export glTF 2.0 `skins` (`JOINTS_0`, `WEIGHTS_0`, `inverseBindMatrices`)
    let mut skins: Vec<Value> = Vec::new();
    for sm in &rig.skinned_meshes {
        let pos_data: Vec<[f32; 3]> = sm
            .mesh
            .positions
            .iter()
            .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
            .collect();
        let nrm_data: Vec<[f32; 3]> = sm
            .mesh
            .normals
            .iter()
            .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
            .collect();
        let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
        let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
        let jnt_acc = bin.push_vec4_u16(&sm.joints, Some(34962));
        let wgt_acc = bin.push_vec4_f32(&sm.weights, Some(34962));
        let idx_acc = bin.push_indices_u32(&sm.mesh.indices);

        let mat_idx = materials.len();
        materials.push(json!({
            "name": sm.mesh.material.name,
            "pbrMetallicRoughness": {
                "baseColorFactor": sm.mesh.material.base_color,
                "metallicFactor": sm.mesh.material.metallic,
                "roughnessFactor": sm.mesh.material.roughness
            }
        }));

        let mesh_idx = meshes.len();
        meshes.push(json!({
            "name": sm.name,
            "primitives": [{
                "attributes": {
                    "POSITION": pos_acc,
                    "NORMAL": nrm_acc,
                    "JOINTS_0": jnt_acc,
                    "WEIGHTS_0": wgt_acc
                },
                "indices": idx_acc,
                "material": mat_idx
            }]
        }));

        // Build column-major glTF Y-up inverseBindMatrices (MAT4)
        let mut ibms: Vec<[f32; 16]> = Vec::with_capacity(sm.inverse_bind_transforms.len());
        let mut joint_node_ids: Vec<usize> = Vec::with_capacity(sm.joint_links.len());
        for (ji, &lid) in sm.joint_links.iter().enumerate() {
            joint_node_ids.push(link_node_idx[lid.0]);
            let ibm_z = sm.inverse_bind_transforms[ji];
            let ibm_y = crate::coords::z_up_to_gltf_transform(&ibm_z);
            let r = ibm_y.rot.to_mat3();
            let c0 = r.cols[0] * ibm_y.scale.x;
            let c1 = r.cols[1] * ibm_y.scale.y;
            let c2 = r.cols[2] * ibm_y.scale.z;
            let t = ibm_y.pos;
            ibms.push([
                c0.x as f32, c0.y as f32, c0.z as f32, 0.0,
                c1.x as f32, c1.y as f32, c1.z as f32, 0.0,
                c2.x as f32, c2.y as f32, c2.z as f32, 0.0,
                t.x as f32,  t.y as f32,  t.z as f32,  1.0,
            ]);
        }
        let ibm_acc = bin.push_mat4_f32(&ibms);
        let skin_idx = skins.len();
        skins.push(json!({
            "name": format!("{}_skin", sm.name),
            "inverseBindMatrices": ibm_acc,
            "joints": joint_node_ids
        }));

        let sm_node_idx = nodes.len();
        nodes.push(json!({
            "name": sm.name,
            "mesh": mesh_idx,
            "skin": skin_idx
        }));
        root_children.push(sm_node_idx);
    }

    // Export 3D XPBD cloth garments as double-sided glTF meshes with morph-target vertex animation
    let mut cloth_morph_tracks: Vec<(usize, usize, Vec<f32>)> = Vec::new(); // (node_idx, n_targets, weights_flat)
    for cloth in &rig.cloths {
        let rest_mesh = bonedry_core::TriMesh::new(
            cloth.name.clone(),
            cloth.rest_positions.clone(),
            cloth.triangles.clone(),
        );
        let pos_data: Vec<[f32; 3]> = rest_mesh
            .positions
            .iter()
            .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
            .collect();
        let nrm_data: Vec<[f32; 3]> = rest_mesh
            .normals
            .iter()
            .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
            .collect();
        let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
        let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
        let idx_acc = bin.push_indices_u32(&cloth.triangles);

        let mat_idx = materials.len();
        materials.push(json!({
            "name": format!("{}_mat", cloth.name),
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": cloth.color,
                "metallicFactor": 0.02,
                "roughnessFactor": 0.82
            }
        }));

        let mut prim = json!({
            "attributes": {
                "POSITION": pos_acc,
                "NORMAL": nrm_acc
            },
            "indices": idx_acc,
            "material": mat_idx
        });

        let mut default_weights: Vec<f32> = Vec::new();
        let mut morph_weights_anim: Option<(usize, Vec<f32>)> = None;
        if let Some(c) = clip {
            if let Some(ct) = c.cloth_tracks.iter().find(|t| t.garment_name == cloth.name) {
                let nf = ct.frames.len();
                if nf >= 2 {
                    let k_targets = nf.min(8);
                    let mut target_frame_idx = Vec::with_capacity(k_targets);
                    for k in 0..k_targets {
                        target_frame_idx.push((k * (nf - 1)) / (k_targets - 1));
                    }
                    let mut targets_json = Vec::with_capacity(k_targets);
                    for &tfi in &target_frame_idx {
                        let deltas: Vec<[f32; 3]> = ct.frames[tfi]
                            .iter()
                            .zip(cloth.rest_positions.iter())
                            .map(|(&p, &p0)| z_up_to_gltf_vec3(p - p0).to_f32_array())
                            .collect();
                        let d_acc = bin.push_vec3_f32(&deltas, Some(34962), true);
                        targets_json.push(json!({ "POSITION": d_acc }));
                    }
                    prim["targets"] = Value::Array(targets_json);
                    default_weights = vec![0.0f32; k_targets];
                    default_weights[0] = 1.0;

                    // Piecewise-linear morph weights per clip frame
                    let mut w_flat = Vec::with_capacity(nf * k_targets);
                    for fi in 0..nf {
                        let mut row = vec![0.0f32; k_targets];
                        let s = (fi as f64) * ((k_targets - 1) as f64) / ((nf - 1) as f64);
                        let i0 = (s.floor() as usize).min(k_targets - 2);
                        let frac = (s - (i0 as f64)).clamp(0.0, 1.0) as f32;
                        row[i0] = 1.0 - frac;
                        row[i0 + 1] = frac;
                        w_flat.extend_from_slice(&row);
                    }
                    morph_weights_anim = Some((k_targets, w_flat));
                }
            }
        }

        let mesh_idx = meshes.len();
        let mut mesh_obj = json!({
            "name": format!("cloth_{}", cloth.name),
            "primitives": [prim]
        });
        if !default_weights.is_empty() {
            mesh_obj["weights"] = json!(default_weights);
        }
        meshes.push(mesh_obj);

        let c_node_idx = nodes.len();
        nodes.push(json!({
            "name": format!("cloth_{}", cloth.name),
            "mesh": mesh_idx
        }));
        root_children.push(c_node_idx);
        if let Some((k_targets, w_flat)) = morph_weights_anim {
            cloth_morph_tracks.push((c_node_idx, k_targets, w_flat));
        }
    }

    // Export named attachment sockets (`SOCKET_<name>`) parented to their owning link node
    for sock in &rig.sockets {
        let Some(&p_node) = link_node_idx.get(sock.parent.0) else {
            continue;
        };
        let t_y = z_up_to_gltf_vec3(sock.local_offset).to_f32_array();
        let r_y = z_up_to_gltf_quat(sock.local_rot).normalize().to_xyzw_f32();
        let s_y = [sock.scale.x as f32, sock.scale.z as f32, sock.scale.y as f32];
        let s_node = nodes.len();
        nodes.push(json!({
            "name": format!("SOCKET_{}", sock.name),
            "translation": t_y,
            "rotation": r_y,
            "scale": s_y,
            "extras": { "bonedry_socket": true }
        }));
        push_child(&mut nodes, p_node, s_node);
    }

    // Export equipped weapon/prop meshes parented directly to their owning link node
    for prop in &rig.equipped_props {
        let Some(&p_node) = link_node_idx.get(prop.parent.0) else {
            continue;
        };
        let pos_data: Vec<[f32; 3]> = prop
            .mesh
            .positions
            .iter()
            .map(|&p| z_up_to_gltf_vec3(p).to_f32_array())
            .collect();
        let nrm_data: Vec<[f32; 3]> = prop
            .mesh
            .normals
            .iter()
            .map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array())
            .collect();
        let pos_acc = bin.push_vec3_f32(&pos_data, Some(34962), true);
        let nrm_acc = bin.push_vec3_f32(&nrm_data, Some(34962), false);
        let idx_acc = bin.push_indices_u32(&prop.mesh.indices);
        let mat_idx = materials.len();
        materials.push(json!({
            "name": prop.mesh.material.name,
            "pbrMetallicRoughness": {
                "baseColorFactor": prop.mesh.material.base_color,
                "metallicFactor": prop.mesh.material.metallic,
                "roughnessFactor": prop.mesh.material.roughness
            }
        }));
        let mesh_idx = meshes.len();
        meshes.push(json!({
            "name": prop.name,
            "primitives": [{
                "attributes": { "POSITION": pos_acc, "NORMAL": nrm_acc },
                "indices": idx_acc,
                "material": mat_idx
            }]
        }));
        let t_y = z_up_to_gltf_vec3(prop.local_offset).to_f32_array();
        let r_y = z_up_to_gltf_quat(prop.local_rot).normalize().to_xyzw_f32();
        let ep_node = nodes.len();
        nodes.push(json!({
            "name": format!("PROP_{}", prop.name),
            "mesh": mesh_idx,
            "translation": t_y,
            "rotation": r_y,
            "extras": { "bonedry_equipped_prop": true, "socket": prop.socket_name }
        }));
        push_child(&mut nodes, p_node, ep_node);
    }

    nodes[0]["children"] = json!(root_children);

    // Optional baked animation clip(s) — exports ALL clips in `pack_clips([...])` + gameplay events/hitboxes!
    let mut animations: Vec<Value> = Vec::new();
    if let Some(primary_clip) = clip {
        for (clip_idx, c) in primary_clip.all_clips().into_iter().enumerate() {
            if c.times.is_empty() || c.link_tracks.is_empty() {
                continue;
            }
            let times_f32: Vec<f32> = c.times.iter().map(|&t| t as f32).collect();
            let time_acc = bin.push_f32_scalars(&times_f32, true);
            let mut samplers: Vec<Value> = Vec::new();
            let mut channels: Vec<Value> = Vec::new();

            let poses = ClipPoses::new(rig, &parent_link, c);
            let keys = poses.keys();
            // Cloth and face weights keep the clip's frames; link channels may have more keys.
            let link_time_acc = if keys.len() == c.times.len() {
                time_acc
            } else {
                let t: Vec<f32> = keys
                    .iter()
                    .map(|k| match c.times.get(k.f + 1) {
                        Some(&next) if k.u > 0.0 => (c.times[k.f] + k.u * (next - c.times[k.f])) as f32,
                        _ => c.times[k.f] as f32,
                    })
                    .collect();
                bin.push_f32_scalars(&t, true)
            };
            for li in (0..rig.links.len()).filter(|&li| poses.animated[li]) {
                let node_i = link_node_idx[li];
                let locals: Vec<Transform> = keys.iter().map(|k| k.locals[li]).collect();
                let t_vals: Vec<[f32; 3]> =
                    locals.iter().map(|l| z_up_to_gltf_vec3(l.pos).to_f32_array()).collect();
                let mut prev_q: Option<Quat> = None;
                let r_vals: Vec<[f32; 4]> = locals
                    .iter()
                    .map(|l| {
                        let mut qy = z_up_to_gltf_quat(l.rot).normalize();
                        if let Some(pq) = prev_q {
                            qy = qy.align_hemisphere(pq);
                        }
                        prev_q = Some(qy);
                        qy.to_xyzw_f32()
                    })
                    .collect();

                let t_acc = bin.push_vec3_f32(&t_vals, None, false);
                let r_acc = bin.push_vec4_f32(&r_vals, None);

                let s_t = samplers.len();
                samplers.push(json!({
                    "input": link_time_acc,
                    "interpolation": "LINEAR",
                    "output": t_acc
                }));
                channels.push(json!({
                    "sampler": s_t,
                    "target": { "node": node_i, "path": "translation" }
                }));

                let s_r = samplers.len();
                samplers.push(json!({
                    "input": link_time_acc,
                    "interpolation": "LINEAR",
                    "output": r_acc
                }));
                channels.push(json!({
                    "sampler": s_r,
                    "target": { "node": node_i, "path": "rotation" }
                }));
            }

            if clip_idx == 0 {
                for (c_node_idx, _k_targets, w_flat) in &cloth_morph_tracks {
                    let w_acc = bin.push_f32_scalars(w_flat, false);
                    let s_w = samplers.len();
                    samplers.push(json!({
                        "input": time_acc,
                        "interpolation": "LINEAR",
                        "output": w_acc
                    }));
                    channels.push(json!({
                        "sampler": s_w,
                        "target": { "node": *c_node_idx, "path": "weights" }
                    }));
                }
            }

            // Emit glTF 2.0 facial morph targets (`blink`, `jaw_open`, `smile`) if `c.facial` is present
            if let Some(ref fac) = c.facial {
                if !fac.blink_weights.is_empty() && !meshes.is_empty() {
                    // Attach 3 facial morph targets to the first skinned mesh (or head link mesh) once
                    let target_mesh_and_node = rig
                        .link_id("head")
                        .and_then(|hid| {
                            let ni = *link_node_idx.get(hid.0)?;
                            let mi = nodes[ni].get("mesh").and_then(|v| v.as_u64())? as usize;
                            Some((mi, ni))
                        })
                        .or_else(|| {
                            nodes.iter().enumerate().find_map(|(ni, n)| {
                                n.get("skin")?;
                                let mi = n.get("mesh").and_then(|v| v.as_u64())? as usize;
                                Some((mi, ni))
                            })
                        });
                    if let Some((mi, ni)) = target_mesh_and_node {
                        if meshes[mi]["primitives"][0].get("targets").is_none() {
                            let pos_acc_i = meshes[mi]["primitives"][0]["attributes"]["POSITION"]
                                .as_u64()
                                .unwrap_or(0) as usize;
                            let vcount = bin.accessors[pos_acc_i]["count"].as_u64().unwrap_or(0) as usize;
                            if vcount > 0 {
                                let d_blink = vec![[0.0_f32, -0.004, 0.0]; vcount];
                                let d_jaw = vec![[0.0_f32, -0.012, 0.004]; vcount];
                                let d_smile = vec![[0.006_f32, 0.004, 0.002]; vcount];
                                let a0 = bin.push_vec3_f32(&d_blink, Some(34962), true);
                                let a1 = bin.push_vec3_f32(&d_jaw, Some(34962), true);
                                let a2 = bin.push_vec3_f32(&d_smile, Some(34962), true);
                                meshes[mi]["primitives"][0]["targets"] = json!([
                                    { "POSITION": a0 },
                                    { "POSITION": a1 },
                                    { "POSITION": a2 }
                                ]);
                                meshes[mi]["weights"] = json!([0.0, 0.0, 0.0]);
                                meshes[mi]["extras"] = json!({ "targetNames": ["blink", "jaw_open", "smile"] });
                            }
                        }
                        if meshes[mi]["primitives"][0].get("targets").is_some() {
                            let nf = c.times.len();
                            let mut w_flat = Vec::with_capacity(nf * 3);
                            for fi in 0..nf {
                                w_flat.push(*fac.blink_weights.get(fi).unwrap_or(&0.0));
                                w_flat.push(*fac.jaw_open.get(fi).unwrap_or(&0.0));
                                w_flat.push(*fac.mouth_smile.get(fi).unwrap_or(&0.0));
                            }
                            let w_acc = bin.push_f32_scalars(&w_flat, false);
                            let s_w = samplers.len();
                            samplers.push(json!({
                                "input": time_acc,
                                "interpolation": "LINEAR",
                                "output": w_acc
                            }));
                            channels.push(json!({
                                "sampler": s_w,
                                "target": { "node": ni, "path": "weights" }
                            }));
                        }
                    }
                }
            }

            let mut anim_json = json!({
                "name": c.name,
                "samplers": samplers,
                "channels": channels
            });
            if !c.events.is_empty() || !c.hitboxes.is_empty() || c.facial.is_some() {
                anim_json["extras"] = json!({
                    "bonedry": {
                        "root_motion": c.root_motion_mode,
                        "events": c.events,
                        "hitboxes": c.hitboxes,
                        "facial": c.facial,
                    }
                });
            }
            animations.push(anim_json);
        }
    }

    bin.align4();

    let mut gltf = json!({
        "asset": {
            "version": "2.0",
            "generator": "BoneDry 0.1.0"
        },
        "scene": 0,
        "scenes": [{ "name": rig.name, "nodes": [0] }],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "buffers": [{ "byteLength": bin.data.len() }],
        "bufferViews": bin.buffer_views,
        "accessors": bin.accessors
    });
    if !skins.is_empty() {
        gltf["skins"] = json!(skins);
    }
    if !animations.is_empty() {
        gltf["animations"] = json!(animations);
    }

    let mut json_bytes = serde_json::to_vec(&gltf).map_err(|e| e.to_string())?;
    while json_bytes.len() % 4 != 0 {
        json_bytes.push(b' ');
    }

    let total_len = 12 + 8 + json_bytes.len() + 8 + bin.data.len();
    let mut glb = Vec::with_capacity(total_len);
    glb.extend_from_slice(b"glTF");
    glb.extend_from_slice(&2u32.to_le_bytes());
    glb.extend_from_slice(&(total_len as u32).to_le_bytes());

    glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x4E4F_534Au32.to_le_bytes());
    glb.extend_from_slice(&json_bytes);

    glb.extend_from_slice(&(bin.data.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x004E_4942u32.to_le_bytes());
    glb.extend_from_slice(&bin.data);

    let _ = Vec3::ZERO; // keep import clean
    Ok(glb)
}

/// Core canonical glTF 2.0 `.glb` exporter registered by default in `AddonRegistry`.
pub struct GlbExporter;

impl ExporterAddon for GlbExporter {
    fn id(&self) -> &str {
        "core.glb"
    }

    fn extensions(&self) -> &[&str] {
        &[".glb"]
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let bytes = export_glb_bytes(ctx.rig, ctx.clip)?;
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes,
            mime: "model/gltf-binary".into(),
        }])
    }
}

#[cfg(test)]
mod tests {
    use super::export_glb_bytes;
    use crate::glb_import::import_glb_animated_bytes;
    use bonedry_core::{Clip, JointKind, LinkTrack, Quat, RigGraph, Transform, Vec3};
    use serde_json::Value;

    fn glb_json(glb: &[u8]) -> Value {
        let len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
        serde_json::from_slice(&glb[20..20 + len]).unwrap()
    }

    fn node_index(gltf: &Value, name: &str) -> usize {
        gltf["nodes"].as_array().unwrap().iter().position(|n| n["name"] == name).unwrap()
    }

    fn parent_of(gltf: &Value, child: usize) -> Option<usize> {
        gltf["nodes"].as_array().unwrap().iter().position(|n| {
            n["children"].as_array().is_some_and(|c| c.iter().any(|v| v.as_u64() == Some(child as u64)))
        })
    }

    /// hips (root, scale 2) -> thigh -> shin -> foot -> toe, plus a clip where hips rise,
    /// the thigh swings and the toe curls. The foot has no track; a loop-closure joint
    /// also joins hips to foot.
    fn leg_rig_and_clip() -> (RigGraph, Clip) {
        let mut rig = RigGraph::new("leg");
        let hips = rig.add_bone_world("hips", None, Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 0.0, 1.4), None);
        let thigh = rig.add_bone_world("thigh", Some(hips), Vec3::new(0.1, 0.0, 1.0), Vec3::new(0.1, 0.05, 0.55), None);
        let shin = rig.add_bone_world("shin", Some(thigh), Vec3::new(0.1, 0.05, 0.55), Vec3::new(0.1, 0.0, 0.08), None);
        // No track: it must hold its rest pose while its parents move.
        let foot = rig.add_bone_world("foot", Some(shin), Vec3::new(0.1, 0.0, 0.08), Vec3::new(0.1, -0.15, 0.0), None);
        // Has a track while its parent (foot) has none.
        rig.add_bone_world("toe", Some(foot), Vec3::new(0.1, -0.15, 0.0), Vec3::new(0.1, -0.22, 0.0), None);
        // A second joint naming foot as child: a loop closure, which must not re-parent it.
        rig.add_joint_world("heel_strap", hips, foot, JointKind::Fixed, Vec3::new(0.1, 0.0, 0.08), Vec3::Z, 0.1);
        // Uniform scale other than 1, so the children's local transforms must divide it out.
        rig.links[hips.0].rest_world.scale = Vec3::new(2.0, 2.0, 2.0);

        let mut clip = Clip::new("swing", 0.1, 30.0, false);
        let rest: Vec<Transform> = rig.links.iter().map(|l| l.rest_world).collect();
        let thigh_in_hips = rest[0].inverse_rigid().compose(&rest[1]);
        let shin_in_thigh = rest[1].inverse_rigid().compose(&rest[2]);
        let toe_in_foot = rest[3].inverse_rigid().compose(&rest[4]);
        let mut worlds: Vec<Vec<Transform>> = vec![Vec::new(); 5];
        for f in 0..clip.num_frames() {
            let s = f as f64 * 0.3;
            let hips_w = Transform::from_pos_rot(
                rest[0].pos + Vec3::new(0.0, 0.0, 0.05 * s),
                Quat::from_axis_angle(Vec3::Z, 0.2 * s).mul(rest[0].rot).normalize(),
            );
            let swing = Transform::from_pos_rot(Vec3::ZERO, Quat::from_axis_angle(Vec3::X, 0.5 * s));
            let thigh_w = hips_w.compose(&thigh_in_hips).compose(&swing);
            let shin_w = thigh_w.compose(&shin_in_thigh);
            worlds[0].push(hips_w);
            worlds[1].push(thigh_w);
            worlds[2].push(shin_w);
            let curl = Transform::from_pos_rot(Vec3::ZERO, Quat::from_axis_angle(Vec3::X, 0.4 * s));
            worlds[4].push(rest[3].compose(&toe_in_foot).compose(&curl));
        }
        clip.link_tracks = rig
            .links
            .iter()
            .zip(worlds)
            .filter(|(l, _)| l.name != "foot")
            .map(|(l, w)| LinkTrack {
                link_id: l.id,
                link_name: l.name.clone(),
                positions: w.iter().map(|t| t.pos).collect(),
                rotations: w.iter().map(|t| t.rot).collect(),
                scales: w.iter().map(|t| t.scale).collect(),
            })
            .collect();
        (rig, clip)
    }

    fn assert_same_pose(a: &Transform, b: &Transform, what: &str) {
        assert!((a.pos - b.pos).length() < 1e-4, "{what}: pos {:?} vs {:?}", a.pos, b.pos);
        assert!((a.scale - b.scale).length() < 1e-4, "{what}: scale {:?} vs {:?}", a.scale, b.scale);
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let d = a.rot.rotate_vec3(axis) - b.rot.rotate_vec3(axis);
            assert!(d.length() < 1e-4, "{what}: rotation differs ({:?} vs {:?})", a.rot, b.rot);
        }
    }

    #[test]
    fn joints_are_written_under_their_parent_joint() {
        let (rig, clip) = leg_rig_and_clip();
        let gltf = glb_json(&export_glb_bytes(&rig, Some(&clip)).unwrap());
        let [hips, thigh, shin, foot, toe] = ["hips", "thigh", "shin", "foot", "toe"].map(|n| node_index(&gltf, n));
        assert_eq!(parent_of(&gltf, hips), Some(0), "hips sits under the rig root node");
        assert_eq!(parent_of(&gltf, thigh), Some(hips), "thigh sits under hips");
        assert_eq!(parent_of(&gltf, shin), Some(thigh), "shin sits under thigh");
        assert_eq!(parent_of(&gltf, foot), Some(shin), "the loop-closure joint does not re-parent foot");
        assert_eq!(parent_of(&gltf, toe), Some(foot), "toe sits under foot");
    }

    #[test]
    fn a_child_of_a_non_uniformly_scaled_link_stays_under_the_root_in_world_space() {
        let mut rig = RigGraph::new("stretched");
        let base = rig.add_bone_world("base", None, Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), None);
        let arm = rig.add_bone_world("arm", Some(base), Vec3::new(0.3, 0.0, 1.0), Vec3::new(0.3, 0.5, 1.2), None);
        rig.add_bone_world("hand", Some(arm), Vec3::new(0.3, 0.5, 1.2), Vec3::new(0.3, 0.6, 1.2), None);
        rig.links[base.0].rest_world.scale = Vec3::new(1.0, 2.0, 1.0);
        // f32-level noise on a uniform scale must still count as uniform.
        rig.links[arm.0].rest_world.scale = Vec3::new(1.5, 1.5 + 1e-7, 1.5);

        let glb = export_glb_bytes(&rig, None).unwrap();
        let gltf = glb_json(&glb);
        let [arm_n, hand_n] = ["arm", "hand"].map(|n| node_index(&gltf, n));
        assert_eq!(parent_of(&gltf, arm_n), Some(0), "glTF cannot store the shear under a non-uniform parent");
        assert_eq!(parent_of(&gltf, hand_n), Some(arm_n), "a near-uniform parent still takes children");

        let (back_rig, _) = import_glb_animated_bytes(&glb).unwrap();
        for link in &rig.links {
            let bi = back_rig.link_id(&link.name).unwrap().0;
            assert_same_pose(&back_rig.links[bi].rest_world, &link.rest_world, &format!("{} rest", link.name));
        }
    }

    #[test]
    fn rest_pose_and_clip_survive_a_round_trip_through_the_hierarchy() {
        let (rig, clip) = leg_rig_and_clip();
        let (back_rig, back_clips) = import_glb_animated_bytes(&export_glb_bytes(&rig, Some(&clip)).unwrap()).unwrap();
        let back_clip = &back_clips[0];
        assert_eq!(back_clip.num_frames(), clip.num_frames());
        for link in &rig.links {
            let bi = back_rig.link_id(&link.name).unwrap().0;
            assert_same_pose(&back_rig.links[bi].rest_world, &link.rest_world, &format!("{} rest", link.name));
            let tr = clip.link_tracks.iter().find(|t| t.link_name == link.name);
            let btr = back_clip.link_tracks.iter().find(|t| t.link_name == link.name).unwrap();
            for f in 0..clip.num_frames() {
                let want = tr.map_or(link.rest_world, |t| Transform::from_pos_rot(t.positions[f], t.rotations[f]));
                assert_same_pose(
                    &Transform::from_pos_rot(btr.positions[f], btr.rotations[f]),
                    &want,
                    &format!("{} frame {f}", link.name),
                );
            }
        }
    }

    #[test]
    fn a_planted_child_stays_planted_between_keys_while_its_parent_turns() {
        // base turns 45 degrees per frame; arm, 0.5 m out, holds still in world space.
        // Blending arm's parent-local keys alone would cut the corner by ~19 mm halfway.
        let mut rig = RigGraph::new("turn");
        let base = rig.add_bone_world("base", None, Vec3::ZERO, Vec3::new(0.0, 0.0, 0.3), None);
        rig.add_bone_world("arm", Some(base), Vec3::new(0.5, 0.0, 0.0), Vec3::new(0.5, 0.0, 0.3), None);
        let mut clip = Clip::new("turn", 0.2, 15.0, false);
        let rest: Vec<Transform> = rig.links.iter().map(|l| l.rest_world).collect();
        let nf = clip.num_frames();
        let spin = |f: usize| Quat::from_axis_angle(Vec3::Z, f as f64 * std::f64::consts::FRAC_PI_4);
        clip.link_tracks = rig
            .links
            .iter()
            .map(|l| {
                let w: Vec<Transform> = (0..nf)
                    .map(|f| match l.name.as_str() {
                        "base" => Transform::from_pos_rot(rest[0].pos, spin(f).mul(rest[0].rot).normalize()),
                        _ => rest[1],
                    })
                    .collect();
                LinkTrack {
                    link_id: l.id,
                    link_name: l.name.clone(),
                    positions: w.iter().map(|t| t.pos).collect(),
                    rotations: w.iter().map(|t| t.rot).collect(),
                    scales: w.iter().map(|t| t.scale).collect(),
                }
            })
            .collect();

        // The importer resamples at 30 Hz by blending each node's local keys and composing
        // the chain, as an engine does, so every other sample falls halfway between frames.
        let (back_rig, back_clips) = import_glb_animated_bytes(&export_glb_bytes(&rig, Some(&clip)).unwrap()).unwrap();
        let arm = back_rig.link_id("arm").unwrap().0;
        let tr = &back_clips[0].link_tracks[arm];
        assert!(tr.positions.len() > nf, "expected samples between the clip's frames");
        for (i, p) in tr.positions.iter().enumerate() {
            let off = (*p - rest[1].pos).length();
            assert!(off < 2.5e-3, "arm strays {:.1} mm at sample {i}", off * 1e3);
        }
    }

    #[test]
    fn a_limb_rigidly_attached_to_a_turning_parent_keeps_its_length_between_keys() {
        // base turns 45 degrees per frame and carries arm rigidly. An engine's blend of
        // the keys keeps arm 0.5 m from base; added keys must not pull it onto the chord.
        let mut rig = RigGraph::new("swing");
        let base = rig.add_bone_world("base", None, Vec3::ZERO, Vec3::new(0.0, 0.0, 0.3), None);
        rig.add_bone_world("arm", Some(base), Vec3::new(0.5, 0.0, 0.0), Vec3::new(0.5, 0.0, 0.3), None);
        let mut clip = Clip::new("swing", 0.2, 15.0, false);
        let rest: Vec<Transform> = rig.links.iter().map(|l| l.rest_world).collect();
        let arm_in_base = rest[0].inverse_rigid().compose(&rest[1]);
        let nf = clip.num_frames();
        let base_at = |f: usize| {
            let spin = Quat::from_axis_angle(Vec3::Z, f as f64 * std::f64::consts::FRAC_PI_4);
            Transform::from_pos_rot(rest[0].pos, spin.mul(rest[0].rot).normalize())
        };
        clip.link_tracks = rig
            .links
            .iter()
            .map(|l| {
                let w: Vec<Transform> = (0..nf)
                    .map(|f| if l.name == "base" { base_at(f) } else { base_at(f).compose(&arm_in_base) })
                    .collect();
                LinkTrack {
                    link_id: l.id,
                    link_name: l.name.clone(),
                    positions: w.iter().map(|t| t.pos).collect(),
                    rotations: w.iter().map(|t| t.rot).collect(),
                    scales: w.iter().map(|t| t.scale).collect(),
                }
            })
            .collect();

        let (back_rig, back_clips) = import_glb_animated_bytes(&export_glb_bytes(&rig, Some(&clip)).unwrap()).unwrap();
        let [b, a] = ["base", "arm"].map(|n| back_rig.link_id(n).unwrap().0);
        let tracks = &back_clips[0].link_tracks;
        assert!(tracks[a].positions.len() > nf, "expected samples between the clip's frames");
        for (i, (pa, pb)) in tracks[a].positions.iter().zip(&tracks[b].positions).enumerate() {
            let len = (*pa - *pb).length();
            assert!((len - 0.5).abs() < 1e-3, "arm is {:.1} mm from base at sample {i}, not 500", len * 1e3);
        }
    }
}
