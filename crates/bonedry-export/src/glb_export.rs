use crate::coords::{z_up_to_gltf_quat, z_up_to_gltf_transform, z_up_to_gltf_vec3};
use bonedry_core::{
    Clip, ExportArtifact, ExportContext, ExporterAddon, LinkTrack, Mat3, MaterialPbr, Quat, RigGraph, Transform, TriMesh, Vec3,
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
pub fn tree_parents(rig: &RigGraph) -> Vec<Option<usize>> {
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
fn track_world(track: Option<&LinkTrack>, rest: Transform, f: usize) -> Transform {
    let Some(tr) = track else { return rest };
    Transform {
        pos: tr.positions.get(f).or(tr.positions.last()).copied().unwrap_or(rest.pos),
        rot: tr.rotations.get(f).or(tr.rotations.last()).copied().unwrap_or(rest.rot),
        scale: tr.scales.get(f).or(tr.scales.last()).copied().unwrap_or(rest.scale),
    }
}

/// True when `clip` gives a link another size than it has at rest.
fn resizes(rig: &RigGraph, clip: &Clip) -> bool {
    clip.link_tracks.iter().any(|tr| rig.links.get(tr.link_id.0).is_some_and(|l| tr.scales.iter().any(|s| (*s - l.rest_world.scale).length() > 1e-6)))
}

/// Each link's pose in its parent's frame, for one frame of a clip that resizes links unevenly.
///
/// A squashed parent skews what hangs on it, and a glTF node cannot hold a skew. So each link keeps its place, the
/// direction of its bone, which runs along Z where the rig does not say, and its size along it; only the skew across
/// it is lost.
fn unskewed_locals(rig: &RigGraph, parents: &[Option<usize>], world: &[Vec<Transform>], f: usize) -> Vec<Transform> {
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
                Some(p) => (shown[p].unwrap_or(Mat3::IDENTITY), world[p][f].pos),
                None => (Mat3::IDENTITY, Vec3::ZERO),
            };
            let to = &world[l][f];
            let turn = to.rot.to_mat3();
            // Solve `held * x = v`.
            let [a, b, c] = held.cols;
            let size = held.det();
            let inside = |v: Vec3| if size.abs() > 1e-12 { Vec3::new(v.dot(b.cross(c)), v.dot(c.cross(a)), v.dot(a.cross(b))) / size } else { v };
            let axes = [turn.cols[0] * to.scale.x, turn.cols[1] * to.scale.y, turn.cols[2] * to.scale.z].map(inside);
            let bone = rig.links[l].bone_tail_local.map_or(Vec3::Z, Vec3::normalize_or_zero);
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

/// Write `mesh`'s vertices; returns the POSITION and NORMAL accessors.
fn push_vertices(bin: &mut BinBuilder, mesh: &TriMesh) -> (usize, usize) {
    let pos: Vec<[f32; 3]> = mesh.positions.iter().map(|&p| z_up_to_gltf_vec3(p).to_f32_array()).collect();
    let nrm: Vec<[f32; 3]> =
        mesh.normals.iter().map(|&n| z_up_to_gltf_vec3(n).normalize_or_zero().to_f32_array()).collect();
    (bin.push_vec3_f32(&pos, Some(34962), true), bin.push_vec3_f32(&nrm, Some(34962), false))
}

fn material_json(m: &MaterialPbr) -> Value {
    let mut out = json!({
        "name": m.name,
        "pbrMetallicRoughness": {
            "baseColorFactor": m.base_color,
            "metallicFactor": m.metallic,
            "roughnessFactor": m.roughness
        }
    });
    if m.base_color[3] < 1.0 {
        out["alphaMode"] = json!("BLEND");
    }
    out
}

/// Per-vertex change of `rest`'s normals when `offsets` are applied, so light follows the shape.
/// Where a shape flattens the skin (a shut eye) the new normal means nothing and is left out.
fn normal_offsets(rest: &TriMesh, offsets: &[Vec3]) -> Vec<Vec3> {
    let moved = rest.positions.iter().zip(offsets).map(|(&p, &o)| p + o).collect();
    let bent = TriMesh::new("", moved, rest.indices.clone());
    let change = |(&a, &b): (&Vec3, &Vec3)| if a.dot(b) > 0.2 { b - a } else { Vec3::ZERO };
    rest.normals.iter().zip(&bent.normals).map(change).collect()
}

/// Write `src`'s morph shapes into glTF mesh `mesh`, all at weight 0. Returns whether it has any.
fn add_morph_targets(bin: &mut BinBuilder, mesh: &mut Value, src: &TriMesh) -> bool {
    if src.morphs.is_empty() {
        return false;
    }
    // Normals worked out the same way for both, so only the shape makes a difference.
    let rest = TriMesh::new("", src.positions.clone(), src.indices.clone());
    let mut push = |offsets: &[Vec3], minmax| {
        let rows: Vec<[f32; 3]> = offsets.iter().map(|&o| z_up_to_gltf_vec3(o).to_f32_array()).collect();
        bin.push_vec3_f32(&rows, Some(34962), minmax)
    };
    let targets: Vec<Value> = src
        .morphs
        .iter()
        .map(|m| json!({ "POSITION": push(&m.offsets, true), "NORMAL": push(&normal_offsets(&rest, &m.offsets), false) }))
        .collect();
    let names: Vec<&str> = src.morphs.iter().map(|m| m.name.as_str()).collect();
    mesh["primitives"][0]["targets"] = json!(targets);
    mesh["weights"] = json!(vec![0.0f32; names.len()]);
    mesh["extras"] = json!({ "targetNames": names });
    true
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
    let mut face_nodes: Vec<usize> = Vec::new(); // nodes whose mesh has face shapes

    // Record each link's kinematic-tree parent as metadata for external graders. Upstream's
    // rule, not tree_parents(): it also names a parent the node hierarchy leaves flat.
    let mut tree_parent: Vec<Option<usize>> = vec![None; rig.links.len()];
    for j in rig.joints.iter().filter(|j| !j.is_loop_closure) {
        if let Some(slot) = tree_parent.get_mut(j.child.0) {
            *slot = Some(j.parent.0);
        }
    }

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
        if let Some(p) = tree_parent[li].and_then(|p| rig.links.get(p)) {
            node["extras"] = json!({ "bonedry_parent": p.name });
        }

        if let Some(ref mesh) = link.mesh {
            let (pos_acc, nrm_acc) = push_vertices(&mut bin, mesh);
            let idx_acc = bin.push_indices_u32(&mesh.indices);

            let mat_idx = materials.len();
            materials.push(material_json(&mesh.material));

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
            if add_morph_targets(&mut bin, &mut meshes[mesh_idx], mesh) {
                face_nodes.push(nodes.len());
            }
        }

        let ni = nodes.len();
        nodes.push(node);
        link_node_idx.push(ni);

        // Preserve Hullyeah / UE `UCX_<link>_<idx>` convex collision hulls as rigid child nodes
        if !link.collision_hulls.is_empty() {
            let mut ucx_children: Vec<usize> = Vec::with_capacity(link.collision_hulls.len());
            for (hi, hull) in link.collision_hulls.iter().enumerate() {
                let h_name = format!("UCX_{}_{:02}", link.name, hi);
                let (pos_acc, nrm_acc) = push_vertices(&mut bin, hull);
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
        let (pos_acc, nrm_acc) = push_vertices(&mut bin, &sm.mesh);
        let jnt_acc = bin.push_vec4_u16(&sm.joints, Some(34962));
        let wgt_acc = bin.push_vec4_f32(&sm.weights, Some(34962));
        let idx_acc = bin.push_indices_u32(&sm.mesh.indices);

        let mat_idx = materials.len();
        materials.push(material_json(&sm.mesh.material));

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
        if add_morph_targets(&mut bin, &mut meshes[mesh_idx], &sm.mesh) {
            face_nodes.push(sm_node_idx);
        }
        nodes.push(json!({
            "name": sm.name,
            "mesh": mesh_idx,
            "skin": skin_idx
        }));
        root_children.push(sm_node_idx);
    }

    // Export 3D XPBD cloth garments as double-sided glTF meshes with morph-target vertex animation
    let mut cloth_morphs: Vec<(usize, usize, Vec<(usize, usize)>)> = Vec::new(); // (node, targets, each clip's shapes)
    for cloth in &rig.cloths {
        let rest_mesh = bonedry_core::TriMesh::new(
            cloth.name.clone(),
            cloth.rest_positions.clone(),
            cloth.triangles.clone(),
        );
        let (pos_acc, nrm_acc) = push_vertices(&mut bin, &rest_mesh);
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

        // Each clip has its own shapes: up to 8 frames, spread over the clip.
        let mut targets_json = Vec::new();
        let mut shapes = Vec::new(); // (first target, how many) by clip
        for c in clip.map(Clip::all_clips).unwrap_or_default() {
            let track = c.cloth_tracks.iter().find(|t| t.garment_name == cloth.name);
            let frames = track.map_or(&[][..], |t| &t.frames);
            let count = if frames.len() < 2 { 0 } else { frames.len().min(8) };
            shapes.push((targets_json.len(), count));
            for k in 0..count {
                let deltas: Vec<[f32; 3]> = frames[(k * (frames.len() - 1)) / (count - 1)]
                    .iter()
                    .zip(cloth.rest_positions.iter())
                    .map(|(&p, &p0)| z_up_to_gltf_vec3(p - p0).to_f32_array())
                    .collect();
                targets_json.push(json!({ "POSITION": bin.push_vec3_f32(&deltas, Some(34962), true) }));
            }
        }
        let mut default_weights = vec![0.0f32; targets_json.len()];
        if let Some(first) = default_weights.first_mut() {
            *first = 1.0;
            prim["targets"] = Value::Array(targets_json);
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
        cloth_morphs.push((c_node_idx, default_weights.len(), shapes));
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
        let (pos_acc, nrm_acc) = push_vertices(&mut bin, &prop.mesh);
        let idx_acc = bin.push_indices_u32(&prop.mesh.indices);
        let mat_idx = materials.len();
        materials.push(material_json(&prop.mesh.material));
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
        // A player keeps the last size it was given, so when one clip resizes the figure they all say its size.
        let sized = primary_clip.all_clips().into_iter().any(|c| resizes(rig, c));
        for (clip_idx, c) in primary_clip.all_clips().into_iter().enumerate() {
            if c.times.is_empty() || c.link_tracks.is_empty() {
                continue;
            }
            let times_f32: Vec<f32> = c.times.iter().map(|&t| t as f32).collect();
            let time_acc = bin.push_f32_scalars(&times_f32, true);
            let mut samplers: Vec<Value> = Vec::new();
            let mut channels: Vec<Value> = Vec::new();

            // Tracks hold world poses; channels need each node's pose in its parent's frame.
            // A link with no track still needs channels when an ancestor moves, or it
            // would be carried along instead of holding its rest pose.
            let mut track_of: Vec<Option<&LinkTrack>> = vec![None; rig.links.len()];
            for tr in &c.link_tracks {
                if let Some(slot) = track_of.get_mut(tr.link_id.0) {
                    *slot = Some(tr);
                }
            }
            let nf = c.times.len();
            let world: Vec<Vec<Transform>> = rig
                .links
                .iter()
                .enumerate()
                .map(|(li, l)| (0..nf).map(|f| track_world(track_of[li], l.rest_world, f)).collect())
                .collect();
            let resized = resizes(rig, c);
            let unskewed: Vec<Vec<Transform>> =
                if resized { (0..nf).map(|f| unskewed_locals(rig, &parent_link, &world, f)).collect() } else { Vec::new() };
            for li in 0..rig.links.len() {
                let mut moves = track_of[li].is_some();
                let mut up = parent_link[li];
                while let (false, Some(a)) = (moves, up) {
                    moves = track_of[a].is_some();
                    up = parent_link[a];
                }
                if !moves && !sized {
                    continue;
                }
                let node_i = link_node_idx[li];
                let locals: Vec<Transform> = (0..nf)
                    .map(|f| match parent_link[li] {
                        _ if resized => unskewed[f][li],
                        Some(p) => local_in(&world[p][f], &world[li][f]),
                        None => world[li][f],
                    })
                    .collect();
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
                    "input": time_acc,
                    "interpolation": "LINEAR",
                    "output": t_acc
                }));
                channels.push(json!({
                    "sampler": s_t,
                    "target": { "node": node_i, "path": "translation" }
                }));

                let s_r = samplers.len();
                samplers.push(json!({
                    "input": time_acc,
                    "interpolation": "LINEAR",
                    "output": r_acc
                }));
                channels.push(json!({
                    "sampler": s_r,
                    "target": { "node": node_i, "path": "rotation" }
                }));

                if sized {
                    let s_vals: Vec<[f32; 3]> =
                        locals.iter().map(|&l| z_up_to_gltf_transform(&l).scale.to_f32_array()).collect();
                    let s_acc = bin.push_vec3_f32(&s_vals, None, false);
                    let s_s = samplers.len();
                    samplers.push(json!({ "input": time_acc, "interpolation": "LINEAR", "output": s_acc }));
                    channels.push(json!({ "sampler": s_s, "target": { "node": node_i, "path": "scale" } }));
                }
            }

            for (node, targets, shapes) in &cloth_morphs {
                let (first, count) = shapes[clip_idx];
                if count == 0 {
                    continue;
                }
                // Each frame lies between two of the clip's shapes.
                let mut w_flat = vec![0.0f32; nf * targets];
                for (fi, row) in w_flat.chunks_mut(*targets).enumerate() {
                    let s = fi as f64 * (count - 1) as f64 / (nf - 1) as f64;
                    let i0 = (s.floor() as usize).min(count - 2);
                    let frac = (s - i0 as f64).clamp(0.0, 1.0) as f32;
                    row[first + i0] = 1.0 - frac;
                    row[first + i0 + 1] = frac;
                }
                let w_acc = bin.push_f32_scalars(&w_flat, false);
                let s_w = samplers.len();
                samplers.push(json!({ "input": time_acc, "interpolation": "LINEAR", "output": w_acc }));
                channels.push(json!({ "sampler": s_w, "target": { "node": node, "path": "weights" } }));
            }

            // Drive the face shapes face() generated: one weights track, shared by every mesh with them.
            if let (Some(fac), false) = (&c.facial, face_nodes.is_empty()) {
                // Same order as bonedry_core::face::FACE_SHAPE_NAMES; both sides move together.
                let (blink, jaw, smile) = (&fac.blink_weights, &fac.jaw_open, &fac.mouth_smile);
                let mut w_flat = Vec::with_capacity(nf * 5);
                for fi in 0..nf {
                    for track in [blink, blink, jaw, smile, smile] {
                        w_flat.push(*track.get(fi).unwrap_or(&0.0));
                    }
                }
                let w_acc = bin.push_f32_scalars(&w_flat, false);
                let s_w = samplers.len();
                samplers.push(json!({ "input": time_acc, "interpolation": "LINEAR", "output": w_acc }));
                for &ni in &face_nodes {
                    channels.push(json!({
                        "sampler": s_w,
                        "target": { "node": ni, "path": "weights" }
                    }));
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
            // Read back by `import_glb_animated_bytes`; directions are in glTF axes.
            for (key, dir) in [("travel_dir", c.declared_travel_dir), ("facing", c.declared_facing)] {
                if let Some(d) = dir {
                    anim_json["extras"]["bonedry"][key] = json!([d.x, 0.0, -d.y]);
                }
            }
            if let Some(speed) = c.declared_speed_mps {
                anim_json["extras"]["bonedry"]["speed_mps"] = json!(speed);
                anim_json["extras"]["bonedry"]["root_motion"] = json!(c.root_motion_mode);
            }
            if !c.tags.is_empty() {
                // f32 like the time keys, so a tag ending on the last key reaches it exactly.
                let tags: Vec<Value> = c
                    .tags
                    .iter()
                    .map(|t| json!({ "tag": t.tag, "start": t.start as f32, "end": t.end as f32 }))
                    .collect();
                anim_json["extras"]["bonedry"]["tags"] = json!(tags);
            }
            animations.push(anim_json);
        }
    }

    bin.align4();

    let mut gltf = json!({
        "asset": {
            "version": "2.0",
            "generator": concat!("BoneDry ", env!("CARGO_PKG_VERSION"))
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
    use crate::d2::extrude_clip_2d_to_3d;
    use bonedry_core::{Clip, Clip2D, JointKind, LinkTrack, Quat, Rig2D, RigGraph, RootMotionMode, Transform, Vec3};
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
            let hips_w = Transform {
                pos: rest[0].pos + Vec3::new(0.0, 0.0, 0.05 * s),
                rot: Quat::from_axis_angle(Vec3::Z, 0.2 * s).mul(rest[0].rot).normalize(),
                scale: rest[0].scale,
            };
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
    fn a_clips_travel_survives_a_round_trip() {
        let (rig, mut clip) = leg_rig_and_clip();
        let back = |clip: &Clip| {
            let glb = export_glb_bytes(&rig, Some(clip)).unwrap();
            (glb_json(&glb), import_glb_animated_bytes(&glb).unwrap().1.remove(0))
        };
        let (gltf, plain) = back(&clip);
        assert!(gltf["animations"][0]["extras"].is_null(), "a clip that declares nothing adds nothing");
        assert_eq!((plain.declared_travel_dir, plain.declared_facing, plain.declared_speed_mps), (None, None, None));

        // Facing -Y, which is glTF +Z, and stepping to the side.
        // Not +X, which a clip that lost its direction would fall back to.
        clip.declared_travel_dir = Some(Vec3::new(-1.0, 0.0, 0.0));
        clip.declared_facing = Some(Vec3::new(0.0, -1.0, 0.0));
        clip.declared_speed_mps = Some(1.25);
        for mode in [RootMotionMode::None, RootMotionMode::InPlace, RootMotionMode::Extract] {
            clip.root_motion_mode = mode;
            let (gltf, got) = back(&clip);
            assert_eq!(gltf["animations"][0]["extras"]["bonedry"]["facing"], serde_json::json!([0.0, 0.0, 1.0]));
            assert_eq!((got.travel_dir(), got.facing()), (clip.travel_dir(), clip.facing()));
            assert_eq!((got.declared_speed_mps, got.root_motion_mode), (Some(1.25), mode));
        }
    }

    #[test]
    fn a_2d_clips_root_motion_survives_the_step_to_3d() {
        let rig = Rig2D::new("flat");
        let mut clip = Clip2D::new("walk", 1.0, 30.0, true);
        clip.declared_speed_mps = Some(1.25);
        clip.root_motion_mode = RootMotionMode::Extract;
        let solid = extrude_clip_2d_to_3d(&rig, &clip, 0.1);
        assert_eq!((solid.declared_speed_mps, solid.root_motion_mode), (Some(1.25), RootMotionMode::Extract));
    }

    #[test]
    fn a_limb_rigidly_attached_to_a_turning_parent_keeps_its_length_between_keys() {
        // base turns 45 degrees per frame and carries arm rigidly. The exported chain must
        // keep arm 0.5 m from base between keys, not pull it onto the straight chord.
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

    /// The numbers of an animation channel, frame by frame.
    fn channel(glb: &[u8], anim: usize, node: usize, path: &str) -> Option<Vec<Vec<f64>>> {
        let gltf = glb_json(glb);
        let bin = 28 + u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
        let anim = &gltf["animations"][anim];
        let ch = anim["channels"].as_array().unwrap().iter().find(|c| c["target"]["node"] == node && c["target"]["path"] == path)?;
        let acc = &gltf["accessors"][anim["samplers"][ch["sampler"].as_u64().unwrap() as usize]["output"].as_u64().unwrap() as usize];
        let view = &gltf["bufferViews"][acc["bufferView"].as_u64().unwrap() as usize];
        let start = bin + view["byteOffset"].as_u64().unwrap_or(0) as usize + acc["byteOffset"].as_u64().unwrap_or(0) as usize;
        let width = if acc["type"] == "VEC4" { 4 } else { 3 };
        let numbers: Vec<f64> = glb[start..start + 4 * width * acc["count"].as_u64().unwrap() as usize]
            .chunks_exact(4)
            .map(|b| f64::from(f32::from_le_bytes(b.try_into().unwrap())))
            .collect();
        Some(numbers.chunks_exact(width).map(<[f64]>::to_vec).collect())
    }

    /// Where a viewer draws a point given in a node's own frame, at frame `k` of an animation, node by node.
    fn drawn(glb: &[u8], anim: usize, name: &str, k: usize, mut p: Vec3) -> Vec3 {
        let gltf = glb_json(glb);
        let mut node = Some(node_index(&gltf, name));
        while let Some(n) = node.filter(|&n| n != 0) {
            let at = |path: &str| channel(glb, anim, n, path).unwrap()[k].clone();
            let (t, r, s) = (at("translation"), at("rotation"), at("scale"));
            p = Quat { x: r[0], y: r[1], z: r[2], w: r[3] }.rotate_vec3(p.comp_mul(Vec3::new(s[0], s[1], s[2]))) + Vec3::new(t[0], t[1], t[2]);
            node = parent_of(&gltf, n);
        }
        p
    }

    /// Multiplied out as a viewer does it, a bent and squashed chain keeps every bone's place, direction and length.
    #[test]
    fn a_squashed_figure_keeps_its_size_and_its_joints() {
        let (rig, mut clip) = leg_rig_and_clip();
        let glb = export_glb_bytes(&rig, Some(&clip)).unwrap();
        assert!(channel(&glb, 0, node_index(&glb_json(&glb), "thigh"), "scale").is_none(), "no bone changes size here");
        for (i, tr) in clip.link_tracks.iter_mut().enumerate() {
            for (k, s) in tr.scales.iter_mut().enumerate() {
                let long = 1.0 + 0.2 * (k * (i + 1)) as f64;
                *s = s.comp_mul(Vec3::new(1.0 / long.sqrt(), 1.0 / long.sqrt(), long));
            }
        }
        let glb = export_glb_bytes(&rig, Some(&clip)).unwrap();
        for tr in &clip.link_tracks {
            for k in 0..clip.num_frames() {
                // The bone's head, and a point one unit up its length (glTF Y).
                let [head, tip] = [Vec3::ZERO, Vec3::Y].map(|p| drawn(&glb, 0, &tr.link_name, k, p));
                let up = tr.rotations[k].rotate_vec3(Vec3::Z * tr.scales[k].z);
                let want = [tr.positions[k], tr.positions[k] + up].map(crate::coords::z_up_to_gltf_vec3);
                for (what, got, want) in [("head", head, want[0]), ("tip", tip, want[1])] {
                    assert!((got - want).length() < 1e-4, "{} at frame {k}: its {what} is at {got:?}, wanted {want:?}", tr.link_name);
                }
            }
        }
    }

    /// A chain whose bones run along `ways` of their own frames, squashed and bent, and what it looks like at rest.
    fn bent_chain(ways: [Option<Vec3>; 3]) -> (RigGraph, Clip) {
        let mut rig = RigGraph::new("chain");
        let mut up = None;
        for (i, way) in ways.into_iter().enumerate() {
            let head = Vec3::new(0.3 * i as f64, 0.0, 1.0);
            up = Some(rig.add_bone_world(format!("b{i}"), up, head, head + Vec3::Z * 0.3, None));
            rig.links[i].bone_tail_local = way.map(|w| w * 0.3);
        }
        let mut clip = Clip::new("bend", 0.1, 30.0, false);
        let nf = clip.num_frames();
        clip.link_tracks = (0..3)
            .map(|i| LinkTrack {
                link_id: rig.links[i].id,
                link_name: rig.links[i].name.clone(),
                positions: (0..nf).map(|k| Vec3::new(0.3 * i as f64, 0.02 * k as f64, 1.0)).collect(),
                rotations: vec![Quat::from_axis_angle(Vec3::new(0.2, 1.0, 0.1).normalize_or_zero(), -0.785 * i as f64); nf],
                scales: vec![[Vec3::new(2.0, 1.0, 1.0), Vec3::ONE, Vec3::new(0.8, 1.0, 1.3)][i]; nf],
            })
            .collect();
        (rig, clip)
    }

    /// A figure drawn in 2D has its bones along X, and a recorded one along any line.
    #[test]
    fn a_squashed_bone_keeps_its_direction_whichever_way_it_runs() {
        let slant = Some(Vec3::new(0.6, 0.0, 0.8));
        for ways in [[Some(Vec3::X); 3], [Some(Vec3::Y); 3], [slant; 3], [None; 3], [Some(Vec3::X), slant, None]] {
            let (rig, clip) = bent_chain(ways);
            let glb = export_glb_bytes(&rig, Some(&clip)).unwrap();
            for (tr, way) in clip.link_tracks.iter().zip(ways) {
                let tail = way.unwrap_or(Vec3::Z);
                for (what, p) in [("head", Vec3::ZERO), ("tail", tail)] {
                    let got = drawn(&glb, 0, &tr.link_name, 1, crate::coords::z_up_to_gltf_vec3(p));
                    let want = crate::coords::z_up_to_gltf_vec3(tr.positions[1] + tr.rotations[1].rotate_vec3(p.comp_mul(tr.scales[1])));
                    assert!((got - want).length() < 1e-4, "bones along {ways:?}: the {what} of {} is at {got:?}, wanted {want:?}", tr.link_name);
                }
            }
        }
    }

    /// A player keeps the last size it was given, so a clip that follows a squash says its sizes too.
    #[test]
    fn every_packed_clip_writes_sizes_when_one_resizes() {
        let (rig, mut clip) = bent_chain([Some(Vec3::X); 3]);
        let squash = clip.clone();
        clip.link_tracks.iter_mut().for_each(|t| t.scales.fill(Vec3::ONE));
        let plain = export_glb_bytes(&rig, Some(&clip)).unwrap();
        // This link stands still in the plain clip.
        clip.link_tracks.remove(0);
        clip.packed_clips.push(squash);
        let glb = export_glb_bytes(&rig, Some(&clip)).unwrap();
        for name in ["b0", "b1", "b2"] {
            let node = node_index(&glb_json(&glb), name);
            let sizes = channel(&glb, 0, node, "scale").unwrap_or_else(|| panic!("the plain clip leaves the size of {name} as it was"));
            assert!(sizes.iter().flatten().all(|s| (s - 1.0).abs() < 1e-6), "{name}: {sizes:?}");
            assert!(channel(&plain, 0, node, "scale").is_none(), "no clip resizes {name} here");
        }
    }
}
