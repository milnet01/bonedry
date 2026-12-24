use bonedry_core::{Clip, LinkId, LinkTrack, Quat, RigGraph};

#[derive(Debug, Clone)]
pub struct TwistBakeSpec {
    pub limb_link: LinkId,
    /// Number of twist bones to distribute along the limb (typically 2 or 3).
    pub count: usize,
}

/// Automatically insert `K` twist bones along `limb_link` using exact Swing-Twist quaternion
/// decomposition (`Quat::swing_twist`), updating both `SkinnedMesh` weights and an optional `Clip`
/// so LBS-only engines (Three.js, Godot, Unity, UE5) eliminate candy-wrapper twist collapse.
/// A limb that has its twist bones already keeps them.
pub fn bake_twist_bones(
    rig: &mut RigGraph,
    clip: Option<&mut Clip>,
    spec: &TwistBakeSpec,
) -> Result<Vec<LinkId>, String> {
    let k = spec.count.clamp(1, 6);
    if spec.limb_link.0 >= rig.links.len() {
        return Err("invalid limb_link for twist baking".into());
    }

    let made = twist_bones(rig, spec.limb_link);
    if !made.is_empty() {
        if let Some(c) = clip {
            spread_twist(rig, c);
        }
        return Ok(made);
    }

    let (head_w, tail_w) = rig.bone_segment_world(spec.limb_link);
    let limb_vec = tail_w - head_w;
    let limb_len = limb_vec.length().max(1e-5);
    let limb_dir_w = limb_vec / limb_len;
    let limb_name = rig.links[spec.limb_link.0].name.clone();

    // 1. Insert K twist bone links along the limb segment
    let mut twist_ids = Vec::with_capacity(k);
    for idx in 0..k {
        let frac0 = (idx as f64) / (k as f64);
        let frac1 = ((idx + 1) as f64) / (k as f64);
        let h = head_w.lerp(tail_w, frac0);
        let t = head_w.lerp(tail_w, frac1);
        let tid = rig.add_bone_world(
            format!("{limb_name}_twist_{}", idx + 1),
            Some(spec.limb_link),
            h,
            t,
            Some("twist".into()),
        );
        rig.links[tid.0].tags.push(BAKED.into());
        twist_ids.push(tid);
    }

    // 2. Re-distribute skin weights on `limb_link` across the K twist bones by projection u in [0, 1]
    for sm in &mut rig.skinned_meshes {
        let Some(limb_slot) = sm.joint_links.iter().position(|&id| id == spec.limb_link) else {
            continue;
        };
        let base_slot = sm.joint_links.len();
        for &tid in &twist_ids {
            sm.joint_links.push(tid);
            let ibm = rig.links[tid.0]
                .rest_world
                .inverse_rigid()
                .compose(&sm.rest_world);
            sm.inverse_bind_transforms.push(ibm);
        }

        for vi in 0..sm.mesh.positions.len() {
            let mut slot_idx = None;
            for s in 0..4 {
                if sm.joints[vi][s] as usize == limb_slot && sm.weights[vi][s] > 1e-5 {
                    slot_idx = Some(s);
                    break;
                }
            }
            let Some(s) = slot_idx else {
                continue;
            };
            let v_world = sm.rest_world.transform_point(sm.mesh.positions[vi]);
            let u = ((v_world - head_w).dot(limb_dir_w) / limb_len).clamp(0.0, 0.9999);
            let bin = ((u * (k as f64)).floor() as usize).min(k - 1);
            sm.joints[vi][s] = (base_slot + bin) as u16;
        }
    }

    if let Some(c) = clip {
        spread_twist(rig, c);
    }
    Ok(twist_ids)
}

/// Tag of a bone whose movement `spread_twist` sets.
const BAKED: &str = "baked_twist";

/// The twist bones made for `limb`, from its head to its tail; not those a script made itself.
fn twist_bones(rig: &RigGraph, limb: LinkId) -> Vec<LinkId> {
    let made = |id: &LinkId| rig.links[id.0].tags.iter().any(|t| t == BAKED);
    rig.joints.iter().filter(|j| j.parent == limb).map(|j| j.child).filter(made).collect()
}

/// Give every twist bone its share of its limb's twist, in `clip` and its packed clips. The poses of the
/// other bones decide the result, so it can run again after they change.
pub fn spread_twist(rig: &RigGraph, clip: &mut Clip) {
    for limb in &rig.links {
        let bones = twist_bones(rig, limb.id);
        if !bones.is_empty() {
            spread_limb_twist(rig, clip, limb.id, &bones);
        }
    }
    for c in &mut clip.packed_clips {
        spread_twist(rig, c);
    }
}

fn spread_limb_twist(rig: &RigGraph, clip: &mut Clip, limb: LinkId, bones: &[LinkId]) {
    let limb_rest = rig.links[limb.0].rest_world;
    let (head, tail) = rig.bone_segment_world(limb);
    let axis = limb_rest.inverse_rigid().transform_dir(tail - head).normalize_or_zero();
    // Twist is measured against the parent.
    let parent = rig.joints.iter().find(|j| j.child == limb && !j.is_loop_closure).map(|j| j.parent);
    let parent_rest = parent.map_or(Quat::IDENTITY, |p| rig.links[p.0].rest_world.rot);
    let rest_rel = parent_rest.conjugate().mul(limb_rest.rot).normalize();

    let n = clip.num_frames();
    let mut tracks: Vec<LinkTrack> = bones
        .iter()
        .map(|&id| LinkTrack {
            link_id: id,
            link_name: rig.links[id.0].name.clone(),
            positions: Vec::with_capacity(n),
            rotations: Vec::with_capacity(n),
            scales: Vec::with_capacity(n),
        })
        .collect();
    for &t in &clip.times {
        let limb_now = clip.sample_link_pose(limb, t).unwrap_or(limb_rest);
        let parent_now = parent.and_then(|p| clip.sample_link_pose(p, t)).map_or(parent_rest, |tf| tf.rot);
        let unturned = parent_now.mul(rest_rel);
        let (swing, twist) = unturned.conjugate().mul(limb_now.rot).normalize().swing_twist(axis);
        for (i, tr) in tracks.iter_mut().enumerate() {
            let share = (i + 1) as f64 / (bones.len() + 1) as f64;
            // As a twist bone sits on its limb at rest.
            let on_limb = limb_rest.inverse_rigid().compose(&rig.links[tr.link_id.0].rest_world);
            let part = Quat::exp_so3(twist.log_so3() * share);
            let rot = unturned.mul(swing).mul(part).mul(on_limb.rot).normalize();
            tr.positions.push(limb_now.transform_point(on_limb.pos));
            tr.rotations.push(tr.rotations.last().map_or(rot, |&prev| rot.align_hemisphere(prev)));
            tr.scales.push(limb_now.scale);
        }
    }
    clip.link_tracks.retain(|t| !bones.contains(&t.link_id));
    clip.link_tracks.extend(tracks);
}
