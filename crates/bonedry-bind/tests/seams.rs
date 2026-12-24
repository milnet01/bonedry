//! Skin that is cut into two vertices along a seam, as every loaded character's is, moves as one (BONEDRY-0075).

use bonedry_bind::{bind_geodesic_voxel, compute_cor_centers, deform_cor, cor::weight_similarity, refine_skin, GvbConfig, RefineConfig, RefineMethod, SkinPoseConfig};
use bonedry_core::{Axis, DeformMode, Quat, RigGraph, SkinnedMesh, Transform, TriMesh, Vec3};
use std::sync::Arc;

/// An arm of two bones in a round sleeve, with the sleeve cut open along its length.
fn cut_arm(segments: usize) -> (RigGraph, SkinnedMesh, Vec<(usize, usize)>) {
    let mut rig = RigGraph::new("arm");
    let b0 = rig.add_bone_world("upper", None, Vec3::ZERO, Vec3::new(0.0, 0.0, 0.4), None);
    let b1 = rig.add_bone_world("lower", Some(b0), Vec3::new(0.0, 0.0, 0.4), Vec3::new(0.0, 0.0, 0.8), None);
    let whole = TriMesh::make_capsule("sleeve", 0.09, 0.64, segments, 5, Axis::Z).transformed(&Transform::from_pos(Vec3::new(0.0, 0.0, 0.4)));
    // Cut wherever a face on the far side of the plane y = 0 meets one on this side.
    let mut mesh = whole.clone();
    let mut twin = vec![None; whole.positions.len()];
    let near: Vec<bool> = {
        let mut near = vec![false; whole.positions.len()];
        for f in &whole.indices {
            if f.iter().map(|&i| whole.positions[i as usize].y).sum::<f64>() < 0.0 {
                f.iter().for_each(|&i| near[i as usize] = true);
            }
        }
        near
    };
    for f in &mut mesh.indices {
        if f.iter().map(|&i| whole.positions[i as usize].y).sum::<f64>() >= 0.0 {
            for i in f.iter_mut().filter(|i| near[**i as usize]) {
                *i = *twin[*i as usize].get_or_insert_with(|| {
                    mesh.positions.push(whole.positions[*i as usize]);
                    if !mesh.normals.is_empty() {
                        mesh.normals.push(whole.normals[*i as usize]);
                    }
                    mesh.positions.len() as u32 - 1
                });
            }
        }
    }
    let pairs: Vec<(usize, usize)> = twin.iter().enumerate().filter_map(|(a, b)| b.map(|b| (a, b as usize))).collect();
    assert!(pairs.len() > 8);
    let cfg = GvbConfig { resolution: 32, stiffness: 0.95, compute_cor: true, deform_mode: DeformMode::Cor };
    let (sm, _) = bind_geodesic_voxel(&rig, Arc::new(mesh), Transform::IDENTITY, &[b0, b1], &cfg).unwrap();
    (rig, sm, pairs)
}

fn widest_crack(rig: &RigGraph, sm: &SkinnedMesh, pairs: &[(usize, usize)]) -> f64 {
    let mut poses: Vec<Transform> = rig.links.iter().map(|l| l.rest_world).collect();
    let turn = Quat::from_axis_angle(Vec3::X, 1.2).mul(Quat::from_axis_angle(Vec3::Z, 1.0));
    poses[1].rot = turn.mul(poses[1].rot);
    let skin = deform_cor(sm, &poses);
    pairs.iter().map(|&(a, b)| (skin[a] - skin[b]).length()).fold(0.0, f64::max)
}

#[test]
fn a_cut_sleeve_stays_closed() {
    let (rig, sm, pairs) = cut_arm(24);
    let crack = widest_crack(&rig, &sm, &pairs);
    assert!(crack < 1e-6, "as bound it opens {crack:.5} m");
    for method in [RefineMethod::Smooth, RefineMethod::Pis] {
        let few = SkinPoseConfig { n_poses: 4, ..Default::default() };
        let mut cfg = RefineConfig { method, gate: false, max_iterations: 8, quality_poses: few, motion_poses: few, ..Default::default() };
        (cfg.pis.n_iterations, cfg.pis.warmup) = (20, 5);
        let (out, report) = refine_skin(&rig, &sm, &cfg);
        assert!(report.applied && out.weights != sm.weights, "{method:?} changed nothing");
        let crack = widest_crack(&rig, &out, &pairs);
        assert!(crack < 1e-6, "{method:?} opens {crack:.5} m");
    }
}

/// A round tube along Z from the origin, with the weights that `hold` gives for a point: bones and their shares.
fn tube(sm: &mut SkinnedMesh, (around, along): (usize, usize), radius: f64, length: f64, hold: impl Fn(Vec3) -> ([u16; 4], [f32; 4])) {
    let mut mesh = TriMesh::make_capsule("tube", 0.09, 0.64, 8, 3, Axis::Z);
    mesh.normals.clear();
    mesh.positions = (0..along * around)
        .map(|v| {
            let a = std::f64::consts::TAU * (v % around) as f64 / around as f64;
            Vec3::new(radius * a.cos(), radius * a.sin(), length * (v / around) as f64 / (along - 1) as f64)
        })
        .collect();
    mesh.indices = (0..(along - 1) * around)
        .flat_map(|v| {
            let next = v - v % around + (v + 1) % around;
            let [a, b, c, d] = [v, next, next + around, v + around].map(|i| i as u32);
            [[a, b, c], [a, c, d]]
        })
        .collect();
    (sm.joints, sm.weights) = mesh.positions.iter().map(|&p| hold(p)).unzip();
    sm.mesh = Arc::new(mesh);
}

/// The centre of rotation of a round sleeve is on its axis, however fine the sleeve.
#[test]
fn a_fine_sleeve_turns_about_its_axis() {
    let (_, mut sm, _) = cut_arm(12);
    for (around, along) in [(12, 21), (64, 41), (128, 81), (256, 401)] {
        // The lower bone takes over between 0.3 and 0.5.
        let lower = |p: Vec3| ((p.z - 0.3) / 0.2).clamp(0.0, 1.0) as f32;
        tube(&mut sm, (around, along), 0.09, 0.8, |p| {
            let w = lower(p);
            (if w > 0.5 { [1, 0, 0, 0] } else { [0, 1, 0, 0] }, [w.max(1.0 - w), w.min(1.0 - w), 0.0, 0.0])
        });
        let start = std::time::Instant::now();
        let centers = compute_cor_centers(&sm);
        let seconds = start.elapsed().as_secs_f64();
        assert!(seconds < 60.0, "{around} x {along} took {seconds:.1} s");
        let blended = |v: usize| (0.05..0.95).contains(&lower(sm.mesh.positions[v]));
        let off = (0..centers.len()).filter(|&v| blended(v)).map(|v| centers[v].x.hypot(centers[v].y)).fold(0.0, f64::max);
        assert!(off < 1e-3, "{around} around: a centre is {off:.3} m off the axis of a 0.09 m sleeve");
    }
}

/// A fine skin whose every vertex blends four bones in its own way is bound in seconds, and its centres are those of the
/// sum over every triangle.
#[test]
fn a_fine_skin_of_smooth_weights_is_bound_quickly_and_well() {
    let (_, mut sm, _) = cut_arm(12);
    // Sixteen bones wind up a trunk 1.6 m tall.
    let bones: Vec<Vec3> = (0..16).map(|i| 2.4 * f64::from(i)).map(|a| Vec3::new(0.1 * a.cos(), 0.1 * a.sin(), a / 24.0)).collect();
    tube(&mut sm, (200, 300), 0.15, 1.6, |p| {
        let mut near: Vec<(f64, u16)> = bones.iter().zip(0..).map(|(&b, i)| ((-(p - b).length_sq() / 0.02).exp(), i)).collect();
        near.sort_by(|a, b| b.0.total_cmp(&a.0));
        let sum: f64 = near[..4].iter().map(|n| n.0 - near[4].0).sum();
        ([0, 1, 2, 3].map(|k| near[k].1), [0, 1, 2, 3].map(|k| ((near[k].0 - near[4].0) / sum) as f32))
    });
    let start = std::time::Instant::now();
    let centers = compute_cor_centers(&sm);
    let seconds = start.elapsed().as_secs_f64();
    println!("CORTIME {seconds:.2} s");
    assert!(seconds < 60.0, "it took {seconds:.1} s");
    let mut worst = 0.0f64;
    for v in (0..centers.len()).step_by(997) {
        let (mut sum, mut all) = (Vec3::ZERO, 0.0);
        for t in &sm.mesh.indices {
            let [a, b, c] = t.map(|i| sm.mesh.positions[i as usize]);
            let like = t.iter().map(|&i| weight_similarity(&sm.joints[v], &sm.weights[v], &sm.joints[i as usize], &sm.weights[i as usize]) / 3.0).sum::<f64>();
            let part = like * (b - a).cross(c - a).length();
            (sum, all) = (sum + (a + b + c) * (part / 3.0), all + part);
        }
        worst = worst.max((centers[v] - sum / all).length());
    }
    println!("CORTIME worst {worst:.5} m");
    assert!(worst < 3e-3, "a centre is {worst:.4} m from where it should be");
}
