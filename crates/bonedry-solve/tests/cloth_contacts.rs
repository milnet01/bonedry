use bonedry_core::{Clip, ClothGarment3D, ClothMaterial, ClothPin3D, LinkId, RigGraph, Vec3};
use bonedry_solve::{simulate_cloth_3d, ClothSim3DConfig};

fn sheet(name: &str, z: f64, size: f64) -> ClothGarment3D {
    ClothGarment3D {
        name: name.into(),
        rest_positions: vec![
            Vec3::new(-size, -size, z),
            Vec3::new(size, -size, z),
            Vec3::new(0.0, size, z),
        ],
        triangles: vec![[0, 1, 2]],
        pins: vec![],
        uvs: vec![],
        color: [1.0; 4],
        material: ClothMaterial::silk(),
    }
}

fn drop_config() -> ClothSim3DConfig {
    ClothSim3DConfig {
        gust_amp: 0.0,
        substeps: 1,
        ground_z: None,
        collide_body: false,
        ..Default::default()
    }
}

fn pinned_sheet() -> ClothGarment3D {
    let mut floor = sheet("lower", 0.0, 1.0);
    floor.pins = floor
        .rest_positions
        .iter()
        .enumerate()
        .map(|(vertex, &local_offset)| ClothPin3D {
            vertex,
            link: LinkId(0),
            local_offset,
        })
        .collect();
    floor
}

#[test]
fn fast_sheet_stops_above_pinned_layer_in_either_order() {
    for reverse in [false, true] {
        let mut rig = RigGraph::new("layers");
        rig.add_bone_world("root", None, Vec3::ZERO, Vec3::Z, None);
        rig.cloths = vec![pinned_sheet(), sheet("falling", 0.1, 0.1)];
        if reverse {
            rig.cloths.reverse();
        }
        let mut clip = Clip::new("drop", 0.5, 4.0, false);
        simulate_cloth_3d(&rig, &mut clip, &drop_config());
        let lower = usize::from(reverse);
        let upper = 1 - lower;
        for frame in &clip.cloth_tracks[lower].frames {
            assert_eq!(frame, &rig.cloths[lower].rest_positions);
        }
        for frame in &clip.cloth_tracks[upper].frames[1..] {
            for p in frame {
                assert!(p.z > 0.0 && p.z < 0.05, "expected contact, got {p:?}");
            }
        }
    }
}

#[test]
fn folded_garment_cannot_tunnel_through_its_own_face() {
    let mut rig = RigGraph::new("fold");
    rig.add_bone_world("root", None, Vec3::ZERO, Vec3::Z, None);
    let mut garment = pinned_sheet();
    garment
        .rest_positions
        .extend(sheet("fold", 0.1, 0.1).rest_positions);
    garment.triangles.push([3, 4, 5]);
    rig.cloths.push(garment);
    let mut clip = Clip::new("drop", 0.5, 4.0, false);
    simulate_cloth_3d(&rig, &mut clip, &drop_config());
    for frame in &clip.cloth_tracks[0].frames {
        assert!(frame[3..].iter().all(|p| p.z > 0.0), "{frame:?}");
    }
}

#[test]
fn fast_cloth_cannot_pass_through_a_body_capsule() {
    let mut rig = RigGraph::new("body");
    rig.add_bone_world("arm", None, -Vec3::X, Vec3::X, None);
    rig.cloths.push(sheet("falling", 0.1, 0.01));
    let mut clip = Clip::new("drop", 0.5, 4.0, false);
    let mut cfg = drop_config();
    cfg.collide_body = true;
    simulate_cloth_3d(&rig, &mut clip, &cfg);
    for frame in &clip.cloth_tracks[0].frames {
        assert!(frame.iter().all(|p| p.z > 0.0), "{frame:?}");
    }
}

#[test]
fn edge_crossings_are_blocked_even_when_all_vertices_miss() {
    let mut rig = RigGraph::new("cross");
    rig.add_bone_world("root", None, Vec3::ZERO, Vec3::Z, None);
    let mut lower = pinned_sheet();
    let mut upper = sheet("falling", 0.1, 1.0);
    // Long, thin triangles at right angles. No vertex sweeps through the
    // opposite triangle or even enters its bounding box.
    for (p, pin) in lower.rest_positions.iter_mut().zip(&mut lower.pins) {
        p.x *= 0.05;
        pin.local_offset = *p;
    }
    for p in &mut upper.rest_positions {
        *p = Vec3::new(p.y, 0.05 * p.x, p.z);
    }
    rig.cloths = vec![lower, upper];
    let mut clip = Clip::new("drop", 0.5, 4.0, false);
    simulate_cloth_3d(&rig, &mut clip, &drop_config());
    for frame in &clip.cloth_tracks[1].frames[1..] {
        assert!(frame.iter().all(|p| p.z > 0.0 && p.z < 0.05), "{frame:?}");
    }
}

#[test]
fn moving_pins_carry_the_free_layer_instead_of_passing_through_it() {
    use bonedry_core::{LinkTrack, Quat};
    let mut rig = RigGraph::new("lift");
    let root = rig.add_bone_world("root", None, Vec3::ZERO, Vec3::Z, None);
    rig.cloths = vec![pinned_sheet(), sheet("free", 0.1, 0.1)];
    let mut clip = Clip::new("lift", 0.5, 4.0, false);
    clip.link_tracks.push(LinkTrack {
        link_id: root,
        link_name: "root".into(),
        positions: vec![Vec3::ZERO, Vec3::Z * 0.2, Vec3::Z * 0.4],
        rotations: vec![Quat::IDENTITY; 3],
        scales: vec![Vec3::ONE; 3],
    });
    let mut cfg = drop_config();
    cfg.gravity = Vec3::ZERO;
    simulate_cloth_3d(&rig, &mut clip, &cfg);
    for (fi, frame) in clip.cloth_tracks[1].frames.iter().enumerate() {
        let height = clip.link_tracks[0].positions[fi].z;
        assert!(clip.cloth_tracks[0].frames[fi]
            .iter()
            .all(|p| p.z == height));
        assert!(frame.iter().all(|p| p.z > height), "{frame:?}");
    }
}
