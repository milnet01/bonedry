//! turn() carries the skin with the bones, and retarget() keeps the direction a clip travels in, onto 3D and onto side-view 2D rigs.
use bonedry_bind::{build_biped_2d, build_standard_biped_rig, GvbConfig};
use bonedry_core::{Clip, Quat, RigGraph, Transform, Vec3};
use bonedry_motion::{generate_walk_cycle, retarget_clip_3d, retarget_clip_3d_to_2d, StrideWheelConfig};

fn biped() -> RigGraph {
    build_standard_biped_rig("hero", &GvbConfig { resolution: 16, compute_cor: false, ..GvbConfig::default() }).unwrap()
}

/// The biped and a walk of it, both turned by `yaw` degrees.
fn walk(yaw: f64) -> (RigGraph, Clip) {
    let mut rig = biped();
    let mut clip = generate_walk_cycle(&rig, "walk", 30.0, &StrideWheelConfig::default());
    let by = Transform::from_pos_rot(Vec3::ZERO, Quat::from_axis_angle(Vec3::Z, yaw.to_radians()));
    rig.turn(&by);
    clip.turn(&by);
    (rig, clip)
}

#[test]
fn a_3d_retarget_keeps_the_travel_direction() {
    let (rig, clip) = walk(-90.0);
    let out = retarget_clip_3d(&rig, &clip, &rig, "copy", false);
    assert!((out.travel_dir() - Vec3::new(0.0, -1.0, 0.0)).length() < 1e-9, "travels {:?}", out.travel_dir());
}

#[test]
fn a_2d_retarget_sees_the_walk_from_its_side_whichever_way_it_goes() {
    let side = build_biped_2d("hero", "side");
    let (rig, clip) = walk(0.0);
    let want = retarget_clip_3d_to_2d(&rig, &clip, &side, "2d");
    let (rig, clip) = walk(-90.0);
    let got = retarget_clip_3d_to_2d(&rig, &clip, &side, "2d");
    let swing = want.link_tracks.iter().flat_map(|t| &t.angles).fold(0.0f64, |m, a| m.max(a.abs()));
    assert!(swing > 0.1);
    for (a, b) in want.link_tracks.iter().zip(&got.link_tracks) {
        for f in 0..a.angles.len() {
            assert!((a.angles[f] - b.angles[f]).abs() < 1e-6, "{} frame {f}: {} vs {}", a.link_name, a.angles[f], b.angles[f]);
            assert!((a.positions[f] - b.positions[f]).length() < 1e-6, "{} frame {f}", a.link_name);
        }
    }
}

#[test]
fn a_turned_rig_moves_its_skin_with_its_bones() {
    let mut rig = biped();
    // A mesh whose own frame is stretched, and neither upright nor at the origin.
    let own = Transform { scale: Vec3::new(2.0, 1.0, 0.5), ..Transform::from_pos_rot(Vec3::new(0.3, -0.2, 0.1), Quat::from_axis_angle(Vec3::Y, 0.7)) };
    let sm = &mut rig.skinned_meshes[0];
    sm.rest_world = own;
    for (ib, l) in sm.inverse_bind_transforms.iter_mut().zip(&sm.joint_links) {
        *ib = rig.links[l.0].rest_world.inverse_rigid().compose(&own);
    }
    let before = rig.clone();
    let by = Transform::from_pos_rot(Vec3::new(1.0, 2.0, 0.0), Quat::from_axis_angle(Vec3::Z, -1.2));
    rig.turn(&by);
    let (old, new) = (&before.skinned_meshes[0], &rig.skinned_meshes[0]);
    assert_eq!(new.joint_links.len(), rig.links.len());
    for (&p, &q) in old.mesh.positions.iter().zip(&new.mesh.positions).step_by(7) {
        let want = by.transform_point(own.transform_point(p));
        assert!((new.rest_world.transform_point(q) - want).length() < 1e-9, "the mesh itself moves");
        for (l, ib) in new.joint_links.iter().zip(&new.inverse_bind_transforms) {
            let got = rig.links[l.0].rest_world.compose(ib).transform_point(q);
            assert!((got - want).length() < 1e-9, "bone {} holds the skin at {got:?}, not {want:?}", l.0);
        }
    }
}
