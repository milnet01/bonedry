//! How a 2D skin bends at a joint (BONEDRY-0069).

use bonedry_bind::{bind_skin_2d, deform_skinned_mesh_2d, Skin2DConfig};
use bonedry_core::{DeformMode2D, Mesh2D, Rig2D, Rot2, SkinnedMesh2D, Transform2D, Vec2};
use std::sync::Arc;

const MODES: [DeformMode2D; 3] = [DeformMode2D::Cor, DeformMode2D::DualComplex, DeformMode2D::Lbs];

/// A strip a metre long and 16 cm wide on two bones that meet in its middle.
fn arm(mode: DeformMode2D) -> SkinnedMesh2D {
    let mut rig = Rig2D::new("arm");
    let upper = rig.add_bone_world("upper", None, Vec2::ZERO, Vec2::new(0.5, 0.0), 0, None);
    let lower = rig.add_bone_world("lower", Some(upper), Vec2::new(0.5, 0.0), Vec2::new(1.0, 0.0), 0, None);
    let outline = [(-0.05, -0.08), (1.05, -0.08), (1.05, 0.08), (-0.05, 0.08)].map(|(x, y)| Vec2::new(x, y));
    let mesh = Mesh2D::make_polygon_refined("skin", &outline, 0.04);
    let cfg = Skin2DConfig { deform_mode: mode, ..Skin2DConfig::default() };
    bind_skin_2d(&rig, Arc::new(mesh), Transform2D::IDENTITY, &[upper, lower], &cfg).unwrap()
}

/// The strip with its elbow at the angle given, the whole arm turned by `turn`, and the lower bone `stretch` as long.
fn bent(skin: &SkinnedMesh2D, turn: f64, elbow: f64, stretch: f64) -> Vec<Vec2> {
    let whole = Rot2::from_angle(turn);
    let mut lower = Transform2D::from_pos_angle(whole.rotate(Vec2::new(0.5, 0.0)), turn + elbow);
    lower.scale.x = stretch;
    deform_skinned_mesh_2d(skin, &[Transform2D::from_pos_rot(Vec2::ZERO, whole), lower])
}

fn furthest(a: &[Vec2], b: &[Vec2]) -> f64 {
    a.iter().zip(b).map(|(p, q)| p.distance(*q)).fold(0.0, f64::max)
}

#[test]
fn a_skin_bends_past_a_right_angle_without_a_jump() {
    for mode in MODES {
        let skin = arm(mode);
        for step in 0..85 {
            let at = |k: i32| bent(&skin, 0.0, f64::from(2 * k).to_radians(), 1.0);
            let moved = furthest(&at(step), &at(step + 1));
            assert!(moved < 0.04, "{mode:?}: {moved} m between {} and {} degrees", 2 * step, 2 * step + 2);
        }
    }
}

#[test]
fn a_skin_turns_with_the_whole_figure() {
    for mode in MODES {
        let skin = arm(mode);
        for turn in [1.0, 2.5, 4.0, -2.0] {
            let expected: Vec<Vec2> = bent(&skin, 0.0, 1.8, 1.0).iter().map(|&p| Rot2::from_angle(turn).rotate(p)).collect();
            let off = furthest(&bent(&skin, turn, 1.8, 1.0), &expected);
            assert!(off < 1e-9, "{mode:?}, turned by {turn}: {off}");
        }
    }
}

/// The skin over a stretched bone is stretched along that bone, whichever way the bone points at rest.
#[test]
fn a_skin_stretches_along_its_bone() {
    let (lean, elbow, stretch) = (1.1, 0.6, 1.4);
    let at_rest = Rot2::from_angle(lean);
    let mut rig = Rig2D::new("arm");
    let upper = rig.add_bone_world("upper", None, Vec2::ZERO, at_rest.rotate(Vec2::new(0.5, 0.0)), 0, None);
    let lower = rig.add_bone_world("lower", Some(upper), at_rest.rotate(Vec2::new(0.5, 0.0)), at_rest.rotate(Vec2::X), 0, None);
    let outline = [(-0.05, -0.08), (1.05, -0.08), (1.05, 0.08), (-0.05, 0.08)].map(|(x, y)| at_rest.rotate(Vec2::new(x, y)));
    let mesh = Arc::new(Mesh2D::make_polygon_refined("skin", &outline, 0.04));
    let mut poses: Vec<Transform2D> = rig.links.iter().map(|l| l.rest_world).collect();
    poses[lower.0].rot = Rot2::from_angle(lean + elbow);
    poses[lower.0].scale.x = stretch;
    for mode in MODES {
        let cfg = Skin2DConfig { deform_mode: mode, ..Skin2DConfig::default() };
        let skin = bind_skin_2d(&rig, mesh.clone(), Transform2D::IDENTITY, &[upper, lower], &cfg).unwrap();
        let mut seen = 0;
        for (vi, now) in deform_skinned_mesh_2d(&skin, &poses).iter().enumerate() {
            // The vertices that only the lower bone moves.
            if skin.joints[vi][0] == 1 && skin.weights[vi][0] > 0.9999 {
                seen += 1;
                let on_bone = at_rest.unrotate(mesh.positions[vi]) - Vec2::new(0.5, 0.0);
                let want = poses[lower.0].pos + poses[lower.0].rot.rotate(Vec2::new(on_bone.x * stretch, on_bone.y));
                assert!(now.distance(want) < 1e-3, "{mode:?}: a point {on_bone:?} along the bone is at {now:?}, not {want:?}");
            }
        }
        assert!(seen > 5, "only {seen} vertices follow the lower bone alone");
    }
}

/// The same drawing has the same shape, wherever its file has its origin.
#[test]
fn a_skin_does_not_depend_on_where_its_origin_is() {
    for mode in MODES {
        let here = arm(mode);
        let origin = Vec2::new(5.0, -3.0);
        let mut there = here.clone();
        let moved = |points: &[Vec2]| points.iter().map(|&p| p - origin).collect::<Vec<_>>();
        there.mesh = Arc::new(Mesh2D { positions: moved(&here.mesh.positions), ..(*here.mesh).clone() });
        there.cor_centers = here.cor_centers.as_ref().map(|c| moved(c));
        there.rest_world = Transform2D::from_pos(origin);
        there.inverse_bind_transforms = here.inverse_bind_transforms.iter().map(|t| t.compose(&there.rest_world)).collect();
        for stretch in [1.0, 1.4] {
            let off = furthest(&bent(&here, 0.3, 1.3, stretch), &bent(&there, 0.3, 1.3, stretch));
            assert!(off < 1e-6, "{mode:?}, stretched {stretch}: {off}");
        }
    }
}

/// A vertex turns about the middle of the skin that its bones share in the same way, which is close by.
#[test]
fn a_vertex_turns_about_a_centre_beside_it() {
    let skin = arm(DeformMode2D::Cor);
    let centers = skin.cor_centers.as_ref().unwrap();
    for (p, (center, w)) in skin.mesh.positions.iter().zip(centers.iter().zip(&skin.weights)) {
        if w[1] > 0.02 {
            assert!((p.x - center.x).abs() < 0.15, "{p:?} turns about {center:?}, with weights {w:?}");
            assert!(center.y.abs() < 0.03, "{p:?} turns about {center:?}");
        }
    }
}
