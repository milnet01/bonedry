//! Collisions and bent joints that the checks used to miss (BONEDRY-0066).

use bonedry_bind::{bind_rigid_2d, bind_rigid_assembly, PartInput, PartInput2D};
use bonedry_core::{
    Axis, Clip, Clip2D, JointKind, JointKind2D, LinkId, LinkTrack, LinkTrack2D, Mesh2D, Quat, Rig2D, RigGraph, Shape2D, Transform,
    Transform2D, TriMesh, Vec2, Vec3,
};
use bonedry_lint::{check_swept_collisions, check_swept_collisions_2d, lint_rig_and_clip, lint_rig_and_clip_2d, LintConfig};
use std::sync::Arc;

/// Two loose parts, the first at the origin.
fn pair(a: TriMesh, b: TriMesh, at: Vec3) -> RigGraph {
    let part = |name: &str, mesh, at| PartInput { name: name.into(), mesh: Arc::new(mesh), rest_world: Transform::from_pos(at), tags: Vec::new() };
    bind_rigid_assembly("pair", &[part("a", a, Vec3::ZERO), part("b", b, at)], Some("a"), 1000.0).unwrap()
}

/// A clip that takes link 1 through `poses`, a tenth of a second apart.
fn moves(poses: &[Transform]) -> Clip {
    let mut clip = Clip::new("go", 0.1 * (poses.len() - 1) as f64, 10.0, false);
    clip.times = (0..poses.len()).map(|k| 0.1 * k as f64).collect();
    clip.link_tracks = vec![LinkTrack {
        link_id: LinkId(1),
        link_name: "b".into(),
        positions: poses.iter().map(|p| p.pos).collect(),
        rotations: poses.iter().map(|p| p.rot).collect(),
        scales: vec![Vec3::ONE; poses.len()],
    }];
    clip
}

fn joined(a: TriMesh, b: TriMesh) -> TriMesh {
    let n = a.positions.len() as u32;
    let positions = a.positions.iter().chain(&b.positions).copied().collect();
    let indices = a.indices.iter().copied().chain(b.indices.iter().map(|t| t.map(|i| i + n))).collect();
    TriMesh::new("joined", positions, indices)
}

#[test]
fn a_roller_that_grazes_a_wall_and_then_touches_it_is_reported() {
    // Turning fast 0.3 mm away, it comes 0.5 mm nearer in the course of one frame.
    let wall = TriMesh::make_box("wall", 0.1, 1.0, 1.0);
    let roller = TriMesh::make_cylinder("roller", 0.1, 0.2, 64, Axis::Z);
    let near = |gap: f64, turn: f64| Transform::from_pos_rot(Vec3::new(0.15 + gap, 0.0, 0.0), Quat::from_axis_angle(Vec3::Z, turn));
    let rig = pair(wall, roller, near(3e-4, 0.0).pos);
    let hit = check_swept_collisions(&rig, &moves(&[near(3e-4, 0.0), near(-2e-4, 3.0)]), 1e-4);
    assert_eq!(hit.collisions.len(), 1, "{:?}", hit.issues);
    let clear = check_swept_collisions(&rig, &moves(&[near(3e-4, 0.0), near(3e-4, 3.0)]), 1e-4);
    assert!(clear.is_clean(), "{:?}", clear.issues);
}

#[test]
fn a_part_that_slides_along_a_channel_into_its_end_is_reported() {
    // The floor is nearest, and the part moves along it; the stop at the end is part of the same mesh.
    let stop = TriMesh::make_box("stop", 0.1, 0.2, 0.4).transformed(&Transform::from_pos(Vec3::new(0.5, 0.0, 0.0)));
    let channel = joined(TriMesh::make_box("floor", 1.0, 0.2, 0.1), stop);
    let at = |x: f64| Transform::from_pos(Vec3::new(x, 0.0, 0.11));
    let rig = pair(channel, TriMesh::make_box("b", 0.1, 0.1, 0.1), at(0.0).pos);
    let rep = check_swept_collisions(&rig, &moves(&[at(0.0), at(0.8)]), 1e-4);
    assert_eq!(rep.collisions.len(), 1);
    assert!((rep.collisions[0].toi - 0.05).abs() < 1e-3, "{}", rep.collisions[0].toi);
    assert!(check_swept_collisions(&rig, &moves(&[at(0.0), at(0.35)]), 1e-4).is_clean());
}

#[test]
fn a_part_inside_another_is_reported() {
    let at = |x: f64| Transform::from_pos(Vec3::new(x, 0.0, 0.0));
    let rig = pair(TriMesh::make_box("a", 1.0, 1.0, 1.0), TriMesh::make_box("b", 0.1, 0.1, 0.1), at(0.1).pos);
    let rep = check_swept_collisions(&rig, &moves(&[at(0.1), at(0.2), at(0.1)]), 1e-4);
    assert_eq!(rep.issues.len(), 1, "once, not once a frame: {:?}", rep.issues);
    assert!(rep.issues[0].message.contains("inside"));
    // Beside it, within the box around it, but not in it.
    let ring = joined(
        TriMesh::make_box("l", 0.1, 1.0, 1.0).transformed(&at(-0.45)),
        TriMesh::make_box("r", 0.1, 1.0, 1.0).transformed(&at(0.45)),
    );
    let rig = pair(ring, TriMesh::make_box("b", 0.1, 0.1, 0.1), at(0.0).pos);
    assert!(check_swept_collisions(&rig, &moves(&[at(0.0), at(0.1)]), 1e-4).is_clean());
}

fn codes(rig: &RigGraph, poses: &[Transform]) -> Vec<String> {
    let cfg = LintConfig { check_swept_collision: false, check_ldlj: false, check_hygiene: false, ..LintConfig::default() };
    lint_rig_and_clip(rig, Some(&moves(poses)), &cfg, &[]).issues.into_iter().map(|i| i.code).collect()
}

/// An IK or a generated clip has poses and no joint curves.
#[test]
fn joints_bent_too_far_are_reported_without_joint_curves() {
    let deg = f64::to_radians;
    let kinds = [
        (JointKind::Hinge { axis: Vec3::Y, range: Some((deg(-30.0), deg(200.0))) }, Vec3::Y, 190.0, -40.0),
        (JointKind::Ball { swing_limit: Some(deg(40.0)), twist_limit: None }, Vec3::Z, 0.0, 0.0),
        (JointKind::Ball { swing_limit: None, twist_limit: Some((deg(-20.0), deg(50.0))) }, Vec3::Z, 45.0, -25.0),
    ];
    for (k, (kind, axis, good, bad)) in kinds.into_iter().enumerate() {
        let mut rig = pair(TriMesh::make_box("a", 0.1, 0.1, 0.1), TriMesh::make_box("b", 0.1, 0.1, 0.4), Vec3::new(0.0, 0.0, 0.3));
        rig.add_joint_world("j", LinkId(0), LinkId(1), kind, Vec3::ZERO, axis, 0.0);
        let turned = |about: Vec3, angle: f64| {
            let q = Quat::from_axis_angle(about, deg(angle));
            Transform::from_pos_rot(q.rotate_vec3(Vec3::new(0.0, 0.0, 0.3)), q)
        };
        let rest = turned(axis, 0.0);
        // The second one swings about X; the others turn about their axis.
        let (good, bad) = if k == 1 { (turned(Vec3::X, 35.0), turned(Vec3::X, 45.0)) } else { (turned(axis, good), turned(axis, bad)) };
        assert_eq!(codes(&rig, &[rest, good, rest]), [""; 0], "joint {k}");
        assert_eq!(codes(&rig, &[rest, bad, rest]), ["JOINT_LIMIT_VIOLATION"], "joint {k}");
    }
}

/// A post a metre to the right, and a part at the origin.
fn pair_2d(b: Mesh2D, collider: Shape2D) -> Rig2D {
    let part = |name: &str, mesh: Mesh2D, colliders, at: f64| PartInput2D {
        name: name.into(), mesh: Some(Arc::new(mesh)), colliders, rest_world: Transform2D::from_pos(Vec2::new(at, 0.0)), z_order: 0, is_static: at > 0.0,
        restitution: 0.0, friction: 0.5, density: None, tags: Vec::new(),
    };
    let post = Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.05, 0.05) };
    let parts = [part("a", Mesh2D::make_rect("a", 0.1, 0.1), vec![post], 1.0), part("b", b, vec![collider], 0.0)];
    bind_rigid_2d("pair", Some("a"), &parts, 100.0, Vec2::ZERO, None, 100.0).unwrap()
}

fn turns_2d(from: f64, to: f64) -> Clip2D {
    let mut clip = Clip2D::new("go", 0.2, 10.0, false);
    clip.link_tracks = vec![LinkTrack2D {
        link_id: LinkId(1),
        link_name: "b".into(),
        positions: vec![Vec2::ZERO; 3],
        angles: vec![from, 0.5 * (from + to), to],
        scales: vec![Vec2::ONE; 3],
        shears: vec![Vec2::ZERO; 3],
    }];
    clip
}

#[test]
fn a_2d_part_drawn_far_from_its_pivot_is_checked_where_it_is() {
    // It turns about the origin, a metre away from its shape, and passes through the post.
    let rig = pair_2d(Mesh2D::make_rect("b", 0.1, 0.1), Shape2D::Circle { center: Vec2::new(1.0, 0.0), radius: 0.05 });
    let rep = check_swept_collisions_2d(&rig, &turns_2d(-1.2, 1.2), 1e-4);
    assert_eq!(rep.collisions.len(), 1);
    assert!(check_swept_collisions_2d(&rig, &turns_2d(0.5, 1.2), 1e-4).is_clean());
}

#[test]
fn a_2d_roller_that_grazes_a_wall_and_then_touches_it_is_reported() {
    let rig = pair_2d(Mesh2D::make_rect("b", 0.1, 0.1), Shape2D::Circle { center: Vec2::ZERO, radius: 0.5 });
    let mut clip = turns_2d(0.0, 6.0);
    let at = |gap: f64| Vec2::new(0.45 - gap, 0.0);
    clip.link_tracks[0].positions = vec![at(6e-3), at(5e-3), at(-3e-3)];
    let rep = check_swept_collisions_2d(&rig, &clip, 1e-4);
    assert_eq!(rep.collisions.len(), 1);
    assert!((rep.collisions[0].toi - 0.1625).abs() < 0.003, "{}", rep.collisions[0].toi);
}

#[test]
fn a_2d_joint_bent_too_far_is_reported_without_joint_curves() {
    let mut rig = pair_2d(Mesh2D::make_rect("b", 0.1, 0.1), Shape2D::Circle { center: Vec2::ZERO, radius: 0.05 });
    rig.add_joint_world("j", LinkId(0), LinkId(1), JointKind2D::Revolute { range: Some((-0.5, 3.5)) }, Vec2::ZERO, Vec2::X, 0.0);
    let cfg = LintConfig { check_swept_collision: false, check_ldlj: false, ..LintConfig::default() };
    let codes = |to: f64| -> Vec<String> { lint_rig_and_clip_2d(&rig, Some(&turns_2d(0.0, to)), &cfg, &[]).issues.into_iter().map(|i| i.code).collect() };
    assert_eq!(codes(3.4), [""; 0]);
    assert_eq!(codes(-0.6), ["JOINT_LIMIT_2D"]);
}

/// The same movement scores the same in 2D and in 3D, and one hard jolt is reported in both (BONEDRY-0085).
#[test]
fn a_movement_is_as_smooth_in_2d_as_in_3d() {
    let solid = pair(TriMesh::make_box("a", 0.1, 0.1, 0.1), TriMesh::make_box("b", 0.1, 0.1, 0.1), Vec3::ZERO);
    let flat = pair_2d(Mesh2D::make_rect("b", 0.1, 0.1), Shape2D::Circle { center: Vec2::ZERO, radius: 0.05 });
    let cfg = LintConfig { check_swept_collision: false, check_hygiene: false, ..LintConfig::default() };
    let score = |path: &dyn Fn(f64) -> f64, frames: usize| {
        let places: Vec<f64> = (0..frames).map(|k| path(0.1 * k as f64)).collect();
        let poses: Vec<Transform> = places.iter().map(|&x| Transform::from_pos(Vec3::new(x, 0.0, 0.3 * x))).collect();
        let mut clip = Clip2D::new("go", 0.1 * (frames - 1) as f64, 10.0, false);
        clip.times = (0..frames).map(|k| 0.1 * k as f64).collect();
        clip.link_tracks = turns_2d(0.0, 0.0).link_tracks;
        let track = &mut clip.link_tracks[0];
        track.positions = places.iter().map(|&x| Vec2::new(x, 0.3 * x)).collect();
        (track.angles, track.scales, track.shears) = (vec![0.0; frames], vec![Vec2::ONE; frames], vec![Vec2::ZERO; frames]);
        let reports = [lint_rig_and_clip(&solid, Some(&moves(&poses)), &cfg, &[]), lint_rig_and_clip_2d(&flat, Some(&clip), &cfg, &[])];
        reports.map(|r| (r.max_ldlj.unwrap(), r.issues.iter().filter(|i| i.code.starts_with("LDLJ")).count()))
    };
    let wave = |t: f64| (2.0 * t).sin();
    for frames in [9, 21, 41] {
        let [solid, flat] = score(&wave, frames);
        assert!((solid.0 - flat.0).abs() < 1e-9, "{frames} frames: {} in 3D, {} in 2D", solid.0, flat.0);
        assert_eq!((solid.1, flat.1), (0, 0));
    }
    let [solid, flat] = score(&|t| if t < 1.0 { 0.0 } else { 30.0 }, 21);
    assert_eq!((solid.1, flat.1), (1, 1), "scores {} and {}", solid.0, flat.0);
}

/// Pins that came apart are a joint fault, so the joint check reports them in 2D and in 3D, looped or not.
#[test]
fn pins_apart_belong_to_the_joint_check() {
    let solid = pair(TriMesh::make_box("a", 0.1, 0.1, 0.1), TriMesh::make_box("b", 0.1, 0.1, 0.1), Vec3::ZERO);
    let flat = pair_2d(Mesh2D::make_rect("b", 0.1, 0.1), Shape2D::Circle { center: Vec2::ZERO, radius: 0.05 });
    let (mut clip, mut clip_2d) = (moves(&[Transform::IDENTITY; 3]), turns_2d(0.0, 0.0));
    (clip.max_loop_residual_m, clip_2d.max_loop_residual_m) = (0.02, 0.02);
    for (loops, limits) in [(true, false), (false, true)] {
        let cfg = LintConfig { check_swept_collision: false, check_loops: loops, check_joint_limits: limits, ..LintConfig::default() };
        let found = [lint_rig_and_clip(&solid, Some(&clip), &cfg, &[]), lint_rig_and_clip_2d(&flat, Some(&clip_2d), &cfg, &[])]
            .map(|r| r.issues.iter().filter(|i| i.code.contains("RESIDUAL")).count());
        assert_eq!(found, [usize::from(limits); 2], "loop check {loops}, joint check {limits}");
    }
}

/// A cup with an open top is not a solid: a part inside it, nearest to its wall, still meets the bottom.
#[test]
fn a_part_that_slides_down_inside_a_cup_meets_its_bottom() {
    let mut cup = TriMesh::make_box("cup", 1.0, 1.0, 1.0);
    let high = |t: &[u32; 3]| t.iter().all(|&i| cup.positions[i as usize].z > 0.0);
    let sides: Vec<[u32; 3]> = cup.indices.iter().copied().filter(|t| !high(t)).collect();
    cup.indices = sides;
    let at = |z: f64| Transform::from_pos(Vec3::new(0.44, 0.0, z));
    let rig = pair(cup, TriMesh::make_box("b", 0.1, 0.1, 0.1), at(0.3).pos);
    let rep = check_swept_collisions(&rig, &moves(&[at(0.3), at(-0.6)]), 1e-4);
    assert_eq!(rep.collisions.len(), 1, "{:?}", rep.issues);
    assert!(check_swept_collisions(&rig, &moves(&[at(0.3), at(-0.4)]), 1e-4).is_clean());
}

/// Swung and twisted at once, a ball joint is measured by its twist alone, whichever way it swings.
#[test]
fn a_twist_at_its_limit_passes_however_far_the_joint_swings() {
    let deg = f64::to_radians;
    let mut rig = pair(TriMesh::make_box("a", 0.1, 0.1, 0.1), TriMesh::make_box("b", 0.1, 0.1, 0.4), Vec3::new(0.0, 0.0, 0.3));
    let kind = JointKind::Ball { swing_limit: Some(deg(90.0)), twist_limit: Some((deg(-45.0), deg(45.0))) };
    rig.add_joint_world("j", LinkId(0), LinkId(1), kind, Vec3::ZERO, Vec3::Z, 0.0);
    let posed = |swing: Quat, twist: f64| {
        let q = swing.mul(Quat::from_axis_angle(Vec3::Z, deg(twist))).normalize();
        Transform::from_pos_rot(q.rotate_vec3(Vec3::new(0.0, 0.0, 0.3)), q)
    };
    let rest = posed(Quat::IDENTITY, 0.0);
    for way in 0..12 {
        for swing in [20.0, 60.0, 89.0] {
            let swing = Quat::from_axis_angle(Vec3::new(deg(30.0 * f64::from(way)).cos(), deg(30.0 * f64::from(way)).sin(), 0.0), deg(swing));
            for side in [1.0, -1.0] {
                assert_eq!(codes(&rig, &[rest, posed(swing, side * 45.0), rest]), [""; 0], "{swing:?}");
                assert_eq!(codes(&rig, &[rest, posed(swing, side * 47.0), rest]), ["JOINT_LIMIT_VIOLATION"], "{swing:?}");
            }
        }
    }
}

#[test]
fn a_mirrored_2d_joint_is_measured_the_mirrored_way() {
    let cfg = LintConfig { check_swept_collision: false, check_ldlj: false, ..LintConfig::default() };
    let codes = |kind: &JointKind2D, end: Transform2D| -> Vec<String> {
        let mut rig = pair_2d(Mesh2D::make_rect("b", 0.1, 0.1), Shape2D::Circle { center: Vec2::ZERO, radius: 0.05 });
        rig.add_joint_world("j", LinkId(0), LinkId(1), kind.clone(), Vec2::ZERO, Vec2::Y, 0.0);
        let mut clip = Clip2D::new("go", 0.2, 10.0, false);
        clip.link_tracks = rig.links.iter().map(|l| {
            let p = if l.id.0 == 0 { l.rest_world } else { end }.mirrored();
            LinkTrack2D { link_id: l.id, link_name: l.name.clone(), positions: vec![p.pos; 3], angles: vec![p.rot.angle(); 3], scales: vec![p.scale; 3], shears: vec![p.shear; 3] }
        }).collect();
        lint_rig_and_clip_2d(&rig, Some(&clip), &cfg, &[]).issues.into_iter().map(|i| i.code).collect()
    };
    let bends = JointKind2D::Revolute { range: Some((0.0, 1.5)) };
    let turned = |angle: f64| Transform2D::from_pos_angle(Vec2::ZERO, angle);
    assert_eq!(codes(&bends, turned(0.8)), [""; 0]);
    assert_eq!(codes(&bends, turned(-0.8)), ["JOINT_LIMIT_2D"]);
    let slides = JointKind2D::Prismatic { axis: Vec2::Y, range: Some((0.0, 0.3)) };
    let up = |y: f64| Transform2D::from_pos(Vec2::new(0.0, y));
    assert_eq!(codes(&slides, up(0.2)), [""; 0]);
    assert_eq!(codes(&slides, up(-0.2)), ["JOINT_LIMIT_2D"]);
}

#[test]
fn a_hand_on_a_figure_without_feet_is_no_paw() {
    let mut rig = pair_2d(Mesh2D::make_rect("b", 0.1, 0.1), Shape2D::Circle { center: Vec2::ZERO, radius: 0.05 });
    rig.links[1].tags.push("hand".into());
    let mut clip = turns_2d(0.0, 0.0);
    clip.link_tracks[0].positions = vec![Vec2::ZERO, Vec2::new(0.1, 0.0), Vec2::new(0.2, 0.0)];
    let cfg = LintConfig { check_swept_collision: false, check_ldlj: false, ..LintConfig::default() };
    let codes: Vec<String> = lint_rig_and_clip_2d(&rig, Some(&clip), &cfg, &[]).issues.into_iter().map(|i| i.code).collect();
    assert_eq!(codes, [""; 0]);
}

/// A part drawn out to twice its size is checked at that size (BONEDRY-0114).
#[test]
fn a_stretched_part_is_checked_as_it_is_drawn() {
    let at = |x: f64, width: f64| Transform { scale: Vec3::new(width, 1.0, 1.0), ..Transform::from_pos(Vec3::new(x, 0.0, 0.0)) };
    let rig = pair(TriMesh::make_box("a", 1.0, 1.0, 1.0), TriMesh::make_box("b", 0.2, 0.2, 0.2), at(0.7, 1.0).pos);
    let run = |poses: &[Transform]| {
        let mut clip = moves(poses);
        clip.link_tracks[0].scales = poses.iter().map(|p| p.scale).collect();
        check_swept_collisions(&rig, &clip, 1e-4)
    };
    // Half the width of each reaches 0.6 at rest and 0.75 stretched.
    assert!(run(&[at(0.7, 1.0), at(0.7, 1.0)]).is_clean());
    assert_eq!(run(&[at(0.7, 1.0), at(0.7, 2.5)]).collisions.len(), 1);
    assert!(run(&[at(0.9, 2.5), at(0.9, 2.5)]).is_clean(), "wide, but still clear");
    let grown = run(&[at(0.7, 1.0), at(0.7, 9.0)]);
    assert!(!grown.issues.iter().any(|i| i.message.contains("starts inside")), "it is clear at first");
    assert!(run(&[at(0.65, 0.5), at(0.6, 0.5)]).is_clean(), "drawn in, it fits where it would not at rest");
    // A part that stands away from the middle of its link moves in as it is drawn in.
    let far = TriMesh::make_box("b", 0.2, 1.0, 1.0).transformed(&Transform::from_pos(Vec3::new(1.0, 0.0, 0.0)));
    let rig = pair(TriMesh::make_box("a", 0.2, 0.2, 0.2), far, Vec3::new(-0.5, 0.0, 0.0));
    let poses = [at(-0.5, 1.0), at(-0.5, 0.5)];
    let mut clip = moves(&poses);
    clip.link_tracks[0].scales = poses.iter().map(|p| p.scale).collect();
    assert_eq!(check_swept_collisions(&rig, &clip, 1e-4).collisions.len(), 1);
}

/// Something thin that a growing part passes over from one frame to the next is met too (BONEDRY-0140).
#[test]
fn a_part_is_checked_at_every_size_it_goes_through() {
    let slab = TriMesh::make_box("b", 0.1, 1.0, 1.0).transformed(&Transform::from_pos(Vec3::new(1.0, 0.0, 0.0)));
    for (blade, hits) in [(1.6, 1), (3.0, 0)] {
        // The slab is at 0.95 to 1.05 first, and at 2.4 to 2.6 then.
        let rig = pair(TriMesh::make_box("a", 0.02, 0.5, 0.5), slab.clone(), Vec3::new(-blade, 0.0, 0.0));
        for sizes in [[1.0, 2.5], [2.5, 1.0]] {
            let poses = sizes.map(|s| Transform { scale: Vec3::new(s, 1.0, 1.0), ..Transform::from_pos(Vec3::new(-blade, 0.0, 0.0)) });
            let mut clip = moves(&poses);
            clip.link_tracks[0].scales = poses.iter().map(|p| p.scale).collect();
            assert_eq!(check_swept_collisions(&rig, &clip, 1e-4).collisions.len(), hits, "a blade at {blade} m, sizes {sizes:?}");
        }
    }
}
