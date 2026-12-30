//! 2D figures stay in one piece, and start and end where they should (BONEDRY-0070).

use bonedry_bind::*;
use bonedry_core::d2::angle_diff;
use bonedry_core::*;
use bonedry_motion::*;
use bonedry_solve::XpbdConfig2D;
use std::sync::Arc;

/// The widest gap at a joint, and where it is. A joint that a rig has from the start with a gap does not count.
fn widest_gap(rig: &Rig2D, clip: &Clip2D) -> (f64, String) {
    let mut worst = (0.0, String::new());
    for (k, &t) in clip.times.iter().enumerate() {
        let poses = clip.sample_all_links(rig, t);
        for j in rig.joints.iter().filter(|j| !matches!(j.kind, JointKind2D::Prismatic { .. } | JointKind2D::Wheel { .. })) {
            let gap = poses[j.parent.0].transform_point(j.anchor_parent).distance(poses[j.child.0].transform_point(j.anchor_child));
            if gap > worst.0 {
                worst = (gap, format!("{} at frame {k} of {}", j.name, clip.name));
            }
        }
    }
    worst
}

/// The largest turn of a link from one frame to the next, in radians.
fn sharpest_turn(clip: &Clip2D, link: &str) -> f64 {
    let tr = clip.link_tracks.iter().find(|t| t.link_name == link).unwrap();
    tr.angles.windows(2).map(|w| (w[1] - w[0]).abs()).fold(0.0, f64::max)
}

#[test]
fn every_2d_movement_keeps_the_limbs_on() {
    let mut torn = Vec::new();
    let mut check = |rig: &Rig2D, style: &str, clip: &Clip2D| {
        let (gap, place) = widest_gap(rig, clip);
        // The solver lets a joint give a little as the body hits the ground.
        if gap >= if clip.is_physics_sim { 2e-3 } else { 1e-3 } {
            torn.push(format!("{style}: {gap:.4} m apart, {place}"));
        }
    };
    for style in ["side", "front"] {
        let rig = build_biped_2d("hero", style);
        let walk = WalkCycle2DConfig::default();
        let run = generate_run_cycle_2d(&rig, "run", 0.6, 60.0, 3.0, 1.2);
        for clip in [
            generate_ragdoll_death_2d(&rig, &run, 0.2, 1.0, Vec2::new(-2.5, 1.0), "death"),
            run,
            generate_walk_cycle_2d(&rig, "walk", 1.0, 30.0, true, &walk),
            generate_idle_breathe_2d(&rig, "idle", 1.0, 30.0, 1.0),
            generate_swing_attack_2d(&rig, "swing", 0.6, 60.0, "right", 30.0, 0.24),
            generate_hit_react_2d(&rig, "hit", 0.6, 60.0, 1.0, 1.0),
            generate_jump_cycle_2d(&rig, "jump", 0.9, 60.0, 0.6),
            generate_jump_arc_2d(&rig, "arc", 0.9, 60.0, 0.6, 1.0),
            generate_dodge_roll_2d(&rig, "dodge", 0.7, 60.0, 1.0, 1.4),
            generate_crouch_walk_2d(&rig, "crouch", 1.0, 30.0, 0.7, 0.5),
        ] {
            check(&rig, style, &clip);
        }
    }
    let dog = build_quadruped_2d("dog");
    for clip in [
        generate_quadruped_gait_2d(&dog, "gallop", 0.5, 60.0, "gallop", 4.0),
        generate_walk_cycle_2d(&dog, "walk", 1.0, 30.0, true, &WalkCycle2DConfig::default()),
        generate_jump_cycle_2d(&dog, "jump", 0.9, 60.0, 0.4),
    ] {
        check(&dog, "dog", &clip);
    }
    assert!(torn.is_empty(), "{torn:#?}");
}

#[test]
fn a_2d_swing_starts_and_ends_at_rest_without_a_jump() {
    let rig = build_biped_2d("hero", "side");
    for arm in ["right", "left"] {
        let clip = generate_swing_attack_2d(&rig, "swing", 0.6, 120.0, arm, 30.0, 0.24);
        let upper = if arm == "left" { "upper_arm_L" } else { "upper_arm_R" };
        let rest = rig.links[rig.link_id(upper).unwrap().0].rest_world.rot.angle();
        let tr = clip.link_tracks.iter().find(|t| t.link_name == upper).unwrap();
        for (when, angle) in [("start", tr.angles[0]), ("end", *tr.angles.last().unwrap())] {
            assert!((angle - rest).abs() < 0.02, "{arm}: {:.2} rad from rest at the {when}", angle - rest);
        }
        assert!(sharpest_turn(&clip, upper) < 0.45, "{arm}: {:.2} rad in one frame", sharpest_turn(&clip, upper));
        // It goes up behind, comes down in front, and is halfway down by the hit.
        let highest = tr.angles.iter().fold(f64::MIN, |m, a| m.max(*a)) - rest;
        assert!(highest > 1.8, "{arm}: raised by {highest:.2} rad");
    }
}

#[test]
fn a_2d_ragdoll_takes_over_without_a_jump_and_comes_to_the_ground() {
    let rig = build_biped_2d("hero", "side");
    let run = generate_run_cycle_2d(&rig, "run", 0.6, 60.0, 3.0, 1.2);
    let at = 0.2;
    let clip = generate_ragdoll_death_2d(&rig, &run, at, 1.5, Vec2::new(-2.5, 1.0), "death");
    let first = clip.times.iter().position(|&t| t > at + 1e-6).unwrap();
    for tr in &clip.link_tracks {
        let turned = (tr.angles[first] - tr.angles[first - 1]).abs();
        assert!(turned < 0.4, "{} turns {turned:.2} rad as the ragdoll begins", tr.link_name);
    }
    for name in ["head", "torso", "pelvis"] {
        let y = clip.link_tracks.iter().find(|t| t.link_name == name).unwrap().positions.last().unwrap().y;
        assert!((0.0..0.5).contains(&y), "{name} ends {y:.2} m up");
    }
}

/// Squashed, a figure is lower and wider, whichever way its bones point; its feet stay on the ground.
#[test]
fn a_2d_jump_squashes_downwards() {
    let rig = build_biped_2d("hero", "side");
    let clip = generate_jump_cycle_2d(&rig, "jump", 1.0, 60.0, 0.6);
    let size = |k: usize| {
        let poses = clip.sample_all_links(&rig, clip.times[k]);
        let points = rig.links.iter().filter_map(|l| Some((l, l.mesh.as_ref()?))).flat_map(|(l, m)| {
            let pose = poses[l.id.0];
            m.positions.iter().map(move |&p| pose.transform_point(p)).collect::<Vec<_>>()
        });
        points.fold((f64::MAX, f64::MIN, f64::MAX, f64::MIN), |b, p| (b.0.min(p.x), b.1.max(p.x), b.2.min(p.y), b.3.max(p.y)))
    };
    let (rest, crouch) = (size(0), size(6));
    assert!(crouch.3 - crouch.2 < 0.92 * (rest.3 - rest.2), "no lower: {rest:?}, {crouch:?}");
    assert!(crouch.1 - crouch.0 > 1.05 * (rest.1 - rest.0), "no wider: {rest:?}, {crouch:?}");
    assert!((crouch.2 - rest.2).abs() < 0.01, "the feet move from {} to {}", rest.2, crouch.2);
    let head = clip.link_tracks.iter().find(|t| t.link_name == "head").unwrap();
    for w in head.positions.windows(2) {
        assert!((w[1].y - w[0].y).abs() < 0.09, "the head jumps from {} to {}", w[0].y, w[1].y);
    }
}

/// An aim constraint turns its bone in an actuated clip too.
#[test]
fn an_actuated_2d_figure_keeps_its_aim() {
    let mut rig = Rig2D::new("turret");
    let base = rig.add_bone_world("base", None, Vec2::ZERO, Vec2::new(0.0, 0.5), 0, None);
    let arm = rig.add_bone_world("arm", Some(base), Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.5), 0, None);
    let eye = rig.add_bone_world("eye", Some(base), Vec2::new(0.0, 0.5), Vec2::new(0.2, 0.5), 0, None);
    let hand = rig.add_bone_world("hand", Some(arm), Vec2::new(1.0, 0.5), Vec2::new(1.2, 0.5), 0, None);
    rig.transform_constraints.push(TransformConstraint2D {
        name: "look".into(), bone: eye, target: hand, pos_mix: 0.0, rot_mix: 1.0, scale_mix: 0.0, aim: true, offset_angle: 0.0,
    });
    let joint_id = rig.joints.iter().find(|j| j.child == arm).unwrap().id;
    let turn = ActuateTarget2D { joint_id, from: 0.0, to: 1.2, ease: EaseMode::Linear, cyclic: false, continuous: false };
    let clip = generate_actuate_2d(&rig, "aim", 1.0, 30.0, false, &[turn], XpbdConfig2D::default());
    let last = clip.sample_all_links(&rig, 1.0);
    let wanted = (last[hand.0].pos - last[eye.0].pos).angle();
    assert!((last[arm.0].rot.angle() - 1.2).abs() < 0.02);
    assert!((last[eye.0].rot.angle() - wanted).abs() < 1e-6, "it looks {:.2}, not {wanted:.2}", last[eye.0].rot.angle());
}

/// Turned round, a figure is its own mirror image: skin, joints, colliders and all.
#[test]
fn a_turned_actor_is_a_mirror_image() {
    let mut rig = build_biped_2d("hero", "side");
    let [torso, head] = ["torso", "head"].map(|n| rig.link_id(n).unwrap());
    let outline = [(-0.1, 0.9), (0.2, 0.9), (0.15, 1.7), (-0.1, 1.7)].map(|(x, y)| Vec2::new(x, y));
    let mesh = Arc::new(Mesh2D::make_polygon_refined("coat", &outline, 0.1));
    let at = Transform2D::from_pos_angle(Vec2::new(0.05, 0.02), 0.1);
    let skin = bind_skin_2d(&rig, mesh, at, &[torso, head], &Skin2DConfig::default()).unwrap();
    rig.skinned_meshes.push(skin);
    rig.add_contact_exclude(torso, head);
    let shin = rig.joints.iter_mut().find(|j| j.name == "j_shin_L").unwrap();
    shin.kind = JointKind2D::Revolute { range: Some((-2.0, 0.1)) };
    let hit = generate_hit_react_2d(&rig, "hit", 0.6, 30.0, 1.0, 1.0);
    let (offset, n) = (Vec2::new(2.0, 0.0), rig.links.len());
    let (pair, clip) = compose_pair_scene_2d(&rig, &hit, offset, false, &rig, &hit, offset, true, false, "duel");
    let same = |what: &str, a: Vec2, b: Vec2| {
        let gap = Vec2::new(4.0 - a.x, a.y).distance(b);
        assert!(gap < 1e-6, "{what} is {gap:.2e} m off its mirror place");
    };
    for t in [0.0, 0.2, 0.6] {
        let poses = clip.sample_all_links(&pair, t);
        let [a, b] = [0, 1].map(|i| deform_skinned_mesh_2d(&pair.skinned_meshes[i], &poses));
        a.iter().zip(&b).for_each(|(&p, &q)| same("the skin", p, q));
        for l in 0..n {
            let [a, b] = [l, l + n].map(|i| pair.links[i].mesh.as_ref().map_or(Vec::new(), |m| m.positions.iter().map(|&p| poses[i].transform_point(p)).collect()));
            a.iter().zip(&b).for_each(|(&p, &q)| same(&pair.links[l].name, p, q));
        }
    }
    let half = pair.joints.len() / 2;
    for (a, b) in pair.joints[..half].iter().zip(&pair.joints[half..]) {
        let place = |j: &Joint2D| pair.links[j.child.0].rest_world.transform_point(j.anchor_child);
        same(&a.name, place(a), place(b));
        assert!((a.rest_rel_angle + b.rest_rel_angle).abs() < 1e-9, "{}", a.name);
    }
    assert!((widest_gap(&pair, &clip).0) < 1e-3, "{:?}", widest_gap(&pair, &clip));
    let knee = pair.joints.iter().find(|j| j.name == "b_j_shin_L").unwrap();
    assert!(matches!(knee.kind, JointKind2D::Revolute { range: Some((lo, hi)) } if lo == -0.1 && hi == 2.0), "{:?}", knee.kind);
    assert_eq!(pair.contact_excludes.len(), 2 * rig.contact_excludes.len());
    let com = |l: usize| pair.links[l].rest_world.transform_point(pair.links[l].inertial.com_local);
    (0..n).for_each(|l| same("the centre of mass", com(l), com(l + n)));
}

/// Bones without a ground line or a shape of their own come to rest on the floor all the same.
#[test]
fn a_bare_2d_skeleton_falls_to_the_floor_and_no_farther() {
    for (ground, floor) in [(None, 0.0), (Some(-0.3), -0.3)] {
        let mut rig = Rig2D::new("bare");
        let torso = rig.add_bone_world("torso", None, Vec2::new(0.0, 1.0), Vec2::new(0.0, 1.5), 0, None);
        let arm = rig.add_bone_world("arm", Some(torso), Vec2::new(0.0, 1.5), Vec2::new(0.4, 1.5), 0, None);
        rig.add_bone_world("hand", Some(arm), Vec2::new(0.4, 1.5), Vec2::new(0.5, 1.5), 0, None);
        for l in &mut rig.links {
            l.colliders.clear();
            l.mesh = None;
        }
        rig.ground_y = ground;
        let still = generate_actuate_2d(&rig, "still", 0.5, 30.0, false, &[], XpbdConfig2D { gravity: Vec2::ZERO, ..XpbdConfig2D::default() });
        let clip = generate_ragdoll_death_2d(&rig, &still, 0.2, 2.5, Vec2::new(0.5, 0.0), "fall");
        for (l, end) in rig.links.iter().zip(clip.sample_all_links(&rig, clip.duration)) {
            for p in [Vec2::ZERO, Vec2::new(l.bone_length.unwrap(), 0.0)] {
                let y = end.transform_point(p).y - floor;
                assert!((-0.01..0.6).contains(&y), "ground {ground:?}: {} ends {y:.2} m over the floor", l.name);
            }
        }
    }
}

/// Two figures in one scene, whose bones have their figure's letter in front, bend as far as one alone.
#[test]
fn both_figures_of_a_pair_fall_with_knees_that_bend_one_way() {
    let one = build_biped_2d("hero", "side");
    let run = generate_run_cycle_2d(&one, "run", 0.6, 60.0, 3.0, 1.2);
    // How far past its limit each knee and elbow goes, by the name of its bone.
    let past_limits = |rig: &Rig2D, clip: &Clip2D, prefix: usize| {
        let fall = generate_ragdoll_death_2d(rig, clip, 0.2, 1.5, Vec2::new(-2.5, 1.0), "death");
        let mut past = Vec::new();
        for j in &rig.joints {
            let name = &rig.links[j.child.0].name;
            if !(name[prefix..].starts_with("shin_") || name[prefix..].starts_with("forearm_")) {
                continue;
            }
            let (lo, hi) = limp_range_2d(&name[prefix..]).unwrap();
            let worst = fall.times.iter().filter(|&&t| t > 0.2).map(|&t| {
                let poses = fall.sample_all_links(rig, t);
                let bend = angle_diff(0.0, poses[j.child.0].rot.angle() - poses[j.parent.0].rot.angle() - j.rest_rel_angle);
                (lo - bend).max(bend - hi)
            });
            past.push((name.clone(), worst.fold(f64::MIN, f64::max)));
        }
        past
    };
    let alone = past_limits(&one, &run, 0);
    let (rig, clip) = compose_pair_scene_2d(&one, &run, Vec2::new(-1.0, 0.0), false, &one, &run, Vec2::new(1.0, 0.0), false, false, "pair");
    let both = past_limits(&rig, &clip, 2);
    assert_eq!((alone.len(), both.len()), (4, 8));
    for (name, past) in both {
        let single = alone.iter().find(|a| a.0 == name[2..]).unwrap().1;
        assert!(past < single.max(0.0) + 0.02, "{name} bends {past:.2} rad past its limit, {single:.2} alone");
    }
}

/// The arm that comes to help takes its hand along, on a tiny figure too (BONEDRY-0147).
#[test]
fn a_2d_two_handed_grip_keeps_the_arm_joined() {
    for size in [1.0, 0.2] {
        let at = |x: f64, y: f64| Vec2::new(x, y) * size;
        let mut rig = Rig2D::new("figure");
        let chest = rig.add_bone_world("chest", None, at(0.0, 1.0), at(0.0, 1.4), 0, None);
        for (side, x) in [("L", 0.05), ("R", -0.05)] {
            let upper = rig.add_bone_world(format!("upper_arm_{side}"), Some(chest), at(x, 1.4), at(x + 0.05, 1.12), 1, None);
            let fore = rig.add_bone_world(format!("forearm_{side}"), Some(upper), at(x + 0.05, 1.12), at(x + 0.15, 0.9), 1, None);
            rig.add_bone_world(format!("hand_{side}"), Some(fore), at(x + 0.15, 0.9), at(x + 0.2, 0.82), 1, None);
        }
        let mut clip = generate_idle_breathe_2d(&rig, "idle", 1.0, 30.0, 1.0);
        let (mesh, base_local, tip_local, _) = build_weapon_prop_2d("staff", "staff", 1.0, None).unwrap();
        let holder = rig.link_id("forearm_R").unwrap();
        rig.equipped_props.push(EquippedProp2D {
            name: "staff".into(),
            socket_name: "hand".into(),
            parent: holder,
            local_offset: Vec2::ZERO,
            local_angle: 0.0,
            mesh,
            base_local,
            tip_local,
            offhand_grip_local: Some(at(0.1, 0.2)),
            z_order: 2,
        });
        let before = clip.clone();
        apply_two_hand_grip_2d(&rig, &mut clip, None, "");
        let moved = rig.link_id("forearm_L").unwrap().0;
        assert_ne!(before.link_tracks[moved].angles, clip.link_tracks[moved].angles);
        let (gap, place) = widest_gap(&rig, &clip);
        assert!(gap < 1e-6, "size {size}: {gap:.4} m apart, {place}");
        let hand = rig.link_id("hand_L").unwrap().0;
        let bend = |c: &Clip2D, k: usize| angle_diff(c.link_tracks[moved].angles[k], c.link_tracks[hand].angles[k]);
        for k in 0..clip.num_frames() {
            assert!((bend(&clip, k) - bend(&before, k)).abs() < 1e-6, "the hand turns on its wrist at frame {k}");
        }
    }
}
