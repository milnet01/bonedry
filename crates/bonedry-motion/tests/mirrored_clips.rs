//! A mirrored clip is the reflection of the clip, with all it carries (BONEDRY-0053).

use bonedry_bind::{build_biped_2d, build_standard_biped_rig, GvbConfig};
use bonedry_core::{ClothTrack2D, ClothTrack3D, JointKind, JointTrack2D, LinkId, Quat, RigGraph, Rig2D, Transform, Transform2D, Vec2, Vec3};
use bonedry_motion::{generate_actuate, generate_run_cycle_2d, generate_swing_attack_2d, generate_swing_attack_3d, mirror_clip_2d, mirror_clip_3d, ActuateTarget, EaseMode};

fn biped() -> RigGraph {
    build_standard_biped_rig("hero", &GvbConfig { resolution: 16, compute_cor: false, ..GvbConfig::default() }).unwrap()
}

fn twin(name: &str) -> String {
    match (name.strip_suffix("_L"), name.strip_suffix("_R")) {
        (Some(stem), _) => format!("{stem}_R"),
        (_, Some(stem)) => format!("{stem}_L"),
        _ => name.into(),
    }
}

#[test]
fn a_mirrored_3d_swing_hits_on_the_other_side() {
    let rig = biped();
    let flip = |p: Vec3| Vec3::new(p.x, -p.y, p.z);
    let mut swing = generate_swing_attack_3d(&rig, "swing", 0.6, 30.0, "right", 30.0, 0.24);
    swing.hitboxes[0].local_offset = Vec3::new(0.01, 0.05, 0.2);
    swing.cloth_tracks.push(ClothTrack3D { garment_name: "cape".into(), frames: vec![vec![Vec3::Y]; swing.num_frames()] });
    let back = mirror_clip_3d(&rig, &swing, "back");
    assert!(back.cloth_tracks.is_empty(), "the old cape hung from the old poses");
    assert_eq!(rig.links[back.hitboxes[0].bone.0].name, twin(&rig.links[swing.hitboxes[0].bone.0].name));
    for k in 0..swing.num_frames() {
        let (now, then) = (back.sample_all_links(&rig, back.times[k]), swing.sample_all_links(&rig, swing.times[k]));
        let same = |what: &str, (a, p): (LinkId, Vec3), (b, q): (LinkId, Vec3)| {
            let gap = (now[a.0].transform_point(p) - flip(then[b.0].transform_point(q))).length();
            assert!(gap < 1e-6, "{what} is {gap:.3} m off its mirror place at frame {k}");
        };
        let (hit, old) = (&back.hitboxes[0], &swing.hitboxes[0]);
        same("the hitbox", (hit.bone, hit.local_offset), (old.bone, old.local_offset));
        let (arc, old) = (&back.smear_arcs[0], &swing.smear_arcs[0]);
        same("the smear's base", (arc.bone, arc.base_local), (old.bone, old.base_local));
        same("the smear's tip", (arc.bone, arc.tip_local), (old.bone, old.tip_local));
    }
}

/// Every hinge's track says how far its bones are turned in the poses.
#[test]
fn mirrored_joint_values_fit_the_mirrored_poses() {
    let mut rig = biped();
    for j in &mut rig.joints {
        if ["shin_L", "shin_R", "forearm_L", "forearm_R"].contains(&rig.links[j.child.0].name.as_str()) {
            j.kind = JointKind::Hinge { axis: j.axis_parent, range: None };
        }
    }
    let id = |child: &str| rig.joints.iter().find(|j| rig.links[j.child.0].name == child).unwrap().id;
    let bend = |child: &str, to: f64| ActuateTarget { joint_id: id(child), from: 0.0, to, ease: EaseMode::Linear, cyclic: false, continuous: false };
    let clip = generate_actuate(&rig, "bend", 0.5, 30.0, false, &[bend("shin_L", 0.8), bend("forearm_R", 0.6)], Default::default());
    let back = mirror_clip_3d(&rig, &clip, "back");
    let mut moved = 0;
    for (label, clip) in [("plain", &clip), ("mirrored", &back)] {
        for jt in &clip.joint_tracks {
            let j = &rig.joints[jt.joint_id.0];
            let JointKind::Hinge { .. } = j.kind else { continue };
            let turn = |p: &Transform, c: &Transform| p.rot.inverse().mul(c.rot);
            let rest = turn(&rig.links[j.parent.0].rest_world, &rig.links[j.child.0].rest_world);
            for (k, &v) in jt.values.iter().enumerate() {
                let poses = clip.sample_all_links(&rig, clip.times[k]);
                let want = Quat::from_axis_angle(j.axis_parent, v).mul(rest);
                let gap = 1.0 - turn(&poses[j.parent.0], &poses[j.child.0]).dot(want).abs();
                assert!(gap < 1e-4, "{label} {} reads {v:.2} at frame {k}", jt.joint_name);
                moved += usize::from(v.abs() > 0.3);
            }
        }
    }
    assert!(moved > 10, "no hinge moves");
}

#[test]
fn a_mirrored_2d_clip_is_the_reflected_picture() {
    let rig: Rig2D = build_biped_2d("hero", "side");
    let flip = |p: Vec2| Vec2::new(-p.x, p.y);
    let mut run = generate_run_cycle_2d(&rig, "run", 0.6, 30.0, 2.5, 1.0);
    for (k, tr) in run.link_tracks.iter_mut().enumerate() {
        tr.scales.iter_mut().for_each(|s| *s = Vec2::new(1.2, 0.8));
        tr.shears.iter_mut().for_each(|s| *s = Vec2::new(0.1, 0.02 * k as f64));
    }
    run.cloth_tracks.push(ClothTrack2D { garment_name: "cape".into(), frames: vec![vec![Vec2::Y]; run.num_frames()] });
    for clip in [run, generate_swing_attack_2d(&rig, "swing", 0.6, 30.0, "right", 30.0, 0.24)] {
        let back = mirror_clip_2d(&rig, &clip, "back");
        assert!(back.cloth_tracks.is_empty(), "the old cape hung from the old poses");
        assert_eq!(back.declared_speed_mps, clip.declared_speed_mps.map(|v| -v));
        for k in 0..clip.num_frames() {
            let (now, then) = (back.sample_all_links(&rig, back.times[k]), clip.sample_all_links(&rig, clip.times[k]));
            let same = |what: &str, a: LinkId, b: LinkId, p: Vec2| {
                let gap = (now[a.0].transform_point(p) - flip(then[b.0].transform_point(p))).length();
                assert!(gap < 1e-6, "{what} is {gap:.3} m off its mirror place at frame {k}");
            };
            for l in &rig.links {
                let from = rig.link_id(&twin(&l.name)).unwrap_or(l.id);
                same(&l.name, l.id, from, Vec2::ZERO);
                same(&l.name, l.id, from, Vec2::new(0.1, 0.03));
            }
            for (hit, old) in back.hitboxes.iter().zip(&clip.hitboxes) {
                same("the hitbox", hit.bone, old.bone, hit.local_offset);
            }
            for (arc, old) in back.smear_arcs.iter().zip(&clip.smear_arcs) {
                same("the smear", arc.bone, old.bone, arc.tip_local);
            }
        }
    }
    // A joint's track goes with the bones that trade sides.
    let mut bent = generate_run_cycle_2d(&rig, "bent", 0.6, 30.0, 2.5, 1.0);
    let joint = |child: &str| rig.joints.iter().find(|j| rig.links[j.child.0].name == child).unwrap();
    for (child, v) in [("shin_L", 0.4), ("shin_R", 0.7)] {
        let j = joint(child);
        bent.joint_tracks.push(JointTrack2D { joint_id: j.id, joint_name: j.name.clone(), values: vec![v; bent.num_frames()] });
    }
    let back = mirror_clip_2d(&rig, &bent, "back");
    let value = |child: &str| back.joint_tracks.iter().find(|t| t.joint_id == joint(child).id).unwrap().values[0];
    assert_eq!((value("shin_L"), value("shin_R")), (0.7, 0.4));
}

/// Taking a flipped bone apart and putting it together again gives the same bone.
#[test]
fn flipped_2d_bones_compose() {
    let parent = |sy: f64, shear: f64| Transform2D { pos: Vec2::new(1.0, 2.0), rot: bonedry_core::Rot2::from_angle(0.7), scale: Vec2::new(2.0, 2.0 * sy), shear: Vec2::new(0.0, shear) };
    let child = Transform2D { pos: Vec2::new(0.3, 0.1), rot: bonedry_core::Rot2::from_angle(0.4), scale: Vec2::new(1.2, 0.8), shear: Vec2::ZERO };
    let near = |a: Vec2, b: Vec2| assert!((a - b).length() < 1e-9, "{a:?} is not {b:?}");
    for (sy, shear) in [(1.0, 0.0), (-1.0, 0.0)] {
        let p = parent(sy, shear);
        let world = p.compose(&child);
        for q in [Vec2::ZERO, Vec2::X, Vec2::Y] {
            near(world.transform_point(q), p.transform_point(child.transform_point(q)));
            near(p.local_of(&world).transform_point(q), child.transform_point(q));
        }
    }
    for shear in [0.0, 0.2] {
        let p = parent(-1.0, shear);
        near(p.inverse().transform_point(p.transform_point(Vec2::new(0.4, 0.9))), Vec2::new(0.4, 0.9));
    }
}

/// The joints of a mirrored clip stand as those of the clip do, and put its bones back where they are.
#[test]
fn a_mirrored_2d_clip_has_the_joint_values_of_the_clip() {
    let rig: Rig2D = build_biped_2d("hero", "side");
    let run = generate_run_cycle_2d(&rig, "run", 0.6, 30.0, 2.5, 1.0);
    let back = mirror_clip_2d(&rig, &run, "back");
    for &t in &run.times {
        let (then, now) = (run.sample_all_links(&rig, t), back.sample_all_links(&rig, t));
        let (a, b) = (bonedry_solve::extract_joint_values_2d(&rig, &then), bonedry_solve::extract_joint_values_2d(&rig, &now));
        for j in &rig.joints {
            let other = rig.link_id(&twin(&rig.links[j.child.0].name)).unwrap_or(j.child);
            let k = rig.joints.iter().find(|k| k.child == other).unwrap();
            assert!((a[&j.id] - b[&k.id]).abs() < 1e-6, "{}: {} in the clip, {} mirrored", j.name, a[&j.id], b[&k.id]);
        }
        let off = |poses: &[Transform2D], q| {
            let again = bonedry_solve::evaluate_fk_2d(&rig, Some(poses[rig.root.0]), q);
            poses.iter().zip(&again).map(|(p, r)| p.transform_point(Vec2::new(0.1, 0.02)).distance(r.transform_point(Vec2::new(0.1, 0.02)))).fold(0.0, f64::max)
        };
        assert!(off(&now, &b) < off(&then, &a) + 1e-6, "{} m off", off(&now, &b));
    }
}

#[test]
fn a_mirrored_2d_clip_brings_the_other_arm_to_the_front() {
    let rig: Rig2D = build_biped_2d("hero", "side");
    let id = |name: &str| rig.link_id(name).unwrap();
    let mut run = generate_run_cycle_2d(&rig, "run", 0.6, 30.0, 2.5, 1.0);
    run.draw_order_events.push(bonedry_core::DrawOrderEvent2D { time: 0.2, order: vec![id("torso"), id("forearm_R")] });
    assert_eq!(mirror_clip_2d(&rig, &run, "back").draw_order_events[0].order, [id("torso"), id("forearm_L")]);
}

#[test]
fn a_wind_without_gusts_bends_and_holds_still() {
    let still = |angles: &[f64]| angles.iter().all(|a| (a - angles[0]).abs() < 1e-9);
    let rig = bonedry_bind::build_plant_2d("p");
    for looped in [true, false] {
        for (gusts, calm) in [(0.0, true), (0.5, false)] {
            let clip = bonedry_motion::generate_wind_sway_2d(&rig, "w", 2.0, 20.0, looped, 6.0, gusts, 1.0);
            assert_eq!(clip.link_tracks.iter().all(|t| still(&t.angles)), calm, "{gusts} gusts a second, loop={looped}");
        }
    }
    let solid = biped();
    for (gusts, calm) in [(0.0, true), (0.5, false)] {
        let cfg = bonedry_motion::WindSwayConfig { gust_hz: gusts, ..Default::default() };
        let clip = bonedry_motion::generate_wind_sway(&solid, "w", 2.0, 20.0, true, &cfg);
        assert_eq!(clip.link_tracks.iter().all(|t| t.rotations.iter().all(|q| q.dot(t.rotations[0]).abs() > 1.0 - 1e-12)), calm, "{gusts} gusts a second");
    }
}

#[test]
fn every_clip_of_a_pack_is_mirrored() {
    let (solid, flat) = (biped(), build_biped_2d("hero", "side"));
    let mut pack = generate_swing_attack_3d(&solid, "a", 0.6, 30.0, "right", 30.0, 0.24);
    let second = generate_swing_attack_3d(&solid, "b", 0.6, 30.0, "left", 60.0, 0.24);
    pack.packed_clips.push(second.clone());
    let (got, want) = (mirror_clip_3d(&solid, &pack, "m"), mirror_clip_3d(&solid, &second, "b"));
    assert_eq!((got.packed_clips.len(), &*got.packed_clips[0].name), (1, "b"));
    for (a, b) in got.packed_clips[0].link_tracks.iter().zip(&want.link_tracks) {
        assert!(a.positions.iter().zip(&b.positions).all(|(p, q)| p.distance(*q) < 1e-9), "3D: {}", a.link_name);
    }
    let mut pack = generate_swing_attack_2d(&flat, "a", 0.6, 30.0, "right", 30.0, 0.24);
    let second = generate_swing_attack_2d(&flat, "b", 0.6, 30.0, "left", 60.0, 0.24);
    pack.packed_clips.push(second.clone());
    let (got, want) = (mirror_clip_2d(&flat, &pack, "m"), mirror_clip_2d(&flat, &second, "b"));
    for (a, b) in got.packed_clips[0].link_tracks.iter().zip(&want.link_tracks) {
        assert!(a.positions.iter().zip(&b.positions).all(|(p, q)| p.distance(*q) < 1e-9), "2D: {}", a.link_name);
    }
}
