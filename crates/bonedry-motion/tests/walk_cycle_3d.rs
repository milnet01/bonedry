//! walk_cycle / run_cycle on a figure laid out like Vestige's RiggedFigure: faces -Y,
//! has hands and toes, and its feet carry the foot_L / foot_R tags (BONEDRY-0015, 0017).

use bonedry_core::{AnimEvent, Clip, EquippedProp3D, JointKind, LinkId, LinkTrack, Quat, RigGraph, Transform, TriMesh, Vec3};
use bonedry_lint::{lint_rig_and_clip, LintConfig};
use bonedry_motion::{
    apply_additive_layer_3d, apply_foot_lock_3d, build_humanoid_balance_rig, apply_hitstop_3d, apply_look_at_3d, generate_crouch_walk_3d, generate_dodge_roll_3d, generate_hit_react_3d, generate_idle_breathe_3d, generate_jump_arc_3d, generate_run_cycle_3d,
    generate_swing_attack_3d, generate_strafe_pack_3d, apply_two_hand_grip_3d, generate_walk_cycle, mirror_clip_3d, StrideWheelConfig,
};

const FWD: Vec3 = Vec3 { x: 0.0, y: -1.0, z: 0.0 };

fn figure() -> RigGraph {
    let mut r = RigGraph::new("figure");
    let v = Vec3::new;
    let mut b = |name: &str, parent: Option<&str>, h: Vec3, t: Vec3, tag: &str| {
        let p = parent.map(|n| r.link_id(n).expect("parent bone"));
        r.add_bone_world(name, p, h, t, Some(tag.to_string()));
    };
    b("hips", None, v(0.0, 0.0, 0.686), v(0.0, 0.013, 0.857), "spine");
    b("spine", Some("hips"), v(0.0, 0.013, 0.857), v(0.0, 0.01, 1.075), "spine");
    b("chest", Some("spine"), v(0.0, 0.01, 1.075), v(0.0, -0.0005, 1.1265), "spine");
    for (s, x) in [("L", 1.0), ("R", -1.0)] {
        let ua = format!("upperarm_{s}");
        let fa = format!("forearm_{s}");
        let arm = format!("arm_{s}");
        b(&ua, Some("chest"), v(0.088 * x, 0.01, 1.074), v(0.306 * x, 0.023, 0.964), &arm);
        b(&fa, Some(&ua), v(0.306 * x, 0.023, 0.964), v(0.447 * x, -0.065, 0.8816), &arm);
        b(&format!("hand_{s}"), Some(&fa), v(0.447 * x, -0.065, 0.8816), v(0.589 * x, -0.1, 0.8), &arm);
        let th = format!("thigh_{s}");
        let sh = format!("shin_{s}");
        let ft = format!("foot_{s}");
        let leg = format!("leg_{s}");
        b(&th, Some("hips"), v(0.068 * x, -0.001, 0.614), v(0.0771 * x, -0.058, 0.3542), &leg);
        b(&sh, Some(&th), v(0.0771 * x, -0.058, 0.3542), v(0.0785 * x, 0.002, 0.085), &leg);
        b(&ft, Some(&sh), v(0.0785 * x, 0.002, 0.085), v(0.0796 * x, -0.0325, 0.022), &ft);
        b(&format!("toe_{s}"), Some(&ft), v(0.0796 * x, -0.0325, 0.022), v(0.08 * x, -0.19, 0.0), &format!("toe_{s}"));
    }
    r
}

fn walk(rig: &RigGraph) -> Clip {
    let cfg = StrideWheelConfig { stride_length_m: 0.5, speed_mps: 0.6, forward: FWD, ..StrideWheelConfig::default() };
    generate_walk_cycle(rig, "walk", 120.0, &cfg)
}

fn run(rig: &RigGraph) -> Clip {
    generate_run_cycle_3d(rig, "run", 120.0, 2.5, 1.0, FWD)
}

/// A stride longer than the legs can take.
fn long_run(rig: &RigGraph) -> Clip {
    generate_run_cycle_3d(rig, "long_run", 120.0, 2.5, 1.6, FWD)
}

/// How far the knee sits in front of the hip-ankle line; 0 for a straight leg.
fn knee_bend_forward(hip: Vec3, knee: Vec3, ankle: Vec3) -> f64 {
    let along = (ankle - hip).normalize_or_zero();
    let v = knee - hip;
    (v - along * v.dot(along)).dot(FWD)
}

fn pos(c: &Clip, rig: &RigGraph, name: &str, k: usize) -> Vec3 {
    c.link_tracks[rig.link_id(name).unwrap().0].positions[k]
}

/// Every bone keeps its length: no joint drifts away from its parent.
#[test]
fn walk_and_run_keep_every_bone_length() {
    let rig = figure();
    for clip in [walk(&rig), run(&rig)] {
        for j in &rig.joints {
            let rest = (rig.links[j.child.0].rest_world.pos - rig.links[j.parent.0].rest_world.pos).length();
            for k in 0..clip.num_frames() {
                let d = (clip.link_tracks[j.child.0].positions[k] - clip.link_tracks[j.parent.0].positions[k]).length();
                assert!(
                    (d - rest).abs() < 1e-3,
                    "{}: {} -> {} is {d:.3} m at frame {k}, rest {rest:.3}",
                    clip.name, rig.links[j.parent.0].name, rig.links[j.child.0].name
                );
            }
        }
    }
}

/// Pinning a foot to the ground takes along what hangs from the leg: the toe and any twist bone stay
/// as they rest on their own bone (BONEDRY-0019). A toe with no frames is left alone.
#[test]
fn a_pinned_leg_keeps_what_hangs_from_it() {
    let mut rig = figure();
    let mut pairs = vec![("foot_L", "toe_L"), ("foot_R", "toe_R")];
    for (bone, twist) in [("thigh_L", "thigh_twist"), ("shin_L", "shin_twist")] {
        let (id, head) = (rig.link_id(bone), rig.links[rig.link_id(bone).unwrap().0].rest_world.pos);
        let at = head + Vec3::new(0.02, 0.01, -0.1);
        rig.add_bone_world(twist, id, at, at + Vec3::new(0.0, 0.0, -0.05), None);
        pairs.push((bone, twist));
    }
    let clips = [
        generate_idle_breathe_3d(&rig, "idle", 2.0, 30.0, 1.0),
        generate_swing_attack_3d(&rig, "swing", 0.8, 30.0, "right", 30.0, 0.24),
        generate_hit_react_3d(&rig, "hit", 0.5, 30.0, FWD, 1.0),
    ];
    for clip in &clips {
        for (bone, hangs) in &pairs {
            let [bone, on] = [bone, hangs].map(|n| rig.link_id(n).unwrap().0);
            let rest = rig.links[bone].rest_world.inverse_rigid().compose(&rig.links[on].rest_world);
            let pose = |i: usize, k: usize| Transform {
                pos: clip.link_tracks[i].positions[k],
                rot: clip.link_tracks[i].rotations[k],
                scale: rest.scale,
            };
            let (mut off, mut turn) = (0.0_f64, 1.0_f64);
            for k in 0..clip.num_frames() {
                let now = pose(bone, k).inverse_rigid().compose(&pose(on, k));
                off = off.max((now.pos - rest.pos).length());
                turn = turn.min(now.rot.conjugate().mul(rest.rot).w.abs());
            }
            // Smoothing between the two pins moves a twist bone up to 1 mm along its turning bone.
            let limit = if rig.links[on].name.starts_with("toe") { 1e-4 } else { 0.002 };
            assert!(off < limit, "{}: {} is {off:.4} m from its place on its bone", clip.name, rig.links[on].name);
            assert!(turn > 1.0 - 1e-5, "{}: {} is turned on its bone", clip.name, rig.links[on].name);
        }
    }
    let mut short = clips[0].clone();
    let toe = rig.link_id("toe_L").unwrap().0;
    short.link_tracks[toe].positions.clear();
    apply_foot_lock_3d(&rig, &mut short, 0.12);
}

/// The feet step along the way the figure faces, and the knees bend forward.
#[test]
fn walk_and_run_step_along_forward() {
    let rig = figure();
    let left = Vec3::Z.cross(FWD);
    for clip in [walk(&rig), run(&rig)] {
        let n = clip.num_frames();
        let along: Vec<f64> = (0..n).map(|k| pos(&clip, &rig, "foot_L", k).dot(FWD)).collect();
        let side: Vec<f64> = (0..n).map(|k| pos(&clip, &rig, "foot_L", k).dot(left)).collect();
        let span = |v: &[f64]| v.iter().cloned().fold(f64::MIN, f64::max) - v.iter().cloned().fold(f64::MAX, f64::min);
        assert!(span(&along) > 0.2, "{}: ankle travels {:.3} m forward", clip.name, span(&along));
        assert!(span(&side) < 0.02, "{}: ankle travels {:.3} m sideways", clip.name, span(&side));
        for k in 0..n {
            let hip = pos(&clip, &rig, "thigh_L", k);
            let knee = pos(&clip, &rig, "shin_L", k);
            let ankle = pos(&clip, &rig, "foot_L", k);
            assert!(knee_bend_forward(hip, knee, ankle) > 0.0, "{}: knee bends backward at frame {k}", clip.name);
        }
    }
}

/// The foot-slide lint cancels travel along the clip's own forward, not +X.
#[test]
fn walk_and_run_facing_minus_y_pass_foot_slide_lint() {
    let rig = figure();
    for clip in [walk(&rig), run(&rig)] {
        let rep = lint_rig_and_clip(&rig, Some(&clip), &LintConfig { check_swept_collision: false, ..LintConfig::default() }, &[]);
        assert!(!rep.issues.iter().any(|i| i.code == "FOOT_SLIDE"), "{}:\n{}", clip.name, rep.format_compact());
    }
}

/// Too long a stride must not drag the hips to the ground and flip the knees backward.
#[test]
fn long_stride_keeps_hips_up_and_knees_forward() {
    let rig = figure();
    let clip = long_run(&rig);
    let rest = |n: &str| rig.links[rig.link_id(n).unwrap().0].rest_world.pos;
    let leg = (rest("shin_L") - rest("thigh_L")).length() + (rest("foot_L") - rest("shin_L")).length();
    for k in 0..clip.num_frames() {
        let hip = pos(&clip, &rig, "thigh_L", k);
        assert!(rest("thigh_L").z - hip.z < 0.45 * leg, "hips {:.3} m below rest at frame {k}", rest("thigh_L").z - hip.z);
        let knee = pos(&clip, &rig, "shin_L", k);
        let ankle = pos(&clip, &rig, "foot_L", k);
        assert!(knee_bend_forward(hip, knee, ankle) > -1e-6, "knee bends backward at frame {k}");
    }
    // 8.2 degrees per step measured; the uncapped drop flipped knees at 70-170.
    assert_leg_turns_under(&rig, &clip, 30.0);
}

/// No leg is pulled straight: near full extension the knee snaps (BONEDRY-0017).
#[test]
fn walk_and_run_never_pull_a_leg_straight() {
    let rig = figure();
    for clip in [walk(&rig), run(&rig)] {
        for s in ["L", "R"] {
            let rest = |n: &str| rig.links[rig.link_id(n).unwrap().0].rest_world.pos;
            let (th, sh, ft) = (format!("thigh_{s}"), format!("shin_{s}"), format!("foot_{s}"));
            let full = (rest(&sh) - rest(&th)).length() + (rest(&ft) - rest(&sh)).length();
            for k in 0..clip.num_frames() {
                let reach = (pos(&clip, &rig, &ft, k) - pos(&clip, &rig, &th, k)).length() / full;
                assert!(reach < 0.951, "{}: leg {s} at {reach:.3} of full length at frame {k}", clip.name);
            }
        }
    }
}

/// Largest turn of any leg joint in one 1/120 s step stays under `limit` degrees.
fn assert_leg_turns_under(rig: &RigGraph, clip: &Clip, limit: f64) {
    for name in ["thigh_L", "shin_L", "foot_L", "thigh_R", "shin_R", "foot_R"] {
        let rots = &clip.link_tracks[rig.link_id(name).unwrap().0].rotations;
        for k in 1..rots.len() {
            let deg = rots[k].angle_between(rots[k - 1]).to_degrees();
            assert!(deg < limit, "{}: {name} turns {deg:.1} deg at frame {k}", clip.name);
        }
    }
}

#[test]
fn walk_has_no_knee_snap() {
    let rig = figure();
    assert_leg_turns_under(&rig, &walk(&rig), 10.0);
}

/// A run has flight: for part of each stride both feet are off the ground, each foot is
/// down well under half the cycle, and the hips stay near standing height (BONEDRY-0018).
#[test]
fn run_has_flight_and_stays_upright() {
    let rig = figure();
    let clip = run(&rig);
    let n = clip.num_frames();
    let z = |name: &str| -> Vec<f64> { (0..n).map(|k| pos(&clip, &rig, name, k).z).collect() };
    let (zl, zr) = (z("foot_L"), z("foot_R"));
    let ground = zl.iter().chain(zr.iter()).cloned().fold(f64::MAX, f64::min);
    let down = |v: f64| v < ground + 0.002;
    let planted = zl.iter().filter(|&&v| down(v)).count() as f64 / n as f64;
    let flight = (0..n).filter(|&k| !down(zl[k]) && !down(zr[k])).count() as f64 / n as f64;
    eprintln!("run: foot_L planted {:.0}% of frames, both feet up {:.0}%", 100.0 * planted, 100.0 * flight);
    assert!(planted < 0.42, "foot_L planted {:.0}% of the cycle", 100.0 * planted);
    assert!(flight > 0.15, "both feet up only {:.0}% of the cycle", 100.0 * flight);
    // Some drop is unavoidable: this leg is already at 97.6% reach standing. Measured 19%.
    let rest = |n: &str| rig.links[rig.link_id(n).unwrap().0].rest_world.pos;
    let leg = (rest("shin_L") - rest("thigh_L")).length() + (rest("foot_L") - rest("shin_L")).length();
    let low = (0..n).map(|k| pos(&clip, &rig, "hips", k).z).fold(f64::MAX, f64::min);
    let sink = (rest("hips").z - low) / leg;
    eprintln!("run: hips lowest {low:.3} m, {:.0}% of leg length below standing", 100.0 * sink);
    assert!(sink < 0.22, "hips sink {:.0}% of leg length below standing", 100.0 * sink);
}

/// Each footstep event fires on the frame its foot lands, once per foot, in time order.
fn assert_footsteps_on_landing(rig: &RigGraph, clip: &Clip, prefix: &str) {
    let n = clip.num_frames();
    for s in ["L", "R"] {
        let z: Vec<f64> = (0..n).map(|k| pos(clip, rig, &format!("foot_{s}"), k).z).collect();
        let ground = z.iter().cloned().fold(f64::MAX, f64::min);
        let down = |k: usize| z[k] < ground + 1e-4;
        // The first frame on the ground after one in the air, wrapping round the loop.
        let lands = (0..n - 1).find(|&k| down(k) && !down((k + n - 2) % (n - 1))).expect("foot lands");
        let evs: Vec<_> = clip.events.iter().filter(|e| e.name == format!("{prefix}_{s}")).collect();
        assert_eq!(evs.len(), 1, "{}: {prefix}_{s} events", clip.name);
        let dt = (evs[0].time - clip.times[lands]).abs();
        let dt = dt.min(clip.duration - dt);
        assert!(
            dt <= 1.0 / 120.0 + 1e-9,
            "{}: {prefix}_{s} at {:.3} s, foot lands at {:.3} s", clip.name, evs[0].time, clip.times[lands]
        );
    }
    assert_eq!(clip.events.len(), 2, "{}: events besides the two footsteps", clip.name);
    assert!(clip.events[0].time <= clip.events[1].time, "{}: events out of time order", clip.name);
}

#[test]
fn run_footsteps_fire_when_the_foot_lands() {
    let rig = figure();
    let clip = run(&rig);
    assert_footsteps_on_landing(&rig, &clip, "footstep");
    assert!(clip.events.iter().all(|e| e.value.as_deref() == Some("run")));
}

#[test]
fn walk_footsteps_fire_when_the_foot_lands() {
    let rig = figure();
    let clip = walk(&rig);
    assert_footsteps_on_landing(&rig, &clip, "footstep");
    assert!(clip.events.iter().all(|e| e.value.as_deref() == Some("walk")));
}

#[test]
fn strafe_footsteps_fire_when_the_foot_lands() {
    let rig = figure();
    let pack = generate_strafe_pack_3d(&rig, "strafe", 120.0, 0.8, 0.5, true);
    assert_eq!(pack.all_clips().len(), 8);
    for clip in pack.all_clips() {
        assert_footsteps_on_landing(&rig, clip, "footstep");
    }
}

#[test]
fn crouch_footsteps_fire_when_the_foot_lands() {
    let rig = figure();
    assert_footsteps_on_landing(&rig, &generate_crouch_walk_3d(&rig, "crouch", 120.0, 0.6, 0.5), "footstep_stealth");
}

/// The heel can lift without the toe sliding or the foot snapping as it leaves the ground.
#[test]
fn crouch_walk_rolls_smoothly_on_planted_toes() {
    let rig = build_humanoid_balance_rig("parts");
    let clip = generate_crouch_walk_3d(&rig, "crouch", 120.0, 0.8, 0.6);
    for side in ["L", "R"] {
        let foot = &rig.links[rig.link_id(&format!("foot_{side}")).unwrap().0];
        let track = &clip.link_tracks[foot.id.0];
        let bounds = foot.mesh.as_ref().unwrap().aabb();
        let at = |k: usize, x| track.positions[k] + track.rotations[k].rotate_vec3(Vec3::new(x, 0.0, bounds.min.z));
        let lands = clip.events.iter().find(|e| e.name == format!("footstep_stealth_{side}")).unwrap().time;
        let planted = |k: usize| (clip.times[k] - lands).rem_euclid(clip.duration) < clip.duration * 0.5;
        let mut heel = 0.0_f64;
        for k in 0..clip.num_frames() {
            let prev = (k + clip.num_frames() - 1) % clip.num_frames();
            let turn = track.rotations[k].angle_between(track.rotations[prev]).to_degrees();
            // The first and last frames are the same instant. At lift-off a stance-only pivot jumps over 17 degrees.
            let limit = if k == 0 { 1e-5 } else { 5.0 };
            assert!(turn < limit, "foot_{side} turns {turn:.6} degrees at frame {k}");
            let toe = at(k, bounds.max.x);
            assert!(toe.z >= -1e-6, "toe_{side} below ground at {toe:?} at frame {k}");
            if planted(k) {
                heel = heel.max(at(k, bounds.min.x).z);
                assert!(toe.z.abs() < 1e-6, "planted toe_{side} at {toe:?} at frame {k}");
                if k > 0 && planted(prev) {
                    let v = (toe - at(prev, bounds.max.x)) / (clip.times[k] - clip.times[prev]);
                    assert!((v + clip.in_place_velocity()).length() < 1e-6, "planted toe_{side} moves at {v:?} at frame {k}");
                }
            }
        }
        assert!(heel > 1e-3, "heel_{side} rose only {heel:.6} m during stance");
    }
}

/// A leg that never steps gets no event: here the right leg has no `leg_R` tag.
#[test]
fn an_untagged_leg_gets_no_footstep() {
    let mut rig = figure();
    for l in &mut rig.links {
        l.tags.retain(|t| t != "leg_R");
    }
    let names: Vec<_> = walk(&rig).events.into_iter().map(|e| e.name).collect();
    assert_eq!(names, ["footstep_L"]);
}

/// Mirroring swaps the feet, so it swaps the footstep names too.
#[test]
fn mirrored_footsteps_name_the_foot_that_lands() {
    let rig = figure();
    assert_footsteps_on_landing(&rig, &mirror_clip_3d(&rig, &run(&rig), "run_m"), "footstep");
}

/// Bounds the run's mid-swing thigh whip (BONEDRY-0018); the straight-leg lock itself is
/// `walk_and_run_never_pull_a_leg_straight`'s.
#[test]
fn run_leg_turn_is_bounded() {
    let rig = figure();
    assert_leg_turns_under(&rig, &run(&rig), 12.0);
}

fn names(clip: &Clip) -> Vec<&str> {
    clip.events.iter().map(|e| e.name.as_str()).collect()
}

/// A footstep comes from the clip its foot follows, at the moment that foot lands (BONEDRY-0033).
#[test]
fn a_layered_clip_has_the_footsteps_of_its_own_feet() {
    let rig = figure();
    let (base, mut over) = (run(&rig), walk(&rig));
    over.events.push(AnimEvent { time: over.duration * 0.5, name: "whoosh".into(), value: None });
    let ids = |names: &[&str]| names.iter().map(|n| rig.link_id(n).unwrap()).collect::<Vec<LinkId>>();

    let arms = apply_additive_layer_3d(&rig, &base, &over, &ids(&["upperarm_L", "forearm_L"]), 1.0, "arms");
    assert_eq!(names(&arms), [names(&base), vec!["whoosh"]].concat());
    assert!((arms.events[2].time - base.duration * 0.5).abs() < 1e-9, "whoosh at {}", arms.events[2].time);
    assert!(arms.events[..2].iter().all(|e| e.value.as_deref() == Some("run")));

    let all: Vec<LinkId> = rig.links.iter().map(|l| l.id).collect();
    let mut legs = apply_additive_layer_3d(&rig, &base, &over, &all, 1.0, "legs");
    legs.events.retain(|e| e.name != "whoosh");
    assert_footsteps_on_landing(&rig, &legs, "footstep");
    assert!(legs.events.iter().all(|e| e.value.as_deref() == Some("walk")));

    let one = apply_additive_layer_3d(&rig, &base, &over, &ids(&["foot_L"]), 1.0, "one");
    let value = |name: &str| one.events.iter().filter(|e| e.name == name).map(|e| e.value.clone().unwrap()).collect::<Vec<_>>();
    assert_eq!((value("footstep_L"), value("footstep_R")), (vec!["walk".to_string()], vec!["run".to_string()]));

    let faint = apply_additive_layer_3d(&rig, &base, &over, &all, 0.2, "faint");
    assert_eq!(names(&faint), [names(&base), vec!["whoosh"]].concat());
}

/// Freezing on a hit moves the later footsteps and windows along with the poses (BONEDRY-0034).
#[test]
fn hitstop_keeps_footsteps_on_the_landing() {
    let rig = figure();
    let base = run(&rig);
    let first = base.events[0].time;
    for at in [first * 0.5, (first + base.events[1].time) * 0.5] {
        let mut clip = base.clone();
        clip.add_tag("locomotion", Some(0.0), Some(at + 0.1)).unwrap();
        apply_hitstop_3d(&mut clip, at, 9, 0.0);
        let (start, end) = (clip.events[2].time, clip.events[3].time);
        assert!(end - start > 0.07, "held {start}..{end}");
        assert!(clip.events[1].time > base.events[1].time, "the later footstep did not move");
        assert_eq!(clip.tags[0].start, 0.0);
        assert!(clip.tags[0].end > at + 0.11, "the tag ends at {}", clip.tags[0].end);
        clip.events.retain(|e| e.name.starts_with("footstep"));
        assert_footsteps_on_landing(&rig, &clip, "footstep");
    }
}

/// Every joint holds together in every movement that steps, and the feet stand on the ground: for bones, and for
/// parts, which turn about their joints though they are placed by their middles (BONEDRY-0139).
#[test]
fn a_figure_stays_joined_as_it_steps() {
    let mut parts = build_humanoid_balance_rig("parts");
    let mut faults = apart_or_off_the_ground(&parts, Vec3::X);
    let hand = parts.link_id("forearm_L").unwrap().0;
    parts.name = "with a tail".into();
    parts.links[hand].tags = vec!["tail".into()];
    faults.extend(apart_or_off_the_ground(&parts, Vec3::X));
    faults.extend(apart_or_off_the_ground(&figure(), FWD));
    // A knee pad is no part of the limb: the thigh still ends at the knee.
    let mut padded = build_humanoid_balance_rig("with a pad");
    let thigh = padded.link_id("thigh_L").unwrap();
    let mut pad = padded.links[padded.link_id("foot_L").unwrap().0].clone();
    (pad.id, pad.name, pad.tags) = (LinkId(padded.links.len()), "pad".into(), Vec::new());
    pad.rest_world = padded.links[thigh.0].rest_world;
    let (id, at) = (pad.id, pad.rest_world.pos);
    padded.links.push(pad);
    padded.add_joint_world("pad", thigh, id, JointKind::Fixed, at, Vec3::Z, 0.0);
    faults.extend(apart_or_off_the_ground(&padded, Vec3::X));
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}

/// The joints that come apart or bend too far, and the feet that stand above or below the ground, as `rig` steps along.
fn apart_or_off_the_ground(rig: &RigGraph, forward: Vec3) -> Vec<String> {
    let cfg = StrideWheelConfig { forward, ..StrideWheelConfig::default() };
    let mut clips = vec![
        generate_walk_cycle(rig, "walk", 60.0, &cfg),
        generate_run_cycle_3d(rig, "run", 60.0, 2.5, 1.0, forward),
        generate_crouch_walk_3d(rig, "crouch", 60.0, 0.8, 0.6),
    ];
    let mut strafe = generate_strafe_pack_3d(rig, "strafe", 60.0, 1.2, 0.8, true);
    clips.append(&mut strafe.packed_clips);
    clips.push(strafe);
    let mut faults = Vec::new();
    for clip in &clips {
        let frames = 0..clip.num_frames();
        faults.extend(joints_apart(rig, clip, 1e-6));
        let lint = lint_rig_and_clip(rig, Some(clip), &LintConfig { check_swept_collision: false, ..LintConfig::default() }, &[]);
        let bent = lint.issues.iter().filter(|i| i.code == "JOINT_LIMIT_VIOLATION" && i.message.contains("ankle"));
        faults.extend(bent.map(|i| format!("{} {}: {}", rig.name, clip.name, i.message)));
        for foot in ["foot_L", "foot_R"] {
            let low = frames.clone().map(|k| pos(clip, rig, foot, k).z).fold(f64::MAX, f64::min);
            let rest = rig.links[rig.link_id(foot).unwrap().0].rest_world.pos.z;
            if (low - rest).abs() > 1e-3 {
                faults.push(format!("{} {}: {foot} stands at {low:.4} m, not {rest:.4}", rig.name, clip.name));
            }
        }
    }
    faults
}

/// The joints of `clip` that come more than `limit` metres apart.
fn joints_apart(rig: &RigGraph, clip: &Clip, limit: f64) -> Vec<String> {
    let at = |l: LinkId, k: usize, p: Vec3| {
        let t = &clip.link_tracks[l.0];
        Transform { pos: t.positions[k], rot: t.rotations[k], scale: t.scales[k] }.transform_point(p)
    };
    let mut apart = Vec::new();
    for j in &rig.joints {
        let gap = |k| (at(j.parent, k, j.anchor_parent) - at(j.child, k, j.anchor_child)).length();
        let worst = (0..clip.num_frames()).map(gap).fold(0.0, f64::max);
        if worst > limit {
            apart.push(format!("{} {}: {} comes {worst:.6} m apart", rig.name, clip.name, j.name));
        }
    }
    apart
}

/// The movements that turn bones on their joints and then plant the feet keep a figure of parts whole (BONEDRY-0142).
#[test]
fn a_figure_of_parts_stays_joined_as_it_acts() {
    let rig = build_humanoid_balance_rig("parts");
    let mut clips = vec![
        generate_idle_breathe_3d(&rig, "idle", 2.0, 30.0, 1.0),
        generate_swing_attack_3d(&rig, "swing", 0.8, 30.0, "right", 30.0, 0.24),
        generate_hit_react_3d(&rig, "hit", 0.5, 30.0, Vec3::X, 1.0),
        generate_jump_arc_3d(&rig, "jump", 1.0, 30.0, 0.5, 0.5),
        generate_dodge_roll_3d(&rig, "dodge", 0.9, 30.0, Vec3::X, 1.5),
    ];
    let mut look = generate_walk_cycle(&rig, "look", 30.0, &StrideWheelConfig::default());
    apply_look_at_3d(&rig, &mut look, Vec3::new(1.0, 2.0, 1.8), 1.0);
    clips.push(look);
    let all: Vec<LinkId> = rig.links.iter().map(|l| l.id).collect();
    let still = generate_idle_breathe_3d(&rig, "still", 0.8, 30.0, 1.0);
    clips.push(apply_additive_layer_3d(&rig, &still, &clips[1], &all, 0.5, "half a swing"));
    let faults: Vec<_> = clips.iter().flat_map(|c| joints_apart(&rig, c, 1e-3)).collect();
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}

/// The second hand reaches the weapon with its arm whole and its hand on: on a figure of parts, on bones, and on a
/// small figure (BONEDRY-0145).
#[test]
fn a_two_handed_grip_keeps_the_arm_joined() {
    let mut bones = figure();
    for side in ["L", "R"] {
        let arm = bones.link_id(&format!("upperarm_{side}")).unwrap();
        bones.links[arm.0].name = format!("upper_arm_{side}");
    }
    let mut small = bones.clone();
    small.name = "small".into();
    small.scale_by(0.4);
    // The nodes of a loaded model have no tails.
    let mut loaded = small.clone();
    loaded.name = "loaded".into();
    loaded.links.iter_mut().for_each(|l| l.bone_tail_local = None);
    let mut faults = Vec::new();
    for mut rig in [build_humanoid_balance_rig("parts"), bones, small, loaded] {
        let clip = generate_idle_breathe_3d(&rig, "idle", 1.0, 30.0, 1.0);
        let link = |name: &str| rig.link_id(name).unwrap();
        let place = |l: LinkId, k: usize| {
            let t = &clip.link_tracks[l.0];
            Transform::from_pos_rot(t.positions[k], t.rotations[k])
        };
        let (upper, fore, holder) = (link("upper_arm_L"), link("forearm_L"), link("forearm_R"));
        let shoulder = place(upper, 0).transform_point(rig.held_at(upper));
        let elbow = place(fore, 0).transform_point(rig.held_at(fore));
        let ahead = if rig.name == "parts" { Vec3::X } else { FWD };
        let grip = shoulder + (ahead - Vec3::Z) * ((elbow - shoulder).length() * 0.9);
        rig.equipped_props.push(EquippedProp3D {
            name: "staff".into(),
            socket_name: "hand".into(),
            parent: holder,
            local_offset: Vec3::ZERO,
            local_rot: Quat::IDENTITY,
            mesh: std::sync::Arc::new(TriMesh::make_box("staff", 0.02, 0.02, 0.5)),
            base_local: Vec3::ZERO,
            tip_local: Vec3::Z,
            offhand_grip_local: Some(place(holder, 0).inverse_rigid().transform_point(grip)),
        });
        let mut gripped = clip.clone();
        apply_two_hand_grip_3d(&rig, &mut gripped, None, "");
        let arm = |fault: &String| ["shoulder_L", "elbow_L", "upperarm_L", "forearm_L", "hand_L"].iter().any(|j| fault.contains(j));
        faults.extend(joints_apart(&rig, &gripped, 1e-6).into_iter().filter(arm));
        // The hand keeps its turn on the forearm, and the arm turns no further than it must.
        if let Some(hand) = rig.link_id("hand_L") {
            let on_arm = |c: &Clip, k: usize| c.link_tracks[fore.0].rotations[k].conjugate().mul(c.link_tracks[hand.0].rotations[k]);
            let turned = |k: usize| on_arm(&gripped, k).rotate_vec3(Vec3::X).distance(on_arm(&clip, k).rotate_vec3(Vec3::X));
            faults.extend((0..clip.num_frames()).filter(|&k| turned(k) > 1e-6).map(|k| format!("{}: the hand turns on its wrist at frame {k}", rig.name)));
        }
        for l in [upper, fore] {
            let (was, now) = (clip.link_tracks[l.0].rotations[0], gripped.link_tracks[l.0].rotations[0]);
            let along = (rig.far_end(l).unwrap() - rig.held_at(l)).normalize_or_zero();
            let turn = now.mul(was.conjugate());
            let roll = Vec3::new(turn.x, turn.y, turn.z).dot(was.rotate_vec3(along)).abs();
            if roll > 1e-6 {
                faults.push(format!("{}: {} rolls by {roll:.3}", rig.name, rig.links[l.0].name));
            }
        }
        let t = &gripped.link_tracks[fore.0];
        // The hand starts at the wrist. A forearm of parts ends as far below its middle as its joint is above it.
        let wrist = rig.link_id("hand_L").map_or(t.positions[0] + t.rotations[0].rotate_vec3(rig.held_at(fore) * -1.0), |h| gripped.link_tracks[h.0].positions[0]);
        let off = (wrist - grip).length();
        if off > 1e-6 {
            faults.push(format!("{}: the hand is {off:.4} m from the grip", rig.name));
        }
    }
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}

/// A figure on straight legs comes down rather than leave the ground or its feet (BONEDRY-0143).
#[test]
fn idle_lowers_the_body_without_lifting_the_feet() {
    let rig = build_humanoid_balance_rig("parts");
    let clip = generate_idle_breathe_3d(&rig, "idle", 2.0, 30.0, 1.0);
    let body = &clip.link_tracks[rig.root.0].positions;
    let peak = clip.num_frames() / 4;
    let rise = body[peak].z - rig.links[rig.root.0].rest_world.pos.z;
    assert!(rise < -1e-3, "idle pelvis rises {rise:+.6} m above rest at frame {peak}");
    for (k, step) in body.windows(2).enumerate() {
        let dz = (step[1].z - step[0].z).abs();
        let limit = 0.4 * (clip.times[k + 1] - clip.times[k]) + 1e-6;
        assert!(dz <= limit, "idle pelvis moves {dz:.6} m at frame {}, limit {limit:.6} m", k + 1);
    }
    for foot in ["foot_L", "foot_R"] {
        let rest = rig.link_by_name(foot).unwrap().rest_world.pos.z;
        for k in 0..clip.num_frames() {
            let height = pos(&clip, &rig, foot, k).z;
            assert!((height - rest).abs() < 1e-3, "idle {foot} at frame {k}: {height:.6} m, rest {rest:.6} m");
        }
    }
}

#[test]
fn lowering_the_body_keeps_the_swing_foot_on_its_path() {
    let rig = build_humanoid_balance_rig("parts");
    let mut clip = Clip::new("swing foot", 0.4, 20.0, true);
    let shin = rig.link_by_name("shin_R").unwrap();
    let knee = shin.rest_world.transform_point(rig.held_at(shin.id));
    clip.link_tracks = rig.links.iter().map(|link| {
        let rest = link.rest_world;
        let poses: Vec<_> = clip.times.iter().enumerate().map(|(k, &t)| {
            let lift = Vec3::Z * if k == 1 { 0.06 } else { 0.0 };
            let turn = if matches!(link.name.as_str(), "shin_R" | "foot_R") {
                Quat::from_axis_angle(Vec3::Y, 0.85 + 0.1 * (t * std::f64::consts::TAU / clip.duration).sin())
            } else { Quat::IDENTITY };
            (knee + turn.rotate_vec3(rest.pos - knee) + lift, turn.mul(rest.rot))
        }).collect();
        LinkTrack { link_id: link.id, link_name: link.name.clone(), positions: poses.iter().map(|p| p.0).collect(), rotations: poses.iter().map(|p| p.1).collect(), scales: vec![rest.scale; poses.len()] }
    }).collect();
    let before = clip.clone();
    apply_foot_lock_3d(&rig, &mut clip, 0.08);
    let foot = rig.link_id("foot_R").unwrap().0;
    for (k, (&want, &got)) in before.link_tracks[foot].positions.iter().zip(&clip.link_tracks[foot].positions).enumerate() {
        let turn = before.link_tracks[foot].rotations[k].conjugate().mul(clip.link_tracks[foot].rotations[k]);
        assert!((got - want).length() < 1e-6 && turn.w.abs() > 1.0 - 1e-12, "swing foot at frame {k}: {got:?}, wanted {want:?}, rotation difference {turn:?}");
    }
    let faults = joints_apart(&rig, &clip, 1e-6);
    assert!(faults.is_empty(), "{}", faults.join("\n"));
    let drop = |k| pos(&before, &rig, "pelvis", k).z - pos(&clip, &rig, "pelvis", k).z;
    assert!(drop(1) > 0.06, "peak body drop is {:.6} m", drop(1));
    let last = clip.num_frames() - 1;
    assert!((drop(0) - drop(last)).abs() < 1e-9, "body drop across the loop seam: {:.6} to {:.6} m", drop(last), drop(0));
    for k in 1..=last {
        let step = (drop(k) - drop(k - 1)).abs();
        let limit = 0.4 * (clip.times[k] - clip.times[k - 1]) + 1e-9;
        assert!(step <= limit, "body drop changes {step:.6} m at frame {k}, limit {limit:.6} m");
    }
}

/// A foot planted far out to the side does not pull the whole figure to the ground (BONEDRY-0143).
#[test]
fn a_wide_stance_lowers_the_body_only_so_far() {
    let rig = build_humanoid_balance_rig("parts");
    let mut clip = Clip::new("wide", 0.4, 20.0, true);
    let n = clip.num_frames();
    clip.link_tracks = rig.links.iter().map(|link| {
        let out = Vec3::Y * if link.name == "foot_L" { 0.79 } else { 0.0 };
        LinkTrack { link_id: link.id, link_name: link.name.clone(), positions: vec![link.rest_world.pos + out; n], rotations: vec![link.rest_world.rot; n], scales: vec![link.rest_world.scale; n] }
    }).collect();
    let before = pos(&clip, &rig, "pelvis", 0).z;
    apply_foot_lock_3d(&rig, &mut clip, 0.08);
    let drop = before - pos(&clip, &rig, "pelvis", 0).z;
    // To reach that foot the body would have to sink 0.59 m; a leg is 0.83 m long.
    assert!(drop > 0.2 && drop < 0.3, "the body sinks {drop:.3} m");
    let faults = joints_apart(&rig, &clip, 1e-6);
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}

/// Frames that hold one pose go on holding it as the body comes down around them (BONEDRY-0143).
#[test]
fn a_frozen_jump_stays_frozen_as_the_body_comes_down() {
    let rig = build_humanoid_balance_rig("parts");
    let mut clip = generate_jump_arc_3d(&rig, "jump", 1.0, 30.0, 0.15, 0.0);
    apply_hitstop_3d(&mut clip, 0.3333, 6, 0.0);
    apply_foot_lock_3d(&rig, &mut clip, 0.1);
    let still = |k: usize| clip.holds[k] == clip.holds[k - 1];
    let held: Vec<usize> = (1..clip.num_frames()).filter(|&k| still(k)).collect();
    assert!(held.len() >= 5, "{held:?}");
    for k in held {
        let step = (pos(&clip, &rig, "pelvis", k) - pos(&clip, &rig, "pelvis", k - 1)).length();
        assert!(step < 1e-9, "the frozen body moves {step:.4} m at frame {k}");
    }
}

/// Toes that are a part of their own stay flat on the ground as the heel comes up (BONEDRY-0144).
#[test]
fn separate_toes_stay_on_the_ground_under_a_raised_heel() {
    let mut rig = build_humanoid_balance_rig("toes");
    for (side, y) in [("L", 0.10), ("R", -0.10)] {
        let foot = rig.link_id(&format!("foot_{side}")).unwrap();
        let mut toe = rig.links[foot.0].clone();
        (toe.id, toe.name, toe.tags) = (LinkId(rig.links.len()), format!("toe_{side}"), Vec::new());
        toe.mesh = Some(std::sync::Arc::new(TriMesh::make_box("toe", 0.08, 0.09, 0.04)));
        toe.rest_world = Transform::from_pos(Vec3::new(0.14, y, 0.02));
        let id = toe.id;
        rig.links.push(toe);
        rig.add_joint_world(format!("toe_{side}"), foot, id, JointKind::Hinge { axis: Vec3::Y, range: Some((-1.0, 1.0)) }, Vec3::new(0.10, y, 0.02), Vec3::Y, 0.1);
    }
    let clip = generate_crouch_walk_3d(&rig, "crouch", 120.0, 0.75, 0.55);
    let raised = |k: usize| clip.link_tracks[rig.link_id("foot_L").unwrap().0].rotations[k].rotate_vec3(Vec3::X).z;
    assert!((0..clip.num_frames()).map(raised).fold(0.0, f64::min) < -0.1, "the heel never comes up");
    let mut faults = joints_apart(&rig, &clip, 1e-6);
    for toe in ["toe_L", "toe_R"] {
        let t = &clip.link_tracks[rig.link_id(toe).unwrap().0];
        let lands = clip.events.iter().find(|e| e.name == format!("footstep_stealth_{}", &toe[4..])).unwrap().time;
        for k in (0..clip.num_frames()).filter(|&k| (clip.times[k] - lands).rem_euclid(clip.duration) < clip.duration * 0.5) {
            let low = [-0.04, 0.04].map(|x| (t.positions[k] + t.rotations[k].rotate_vec3(Vec3::new(x, 0.0, -0.02))).z).into_iter().fold(f64::MAX, f64::min);
            if low < -1e-6 {
                faults.push(format!("{toe} is {low:.4} m deep at frame {k}"));
            }
        }
    }
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}
