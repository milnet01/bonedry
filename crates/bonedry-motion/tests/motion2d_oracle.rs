use bonedry_bind::{build_biped_2d, build_quadruped_2d};
use bonedry_core::{AnimEvent, Clip2D, LinkId, LinkTrack2D, Rig2D, RootMotionMode, Rot2, SlotSwap2D, Vec2};
use bonedry_lint::{lint_rig_and_clip_2d, LintConfig};
use bonedry_motion::{
    apply_motion_polish_2d, generate_dodge_roll_2d, apply_additive_layer_2d, apply_hitstop_2d, apply_root_motion_2d, apply_squash_stretch_2d, generate_crouch_walk_2d, generate_jump_arc_2d, generate_quadruped_gait_2d, generate_jump_cycle_2d, generate_run_cycle_2d, generate_strafe_pack_2d, generate_walk_cycle_2d,
    mirror_clip_2d, rollout_rig2d_policy, spring_decay_vec2, transition_inertial_quintic_2d, PolicyLayer,
    PolicyMetadata, PolicyMlp, RigRl2DEnv, RigRl2DSpec, WalkCycle2DConfig,
};

#[test]
fn holden_2d_spring_semigroup_invariance() {
    let x0 = Vec2::new(1.4, -0.75);
    let v0 = Vec2::new(-2.1, 3.2);
    let hl = 0.08;
    let total_dt = 0.12;

    let (x_one, v_one) = spring_decay_vec2(x0, v0, hl, total_dt);
    let mut x_sub = x0;
    let mut v_sub = v0;
    for dt in [0.01, 0.03, 0.025, 0.055] {
        let (nx, nv) = spring_decay_vec2(x_sub, v_sub, hl, dt);
        x_sub = nx;
        v_sub = nv;
    }
    assert!(x_one.distance(x_sub) < 1e-11);
    assert!(v_one.distance(v_sub) < 1e-10);
}

#[test]
fn walk_cycle_2d_squash_and_bollo_transition() {
    let rig = build_biped_2d("hero", "side");
    let mut walk = generate_walk_cycle_2d(
        &rig,
        "walk",
        1.0,
        30.0,
        true,
        &WalkCycle2DConfig::default(),
    );
    assert_eq!(walk.num_frames(), 31);

    // Loop closure on pelvis
    let pelvis_tr = walk.link_tracks.iter().find(|t| t.link_name == "pelvis").unwrap();
    assert!(pelvis_tr.positions[0].distance(*pelvis_tr.positions.last().unwrap()) < 1e-3);

    // Area-preserving squash & stretch
    let torso_id = rig.link_id("torso").unwrap();
    apply_squash_stretch_2d(&rig, &mut walk, &[torso_id], 0.15);
    let torso_tr = walk.link_tracks.iter().find(|t| t.link_id == torso_id).unwrap();
    for s in &torso_tr.scales {
        assert!((s.x * s.y - 1.0).abs() < 1e-9, "squash-stretch must conserve 2D area");
    }

    // Bollo quintic transition walk -> jump
    let jump = generate_jump_cycle_2d(&rig, "jump", 0.9, 30.0, 0.6);
    let blended = transition_inertial_quintic_2d(&walk, &jump, "walk_to_jump", 0.25);
    assert!(blended.duration > 1.8);
    assert!(blended.link_tracks.iter().all(|tr| tr.positions.iter().all(|p| p.is_finite())));
}

fn track_2d<'a>(clip: &'a Clip2D, name: &str) -> &'a LinkTrack2D {
    clip.link_tracks.iter().find(|t| t.link_name == name).unwrap()
}

/// Frames of the loop on which a foot is down, meaning within 2 mm of its rest height, which is
/// also the lowest it may go (BONEDRY-0036).
fn frames_down_2d(rig: &Rig2D, clip: &Clip2D, foot: &str) -> Vec<bool> {
    let rest = rig.links[rig.link_id(foot).unwrap().0].rest_world.pos.y;
    let heights = track_2d(clip, foot).positions.iter().map(|p| p.y - rest);
    let down: Vec<bool> = heights
        .map(|h| {
            assert!(h > -0.002, "{}: {foot} sinks {:.3} m into the ground", clip.name, -h);
            h < 0.002
        })
        .collect();
    down[..down.len() - 1].to_vec()
}

/// Every bone starts where the bone above it ends.
fn assert_legs_joined_2d(rig: &Rig2D, clip: &Clip2D) {
    for (upper, lower) in [("thigh_L", "shin_L"), ("shin_L", "foot_L"), ("thigh_R", "shin_R"), ("shin_R", "foot_R")] {
        let len = rig.links[rig.link_id(upper).unwrap().0].bone_length.unwrap();
        let (u, l) = (track_2d(clip, upper), track_2d(clip, lower));
        for k in 0..u.positions.len() {
            let end = u.positions[k] + Vec2::new(u.angles[k].cos(), u.angles[k].sin()) * len;
            let gap = end.distance(l.positions[k]);
            assert!(gap < 1e-6, "{}: {lower} is {gap:.3} m off the end of {upper} on frame {k}", clip.name);
        }
    }
}

/// A walk always has a foot on the ground, and each foot is down for half the cycle.
#[test]
fn walk_and_crouch_2d_keep_the_planted_foot_down() {
    let rig = build_biped_2d("hero", "side");
    let mut clips = Vec::new();
    for stride_m in [0.4, 0.72, 1.0] {
        let cfg = WalkCycle2DConfig { stride_m, ..WalkCycle2DConfig::default() };
        clips.push(generate_walk_cycle_2d(&rig, format!("walk_{stride_m}"), 1.0, 120.0, true, &cfg));
    }
    for stride in [0.35, 0.5, 0.75] {
        clips.push(generate_crouch_walk_2d(&rig, format!("crouch_{stride}"), 1.0, 120.0, 0.8, stride));
    }
    for clip in &clips {
        let (l, r) = (frames_down_2d(&rig, clip, "foot_L"), frames_down_2d(&rig, clip, "foot_R"));
        assert!(l.iter().zip(&r).all(|(l, r)| *l || *r), "{}: both feet in the air", clip.name);
        for down in [&l, &r] {
            let n = down.iter().filter(|d| **d).count();
            assert!((60..=80).contains(&n), "{}: a foot is down {n} of 120 frames", clip.name);
        }
        assert_legs_joined_2d(&rig, clip);
    }
}

/// A foot within 15 mm of the ground moves back at the clip's speed, to 0.2 m/s.
#[test]
fn walk_and_crouch_2d_feet_do_not_slide() {
    let rig = build_biped_2d("hero", "side");
    let mut clips = Vec::new();
    for stride_m in [0.5, 0.68, 0.72] {
        let cfg = WalkCycle2DConfig { stride_m, ..WalkCycle2DConfig::default() };
        for fps in [30.0, 60.0] {
            let name = format!("walk_{stride_m}_{fps}");
            clips.push(generate_walk_cycle_2d(&rig, name, 1.0, fps, true, &cfg));
        }
        clips.push(generate_crouch_walk_2d(&rig, format!("crouch_{stride_m}"), 1.0, 30.0, 0.8, stride_m));
    }
    for clip in &clips {
        for foot in ["foot_L", "foot_R"] {
            let p = &track_2d(clip, foot).positions;
            let low = p.iter().map(|p| p.y).fold(f64::MAX, f64::min) + 0.015;
            for w in p.windows(2).filter(|w| w[0].y <= low && w[1].y <= low) {
                let slide = ((w[1].x - w[0].x) * clip.fps + clip.declared_speed_mps.unwrap()).abs();
                assert!(slide < 0.2, "{}: {foot} slides at {slide:.2} m/s", clip.name);
            }
        }
    }
}

/// The crouch holds the hips well below the walk's at the same stride.
#[test]
fn crouch_walk_2d_is_lower_than_the_walk() {
    let rig = build_biped_2d("hero", "side");
    let cfg = WalkCycle2DConfig { stride_m: 0.5, ..WalkCycle2DConfig::default() };
    let walk = generate_walk_cycle_2d(&rig, "walk", 1.0, 60.0, true, &cfg);
    let crouch = generate_crouch_walk_2d(&rig, "crouch", 1.0, 60.0, 0.8, 0.5);
    let top = |c: &Clip2D| track_2d(c, "pelvis").positions.iter().map(|p| p.y).fold(f64::MIN, f64::max);
    assert!(top(&crouch) < top(&walk) - 0.10, "crouch {:.3} walk {:.3}", top(&crouch), top(&walk));
}

/// The run plants each foot for a quarter of the cycle, leaves the ground between steps, and
/// does not crouch to do it.
#[test]
fn run_2d_plants_each_foot_and_has_a_flight_phase() {
    let rig = build_biped_2d("hero", "side");
    for stride in [0.85, 1.0, 1.25] {
        let run = generate_run_cycle_2d(&rig, format!("run_{stride}"), 0.6, 200.0, 2.5, stride);
        let (l, r) = (frames_down_2d(&rig, &run, "foot_L"), frames_down_2d(&rig, &run, "foot_R"));
        for down in [&l, &r] {
            let n = down.iter().filter(|d| **d).count();
            assert!((30..=54).contains(&n), "{}: a foot is down {n} of 120 frames", run.name);
        }
        let air = l.iter().zip(&r).filter(|(l, r)| !**l && !**r).count();
        assert!(air >= 24, "{}: both feet up on only {air} of 120 frames", run.name);
        let hips = track_2d(&run, "pelvis").positions.iter().map(|p| p.y).fold(f64::MAX, f64::min);
        assert!(hips > 0.84 - 0.20, "{}: hips down to {hips:.3} m of 0.84 standing", run.name);
        assert_legs_joined_2d(&rig, &run);
    }
}

/// The body tips the way the figure travels, +X, on every frame of all three gaits (BONEDRY-0037).
#[test]
fn walk_run_and_crouch_2d_lean_forwards() {
    let rig = build_biped_2d("hero", "side");
    let gaits = [
        generate_walk_cycle_2d(&rig, "walk", 1.0, 30.0, true, &WalkCycle2DConfig::default()),
        generate_run_cycle_2d(&rig, "run", 0.6, 30.0, 2.5, 1.0),
        generate_crouch_walk_2d(&rig, "crouch", 1.0, 30.0, 0.8, 0.5),
    ];
    for clip in &gaits {
        let (hips, head) = (track_2d(clip, "pelvis"), track_2d(clip, "head"));
        for (k, (p, h)) in hips.positions.iter().zip(&head.positions).enumerate() {
            assert!(h.x > p.x, "{}: head {:.3} m behind the hips on frame {k}", clip.name, p.x - h.x);
        }
    }
}

/// A quadruped's four legs stay in one piece, hang from the body, reach the ground each step and
/// never go through it (BONEDRY-0038).
#[test]
fn walk_run_and_crouch_2d_keep_quadruped_legs_joined_and_planted() {
    let dog = build_quadruped_2d("dog");
    let rest = |name: &str| dog.links[dog.link_id(name).unwrap().0].rest_world;
    let len = |name: &str| dog.links[dog.link_id(name).unwrap().0].bone_length.unwrap();
    let cfg = WalkCycle2DConfig { stride_m: 0.5, ..WalkCycle2DConfig::default() };
    let clips = [
        generate_walk_cycle_2d(&dog, "walk", 1.0, 120.0, true, &cfg),
        generate_run_cycle_2d(&dog, "run", 0.6, 200.0, 2.5, 0.85),
        generate_crouch_walk_2d(&dog, "crouch", 1.0, 120.0, 0.8, 0.5),
    ];
    for clip in &clips {
        for (body, thigh, shin) in [
            ("pelvis", "thigh_BL", "shin_BL"),
            ("pelvis", "thigh_BR", "shin_BR"),
            ("chest", "thigh_FL", "shin_FL"),
            ("chest", "thigh_FR", "shin_FR"),
        ] {
            let (b, t, s) = (track_2d(clip, body), track_2d(clip, thigh), track_2d(clip, shin));
            let along = |tr: &LinkTrack2D, k: usize, len: f64| {
                tr.positions[k] + Vec2::new(tr.angles[k].cos(), tr.angles[k].sin()) * len
            };
            let paw_rest = dog.bone_segment_world(dog.link_id(shin).unwrap()).1.y;
            let frames = t.positions.len();
            let mut down = 0;
            let mut planted_at: Option<f64> = None;
            for k in 0..frames {
                let hip = b.positions[k]
                    + Rot2::from_angle(b.angles[k] - rest(body).rot.angle())
                        .rotate(rest(thigh).pos - rest(body).pos);
                let hip_gap = hip.distance(t.positions[k]);
                assert!(hip_gap < 1e-6, "{}: {thigh} is {hip_gap:.3} m off the {body} on frame {k}", clip.name);
                let knee_gap = along(t, k, len(thigh)).distance(s.positions[k]);
                assert!(knee_gap < 1e-6, "{}: {shin} is {knee_gap:.3} m off {thigh} on frame {k}", clip.name);
                let paw = along(s, k, len(shin));
                let height = paw.y - paw_rest;
                assert!(height > -0.002, "{}: {shin} sinks {:.3} m into the ground", clip.name, -height);
                down += usize::from(height < 0.002);
                if let Some(x) = planted_at.filter(|_| height < 0.002) {
                    let slide = ((paw.x - x) * clip.fps + clip.declared_speed_mps.unwrap()).abs();
                    assert!(slide < 0.2, "{}: {shin} slides at {slide:.2} m/s on frame {k}", clip.name);
                }
                planted_at = (height < 0.002).then_some(paw.x);
                let knee = s.positions[k].y;
                assert!(knee > 0.034, "{}: the {shin} knee is {knee:.3} m up on frame {k}, inside its own radius", clip.name);
            }
            // The run is down for a quarter of the cycle at most, less where its stride outreaches the legs.
            let least = if clip.name == "run" { frames / 10 } else { frames * 2 / 5 };
            assert!(down >= least, "{}: {shin} is down {down} of {frames} frames", clip.name);
        }
    }
    let steps = clips[1].events.iter().filter(|e| e.name.starts_with("footstep_")).count();
    assert_eq!(steps, 2, "the run's footstep events are the hind feet's");
}

/// Paw bones below the front shins stay on them, and flat while planted.
#[test]
fn walk_2d_keeps_separate_front_paws_flat() {
    let mut dog = build_quadruped_2d("dog");
    let shin = dog.link_id("shin_FL").unwrap();
    let ankle = dog.bone_segment_world(shin).1;
    dog.add_bone_world("paw_FL", Some(shin), ankle, ankle + Vec2::new(0.08, 0.0), 0, None);
    let len = dog.links[shin.0].bone_length.unwrap();
    let cfg = WalkCycle2DConfig { stride_m: 0.5, ..WalkCycle2DConfig::default() };
    let walk = generate_walk_cycle_2d(&dog, "walk", 1.0, 60.0, true, &cfg);
    let (s, p) = (track_2d(&walk, "shin_FL"), track_2d(&walk, "paw_FL"));
    for k in 0..p.positions.len() {
        let end = s.positions[k] + Vec2::new(s.angles[k].cos(), s.angles[k].sin()) * len;
        assert!(end.distance(p.positions[k]) < 1e-6, "paw leaves the shin on frame {k}");
        if p.positions[k].y < ankle.y + 0.002 {
            assert!(p.angles[k].abs() < 0.02, "paw tips {:.2} rad on frame {k}", p.angles[k]);
        }
    }
}

/// A rig with no legs stays where it is.
#[test]
fn hip_drop_2d_leaves_legless_rigs_alone() {
    let mut worm = Rig2D::new("worm");
    worm.add_bone_world("body", None, Vec2::new(0.0, 0.1), Vec2::new(0.5, 0.1), 0, Some("pelvis".into()));
    let crouch = generate_crouch_walk_2d(&worm, "crouch", 1.0, 30.0, 0.8, 0.5);
    assert!(track_2d(&crouch, "body").positions.iter().all(|p| p.y > 0.08));
}

/// A link the walk does not animate itself, such as a held weapon, stays fixed to its parent.
#[test]
fn walk_2d_carries_links_it_does_not_animate() {
    let mut rig = build_biped_2d("hero", "side");
    let hand = rig.link_id("forearm_R").unwrap();
    let from = rig.bone_segment_world(hand).1;
    rig.add_bone_world("sword", Some(hand), from, from + Vec2::new(0.5, 0.0), 7, None);
    let len = rig.links[hand.0].bone_length.unwrap();
    let walk = generate_walk_cycle_2d(&rig, "walk", 1.0, 30.0, true, &WalkCycle2DConfig::default());
    let (h, s) = (track_2d(&walk, "forearm_R"), track_2d(&walk, "sword"));
    for k in 0..h.positions.len() {
        let end = h.positions[k] + Vec2::new(h.angles[k].cos(), h.angles[k].sin()) * len;
        assert!(end.distance(s.positions[k]) < 1e-6, "sword leaves the hand on frame {k}");
    }
}

/// Each foot has one footstep event, and it fires as that foot comes down: on the ground
/// then, in the air 50 ms before (BONEDRY-0024).
fn assert_footsteps_on_landing_2d(clip: &Clip2D) {
    for s in ["L", "R"] {
        let foot = format!("foot_{s}");
        let track = clip.link_tracks.iter().find(|t| t.link_name == foot).unwrap();
        let ground = track.positions.iter().map(|p| p.y).fold(f64::MAX, f64::min);
        // Height above the ground at a time, wrapping round the loop.
        let height = |t: f64| {
            let k = (t.rem_euclid(clip.duration) * clip.fps).round() as usize;
            track.positions[k].y - ground
        };
        let evs: Vec<_> = clip.events.iter().filter(|e| e.name == format!("footstep_{s}")).collect();
        assert_eq!(evs.len(), 1, "{}: footstep_{s} events", clip.name);
        let (at, before) = (height(evs[0].time), height(evs[0].time - 0.05));
        assert!(at < 0.005, "{}: {foot} is {at:.3} m up at footstep_{s}", clip.name);
        assert!(before > 0.015, "{}: {foot} was already down before footstep_{s} ({before:.3} m)", clip.name);
    }
    assert_eq!(clip.events.len(), 2, "{}: events besides the two footsteps", clip.name);
    assert!(clip.events[0].time <= clip.events[1].time, "{}: events out of time order", clip.name);
}

#[test]
fn run_2d_footsteps_fire_when_the_foot_lands() {
    let rig = build_biped_2d("hero", "side");
    for stride in [0.85, 1.0, 1.25] {
        let run = generate_run_cycle_2d(&rig, format!("run_{stride}"), 0.6, 120.0, 2.5, stride);
        assert_footsteps_on_landing_2d(&run);
        assert!(run.events.iter().all(|e| e.value.as_deref() == Some("run")));
    }
}

/// Mirroring swaps the feet, so it swaps the footstep names too.
#[test]
fn mirrored_2d_footsteps_name_the_foot_that_lands() {
    let rig = build_biped_2d("hero", "side");
    let run = generate_run_cycle_2d(&rig, "run", 0.6, 120.0, 2.5, 1.0);
    assert_footsteps_on_landing_2d(&mirror_clip_2d(&rig, &run, "run_m"));
}

#[test]
fn rig_rl_2d_env_and_pure_rust_mlp_rollout() {
    let mut rig = Rig2D::new("rl_arm_2d");
    let b0 = rig.add_bone_world("base", None, Vec2::ZERO, Vec2::new(0.0, 0.1), 0, None);
    let b1 = rig.add_bone_world("l1", Some(b0), Vec2::new(0.0, 0.1), Vec2::new(0.4, 0.1), 0, None);
    let b2 = rig.add_bone_world("l2", Some(b1), Vec2::new(0.4, 0.1), Vec2::new(0.8, 0.1), 0, None);

    let spec = RigRl2DSpec::from_rig(&rig, Some(b2));
    assert_eq!(spec.act_dim(), 2);
    let mut env = RigRl2DEnv::new(spec.clone(), 42);
    let mut obs = vec![0.0f32; spec.obs_dim()];
    env.write_obs(&mut obs);
    let (rew, done) = env.step(&[0.5, -0.3]);
    assert!(rew.is_finite() && !done);

    let policy = PolicyMlp {
        format: "bonedry-policy-v1".into(),
        obs_dim: spec.obs_dim(),
        act_dim: spec.act_dim(),
        obs_mean: vec![0.0; spec.obs_dim()],
        obs_std: vec![1.0; spec.obs_dim()],
        layers: vec![PolicyLayer {
            in_dim: spec.obs_dim(),
            out_dim: spec.act_dim(),
            weights: vec![0.05; spec.obs_dim() * spec.act_dim()],
            bias: vec![0.0; spec.act_dim()],
            activation: "tanh".into(),
        }],
        metadata: PolicyMetadata {
            trainer: "test".into(),
            env_name: "rl_arm_2d".into(),
            task: "reach".into(),
            end_effector: "l2".into(),
            joint_names: vec!["j_l1".into(), "j_l2".into()],
            ..PolicyMetadata::default()
        },
    };
    let clip = rollout_rig2d_policy(
        &rig,
        &policy,
        "rl_2d",
        1.0,
        30.0,
        42,
        Some(b2),
        &[Vec2::new(0.5, 0.5)],
    );
    assert_eq!(clip.num_frames(), 31);
}

/// A footstep comes from the clip its foot follows, at the moment that foot lands (BONEDRY-0033).
#[test]
fn a_layered_2d_clip_has_the_footsteps_of_its_own_feet() {
    let rig = build_biped_2d("hero", "side");
    let quick = generate_run_cycle_2d(&rig, "quick", 0.6, 120.0, 2.5, 1.0);
    let mut slow = generate_run_cycle_2d(&rig, "slow", 0.9, 120.0, 2.0, 1.0);
    slow.slot_swaps.push(SlotSwap2D { time: 0.45, slot: "hand".into(), attachment: "fist".into() });
    let times = |c: &Clip2D| c.events.iter().map(|e| e.time).collect::<Vec<_>>();

    let arm = apply_additive_layer_2d(&rig, &quick, &slow, &[rig.link_id("forearm_R").unwrap()], 1.0, "arm");
    assert_eq!(times(&arm), times(&quick));
    assert!((arm.slot_swaps[0].time - 0.3).abs() < 1e-9, "the swap is at {}", arm.slot_swaps[0].time);

    let all: Vec<LinkId> = rig.links.iter().map(|l| l.id).collect();
    assert_footsteps_on_landing_2d(&apply_additive_layer_2d(&rig, &quick, &slow, &all, 1.0, "all"));
}

/// Freezing on a hit moves the later footsteps along with the poses (BONEDRY-0034).
#[test]
fn hitstop_2d_keeps_footsteps_on_the_landing() {
    let rig = build_biped_2d("hero", "side");
    let mut run = generate_run_cycle_2d(&rig, "run", 0.6, 120.0, 2.5, 1.0);
    let (first, second) = (run.events[0].time, run.events[1].time);
    apply_hitstop_2d(&mut run, (first + second) * 0.5, 9, 0.0);
    assert!(run.events[1].time > second, "the later footstep did not move");
    run.events.retain(|e| e.name.starts_with("footstep"));
    assert_footsteps_on_landing_2d(&run);
}

/// Root motion reaches every clip of a pack, and adds each clip's travel once (BONEDRY-0032).
#[test]
fn root_motion_2d_covers_the_whole_pack() {
    let rig = build_biped_2d("hero", "side");
    let mut pack = generate_run_cycle_2d(&rig, "run", 0.6, 30.0, 2.5, 1.0);
    pack.packed_clips.push(generate_walk_cycle_2d(&rig, "walk", 1.0, 30.0, true, &WalkCycle2DConfig::default()));
    let hips = |c: &Clip2D| {
        let p = &c.link_tracks.iter().find(|t| t.link_id == rig.root).unwrap().positions;
        p[p.len() - 1].x - p[0].x
    };
    for _ in 0..2 {
        apply_root_motion_2d(&rig, &mut pack, RootMotionMode::Extract);
        for c in [&pack, &pack.packed_clips[0]] {
            let travel = c.declared_speed_mps.unwrap() * c.duration;
            assert!((hips(c) - travel).abs() < 1e-6, "{}: moved {} m, not {travel} m", c.name, hips(c));
        }
    }
    apply_root_motion_2d(&rig, &mut pack, RootMotionMode::InPlace);
    assert!(hips(&pack).abs() < 1e-9 && hips(&pack.packed_clips[0]).abs() < 1e-9);
}

/// The backward clip of a strafe pack travels backward (BONEDRY-0032).
#[test]
fn a_2d_strafe_pack_steps_back() {
    let rig = build_biped_2d("hero", "side");
    let mut pack = generate_strafe_pack_2d(&rig, "strafe", 1.0, 30.0, 1.2, 0.7);
    apply_root_motion_2d(&rig, &mut pack, RootMotionMode::Extract);
    let back = &pack.packed_clips[0];
    let hips = &back.link_tracks[rig.root.0].positions;
    let travel = hips[hips.len() - 1].x - hips[0].x;
    assert!((travel + 1.2 * back.duration).abs() < 1e-6, "{} moved {travel} m", back.name);
}

/// A window shorter than a frame stays open after the hit, where the clip plays faster to catch up (BONEDRY-0034).
#[test]
fn hitstop_keeps_a_short_window_open() {
    let rig = build_biped_2d("hero", "side");
    let mut clip = generate_walk_cycle_2d(&rig, "walk", 1.0, 30.0, true, &WalkCycle2DConfig::default());
    clip.events.clear();
    for time in [0.505, 0.53] {
        clip.events.push(AnimEvent { time, name: "mark".into(), value: None });
    }
    apply_hitstop_2d(&mut clip, 0.2, 6, 0.0);
    let marks: Vec<f64> = clip.events.iter().filter(|e| e.name == "mark").map(|e| e.time).collect();
    assert!(marks[0] > 0.505 && marks[1] - marks[0] > 0.01, "{marks:?}");
}

/// The slide check gives the same verdict at any frame rate, on clean and on sliding clips (BONEDRY-0039).
#[test]
fn foot_slide_2d_does_not_depend_on_the_frame_rate() {
    let rig = build_biped_2d("hero", "side");
    let slides = |c: &Clip2D| {
        let rep = lint_rig_and_clip_2d(&rig, Some(c), &LintConfig::default(), &[]);
        rep.issues.iter().filter(|i| i.code == "FOOT_SLIDE_2D").map(|i| i.message.clone()).collect::<Vec<_>>()
    };
    let mut wrong = Vec::new();
    for fps in [24.0, 30.0, 60.0, 120.0, 240.0] {
        for stride in [0.7, 0.9, 1.1] {
            // The body covers two strides a clip, and the clip lasts a second.
            let cfg = WalkCycle2DConfig { stride_m: stride, speed_mps: 2.0 * stride, ..WalkCycle2DConfig::default() };
            let mut walk = generate_walk_cycle_2d(&rig, "walk", 1.0, fps, true, &cfg);
            wrong.extend(slides(&walk).iter().map(|m| format!("walk {stride} at {fps} fps: {m}")));
            walk.declared_speed_mps = walk.declared_speed_mps.map(|v| v + 0.5);
            if slides(&walk).len() != 2 {
                wrong.push(format!("walk {stride} at {fps} fps: half a metre a second of slide went unseen"));
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// A roll ends a whole turn from where it began, and what follows it does not unwind it (BONEDRY-0025, 0068).
#[test]
fn nothing_spins_after_a_2d_roll() {
    let rig = build_biped_2d("hero", "side");
    let walk = generate_walk_cycle_2d(&rig, "walk", 1.0, 30.0, true, &WalkCycle2DConfig::default());
    for dir in [1.0, -1.0] {
        let roll = generate_dodge_roll_2d(&rig, "roll", 0.62, 30.0, dir, 1.35);
        let mut polished = roll.clone();
        apply_motion_polish_2d(&rig, &mut polished, 4);
        let blended = transition_inertial_quintic_2d(&roll, &walk, "roll_to_walk", 0.25);
        for clip in [&polished, &blended] {
            for tr in &clip.link_tracks {
                let after = if clip.duration > roll.duration { roll.num_frames() - 1 } else { 0 };
                for (k, pair) in tr.angles.windows(2).enumerate() {
                    let (step, most) = ((pair[1] - pair[0]).abs(), if k >= after && after > 0 { 0.5 } else { 3.0 });
                    assert!(step < most, "{} way {dir}: {} turns {step:.2} rad after frame {k}", clip.name, tr.link_name);
                }
            }
        }
        for tr in &blended.link_tracks {
            let (a, b) = (roll.link_tracks.iter().find(|t| t.link_id == tr.link_id).unwrap(), &tr.positions);
            let seam = roll.num_frames() - 1;
            assert!((b[seam + 1] - a.positions[seam]).length() < 0.15, "{} way {dir} jumps into the walk", tr.link_name);
        }
    }
}

/// A mark a hair after the hit frame keeps a real time (BONEDRY-0034).
#[test]
fn a_mark_right_on_the_hit_keeps_its_time() {
    let rig = build_biped_2d("hero", "side");
    let mut clip = generate_walk_cycle_2d(&rig, "walk", 2.0, 60.0, true, &WalkCycle2DConfig::default());
    clip.events = (0..=120).flat_map(|k| [-1e-10, 0.0, 1e-10].map(|off| k as f64 / 60.0 + off)).map(|time| AnimEvent { time, name: "mark".into(), value: None }).collect();
    apply_hitstop_2d(&mut clip, 1.84, 4, 0.0);
    assert!(clip.events.iter().all(|e| e.time.is_finite() && e.time <= 2.1), "{:?}", clip.events.iter().map(|e| e.time).fold(0.0, f64::max));
}

/// `gravity=(0, 0)` was taken for "not given", and the figure fell (BONEDRY-0067).
#[test]
fn a_2d_figure_floats_without_gravity() {
    let rig = bonedry_bind::build_ragdoll_2d("doll");
    let cfg = bonedry_solve::XpbdConfig2D { gravity: Vec2::ZERO, ..Default::default() };
    let clip = bonedry_motion::generate_simulate_2d(&rig, "float", 1.0, 30.0, cfg, &Default::default(), &Default::default());
    for tr in &clip.link_tracks {
        assert!(tr.positions[0].distance(*tr.positions.last().unwrap()) < 1e-3, "{}", tr.link_name);
    }
}

/// Whatever length, stride and speed are asked for, the feet keep up with the speed that the clip declares, and the
/// clip keeps its length (BONEDRY-0071).
#[test]
fn a_2d_figure_moves_as_fast_as_its_feet() {
    let mut wrong = Vec::new();
    for rig in [build_biped_2d("hero", "side"), build_quadruped_2d("dog")] {
        for duration in [0.6, 1.0, 2.0, 3.1] {
            for (stride_m, speed_mps) in [(0.72, 1.4), (0.5, 1.4), (0.6, 0.8)] {
                let cfg = WalkCycle2DConfig { stride_m, speed_mps, ..WalkCycle2DConfig::default() };
                let clip = generate_walk_cycle_2d(&rig, "walk", duration, 60.0, true, &cfg);
                assert_eq!((clip.duration, clip.declared_speed_mps), (duration, Some(speed_mps)));
                let rep = lint_rig_and_clip_2d(&rig, Some(&clip), &LintConfig::default(), &[]);
                let slides = rep.issues.iter().filter(|i| i.code == "FOOT_SLIDE_2D");
                wrong.extend(slides.map(|i| format!("{} {duration} s, {stride_m} m at {speed_mps}: {}", rig.name, i.message)));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
    let rig = build_biped_2d("hero", "side");
    let long = generate_run_cycle_2d(&rig, "run", 1.4, 60.0, 2.5, 0.85);
    assert_eq!(long.events.len(), 4, "two strides of the run fit in the clip: {:?}", long.events);
    // Walking backwards, the feet go the other way.
    let back = generate_walk_cycle_2d(&rig, "back", 1.0, 60.0, true, &WalkCycle2DConfig { speed_mps: -1.0, ..WalkCycle2DConfig::default() });
    let rep = lint_rig_and_clip_2d(&rig, Some(&back), &LintConfig::default(), &[]);
    assert!(rep.issues.iter().all(|i| i.code != "FOOT_SLIDE_2D"), "{:?}", rep.issues);
}

/// Lowest point that the end of a paw reaches over the ground it stands on at rest, and its highest.
fn paw_heights(dog: &Rig2D, clip: &Clip2D, shin: &str) -> (f64, f64) {
    let id = dog.link_id(shin).unwrap();
    let tip = Vec2::new(dog.links[id.0].bone_length.unwrap(), 0.0);
    let rest = dog.bone_segment_world(id).1.y;
    let heights = clip.times.iter().map(|&t| clip.sample_link_pose(id, t).unwrap().transform_point(tip).y - rest);
    heights.fold((f64::MAX, f64::MIN), |(lo, hi), h| (lo.min(h), hi.max(h)))
}

/// A trotting or galloping animal plants all four paws, and nothing of it goes into the ground (BONEDRY-0040).
#[test]
fn a_2d_quadruped_gait_plants_its_paws() {
    let dog = build_quadruped_2d("dog");
    let shins = ["shin_BL", "shin_BR", "shin_FL", "shin_FR"];
    for (gait, duration, speed) in [("trot", 0.8, 1.8), ("trot", 1.5, 2.5), ("gallop", 0.5, 4.0), ("gallop", 1.3, 5.0)] {
        let clip = generate_quadruped_gait_2d(&dog, gait, duration, 60.0, gait, speed);
        assert_eq!((clip.duration, clip.declared_speed_mps), (duration, Some(speed)));
        let rep = lint_rig_and_clip_2d(&dog, Some(&clip), &LintConfig::default(), &[]);
        let slides: Vec<_> = rep.issues.iter().filter(|i| i.code == "FOOT_SLIDE_2D").map(|i| &i.message).collect();
        assert!(slides.is_empty(), "{gait} {duration} s at {speed}: {slides:#?}");
        for shin in shins {
            let (low, high) = paw_heights(&dog, &clip, shin);
            assert!(low.abs() < 0.002 && high > 0.04, "{gait} at {speed}: {shin} moves between {low:.3} and {high:.3} m");
            let knee = clip.link_tracks.iter().find(|t| t.link_name == shin).unwrap();
            assert!(knee.positions.iter().all(|p| p.y > 0.08), "{gait} at {speed}: the knee of {shin} is on the ground");
        }
    }
    // The slide check sees the front paws, though they are tagged as hands.
    let mut clip = generate_quadruped_gait_2d(&dog, "trot", 0.8, 60.0, "trot", 1.8);
    clip.declared_speed_mps = Some(3.0);
    let rep = lint_rig_and_clip_2d(&dog, Some(&clip), &LintConfig::default(), &[]);
    let seen = |s: &str| rep.issues.iter().any(|i| i.code == "FOOT_SLIDE_2D" && i.links == [s.to_string()]);
    assert!(shins.iter().all(|s| seen(s)), "{:?}", rep.issues);
    // Crouching for a jump keeps the paws out of the ground.
    let clip = generate_jump_arc_2d(&dog, "arc", 0.9, 60.0, 0.5, 1.0);
    for shin in shins {
        let (low, _) = paw_heights(&dog, &clip, shin);
        assert!(low > -0.002, "{shin} goes {:.3} m into the ground", -low);
    }
}

/// A fast gait drawn with few frames is not a jump at the loop seam; a movement that turns back sharply there is.
#[test]
fn the_2d_loop_seam_is_judged_by_the_clips_own_turns() {
    let dog = build_quadruped_2d("dog");
    let jumps = |clip: &Clip2D| {
        let rep = lint_rig_and_clip_2d(&dog, Some(clip), &LintConfig::default(), &[]);
        rep.issues.into_iter().filter(|i| i.code.starts_with("LOOP_SEAM")).map(|i| i.message).collect::<Vec<_>>()
    };
    for (gait, duration, speed) in [("gallop", 0.9, 4.0), ("gallop", 0.6, 3.8), ("trot", 0.8, 1.8), ("trot", 1.0, 2.5)] {
        let clip = generate_quadruped_gait_2d(&dog, gait, duration, 30.0, gait, speed);
        assert!(jumps(&clip).is_empty(), "{gait} {duration} s at {speed}: {:?}", jumps(&clip));
    }
    let mut clip = generate_quadruped_gait_2d(&dog, "trot", 1.0, 30.0, "trot", 1.8);
    let last = (clip.num_frames() - 1) as f64;
    for tr in &mut clip.link_tracks {
        for k in 0..tr.positions.len() {
            let arc = (std::f64::consts::PI * k as f64 / last).sin();
            (tr.positions[k], tr.angles[k]) = (Vec2::new(0.0, 0.3 * arc), 0.8 * arc);
        }
    }
    assert_eq!(jumps(&clip).len(), 2 * dog.links.len());
}

/// A slide is measured over the same time at any frame rate (BONEDRY-0105).
#[test]
fn a_2d_slide_of_a_moment_is_as_fast_at_any_frame_rate() {
    let rig = build_biped_2d("hero", "side");
    let foot = rig.link_id("foot_L").unwrap();
    let limit = LintConfig::default().max_foot_slide_mps;
    for fps in [50.0, 100.0] {
        let mut clip = bonedry_core::Clip2D::new("slip", 1.0, fps, false);
        let slid = |t: f64| Vec2::new(1.17 * limit * (t - 0.44 + 1.0 / 30.0).clamp(0.0, 1.0 / 30.0), 0.0);
        clip.link_tracks = rig
            .links
            .iter()
            .map(|l| bonedry_core::LinkTrack2D {
                link_id: l.id,
                link_name: l.name.clone(),
                positions: clip.times.iter().map(|&t| l.rest_world.pos + if l.id == foot { slid(t) } else { Vec2::ZERO }).collect(),
                angles: vec![l.rest_world.rot.angle(); clip.times.len()],
                scales: vec![Vec2::ONE; clip.times.len()],
                shears: vec![Vec2::ZERO; clip.times.len()],
            })
            .collect();
        let found = lint_rig_and_clip_2d(&rig, Some(&clip), &LintConfig::default(), &[]);
        assert!(found.issues.iter().any(|i| i.code == "FOOT_SLIDE_2D"), "nothing said at {fps} fps");
    }
}
