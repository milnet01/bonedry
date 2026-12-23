use bonedry_bind::build_biped_2d;
use bonedry_core::{Clip2D, Rig2D, Vec2};
use bonedry_motion::{
    apply_squash_stretch_2d, generate_jump_cycle_2d, generate_run_cycle_2d, generate_walk_cycle_2d,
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
