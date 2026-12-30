use bonedry_bind::{build_biped_2d, build_standard_biped_rig, GvbConfig};
use bonedry_core::{Clip, Clip2D, ClothGarment3D, ClothMaterial, GroomCurves3D, LinkTrack, Quat, RootMotionMode, Transform, Vec2, Vec3};
use bonedry_solve::{simulate_cloth_2d, simulate_cloth_3d, simulate_grooms_3d, ClothSim2DConfig, ClothSim3DConfig};

#[test]
fn cloth_3d_xpbd_gravity_wind_inextensibility_and_loop_closure() {
    let mut rig = build_standard_biped_rig("hero_3d", &GvbConfig::default()).unwrap();
    let chest = rig.link_id("chest").unwrap();
    let cape = ClothGarment3D::make_cape_3d(
        "cape",
        chest,
        rig.links[chest.0].rest_world,
        Vec3::new(-0.10, 0.0, 1.44),
        0.38,
        0.64,
        0.92,
        6,
        8,
        [0.78, 0.16, 0.18, 1.0],
        ClothMaterial::cape(),
    );
    let rest_edge_01 = cape.rest_positions[0].distance(cape.rest_positions[6]);
    rig.cloths.push(cape);

    let mut clip = Clip::new("stand_wind", 1.0, 20.0, true);
    let cfg = ClothSim3DConfig {
        wind: Vec3::new(-3.0, 0.3, 0.0),
        gust_amp: 0.5,
        substeps: 8,
        iterations: 8,
        collide_body: true,
        ..ClothSim3DConfig::default()
    };
    simulate_cloth_3d(&rig, &mut clip, &cfg);

    assert_eq!(clip.cloth_tracks.len(), 1);
    let tr = &clip.cloth_tracks[0];
    assert_eq!(tr.frames.len(), clip.num_frames());

    // 1. Pinned top vertex stays locked to chest shoulder
    let p0_rest = rig.cloths[0].rest_positions[0];
    for frame in &tr.frames {
        assert!(frame[0].distance(p0_rest) < 1e-4, "pinned vertex drifted");
    }

    // 2. Strong -X wind pushes bottom hem further back (-X) than rest pose
    let last_idx = rig.cloths[0].rest_positions.len() - 1;
    let hem_rest_x = rig.cloths[0].rest_positions[last_idx].x;
    let hem_mid_x = tr.frames[tr.frames.len() / 2][last_idx].x;
    assert!(
        hem_mid_x < hem_rest_x - 0.08,
        "3D cloth hem should billow backward under -X wind: rest={hem_rest_x:.3}, sim={hem_mid_x:.3}"
    );

    // 3. Stretch inextensibility: structural edge length stays within 6% of rest
    let sim_edge_01 = tr.frames[tr.frames.len() / 2][0].distance(tr.frames[tr.frames.len() / 2][6]);
    assert!(
        (sim_edge_01 - rest_edge_01).abs() / rest_edge_01 < 0.06,
        "3D cloth over-stretched: rest={rest_edge_01:.4}, sim={sim_edge_01:.4}"
    );

    // 4. Seamless periodic loop closure
    let max_seam = tr
        .frames
        .first()
        .unwrap()
        .iter()
        .zip(tr.frames.last().unwrap().iter())
        .map(|(&a, &b)| a.distance(b))
        .fold(0.0f64, f64::max);
    assert!(max_seam < 1e-5, "3D looped cloth seam mismatch: {max_seam}");
}

#[test]
fn cloth_2d_xpbd_flared_cloak_wind_area_and_loop_closure() {
    let rig = build_biped_2d("hero_2d", "side");
    assert_eq!(rig.cloths.len(), 1, "biped_2d should carry flared 2D XPBD cloak");
    assert!(
        rig.link_id("cape_1").is_none(),
        "legacy skinny cape_1 stick must be replaced by real 2D cloth"
    );

    let mut clip = Clip2D::new("wind_2d", 1.0, 20.0, true);
    clip.declared_speed_mps = Some(1.4);
    simulate_cloth_2d(
        &rig,
        &mut clip,
        &ClothSim2DConfig {
            wind: Vec2::new(-1.5, 0.0),
            gust_amp: 0.6,
            substeps: 8,
            iterations: 8,
            collide_body: true,
            ..ClothSim2DConfig::default()
        },
    );

    assert_eq!(clip.cloth_tracks.len(), 1);
    let tr = &clip.cloth_tracks[0];
    let n_verts = rig.cloths[0].rest_positions.len();

    // Bottom hem streams backward (-X) relative to collar under walk slipstream + wind
    let mid = &tr.frames[tr.frames.len() / 2];
    let collar_x = mid[0].x;
    let hem_x = mid[n_verts - 1].x;
    assert!(
        hem_x < collar_x - 0.12,
        "2D cloth hem should billow behind collar: collar={collar_x:.3}, hem={hem_x:.3}"
    );

    // Flared cloth maintains non-collapsed hem width (no collapse into a skinny line)
    let cols = 4usize;
    let hem_left = mid[n_verts - cols];
    let hem_right = mid[n_verts - 1];
    let hem_width = hem_left.distance(hem_right);
    assert!(
        hem_width > 0.14,
        "2D flared cloth should maintain wide hem silhouette, got {hem_width:.3} m"
    );

    // Seamless periodic loop closure
    let max_seam = tr
        .frames
        .first()
        .unwrap()
        .iter()
        .zip(tr.frames.last().unwrap().iter())
        .map(|(&a, &b)| a.distance(b))
        .fold(0.0f64, f64::max);
    assert!(max_seam < 1e-5, "2D looped cloth seam mismatch: {max_seam}");
}

/// A one second travelling clip with a cape, turned by `yaw` degrees before the cloth is simulated.
fn cape_in_travel(yaw: f64, mode: RootMotionMode, speed: f64) -> Vec<Vec3> {
    let mut rig = build_standard_biped_rig("hero", &GvbConfig { resolution: 16, ..GvbConfig::default() }).unwrap();
    let chest = rig.link_id("chest").unwrap();
    rig.cloths.push(ClothGarment3D::make_cape_3d(
        "cape", chest, rig.links[chest.0].rest_world, Vec3::new(-0.10, 0.0, 1.44), 0.38, 0.64, 0.92, 5, 6,
        [1.0; 4], ClothMaterial::cape(),
    ));
    let mut clip = Clip::new("travel", 1.0, 20.0, false);
    clip.declared_speed_mps = Some(speed);
    clip.root_motion_mode = mode;
    let by = Transform::from_pos_rot(Vec3::ZERO, Quat::from_axis_angle(Vec3::Z, yaw.to_radians()));
    rig.turn(&by);
    clip.turn(&by);
    let cfg = ClothSim3DConfig { gust_amp: 0.0, collide_body: false, ..ClothSim3DConfig::default() };
    simulate_cloth_3d(&rig, &mut clip, &cfg);
    let back = by.inverse_rigid();
    clip.cloth_tracks[0].frames.last().unwrap().iter().map(|&p| back.transform_point(p)).collect()
}

#[test]
fn cloth_feels_the_wind_of_travel_from_the_way_the_clip_goes() {
    let apart = |a: &[Vec3], b: &[Vec3]| a.iter().zip(b).map(|(p, q)| p.distance(*q)).fold(0.0, f64::max);
    let (still, plus_x) = (cape_in_travel(0.0, RootMotionMode::None, 0.0), cape_in_travel(0.0, RootMotionMode::None, 4.0));
    assert!(apart(&still, &plus_x) > 0.05, "4 m/s must move the cape for this test to mean anything");
    let turned = cape_in_travel(-90.0, RootMotionMode::None, 4.0);
    assert!(apart(&plus_x, &turned) < 1e-3, "the cape streams {} m differently along -Y", apart(&plus_x, &turned));
    // Extracted poses travel themselves: adding the declared speed would count it twice.
    let extracted = cape_in_travel(0.0, RootMotionMode::Extract, 4.0);
    assert!(apart(&still, &extracted) < 1e-9);
}

/// Asked for no gusts, the wind blows steadily, in a looped clip too.
#[test]
fn hair_in_a_wind_without_gusts_hangs_still() {
    let mut rig = build_standard_biped_rig("hero", &GvbConfig { resolution: 16, compute_cor: false, ..GvbConfig::default() }).unwrap();
    let head = rig.link_id("head").unwrap();
    let at = rig.links[head.0].rest_world;
    rig.grooms.push(GroomCurves3D::make_groom_3d("hair", head, at, at.pos + Vec3::Z * 0.1, 0.1, 0.4, 3, 3, 6, 0.0, 0.002, 0.001, [1.0; 4], ClothMaterial::cape()));
    let clip = Clip::new("stand", 1.0, 20.0, true);
    let blown = |gust_amp: f64, gust_hz: f64| {
        let cfg = ClothSim3DConfig { wind: Vec3::new(4.0, 0.0, 0.0), gust_amp, gust_hz, ..ClothSim3DConfig::default() };
        simulate_grooms_3d(&rig, &clip, &cfg).remove(0).frames
    };
    let apart = |a: &[Vec<Vec3>], b: &[Vec<Vec3>]| a.iter().flatten().zip(b.iter().flatten()).map(|(p, q)| p.distance(*q)).fold(0.0, f64::max);
    let steady = blown(0.0, 1.0);
    assert!(apart(&blown(0.8, 0.0), &steady) < 1e-9, "it swings {} m", apart(&blown(0.8, 0.0), &steady));
    assert!(apart(&blown(0.8, 0.3), &steady) > 1e-3, "a slow gust still comes once a loop");
}

/// Hair on a turned head grows from the same places on the head (BONEDRY-0118).
#[test]
fn hair_turns_with_the_head() {
    let mut rig = build_standard_biped_rig("hero", &GvbConfig { resolution: 16, compute_cor: false, ..GvbConfig::default() }).unwrap();
    let head = rig.link_id("head").unwrap();
    let rest = rig.links[head.0].rest_world;
    rig.grooms.push(GroomCurves3D::make_groom_3d("hair", head, rest, rest.pos + Vec3::Z * 0.1, 0.1, 0.4, 3, 24, 6, 0.0, 0.002, 0.001, [1.0; 4], ClothMaterial::cape()));
    let roots = |turn: f64| {
        let rot = Quat::from_axis_angle(Vec3::Z, turn).mul(rest.rot);
        let mut clip = Clip::new("stand", 0.5, 20.0, false);
        let n = clip.num_frames();
        clip.link_tracks.push(LinkTrack { link_id: head, link_name: "head".into(), positions: vec![rest.pos; n], rotations: vec![rot; n], scales: vec![Vec3::ONE; n] });
        let track = simulate_grooms_3d(&rig, &clip, &ClothSim3DConfig::default()).remove(0);
        let on_head = Transform::from_pos_rot(rest.pos, rot).inverse_rigid();
        track.frames[0].iter().step_by(track.cvs_per_strand).map(|&p| on_head.transform_point(p)).collect::<Vec<_>>()
    };
    for (k, (a, b)) in roots(0.0).iter().zip(&roots(std::f64::consts::FRAC_PI_2)).enumerate() {
        assert!(a.distance(*b) < 1e-9, "strand {k} moves {:.4} m over the head", a.distance(*b));
    }
}
