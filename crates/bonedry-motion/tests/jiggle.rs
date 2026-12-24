//! A loose part lags behind the body that carries it, and settles (BONEDRY-0079).

use bonedry_core::*;
use bonedry_motion::*;

const FPS: f64 = 60.0;
const PULL: f64 = 1.0;
const STIFFNESS: f64 = 100.0;

/// Stands still for a second, then speeds up along X at `PULL` m/s².
fn travelled(t: f64) -> f64 {
    0.5 * PULL * (t - 1.0).max(0.0).powi(2)
}

/// How far each frame of the named part was moved along X, and the largest move in any other direction.
fn check(moved: &[(f64, f64)]) {
    let worst_side = moved.iter().map(|m| m.1).fold(0.0, f64::max);
    assert!(worst_side < 1e-9, "it also moved {worst_side} m sideways");
    let still = moved[..58].iter().map(|m| m.0.abs()).fold(0.0, f64::max);
    assert!(still < 1e-9, "it moved {still} m while standing still");
    // A spring pulled by a steady acceleration comes to rest at pull / stiffness behind.
    let lag = -PULL / STIFFNESS;
    let end = moved[moved.len() - 2].0;
    assert!((end - lag).abs() < 2e-4, "it settled at {end:.5} m, wanted {lag:.5}");
    // This one is loose enough to swing past that point first.
    let furthest = moved.iter().map(|m| m.0).fold(0.0, f64::min);
    assert!(furthest < 1.3 * lag, "it never swung past: furthest {furthest:.5} m");
}

#[test]
fn a_loose_part_lags_swings_and_settles_3d() {
    let mut clip = Clip::new("start", 4.0, FPS, false);
    let nf = clip.num_frames();
    let path: Vec<Vec3> = clip.times.iter().map(|&t| Vec3::new(travelled(t), 0.0, 1.0)).collect();
    for (k, name) in ["ponytail", "body"].into_iter().enumerate() {
        clip.link_tracks.push(LinkTrack { link_id: LinkId(k), link_name: name.into(), positions: path.clone(), rotations: vec![Quat::IDENTITY; nf], scales: Vec::new() });
    }
    apply_jiggle_bone_3d(&RigGraph::new("none"), &mut clip, &["ponytail".into()], STIFFNESS, 4.0, 1.0, 0.0);

    let hair = &clip.link_tracks[0];
    check(&hair.positions.iter().zip(&path).map(|(p, q)| (p.x - q.x, (p.y - q.y).abs().max((p.z - q.z).abs()))).collect::<Vec<_>>());
    // Its top tips back as it lags.
    assert!(hair.rotations[nf - 2].rotate_vec3(Vec3::Z).x < -0.03, "it does not lean back");
    assert_eq!(clip.link_tracks[1].positions, path, "a part that was not named moved");
}

#[test]
fn a_loose_part_lags_swings_and_settles_2d() {
    let mut clip = Clip2D::new("start", 4.0, FPS, false);
    let nf = clip.num_frames();
    let path: Vec<Vec2> = clip.times.iter().map(|&t| Vec2::new(travelled(t), 1.0)).collect();
    for (k, name) in ["ponytail", "body"].into_iter().enumerate() {
        clip.link_tracks.push(LinkTrack2D { link_id: LinkId(k), link_name: name.into(), positions: path.clone(), angles: vec![0.0; nf], scales: Vec::new(), shears: Vec::new() });
    }
    apply_jiggle_bone_2d(&Rig2D::new("none"), &mut clip, &["ponytail".into()], STIFFNESS, 4.0, 1.0, 0.0);

    let hair = &clip.link_tracks[0];
    check(&hair.positions.iter().zip(&path).map(|(p, q)| (p.x - q.x, (p.y - q.y).abs())).collect::<Vec<_>>());
    assert!(hair.angles[nf - 2] > 0.03, "it does not lean back: {}", hair.angles[nf - 2]);
    assert_eq!(clip.link_tracks[1].positions, path, "a part that was not named moved");
}

/// The free end of a part lags, whichever way the part points.
#[test]
fn a_part_that_hangs_down_swings_its_lower_end_back() {
    let frames = |clip_len: usize| (0..clip_len).map(|k| travelled(k as f64 / FPS)).collect::<Vec<f64>>();
    let mut rig = Rig2D::new("r");
    rig.add_bone_world("braid", None, Vec2::new(0.0, 1.0), Vec2::new(0.0, 0.6), 0, None);
    let mut clip = Clip2D::new("start", 4.0, FPS, false);
    let nf = clip.num_frames();
    let down = rig.links[0].rest_world.rot.angle();
    clip.link_tracks.push(LinkTrack2D { link_id: LinkId(0), link_name: "braid".into(), positions: frames(nf).iter().map(|&x| Vec2::new(x, 1.0)).collect(), angles: vec![down; nf], scales: Vec::new(), shears: Vec::new() });
    apply_jiggle_bone_2d(&rig, &mut clip, &["braid".into()], STIFFNESS, 4.0, 1.0, 0.0);
    let end = Rot2::from_angle(clip.link_tracks[0].angles[nf - 2]).rotate(Vec2::X);
    assert!(end.x < -0.03 && end.y < 0.0, "in 2D its end points to {end:?}");

    let mut rig = RigGraph::new("r");
    rig.add_bone_world("braid", None, Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 0.0, 0.6), None);
    let mut clip = Clip::new("start", 4.0, FPS, false);
    clip.link_tracks.push(LinkTrack { link_id: LinkId(0), link_name: "braid".into(), positions: frames(nf).iter().map(|&x| Vec3::new(x, 0.0, 1.0)).collect(), rotations: vec![rig.links[0].rest_world.rot; nf], scales: Vec::new() });
    apply_jiggle_bone_3d(&rig, &mut clip, &["braid".into()], STIFFNESS, 4.0, 1.0, 0.0);
    let end = clip.link_tracks[0].rotations[nf - 2].rotate_vec3(Vec3::Z);
    assert!(end.x < -0.03 && end.z < 0.0, "in 3D its end points to {end:?}");
}
