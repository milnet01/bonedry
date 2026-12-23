//! Every strafe_pack clip steps the way its name says while the body faces +X, with the legs joined and clear of each other.
use bonedry_bind::{build_biped_2d, build_standard_biped_rig, GvbConfig};
use bonedry_core::{Clip, RigGraph, Vec3};
use bonedry_motion::{apply_foot_lock_3d, generate_strafe_pack_3d, mirror_clip_3d, retarget_clip_3d_to_2d};

const SPEED: f64 = 1.2;
/// Radius of a shin in the generated biped's mesh.
const SHIN_RADIUS: f64 = 0.055;

fn strafes(stride: f64) -> (RigGraph, Vec<Clip>) {
    let rig = build_standard_biped_rig("hero", &GvbConfig { resolution: 16, compute_cor: false, ..GvbConfig::default() }).unwrap();
    let pack = generate_strafe_pack_3d(&rig, "strafe", 120.0, SPEED, stride, true);
    let clips = pack.all_clips().into_iter().cloned().collect();
    (rig, clips)
}

/// The direction a clip's name asks for, for a character facing +X with +Y on its left.
fn named_direction(clip: &Clip) -> Vec3 {
    let has = |part: &str| if clip.name.contains(part) { 1.0 } else { 0.0 };
    Vec3::new(has("fwd") - has("back"), has("left") - has("right"), 0.0).normalize_or_zero()
}

fn pos(rig: &RigGraph, clip: &Clip, bone: &str, k: usize) -> Vec3 {
    clip.link_tracks[rig.link_id(bone).unwrap().0].positions[k]
}

#[test]
fn a_planted_foot_moves_against_the_named_direction_at_the_clip_speed() {
    let (rig, clips) = strafes(0.9);
    assert_eq!(clips.len(), 8);
    for clip in &clips {
        let dir = named_direction(clip);
        for foot in ["foot_L", "foot_R"] {
            let ground = rig.links[rig.link_id(foot).unwrap().0].rest_world.pos.z;
            let mut planted = 0;
            for k in 1..clip.num_frames() {
                let (a, b) = (pos(&rig, clip, foot, k - 1), pos(&rig, clip, foot, k));
                if (a.z - ground).abs() < 1e-9 && (b.z - ground).abs() < 1e-9 {
                    planted += 1;
                    let v = (b - a) / (clip.times[k] - clip.times[k - 1]);
                    assert!((v + dir * SPEED).length() < 1e-6, "{}: planted {foot} moves at {v:?} at frame {k}", clip.name);
                }
            }
            assert!(planted * 3 > clip.num_frames(), "{}: {foot} is planted in {planted} of {} steps", clip.name, clip.num_frames());
        }
        assert!((clip.travel_dir() - dir).length() < 1e-9, "{} declares travel along {:?}", clip.name, clip.travel_dir());
    }
}

#[test]
fn the_legs_stay_joined_and_the_knees_bend_forward() {
    let (rig, clips) = strafes(0.9);
    for clip in &clips {
        for k in 0..clip.num_frames() {
            for j in rig.joints.iter().filter(|j| ["thigh", "shin", "foot"].iter().any(|b| rig.links[j.child.0].name.starts_with(b))) {
                let (p, c) = (&rig.links[j.parent.0], &rig.links[j.child.0]);
                let joint = p.rest_world.inverse_rigid().transform_point(c.rest_world.pos);
                let tr = &clip.link_tracks[p.id.0];
                let off = (tr.positions[k] + tr.rotations[k].rotate_vec3(joint) - pos(&rig, clip, &c.name, k)).length();
                assert!(off < 1e-6, "{}: {} sits {off:.3} m off {} at frame {k}", clip.name, c.name, p.name);
            }
        }
        assert_knees_bend_forward(&rig, clip);
    }
}

fn assert_knees_bend_forward(rig: &RigGraph, clip: &Clip) {
    for k in 0..clip.num_frames() {
        for s in ["L", "R"] {
            let [hip, knee, ankle] = ["thigh", "shin", "foot"].map(|b| pos(rig, clip, &format!("{b}_{s}"), k));
            let bend = (knee - hip) - (ankle - hip) * ((knee - hip).dot(ankle - hip) / (ankle - hip).length_sq());
            assert!(bend.x > 0.5 * bend.length(), "{}: knee {s} bends to {bend:?} at frame {k}", clip.name);
        }
    }
}

/// Later stages must not take the way a strafe travels for the way it faces.
#[test]
fn foot_lock_mirror_and_side_view_know_which_way_a_strafe_faces() {
    let (rig, clips) = strafes(0.9);
    let side = build_biped_2d("hero", "side");
    for clip in &clips {
        let mut locked = clip.clone();
        apply_foot_lock_3d(&rig, &mut locked, 0.05);
        assert_knees_bend_forward(&rig, &locked);

        let dir = named_direction(clip);
        let mirrored = mirror_clip_3d(&rig, clip, "mirrored").travel_dir();
        assert!((mirrored - Vec3::new(dir.x, -dir.y, 0.0)).length() < 1e-9, "{} mirrored travels {mirrored:?}", clip.name);

        // A side view sees only the forward part of the travel.
        let speed = |c: &Clip| retarget_clip_3d_to_2d(&rig, c, &side, "side").declared_speed_mps.unwrap();
        let (got, want) = (speed(clip), speed(&clips[0]) * dir.x);
        assert!((got - want).abs() < 1e-9, "{}: side view travels at {got}, not {want}", clip.name);
    }
}

/// Sideways steps cross the feet over, so the shins must pass in front of each other, not through.
#[test]
fn the_shins_never_pass_through_each_other() {
    for stride in [0.5, 0.85, 1.2] {
        let (rig, clips) = strafes(stride);
        for clip in &clips {
            let gap_at = |k: usize| {
                let shin = |s: &str| {
                    let (knee, ankle) = (pos(&rig, clip, &format!("shin_{s}"), k), pos(&rig, clip, &format!("foot_{s}"), k));
                    (0..=40).map(move |i| knee.lerp(ankle, i as f64 / 40.0))
                };
                let right: Vec<Vec3> = shin("R").collect();
                shin("L").flat_map(|a| right.iter().map(move |&b| (a - b).length())).fold(f64::MAX, f64::min)
            };
            let gap = (0..clip.num_frames()).map(gap_at).fold(f64::MAX, f64::min);
            assert!(gap > 2.0 * SHIN_RADIUS, "{} stride {stride}: the shins come within {gap:.3} m", clip.name);
        }
    }
}
