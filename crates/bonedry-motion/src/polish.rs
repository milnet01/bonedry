//! Physics-Clean `foot_lock` Analytic 2-Bone IK Pass & C2 Zero-Phase Jerk/Seam Motion Polish
//! for both 3D (`Clip`) and 2D (`Clip2D`).

use crate::locomotion::MAX_HIP_DROP;
use bonedry_core::d2::angle_diff;
use bonedry_core::{Clip, Clip2D, LinkId, LinkTrack, Quat, Rig2D, RigGraph, Rot2, Transform, Vec2, Vec3};
use bonedry_solve::{solve_two_bone_ik, solve_two_bone_ik_2d, TwoBone2DConfig};

#[inline]
fn smoothstep5(t: f64) -> f64 {
    let x = t.clamp(0.0, 1.0);
    x * x * x * (x * (x * 6.0 - 15.0) + 10.0)
}

/// How `plant_feet_3d` and its 2D twin time the two stands: planted up to frame `up`, and again from `down`.
struct Stands {
    up: usize,
    down: usize,
}

impl Stands {
    /// `lift` and `land` are fractions of a clip of `frames` frames.
    fn new(frames: usize, lift: f64, land: f64) -> Self {
        let last = (frames - 1) as f64;
        Self { up: (lift * last) as usize, down: (land * last).ceil() as usize }
    }

    /// For frame `fi`: whether the landing stand is the nearer one, the frame whose distance from that
    /// stand applies, and how much of it (1 while planted, 0 halfway through the air).
    fn at(&self, fi: usize) -> (bool, usize, f64) {
        let s = 2.0 * (fi as f64 - self.up as f64) / (self.down - self.up).max(1) as f64;
        if s < 1.0 {
            (false, fi.min(self.up), 1.0 - smoothstep5(s))
        } else {
            (true, fi.max(self.down), smoothstep5(s - 1.0))
        }
    }
}

/// A two-bone leg: thigh, shin and foot, with the tracks hanging from each. A leg without a foot bone ends in the tip of
/// its shin: `tip` is that place as seen from the shin's joint, and the shin stands in for the foot. Its poses stand at the joints: the
/// hip, the knee and the ankle.
struct Leg {
    links: [LinkId; 3],
    tracks: [usize; 3],
    /// Where on each link its joint is.
    held: [Vec3; 3],
    tip: Option<Transform>,
    hanging: Vec<(usize, usize)>,
}

impl Leg {
    /// The leg on side `L` or `R`; `None` when the rig or the clip lacks its thigh or shin, or nothing tells where it ends.
    fn find(rig: &RigGraph, clip: &Clip, side: &str) -> Option<Self> {
        let ids: Vec<LinkId> = clip.link_tracks.iter().map(|t| t.link_id).collect();
        let joints: Vec<_> = rig.joints.iter().filter(|j| !j.is_loop_closure).map(|j| (j.child, j.parent)).collect();
        let (links, tracks) = leg_tracks(|name| rig.link_id(name), &ids, side)?;
        let footless = links[1] == links[2];
        let held = links.map(|l| rig.held_at(l));
        let tip = if footless { Some(Transform::from_pos_rot(rig.links[links[1].0].bone_tail_local? - held[1], Quat::IDENTITY)) } else { None };
        let mut hanging = hangers(&joints, &ids, links);
        let full = |t: &LinkTrack| t.positions.len().min(t.rotations.len()) >= clip.num_frames();
        hanging.retain(|&(ti, _)| full(&clip.link_tracks[ti]));
        Some(Self { links, tracks, held, tip, hanging })
    }

    /// The hip, the knee and where the leg ends, given a pose for each of its links.
    fn ending(&self, links: [Transform; 3]) -> [Transform; 3] {
        let [thigh, shin, foot] = std::array::from_fn(|i| Transform { pos: links[i].transform_point(self.held[i]), ..links[i] });
        [thigh, shin, self.tip.map_or(foot, |tip| shin.compose(&tip))]
    }

    fn rest(&self, rig: &RigGraph) -> [Transform; 3] {
        self.ending(self.links.map(|l| rig.links[l.0].rest_world))
    }

    fn at(&self, clip: &Clip, frame: usize) -> [Transform; 3] {
        self.ending(self.tracks.map(|ti| pose_at(clip, ti, frame)))
    }

    /// Pose the leg at `frame`; whatever hangs from a bone moves with it.
    fn put(&self, clip: &mut Clip, frame: usize, pose: [Transform; 3]) {
        let before = self.at(clip, frame);
        let bones = if self.tip.is_some() { 2 } else { 3 };
        for i in 0..bones {
            set_pose(clip, self.tracks[i], frame, &Transform { pos: pose[i].transform_point(-self.held[i]), ..pose[i] });
        }
        for &(ti, bone) in &self.hanging {
            let on_bone = before[bone].inverse_rigid().compose(&pose_at(clip, ti, frame));
            set_pose(clip, ti, frame, &pose[bone].compose(&on_bone));
        }
    }
}

pub(crate) fn set_pose(clip: &mut Clip, track: usize, frame: usize, pose: &Transform) {
    let t = &mut clip.link_tracks[track];
    t.positions[frame] = pose.pos;
    t.rotations[frame] = pose.rot.normalize();
}

/// Turn the bone from its current pose, using its rest direction because smoothed joints may have drifted.
fn turn_bone(bone: Transform, next: Transform, rot: Quat, to: Vec3) -> Quat {
    let from = rot.mul(bone.rot.conjugate()).rotate_vec3(next.pos - bone.pos);
    Quat::from_rotation_arc(from.normalize_or_zero(), to.normalize_or_zero()).mul(rot)
}

/// Stand both feet where they rest until `lift`, and `travel` further on from `land` (both fractions of the clip).
/// In the air each foot keeps its own path, blended into those two places.
pub(crate) fn plant_feet_3d(rig: &RigGraph, clip: &mut Clip, lift: f64, land: f64, travel: Vec3) {
    let nf = clip.num_frames();
    let stands = Stands::new(nf, lift, land);
    for side in ["L", "R"] {
        let Some(leg) = Leg::find(rig, clip, side) else { continue };
        let [thigh, shin, foot] = leg.rest(rig);
        let (l1, l2) = ((shin.pos - thigh.pos).length(), (foot.pos - shin.pos).length());
        let own_path: Vec<_> = (0..nf).map(|fi| leg.at(clip, fi)).collect();
        for (fi, &[hip, knee, own]) in own_path.iter().enumerate() {
            let (landing, from, w) = stands.at(fi);
            let spot = if landing { foot.pos + travel } else { foot.pos };
            let planted = own_path[from][2];
            let (dp, dq) = (spot - planted.pos, foot.rot.mul(planted.rot.conjugate()));
            // The knee keeps to the side it bends to; a straight leg bends the way the body faces.
            let ahead = hip.rot.mul(thigh.rot.conjugate()).rotate_vec3(clip.facing());
            let ik = solve_two_bone_ik(hip.pos, l1, l2, own.pos + dp * w, knee.pos + ahead * 0.05);
            let pose = |pos: Vec3, rot: Quat| Transform { pos, rot, ..Transform::IDENTITY };
            let new = [
                pose(hip.pos, turn_bone(thigh, shin, hip.rot, ik.mid - hip.pos)),
                pose(ik.mid, turn_bone(shin, foot, knee.rot, ik.end - ik.mid)),
                pose(ik.end, Quat::IDENTITY.slerp(dq, w).mul(own.rot)),
            ];
            leg.put(clip, fi, new);
        }
    }
}

/// The thigh, shin and foot on `side`, as links and as places in `tracks`, the links the clip has tracks for. The shin
/// comes twice in a rig without that foot.
fn leg_tracks(
    link: impl Fn(&str) -> Option<LinkId>,
    tracks: &[LinkId],
    side: &str,
) -> Option<([LinkId; 3], [usize; 3])> {
    let bone = |name: &str| link(&format!("{name}_{side}"));
    let shin = bone("shin")?;
    let links = [bone("thigh")?, shin, bone("foot").unwrap_or(shin)];
    let place = |l: LinkId| tracks.iter().position(|&t| t == l);
    Some((links, [place(links[0])?, place(links[1])?, place(links[2])?]))
}

/// The places in `tracks` of the links hanging below `chain`, each with the place in `chain` of the link
/// it hangs from. `joints` are (child, parent) pairs.
pub(crate) fn hangers(joints: &[(LinkId, LinkId)], tracks: &[LinkId], chain: [LinkId; 3]) -> Vec<(usize, usize)> {
    let parent = |l: LinkId| joints.iter().find(|j| j.0 == l).map(|j| j.1);
    let holder = |l: LinkId| {
        std::iter::successors(Some(l), |&l| parent(l))
            .take(joints.len() + 1)
            .find_map(|l| chain.iter().position(|&c| c == l))
    };
    let below = tracks.iter().enumerate().filter(|(_, l)| !chain.contains(l));
    below.filter_map(|(ti, &l)| Some((ti, holder(l)?))).collect()
}

pub(crate) fn pose_at(clip: &Clip, track: usize, frame: usize) -> Transform {
    let t = &clip.link_tracks[track];
    Transform { pos: t.positions[frame], rot: t.rotations[frame], ..Transform::IDENTITY }
}

/// How fast `apply_foot_lock_3d` lowers and raises the body around a stance that needs it, in metres per second.
const FOOT_LOCK_DROP_RATE_MPS: f64 = 0.4;

/// Keep 3D stance feet on the ground within leg reach, lowering the figure as needed.
/// Whatever hangs from the leg, such as the toes, moves with the bone it hangs from. A foot in the air keeps its place
/// as far as the lowered leg reaches.
pub fn apply_foot_lock_3d(rig: &RigGraph, clip: &mut Clip, stance_thresh_m: f64) {
    let nf = clip.num_frames();
    if nf < 3 {
        return;
    }
    let thresh = stance_thresh_m.clamp(0.005, 0.15);
    let mut drop = vec![0.0_f64; nf];
    let velocity = clip.in_place_velocity();
    let legs: Vec<_> = ["L", "R"].into_iter().filter_map(|side| {
        let leg = Leg::find(rig, clip, side)?;
        let rest @ [thigh, shin, foot] = leg.rest(rig);
        let l1 = (shin.pos - thigh.pos).length();
        let l2 = (foot.pos - shin.pos).length();
        if l1 == 0.0 || l2 == 0.0 {
            return None;
        }
        let folded = (l1 - l2).abs();
        let reach = ((l1 + l2) * 0.996).max(folded);
        let own_path: Vec<_> = (0..nf).map(|fi| leg.at(clip, fi)).collect();
        let mut anchor = None;
        let targets: Vec<_> = own_path.iter().enumerate().map(|(k, &[hip, _, own])| {
            if own.pos.z <= foot.pos.z + thresh {
                // An in-place clip moves the ground contact backward from the start of each stance.
                let (pos, time) = *anchor.get_or_insert((own.pos, clip.times[k]));
                let expected = pos - velocity * (clip.times[k] - time);
                let target = Vec3::new(expected.x, expected.y, foot.pos.z);
                let d = hip.pos - target;
                let h2 = d.x * d.x + d.y * d.y;
                if h2 < reach * reach {
                    // As in the walk, past a point the leg ends short of its place instead of the body sinking on.
                    drop[k] = drop[k].max((d.z - (reach * reach - h2).sqrt()).min(MAX_HIP_DROP * (l1 + l2)));
                }
                Some(target)
            } else {
                anchor = None;
                None
            }
        }).collect();
        Some((leg, rest, l1, l2, folded, reach, own_path, targets))
    }).collect();

    if drop.iter().any(|&d| d > 0.0) {
        // The greatest rate-limited need from either direction. A second pass carries it across a loop's seam.
        let last = nf - 1;
        let seam = (clip.duration - (clip.times[last] - clip.times[0])).max(0.0) * FOOT_LOCK_DROP_RATE_MPS;
        for _ in 0..=usize::from(clip.looped) {
            if clip.looped {
                drop[0] = drop[0].max(drop[last] - seam);
                drop[last] = drop[last].max(drop[0] - seam);
            }
            for k in 1..nf {
                let step = FOOT_LOCK_DROP_RATE_MPS * (clip.times[k] - clip.times[k - 1]);
                drop[k] = drop[k].max(drop[k - 1] - step);
            }
            for k in (1..nf).rev() {
                let step = FOOT_LOCK_DROP_RATE_MPS * (clip.times[k] - clip.times[k - 1]);
                drop[k - 1] = drop[k - 1].max(drop[k] - step);
            }
        }
        // Frames that hold one pose go on holding it.
        let mut most = vec![0.0_f64; nf];
        clip.holds.iter().zip(&drop).for_each(|(&h, &d)| most[h] = most[h].max(d));
        clip.holds.iter().zip(&mut drop).for_each(|(&h, d)| *d = most[h]);
        // Cape and hair stay behind, which tells the engine to simulate them again.
        let lower = |(p, &d): (&mut Vec3, &f64)| { if d > 0.0 { p.z -= d; } };
        for tr in &mut clip.link_tracks {
            tr.positions.iter_mut().zip(&drop).for_each(lower);
        }
    }

    let facing = clip.facing();
    for (leg, [thigh, shin, foot], l1, l2, folded, reach, own_path, targets) in legs {
        let th_rest_dir = (shin.pos - thigh.pos).normalize_or_zero();
        let sh_rest_dir = (foot.pos - shin.pos).normalize_or_zero();
        for (fi, ([old_hip, old_knee, own], target)) in own_path.into_iter().zip(targets).enumerate() {
            let planted = target.is_some();
            if !planted && drop[fi] == 0.0 {
                continue;
            }
            let tgt = target.unwrap_or(own.pos);
            let hip = old_hip.pos - Vec3::Z * drop[fi];
            let to_t = tgt - hip;
            let raw_dist = to_t.length();
            let dist = if planted { raw_dist.clamp((folded + 1e-3).min(reach), reach) } else { raw_dist.clamp(folded, l1 + l2) };
            let dir = if raw_dist > 0.0 { to_t / raw_dist } else { -Vec3::Z };
            let end = if dist == raw_dist { tgt } else { hip + dir * dist };
            let cos_a = if dist == 0.0 { 0.0 } else { ((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist)).clamp(-1.0, 1.0) };
            let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
            let pole_hint = if planted { facing } else {
                let ahead = old_hip.rot.mul(thigh.rot.conjugate()).rotate_vec3(facing);
                old_knee.pos - old_hip.pos + ahead * 0.05
            };
            let pole = pole_hint - dir * pole_hint.dot(dir);
            let pole = if pole.length_sq() > 1e-12 { pole.normalize_or_zero() } else { dir.any_orthogonal() };
            let knee = hip + dir * (l1 * cos_a) + pole * (l1 * sin_a);
            let (upper_rot, lower_rot, foot_rot) = if planted {
                (
                    Quat::from_rotation_arc(th_rest_dir, (knee - hip).normalize_or_zero()).mul(thigh.rot).normalize(),
                    Quat::from_rotation_arc(sh_rest_dir, (end - knee).normalize_or_zero()).mul(shin.rot).normalize(),
                    foot.rot,
                )
            } else {
                (turn_bone(thigh, shin, old_hip.rot, knee - hip), turn_bone(shin, foot, old_knee.rot, end - knee), own.rot)
            };
            leg.put(clip, fi, [Transform::from_pos_rot(hip, upper_rot), Transform::from_pos_rot(knee, lower_rot), Transform::from_pos_rot(end, foot_rot)]);
        }
    }
}

/// The 2D twin of `plant_feet_3d`; `travel` is along X.
pub(crate) fn plant_feet_2d(rig: &Rig2D, clip: &mut Clip2D, lift: f64, land: f64, travel: f64) {
    let nf = clip.num_frames();
    let stands = Stands::new(nf, lift, land);
    for side in ["L", "R"] {
        let Some(leg) = Leg2D::find(rig, clip, side) else { continue };
        let [thigh, shin, foot] = leg.rest(rig);
        let (l1, l2) = ((shin.0 - thigh.0).length(), (foot.0 - shin.0).length());
        let own_path: Vec<_> = (0..nf).map(|fi| leg.at(clip, fi)).collect();
        for (fi, &[hip, _, own]) in own_path.iter().enumerate() {
            let (landing, from, w) = stands.at(fi);
            let spot = foot.0 + Vec2::new(if landing { travel } else { 0.0 }, 0.0);
            let (planted_pos, planted_angle) = own_path[from][2];
            let mut target = own.0 + (spot - planted_pos) * w;
            // A foot leaves the ground before it travels, or its first frame in the air is a slide. One that
            // hardly rises still gets to its own path by the middle.
            target.y = target.y.max(spot.y);
            let free = smoothstep5((target.y - spot.y) / 0.03).max((1.0 - w).powi(4));
            target.x = spot.x + (target.x - spot.x) * free;
            // The figure is seen from the side facing +X, so the default bend puts its knee in front.
            let ik = solve_two_bone_ik_2d(hip.0, l1, l2, target, &TwoBone2DConfig::default());
            // Turned from rest, not from the clip's own angles, which need not match its joints once smoothed.
            let new = [
                (hip.0, thigh.1 + ik.angle1 - (shin.0 - thigh.0).angle()),
                (ik.mid, shin.1 + ik.angle2 - (foot.0 - shin.0).angle()),
                (ik.end, own.1 + angle_diff(planted_angle, foot.1) * w),
            ];
            leg.put(clip, fi, new);
        }
    }
}

/// `Leg` for a 2D rig; a pose is a place and an angle.
struct Leg2D {
    links: [LinkId; 3],
    tracks: [usize; 3],
    tip: Option<Vec2>,
    hanging: Vec<(usize, usize)>,
}

impl Leg2D {
    fn find(rig: &Rig2D, clip: &Clip2D, side: &str) -> Option<Self> {
        let ids: Vec<LinkId> = clip.link_tracks.iter().map(|t| t.link_id).collect();
        let joints: Vec<_> = rig.joints.iter().filter(|j| !j.is_loop_closure).map(|j| (j.child, j.parent)).collect();
        let (links, tracks) = leg_tracks(|name| rig.link_id(name), &ids, side)?;
        let footless = links[1] == links[2];
        let tip = if footless { Some(Vec2::new(rig.links[links[1].0].bone_length?, 0.0)) } else { None };
        Some(Self { links, tracks, tip, hanging: hangers(&joints, &ids, links) })
    }

    fn ending(&self, [thigh, shin, foot]: [(Vec2, f64); 3]) -> [(Vec2, f64); 3] {
        let tip = |tip| (shin.0 + Rot2::from_angle(shin.1).rotate(tip), shin.1);
        [thigh, shin, self.tip.map_or(foot, tip)]
    }

    fn rest(&self, rig: &Rig2D) -> [(Vec2, f64); 3] {
        let rest = |l: LinkId| rig.links[l.0].rest_world;
        self.ending(self.links.map(|l| (rest(l).pos, rest(l).rot.angle())))
    }

    fn at(&self, clip: &Clip2D, frame: usize) -> [(Vec2, f64); 3] {
        self.ending(self.tracks.map(|ti| (clip.link_tracks[ti].positions[frame], clip.link_tracks[ti].angles[frame])))
    }

    fn put(&self, clip: &mut Clip2D, frame: usize, pose: [(Vec2, f64); 3]) {
        let before = self.at(clip, frame);
        // The nearest equal angle, so that a clip whose angles run on past half a turn keeps doing so.
        let turns: [f64; 3] = std::array::from_fn(|i| angle_diff(before[i].1, pose[i].1));
        let bones = if self.tip.is_some() { 2 } else { 3 };
        for ((ti, (pos, _)), turn) in self.tracks.into_iter().zip(pose).zip(turns).take(bones) {
            clip.link_tracks[ti].positions[frame] = pos;
            clip.link_tracks[ti].angles[frame] += turn;
        }
        for &(ti, bone) in &self.hanging {
            let track = &mut clip.link_tracks[ti];
            let (Some(pos), Some(angle)) = (track.positions.get_mut(frame), track.angles.get_mut(frame)) else { continue };
            *pos = pose[bone].0 + Rot2::from_angle(turns[bone]).rotate(*pos - before[bone].0);
            *angle += turns[bone];
        }
    }
}

/// Pin 2D stance feet (`foot_L`/`foot_R`) to exact world ground contacts via analytic 2D 2-bone leg IK.
/// Whatever hangs from the leg, such as the toes, moves with the bone it hangs from.
pub fn apply_foot_lock_2d(rig: &Rig2D, clip: &mut Clip2D, stance_thresh_m: f64) {
    let nf = clip.num_frames();
    if nf < 3 {
        return;
    }
    let thresh = stance_thresh_m.clamp(0.005, 0.15);
    for side in ["L", "R"] {
        let Some(leg) = Leg2D::find(rig, clip, side) else { continue };
        let [th_id, sh_id, _] = leg.links;
        let [thigh, _, foot] = leg.rest(rig);
        let own_path: Vec<_> = (0..nf).map(|fi| leg.at(clip, fi)).collect();
        let rest_ft_y = foot.0.y;
        let l1 = rig.links[th_id.0].bone_length.unwrap_or(0.42).max(0.15);
        let l2 = rig.links[sh_id.0].bone_length.unwrap_or(0.40).max(0.15);
        let speed_x = clip.declared_speed_mps.unwrap_or(0.0);
        // As straight as the leg is at rest, or nearly straight, where the knee would snap.
        let rest_leg = foot.0.distance(thigh.0);
        let reach = rest_leg.clamp((l1 + l2) * 0.996, l1 + l2);

        let is_stance: Vec<bool> = own_path.iter().map(|[.., foot]| foot.0.y <= rest_ft_y + thresh).collect();
        let mut target_pos: Vec<Option<Vec2>> = vec![None; nf];
        let mut fi = 0;
        while fi < nf {
            if !is_stance[fi] {
                fi += 1;
                continue;
            }
            let start = fi;
            while fi < nf && is_stance[fi] {
                fi += 1;
            }
            let end = fi;
            let anchor = own_path[start][2].0;
            let t0 = clip.times[start];
            for (k, slot) in target_pos.iter_mut().enumerate().take(end).skip(start) {
                let dt = clip.times[k] - t0;
                let ex = if clip.root_motion_mode == bonedry_core::RootMotionMode::Extract {
                    anchor.x
                } else {
                    anchor.x - speed_x * dt
                };
                *slot = Some(Vec2::new(ex, rest_ft_y));
            }
        }
        for (fi, tgt_opt) in target_pos.iter().enumerate().take(nf) {
            let Some(tgt) = *tgt_opt else { continue };
            let hip = own_path[fi][0].0;
            let d = tgt - hip;
            let dist = d.length().clamp((l1 - l2).abs() + 1e-3, reach);
            let base = d.y.atan2(d.x);
            let cos_a = ((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist)).clamp(-1.0, 1.0);
            let a = cos_a.acos();
            // Side-view facing +X: knee bends forward (+X => +a from downward vector)
            let u_ang = base + a;
            let knee = hip + Vec2::from_angle(u_ang) * l1;
            let l_ang = (tgt - knee).y.atan2((tgt - knee).x);
            // Out of reach, the foot stays on the leg.
            let ankle = knee + Vec2::from_angle(l_ang) * l2;
            leg.put(clip, fi, [(hip, u_ang), (knee, l_ang), (ankle, foot.1)]);
        }
    }
}

/// `track` run `passes` times through a five-frame bell. `mix` averages five neighbours with `BELL`, given the value they
/// surround. A clip that does not loop keeps its first and last frame.
fn smoothed<T: Copy>(track: &[T], looped: bool, passes: usize, mix: impl Fn(T, [T; 5]) -> T) -> Vec<T> {
    let last = track.len() - 1;
    let mut now = track.to_vec();
    for _ in 0..passes {
        let near = |i: usize, off: usize| {
            let k = (i + off) as isize - 2;
            now[if looped { k.rem_euclid(last as isize) } else { k.clamp(0, last as isize) } as usize]
        };
        now = (0..=last)
            .map(|i| if looped || (i > 0 && i < last) { mix(now[i], std::array::from_fn(|off| near(i, off))) } else { now[i] })
            .collect();
    }
    now
}

const BELL: [f64; 5] = [0.0625, 0.25, 0.375, 0.25, 0.0625];

/// The joints that hold a part to the one above it, from the root outwards, as (joint, track above, track of the part).
/// `full` tells which tracks have a pose at every frame.
fn held_joints(
    joints: impl Iterator<Item = (usize, LinkId, LinkId)>,
    tracks: &[LinkId],
    full: impl Fn(usize) -> bool,
) -> Vec<(usize, usize, usize)> {
    let place = |l: LinkId| tracks.iter().position(|&t| t == l).filter(|&ti| full(ti));
    joints.filter_map(|(j, above, part)| Some((j, place(above)?, place(part)?))).collect()
}

/// Zero-phase C2 smoothing pass on a 3D clip (`passes` iterations) that eliminates `LDLJ_JERK_SPIKE` and
/// `LOOP_SEAM_ROT` warnings while keeping feet ground-clamped. Joints stay as closed as they were.
pub fn apply_motion_polish_3d(rig: &RigGraph, clip: &mut Clip, passes: usize) {
    let nf = clip.num_frames();
    if nf < 5 {
        return;
    }
    clip.holds.clear();
    let (passes, looped) = (passes.clamp(1, 16), clip.looped);
    let smooth_path = |path: &[Vec3]| {
        smoothed(path, looped, passes, |_, near| near.iter().zip(BELL).fold(Vec3::ZERO, |sum, (&p, w)| sum + p * w))
    };

    let ids: Vec<LinkId> = clip.link_tracks.iter().map(|t| t.link_id).collect();
    let tree = rig.partition_spanning_tree().0;
    let held = held_joints(
        tree.iter().map(|j| (j.0, rig.joints[j.0].parent, rig.joints[j.0].child)),
        &ids,
        |ti| clip.link_tracks[ti].positions.len().min(clip.link_tracks[ti].rotations.len()) == nf,
    );
    // Where each joint sits on the part above it. A joint that does not slide keeps this place.
    let sockets: Vec<Vec<Vec3>> = held
        .iter()
        .map(|&(j, above, part)| {
            let (a, p) = (&clip.link_tracks[above], &clip.link_tracks[part]);
            let socket = |k: usize| {
                let pin = p.positions[k] + p.rotations[k].rotate_vec3(rig.joints[j].anchor_child);
                a.rotations[k].conjugate().rotate_vec3(pin - a.positions[k])
            };
            smooth_path(&(0..nf).map(socket).collect::<Vec<_>>())
        })
        .collect();
    for tr in &mut clip.link_tracks {
        tr.positions = smooth_path(&tr.positions);
        tr.rotations = smoothed(&tr.rotations, looped, passes, |centre, near| {
            let sum = near.iter().zip(BELL).fold([0.0; 4], |sum, (&q, w)| {
                let q = q.align_hemisphere(centre);
                [sum[0] + q.x * w, sum[1] + q.y * w, sum[2] + q.z * w, sum[3] + q.w * w]
            });
            Quat::from_xyzw(sum[0], sum[1], sum[2], sum[3]).normalize()
        });
    }
    for (&(j, above, part), socket) in held.iter().zip(&sockets) {
        for k in 0..nf {
            let a = &clip.link_tracks[above];
            let pin = a.positions[k] + a.rotations[k].rotate_vec3(socket[k]);
            let p = &mut clip.link_tracks[part];
            p.positions[k] = pin - p.rotations[k].rotate_vec3(rig.joints[j].anchor_child);
        }
    }

    // Re-clamp feet so no floor penetration occurs after smoothing
    for fi in 0..nf {
        let feet = clip.link_tracks.iter().filter(|tr| tr.link_name.contains("foot"));
        let lift = feet.map(|tr| rig.links[tr.link_id.0].rest_world.pos.z - tr.positions[fi].z).fold(0.0, f64::max);
        clip.link_tracks.iter_mut().for_each(|tr| tr.positions[fi].z += lift);
    }
}

/// Zero-phase C2 smoothing pass on a 2D clip (`passes` iterations). Joints stay as closed as they were.
pub fn apply_motion_polish_2d(rig: &Rig2D, clip: &mut Clip2D, passes: usize) {
    let nf = clip.num_frames();
    if nf < 5 {
        return;
    }
    clip.holds.clear();
    let (passes, looped) = (passes.clamp(1, 16), clip.looped);
    let smooth_path = |path: &[Vec2]| {
        smoothed(path, looped, passes, |_, near| near.iter().zip(BELL).fold(Vec2::ZERO, |sum, (&p, w)| sum + p * w))
    };

    let ids: Vec<LinkId> = clip.link_tracks.iter().map(|t| t.link_id).collect();
    let tree = rig.partition_spanning_tree().0;
    let held = held_joints(
        tree.iter().map(|j| (j.0, rig.joints[j.0].parent, rig.joints[j.0].child)),
        &ids,
        |ti| clip.link_tracks[ti].positions.len().min(clip.link_tracks[ti].angles.len()) == nf,
    );
    let sockets: Vec<Vec<Vec2>> = held
        .iter()
        .map(|&(j, above, part)| {
            let (a, p) = (&clip.link_tracks[above], &clip.link_tracks[part]);
            let socket = |k: usize| {
                let pin = p.positions[k] + Rot2::from_angle(p.angles[k]).rotate(rig.joints[j].anchor_child);
                Rot2::from_angle(-a.angles[k]).rotate(pin - a.positions[k])
            };
            smooth_path(&(0..nf).map(socket).collect::<Vec<_>>())
        })
        .collect();
    for tr in &mut clip.link_tracks {
        tr.positions = smooth_path(&tr.positions);
        tr.angles = smoothed(&tr.angles, looped, passes, |centre, near| {
            let (sx, sy) = near.iter().zip(BELL).fold((0.0, 0.0), |(x, y), (a, w)| (x + a.cos() * w, y + a.sin() * w));
            // Keep the whole turns, as in a roll.
            centre + angle_diff(centre, sy.atan2(sx))
        });
    }
    for (&(j, above, part), socket) in held.iter().zip(&sockets) {
        for k in 0..nf {
            let a = &clip.link_tracks[above];
            let pin = a.positions[k] + Rot2::from_angle(a.angles[k]).rotate(socket[k]);
            let p = &mut clip.link_tracks[part];
            p.positions[k] = pin - Rot2::from_angle(p.angles[k]).rotate(rig.joints[j].anchor_child);
        }
    }
    for fi in 0..nf {
        let feet = clip.link_tracks.iter().filter(|tr| tr.link_name.contains("foot"));
        let lift = feet.map(|tr| rig.links[tr.link_id.0].rest_world.pos.y - tr.positions[fi].y).fold(0.0, f64::max);
        clip.link_tracks.iter_mut().for_each(|tr| tr.positions[fi].y += lift);
    }
}
