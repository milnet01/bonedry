//! Physics-Clean `foot_lock` Analytic 2-Bone IK Pass & C2 Zero-Phase Jerk/Seam Motion Polish
//! for both 3D (`Clip`) and 2D (`Clip2D`).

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

/// A two-bone leg: thigh, shin and foot, with the tracks hanging from each.
pub(crate) struct Leg {
    links: [LinkId; 3],
    tracks: [usize; 3],
    hanging: Vec<(usize, usize)>,
}

impl Leg {
    /// The leg on side `L` or `R`; `None` when the rig or the clip lacks one of its bones.
    fn find(rig: &RigGraph, clip: &Clip, side: &str) -> Option<Self> {
        let ids: Vec<LinkId> = clip.link_tracks.iter().map(|t| t.link_id).collect();
        let joints: Vec<_> = rig.joints.iter().filter(|j| !j.is_loop_closure).map(|j| (j.child, j.parent)).collect();
        let (links, tracks) = leg_tracks(|name| rig.link_id(name), &ids, side)?;
        let mut hanging = hangers(&joints, &ids, links);
        let full = |t: &LinkTrack| t.positions.len().min(t.rotations.len()) >= clip.num_frames();
        hanging.retain(|&(ti, _)| full(&clip.link_tracks[ti]));
        Some(Self { links, tracks, hanging })
    }

    fn at(&self, clip: &Clip, frame: usize) -> [Transform; 3] {
        self.tracks.map(|ti| pose_at(clip, ti, frame))
    }

    /// Pose the leg at `frame`; whatever hangs from a bone moves with it.
    fn put(&self, clip: &mut Clip, frame: usize, pose: [Transform; 3]) {
        let before = self.at(clip, frame);
        for (ti, tf) in self.tracks.into_iter().zip(&pose) {
            set_pose(clip, ti, frame, tf);
        }
        for &(ti, bone) in &self.hanging {
            let on_bone = before[bone].inverse_rigid().compose(&pose_at(clip, ti, frame));
            set_pose(clip, ti, frame, &pose[bone].compose(&on_bone));
        }
    }
}

fn set_pose(clip: &mut Clip, track: usize, frame: usize, pose: &Transform) {
    let t = &mut clip.link_tracks[track];
    t.positions[frame] = pose.pos;
    t.rotations[frame] = pose.rot.normalize();
}

/// Stand both feet where they rest until `lift`, and `travel` further on from `land` (both fractions of the clip).
/// In the air each foot keeps its own path, blended into those two places.
pub(crate) fn plant_feet_3d(rig: &RigGraph, clip: &mut Clip, lift: f64, land: f64, travel: Vec3) {
    let nf = clip.num_frames();
    let stands = Stands::new(nf, lift, land);
    for side in ["L", "R"] {
        let Some(leg) = Leg::find(rig, clip, side) else { continue };
        let [thigh, shin, foot] = leg.links.map(|l| rig.links[l.0].rest_world);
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
            let turn = |from: Vec3, to: Vec3, rot: Quat| {
                Quat::from_rotation_arc(from.normalize_or_zero(), to.normalize_or_zero()).mul(rot)
            };
            // Where a bone turned to `rot` points; the clip's joints need not agree once smoothed.
            let points = |bone: &Transform, next: &Transform, rot: Quat| {
                rot.mul(bone.rot.conjugate()).rotate_vec3(next.pos - bone.pos)
            };
            let pose = |pos: Vec3, rot: Quat| Transform { pos, rot, ..Transform::IDENTITY };
            let new = [
                pose(hip.pos, turn(points(&thigh, &shin, hip.rot), ik.mid - hip.pos, hip.rot)),
                pose(ik.mid, turn(points(&shin, &foot, knee.rot), ik.end - ik.mid, knee.rot)),
                pose(ik.end, Quat::IDENTITY.slerp(dq, w).mul(own.rot)),
            ];
            leg.put(clip, fi, new);
        }
    }
}

/// The thigh, shin and foot on `side`, as links and as places in `tracks`, the links the clip has tracks for.
fn leg_tracks(
    link: impl Fn(&str) -> Option<LinkId>,
    tracks: &[LinkId],
    side: &str,
) -> Option<([LinkId; 3], [usize; 3])> {
    let bone = |name: &str| link(&format!("{name}_{side}"));
    let links = [bone("thigh")?, bone("shin")?, bone("foot")?];
    let place = |l: LinkId| tracks.iter().position(|&t| t == l);
    Some((links, [place(links[0])?, place(links[1])?, place(links[2])?]))
}

/// The places in `tracks` of the links hanging below `chain`, each with the place in `chain` of the link
/// it hangs from. `joints` are (child, parent) pairs.
fn hangers(joints: &[(LinkId, LinkId)], tracks: &[LinkId], chain: [LinkId; 3]) -> Vec<(usize, usize)> {
    let parent = |l: LinkId| joints.iter().find(|j| j.0 == l).map(|j| j.1);
    let holder = |l: LinkId| {
        std::iter::successors(Some(l), |&l| parent(l))
            .take(joints.len() + 1)
            .find_map(|l| chain.iter().position(|&c| c == l))
    };
    let below = tracks.iter().enumerate().filter(|(_, l)| !chain.contains(l));
    below.filter_map(|(ti, &l)| Some((ti, holder(l)?))).collect()
}

fn pose_at(clip: &Clip, track: usize, frame: usize) -> Transform {
    let t = &clip.link_tracks[track];
    Transform { pos: t.positions[frame], rot: t.rotations[frame], ..Transform::IDENTITY }
}

/// Pin 3D stance feet (`foot_L`/`foot_R`) to exact world ground contacts via analytic 2-bone leg IK
/// with smooth quintic blend-in/out, eliminating `FOOT_SLIDE` warnings on lunges, slashes, and retargets.
/// Whatever hangs from the leg, such as the toes, moves with the bone it hangs from.
pub fn apply_foot_lock_3d(rig: &RigGraph, clip: &mut Clip, stance_thresh_m: f64) {
    let nf = clip.num_frames();
    if nf < 3 {
        return;
    }
    let thresh = stance_thresh_m.clamp(0.005, 0.15);
    for side in ["L", "R"] {
        let Some(leg) = Leg::find(rig, clip, side) else { continue };
        let [th_ti, _, ft_ti] = leg.tracks;
        let [thigh, shin, foot] = leg.links.map(|l| rig.links[l.0].rest_world);
        let rest_ft_z = foot.pos.z;
        let l1 = (shin.pos - thigh.pos).length().max(0.2);
        let l2 = (foot.pos - shin.pos).length().max(0.2);
        let th_rest_dir = (shin.pos - thigh.pos).normalize_or_zero();
        let sh_rest_dir = (foot.pos - shin.pos).normalize_or_zero();

        let is_stance: Vec<bool> = (0..nf)
            .map(|fi| clip.link_tracks[ft_ti].positions[fi].z <= rest_ft_z + thresh)
            .collect();

        // Compute locked target per stance interval (anchor at start of stance, accounting for declared speed)
        // An in-place clip moves the world backward at its travel velocity.
        let velocity = clip.in_place_velocity();
        let mut target_pos: Vec<Option<Vec3>> = vec![None; nf];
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
            let end = fi; // exclusive
            let anchor = clip.link_tracks[ft_ti].positions[start];
            let t0 = clip.times[start];
            for (k, slot) in target_pos.iter_mut().enumerate().take(end).skip(start) {
                let dt = clip.times[k] - t0;
                let expected = anchor - velocity * dt;
                *slot = Some(Vec3::new(expected.x, expected.y, rest_ft_z));
            }
        }

        // Solve 2-bone analytic leg IK toward each locked foot target with the knee bending forward
        for (fi, tgt_opt) in target_pos.iter().enumerate().take(nf) {
            let Some(tgt) = *tgt_opt else { continue };
            let hip = clip.link_tracks[th_ti].positions[fi];
            let to_t = tgt - hip;
            let dist = to_t.length().clamp((l1 - l2).abs() + 1e-3, (l1 + l2) * 0.996);
            let dir = to_t.normalize_or_zero();
            if dir.length_sq() < 1e-6 {
                continue;
            }
            let cos_a = ((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist)).clamp(-1.0, 1.0);
            let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
            let pole_hint = clip.facing();
            let pole = (pole_hint - dir * pole_hint.dot(dir)).normalize_or_zero();
            let pole = if pole.length_sq() > 1e-4 { pole } else { pole_hint };
            let knee = hip + dir * (l1 * cos_a) + pole * (l1 * sin_a);
            let u_dir = (knee - hip).normalize_or_zero();
            let l_dir = (tgt - knee).normalize_or_zero();
            let pose = |pos: Vec3, rot: Quat| Transform { pos, rot, ..Transform::IDENTITY };
            let new = [
                pose(hip, Quat::from_rotation_arc(th_rest_dir, u_dir).mul(thigh.rot).normalize()),
                pose(knee, Quat::from_rotation_arc(sh_rest_dir, l_dir).mul(shin.rot).normalize()),
                pose(tgt, foot.rot),
            ];
            leg.put(clip, fi, new);
        }
    }
}

/// The 2D twin of `plant_feet_3d`; `travel` is along X.
pub(crate) fn plant_feet_2d(rig: &Rig2D, clip: &mut Clip2D, lift: f64, land: f64, travel: f64) {
    let nf = clip.num_frames();
    let stands = Stands::new(nf, lift, land);
    for side in ["L", "R"] {
        let Some(leg) = Leg2D::find(rig, clip, side) else { continue };
        let [thigh, shin, foot] = leg.links.map(|l| rig.links[l.0].rest_world);
        let (l1, l2) = ((shin.pos - thigh.pos).length(), (foot.pos - shin.pos).length());
        let own_path: Vec<_> = (0..nf).map(|fi| leg.at(clip, fi)).collect();
        for (fi, &[hip, _, own]) in own_path.iter().enumerate() {
            let (landing, from, w) = stands.at(fi);
            let spot = foot.pos + Vec2::new(if landing { travel } else { 0.0 }, 0.0);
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
                (hip.0, thigh.rot.angle() + ik.angle1 - (shin.pos - thigh.pos).angle()),
                (ik.mid, shin.rot.angle() + ik.angle2 - (foot.pos - shin.pos).angle()),
                (ik.end, own.1 + angle_diff(planted_angle, foot.rot.angle()) * w),
            ];
            leg.put(clip, fi, new);
        }
    }
}

/// `Leg` for a 2D rig; a pose is a place and an angle.
struct Leg2D {
    links: [LinkId; 3],
    tracks: [usize; 3],
    hanging: Vec<(usize, usize)>,
}

impl Leg2D {
    fn find(rig: &Rig2D, clip: &Clip2D, side: &str) -> Option<Self> {
        let ids: Vec<LinkId> = clip.link_tracks.iter().map(|t| t.link_id).collect();
        let joints: Vec<_> = rig.joints.iter().filter(|j| !j.is_loop_closure).map(|j| (j.child, j.parent)).collect();
        let (links, tracks) = leg_tracks(|name| rig.link_id(name), &ids, side)?;
        Some(Self { links, tracks, hanging: hangers(&joints, &ids, links) })
    }

    fn at(&self, clip: &Clip2D, frame: usize) -> [(Vec2, f64); 3] {
        self.tracks.map(|ti| (clip.link_tracks[ti].positions[frame], clip.link_tracks[ti].angles[frame]))
    }

    fn put(&self, clip: &mut Clip2D, frame: usize, pose: [(Vec2, f64); 3]) {
        let before = self.at(clip, frame);
        // The nearest equal angle, so that a clip whose angles run on past half a turn keeps doing so.
        let turns: [f64; 3] = std::array::from_fn(|i| angle_diff(before[i].1, pose[i].1));
        for ((ti, (pos, _)), turn) in self.tracks.into_iter().zip(pose).zip(turns) {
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
        let [th_id, sh_id, ft_id] = leg.links;
        let [th_ti, _, ft_ti] = leg.tracks;
        let rest_ft_y = rig.links[ft_id.0].rest_world.pos.y;
        let l1 = rig.links[th_id.0].bone_length.unwrap_or(0.42).max(0.15);
        let l2 = rig.links[sh_id.0].bone_length.unwrap_or(0.40).max(0.15);
        let speed_x = clip.declared_speed_mps.unwrap_or(0.0);
        // As straight as the leg is at rest, or nearly straight, where the knee would snap.
        let rest_leg = rig.links[ft_id.0].rest_world.pos.distance(rig.links[th_id.0].rest_world.pos);
        let reach = rest_leg.clamp((l1 + l2) * 0.996, l1 + l2);

        let is_stance: Vec<bool> = (0..nf)
            .map(|fi| clip.link_tracks[ft_ti].positions[fi].y <= rest_ft_y + thresh)
            .collect();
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
            let anchor = clip.link_tracks[ft_ti].positions[start];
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
            let hip = clip.link_tracks[th_ti].positions[fi];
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
            leg.put(clip, fi, [(hip, u_ang), (knee, l_ang), (ankle, rig.links[ft_id.0].rest_world.rot.angle())]);
        }
    }
}

/// Zero-phase C2 Gaussian/Savitzky-style smoothing pass on a 3D clip (`passes` iterations)
/// that eliminates `LDLJ_JERK_SPIKE` and `LOOP_SEAM_ROT` warnings while keeping feet ground-clamped.
pub fn apply_motion_polish_3d(rig: &RigGraph, clip: &mut Clip, passes: usize) {
    let nf = clip.num_frames();
    if nf < 5 {
        return;
    }
    clip.holds.clear();
    let iters = passes.clamp(1, 16);
    let looped = clip.looped;
    let kern: [f64; 5] = [0.0625, 0.25, 0.375, 0.25, 0.0625];

    for tr in &mut clip.link_tracks {
        // Skip locked foot links if they are completely stationary
        let mut p_cur = tr.positions.clone();
        let mut r_cur = tr.rotations.clone();
        for _ in 0..iters {
            let mut p_next = p_cur.clone();
            let mut r_next = r_cur.clone();
            let period = nf - 1;
            for i in 0..nf {
                if !looped && (i == 0 || i == nf - 1) {
                    continue;
                }
                let mut ps = Vec3::ZERO;
                let mut qx = 0.0;
                let mut qy = 0.0;
                let mut qz = 0.0;
                let mut qw = 0.0;
                let ref_q = r_cur[i];
                for (ki, &w) in kern.iter().enumerate() {
                    let off = ki as isize - 2;
                    let idx = if looped {
                        ((i as isize + off).rem_euclid(period as isize)) as usize
                    } else {
                        (i as isize + off).clamp(0, (nf - 1) as isize) as usize
                    };
                    ps += p_cur[idx] * w;
                    let mut q = r_cur[idx];
                    if q.x * ref_q.x + q.y * ref_q.y + q.z * ref_q.z + q.w * ref_q.w < 0.0 {
                        q = Quat::from_xyzw(-q.x, -q.y, -q.z, -q.w);
                    }
                    qx += q.x * w;
                    qy += q.y * w;
                    qz += q.z * w;
                    qw += q.w * w;
                }
                p_next[i] = ps;
                r_next[i] = Quat::from_xyzw(qx, qy, qz, qw).normalize();
            }
            if looped {
                p_next[nf - 1] = p_next[0];
                r_next[nf - 1] = r_next[0];
            }
            p_cur = p_next;
            r_cur = r_next;
        }
        tr.positions = p_cur;
        tr.rotations = r_cur;
    }

    // Re-clamp feet so no floor penetration occurs after smoothing
    let _ = smoothstep5(1.0);
    for fi in 0..nf {
        let mut lift = 0.0_f64;
        for tr in &clip.link_tracks {
            if tr.link_name.contains("foot") {
                let rz = rig.links[tr.link_id.0].rest_world.pos.z;
                if tr.positions[fi].z < rz {
                    lift = lift.max(rz - tr.positions[fi].z);
                }
            }
        }
        if lift > 0.0 {
            for tr in &mut clip.link_tracks {
                tr.positions[fi].z += lift;
            }
        }
    }
}

/// Zero-phase C2 smoothing pass on a 2D clip (`passes` iterations).
pub fn apply_motion_polish_2d(rig: &Rig2D, clip: &mut Clip2D, passes: usize) {
    let nf = clip.num_frames();
    if nf < 5 {
        return;
    }
    clip.holds.clear();
    let iters = passes.clamp(1, 16);
    let looped = clip.looped;
    let kern: [f64; 5] = [0.0625, 0.25, 0.375, 0.25, 0.0625];
    for tr in &mut clip.link_tracks {
        let mut p_cur = tr.positions.clone();
        let mut a_cur = tr.angles.clone();
        for _ in 0..iters {
            let mut p_next = p_cur.clone();
            let mut a_next = a_cur.clone();
            let period = nf - 1;
            for i in 0..nf {
                if !looped && (i == 0 || i == nf - 1) {
                    continue;
                }
                let mut ps = Vec2::ZERO;
                let mut sx = 0.0;
                let mut sy = 0.0;
                for (ki, &w) in kern.iter().enumerate() {
                    let off = ki as isize - 2;
                    let idx = if looped {
                        ((i as isize + off).rem_euclid(period as isize)) as usize
                    } else {
                        (i as isize + off).clamp(0, (nf - 1) as isize) as usize
                    };
                    ps += p_cur[idx] * w;
                    sx += a_cur[idx].cos() * w;
                    sy += a_cur[idx].sin() * w;
                }
                p_next[i] = ps;
                // Keep the whole turns, as in a roll.
                a_next[i] = a_cur[i] + angle_diff(a_cur[i], sy.atan2(sx));
            }
            if looped {
                p_next[nf - 1] = p_next[0];
                a_next[nf - 1] = a_cur[nf - 1] + angle_diff(a_cur[nf - 1], a_next[0]);
            }
            p_cur = p_next;
            a_cur = a_next;
        }
        tr.positions = p_cur;
        tr.angles = a_cur;
    }
    for fi in 0..nf {
        let mut lift = 0.0_f64;
        for tr in &clip.link_tracks {
            if tr.link_name.contains("foot") {
                let ry = rig.links[tr.link_id.0].rest_world.pos.y;
                if tr.positions[fi].y < ry {
                    lift = lift.max(ry - tr.positions[fi].y);
                }
            }
        }
        if lift > 0.0 {
            for tr in &mut clip.link_tracks {
                tr.positions[fi].y += lift;
            }
        }
    }
}
