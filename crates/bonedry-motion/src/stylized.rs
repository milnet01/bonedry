//! Stylized & Combat-Feel Animation Operators (3D & 2D):
//! - `stepped`: "On-2s" / "On-3s" quantized pose holds with optional smooth 60fps root motion
//!   (Blender Studio *Playable Stop Motion in Godot* technique).
//! - `squash_stretch`: Volume-preserving non-uniform bone scaling `(1/sqrt(s), 1/sqrt(s), s)`
//!   driven by vertical acceleration or an impact pulse window (*Fortnite* / *Spider-Verse* feel).
//! - `hitstop`: Impact freeze frames with damped high-frequency micro-shake and gameplay events.
//! - `jiggle_bone`: Parent-acceleration-driven under-damped spring dynamics on secondary bones
//!   (chest, shoulders, pauldrons, belly, ears, tail — Santa Monica *God of War Ragnarök* style).

use bonedry_core::{AnimEvent, Clip, Clip2D, Quat, Rig2D, RigGraph, Rot2, Vec2, Vec3};

/// Quantize bone poses on a 3D [`Clip`] to `target_fps` (e.g. `12.0` for "on-2s", `8.0` for "on-3s")
/// while optionally keeping root translation smooth at native clip FPS for responsive game controls.
pub fn apply_stepped_3d(rig: &RigGraph, clip: &mut Clip, target_fps: f64, keep_root_smooth: bool) {
    let nf = clip.num_frames();
    if nf < 3 {
        return;
    }
    let step_fps = target_fps.clamp(2.0, clip.fps.max(2.0));
    let stride = (clip.fps / step_fps).round().max(1.0) as usize;
    clip.is_stylized_stepped = true;
    if stride <= 1 {
        return;
    }

    let root_id = rig.root;
    let orig_root_pos: Vec<Vec3> = clip
        .link_tracks
        .iter()
        .find(|t| t.link_id == root_id)
        .map(|t| t.positions.clone())
        .unwrap_or_default();

    for tr in &mut clip.link_tracks {
        let is_root = tr.link_id == root_id;
        let is_foot = tr.link_name.contains("foot") || tr.link_name.contains("toe");
        let orig_p = tr.positions.clone();
        let orig_r = tr.rotations.clone();
        let orig_s = tr.scales.clone();

        for fi in 0..nf {
            if clip.looped && fi == nf - 1 {
                tr.positions[fi] = tr.positions[0];
                tr.rotations[fi] = tr.rotations[0];
                tr.scales[fi] = tr.scales[0];
                continue;
            }
            let hold = (fi / stride) * stride;
            let hold = hold.min(nf - 1);
            if keep_root_smooth && !orig_root_pos.is_empty() {
                // Keep full-rate root translation & grounded feet while stepping upper-body pose holds
                let root_delta = orig_root_pos[fi] - orig_root_pos[hold];
                tr.positions[fi] = if is_root || is_foot {
                    orig_p[fi]
                } else {
                    orig_p[hold] + root_delta
                };
            } else {
                tr.positions[fi] = if is_foot { orig_p[fi] } else { orig_p[hold] };
            }
            tr.rotations[fi] = orig_r[hold];
            tr.scales[fi] = orig_s[hold];
        }
    }

    // Keep feet clamped above rest ground plane after quantized hold
    let mut lifts = vec![Vec3::ZERO; nf];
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
            lifts[fi].z = lift;
        }
    }

    // Garments and hair hold with the body.
    let looped = clip.looped;
    clip.holds = hold_frames_of(&clip.holds, nf, |fi| stepped_from::<Vec3>(fi, nf, stride, looped, &[]).0);
    for frames in clip.soft_frames_mut() {
        rearrange(frames, |fi| {
            let (hold, slide) = stepped_from(fi, nf, stride, looped, if keep_root_smooth { &orig_root_pos } else { &[] });
            (hold, slide.unwrap_or(Vec3::ZERO) + lifts[fi])
        });
    }

    for jt in &mut clip.joint_tracks {
        let orig = jt.values.clone();
        for fi in 0..nf {
            if clip.looped && fi == nf - 1 {
                jt.values[fi] = jt.values[0];
            } else {
                let hold = ((fi / stride) * stride).min(nf - 1);
                jt.values[fi] = orig[hold];
            }
        }
    }
}

/// Quantize bone poses on a 2D [`Clip2D`] to `target_fps` ("on-2s" / "on-3s") while optionally
/// keeping root translation smooth at native clip FPS.
pub fn apply_stepped_2d(rig: &Rig2D, clip: &mut Clip2D, target_fps: f64, keep_root_smooth: bool) {
    let nf = clip.num_frames();
    if nf < 3 {
        return;
    }
    let step_fps = target_fps.clamp(2.0, clip.fps.max(2.0));
    let stride = (clip.fps / step_fps).round().max(1.0) as usize;
    clip.is_stylized_stepped = true;
    if stride <= 1 {
        return;
    }

    let root_id = rig.root;
    let orig_root_pos: Vec<Vec2> = clip
        .link_tracks
        .iter()
        .find(|t| t.link_id == root_id)
        .map(|t| t.positions.clone())
        .unwrap_or_default();

    for tr in &mut clip.link_tracks {
        let is_root = tr.link_id == root_id;
        let is_foot = tr.link_name.contains("foot") || tr.link_name.contains("toe");
        let orig_p = tr.positions.clone();
        let orig_a = tr.angles.clone();
        let orig_s = tr.scales.clone();
        let orig_sh = tr.shears.clone();

        for fi in 0..nf {
            if clip.looped && fi == nf - 1 {
                tr.positions[fi] = tr.positions[0];
                tr.angles[fi] = tr.angles[0];
                tr.scales[fi] = tr.scales[0];
                tr.shears[fi] = tr.shears[0];
                continue;
            }
            let hold = ((fi / stride) * stride).min(nf - 1);
            if keep_root_smooth && !orig_root_pos.is_empty() {
                let root_delta = orig_root_pos[fi] - orig_root_pos[hold];
                tr.positions[fi] = if is_root || is_foot {
                    orig_p[fi]
                } else {
                    orig_p[hold] + root_delta
                };
            } else {
                tr.positions[fi] = if is_foot { orig_p[fi] } else { orig_p[hold] };
            }
            tr.angles[fi] = orig_a[hold];
            tr.scales[fi] = orig_s[hold];
            tr.shears[fi] = orig_sh[hold];
        }
    }

    // Garments hold with the body.
    clip.holds = hold_frames_of(&clip.holds, nf, |fi| stepped_from::<Vec2>(fi, nf, stride, clip.looped, &[]).0);
    for track in &mut clip.cloth_tracks {
        rearrange(&mut track.frames, |fi| {
            let (hold, slide) = stepped_from(fi, nf, stride, clip.looped, if keep_root_smooth { &orig_root_pos } else { &[] });
            (hold, slide.unwrap_or(Vec2::ZERO))
        });
    }
}

/// The frame a stepped clip holds at `fi`, and how far the root, when it stays smooth, slides on from there.
fn stepped_from<V: Copy + std::ops::Sub<Output = V>>(fi: usize, nf: usize, stride: usize, looped: bool, root: &[V]) -> (usize, Option<V>) {
    let hold = if looped && fi == nf - 1 { 0 } else { (fi / stride) * stride };
    let slide = if looped && fi == nf - 1 { None } else { root.get(fi).map(|&at| at - root[hold]) };
    (hold, slide)
}

/// The holds of a clip whose frame `i` now shows its frame `shown(i)`.
fn hold_frames_of(old: &[usize], nf: usize, shown: impl Fn(usize) -> usize) -> Vec<usize> {
    (0..nf).map(|fi| old.get(shown(fi)).copied().unwrap_or(shown(fi))).collect()
}

/// Show at each frame an earlier one, moved: `from` gives its number and by how much.
fn rearrange<V: Copy + std::ops::Add<Output = V>>(frames: &mut Vec<Vec<V>>, from: impl Fn(usize) -> (usize, V)) {
    let old = std::mem::take(frames);
    *frames = (0..old.len())
        .map(|fi| {
            let (k, by) = from(fi);
            old[k].iter().map(|&p| p + by).collect()
        })
        .collect();
}

/// Apply exact volume-preserving 3D squash & stretch (`sx * sy * sz == 1.0`) to selected bones
/// (or all core torso/limb bones when `bones` is empty).
///
/// If `pulse_at` is `Some(t)`, applies a crisp bell-shaped impact squash/stretch centered at `t`
/// over `pulse_window` seconds; otherwise derives stretch automatically from root vertical velocity
/// and squash from peak vertical acceleration (jump takeoff / landing compression).
pub fn apply_squash_stretch_3d(
    rig: &RigGraph,
    clip: &mut Clip,
    bones: &[String],
    amount: f64,
    pulse_at: Option<f64>,
    pulse_window: f64,
) {
    let nf = clip.num_frames();
    if nf < 3 {
        return;
    }
    let amp = amount.clamp(-0.6, 0.6);
    if amp.abs() < 1e-6 {
        return;
    }
    clip.is_stylized_stepped = true;
    let dt = (clip.duration / ((nf - 1) as f64)).max(1e-4);

    // Compute per-frame axial stretch factor `s(t)` (s > 1 => stretch along Z, s < 1 => squash)
    let mut s_curve = vec![1.0_f64; nf];
    if let Some(t_hit) = pulse_at {
        let half_w = (pulse_window * 0.5).max(dt);
        for (fi, &t) in clip.times.iter().enumerate() {
            let u = ((t - t_hit) / half_w).abs();
            if u < 1.0 {
                // Smooth raised-cosine pulse: compresses then rebounds slightly
                let env = 0.5 * (1.0 + (std::f64::consts::PI * u).cos());
                s_curve[fi] = (1.0 - amp * env).clamp(0.55, 1.65);
            }
        }
    } else if let Some(root_tr) = clip.link_tracks.iter().find(|t| t.link_id == rig.root) {
        let mut max_signal = 0.5_f64;
        let mut raw = vec![0.0_f64; nf];
        for fi in 0..nf {
            let im1 = if fi > 0 { fi - 1 } else if clip.looped { nf - 2 } else { 0 };
            let ip1 = if fi + 1 < nf { fi + 1 } else if clip.looped { 1 } else { nf - 1 };
            let vz = (root_tr.positions[ip1].z - root_tr.positions[im1].z) / (2.0 * dt);
            let az = (root_tr.positions[ip1].z - 2.0 * root_tr.positions[fi].z
                + root_tr.positions[im1].z)
                / (dt * dt);
            // Moving fast vertically stretches; landing (positive upward deceleration) squashes
            let sig = vz.abs() * 0.35 - az * 0.04;
            raw[fi] = sig;
            max_signal = max_signal.max(sig.abs());
        }
        for fi in 0..nf {
            let norm = (raw[fi] / max_signal).clamp(-1.0, 1.0);
            s_curve[fi] = (1.0 + amp * norm).clamp(0.60, 1.60);
        }
        if clip.looped {
            s_curve[nf - 1] = s_curve[0];
        }
    }

    for tr in &mut clip.link_tracks {
        let selected = if bones.is_empty() {
            true
        } else {
            bones.iter().any(|b| b == &tr.link_name)
        };
        if !selected {
            continue;
        }
        for fi in 0..nf {
            let sz = s_curve[fi];
            let sxy = 1.0 / sz.sqrt();
            tr.scales[fi] = Vec3::new(
                tr.scales[fi].x * sxy,
                tr.scales[fi].y * sxy,
                tr.scales[fi].z * sz,
            );
        }
    }
}

/// When a clip held at frame `hit` shows what it showed at time `t`; frame `i` of the held clip shows
/// frame `source(i)` of the old one. Up to the hit nothing moves.
fn time_after_hold(times: &[f64], hit: usize, source: &dyn Fn(usize) -> usize, t: f64) -> f64 {
    if t <= times[hit] + 1e-9 {
        return t;
    }
    let shown = |i: usize| times[source(i)];
    let Some(i) = (hit + 1..times.len()).find(|&i| shown(i) >= t - 1e-9) else { return t };
    let part = (t - shown(i - 1)) / (shown(i) - shown(i - 1));
    times[i - 1] + part * (times[i] - times[i - 1])
}

/// Insert crisp impact hitstop freeze frames into a 3D [`Clip`] at timestamp `at_time`,
/// holding the impact pose for `hold_frames` with optional damped micro-shake (`shake_m`),
/// while emitting `"hitstop_start"` and `"hitstop_end"` events.
pub fn apply_hitstop_3d(clip: &mut Clip, at_time: f64, hold_frames: usize, shake_m: f64) {
    let nf = clip.num_frames();
    if nf < 4 || hold_frames == 0 {
        return;
    }
    let hit_idx = clip
        .times
        .partition_point(|&t| t < at_time)
        .min(nf.saturating_sub(2));
    let hold = hold_frames.min(nf.saturating_sub(hit_idx + 1));
    if hold == 0 {
        return;
    }
    clip.is_stylized_stepped = true;

    // Remap original frame index `src(fi)` so `hit_idx..hit_idx+hold` holds `hit_idx`,
    // and the remaining tail compresses smoothly into `hit_idx+hold..nf` preserving duration & endpoint.
    let tail_dst = nf - 1 - (hit_idx + hold);
    let tail_src = nf - 1 - hit_idx;
    let map_idx = |fi: usize| -> usize {
        if fi <= hit_idx {
            fi
        } else if fi < hit_idx + hold {
            hit_idx
        } else if tail_dst == 0 {
            nf - 1
        } else {
            let u = (fi - (hit_idx + hold)) as f64 / (tail_dst as f64);
            (hit_idx + (u * tail_src as f64).round() as usize).min(nf - 1)
        }
    };
    // The body trembles while it holds, less and less.
    let shake = |fi: usize| {
        if fi < hit_idx || fi >= hit_idx + hold || shake_m <= 1e-6 {
            return Vec3::ZERO;
        }
        let k = fi - hit_idx;
        let by = shake_m * (1.0 - k as f64 / hold as f64) * if k % 2 == 0 { 1.0 } else { -1.0 };
        Vec3::new(by, -0.5 * by, 0.0)
    };

    for tr in &mut clip.link_tracks {
        let is_foot = tr.link_name.contains("foot") || tr.link_name.contains("toe");
        let orig_p = tr.positions.clone();
        let orig_r = tr.rotations.clone();
        let orig_s = tr.scales.clone();
        for fi in 0..nf {
            let si = map_idx(fi);
            let mut p = orig_p[si];
            // Keep planted stance feet anchored during impact micro-shake to prevent foot slide
            if !is_foot {
                p += shake(fi);
            }
            tr.positions[fi] = p;
            tr.rotations[fi] = orig_r[si];
            tr.scales[fi] = orig_s[si];
        }
    }
    for jt in &mut clip.joint_tracks {
        let orig = jt.values.clone();
        for fi in 0..nf {
            jt.values[fi] = orig[map_idx(fi)];
        }
    }

    for frames in clip.soft_frames_mut() {
        rearrange(frames, |fi| (map_idx(fi), shake(fi)));
    }
    clip.holds = hold_frames_of(&clip.holds, nf, map_idx);
    let times = clip.times.clone();
    clip.move_marks(&|t| time_after_hold(&times, hit_idx, &map_idx, t));
    let t_start = clip.times[hit_idx];
    let t_end = clip.times[(hit_idx + hold).min(nf - 1)];
    clip.events.push(AnimEvent {
        name: "hitstop_start".into(),
        time: t_start,
        value: Some(format!("frames={hold}")),
    });
    clip.events.push(AnimEvent {
        name: "hitstop_end".into(),
        time: t_end,
        value: None,
    });
}

/// Insert crisp impact hitstop freeze frames into a 2D [`Clip2D`] at `at_time`.
pub fn apply_hitstop_2d(clip: &mut Clip2D, at_time: f64, hold_frames: usize, shake_m: f64) {
    let nf = clip.num_frames();
    if nf < 4 || hold_frames == 0 {
        return;
    }
    let hit_idx = clip
        .times
        .partition_point(|&t| t < at_time)
        .min(nf.saturating_sub(2));
    let hold = hold_frames.min(nf.saturating_sub(hit_idx + 1));
    if hold == 0 {
        return;
    }
    clip.is_stylized_stepped = true;

    let tail_dst = nf - 1 - (hit_idx + hold);
    let tail_src = nf - 1 - hit_idx;
    let map_idx = |fi: usize| -> usize {
        if fi <= hit_idx {
            fi
        } else if fi < hit_idx + hold {
            hit_idx
        } else if tail_dst == 0 {
            nf - 1
        } else {
            let u = (fi - (hit_idx + hold)) as f64 / (tail_dst as f64);
            (hit_idx + (u * tail_src as f64).round() as usize).min(nf - 1)
        }
    };
    // The body trembles while it holds, less and less.
    let shake = |fi: usize| {
        if fi < hit_idx || fi >= hit_idx + hold || shake_m <= 1e-6 {
            return Vec2::ZERO;
        }
        let k = fi - hit_idx;
        let by = shake_m * (1.0 - k as f64 / hold as f64) * if k % 2 == 0 { 1.0 } else { -1.0 };
        Vec2::new(by, -0.4 * by)
    };

    for tr in &mut clip.link_tracks {
        let is_foot = tr.link_name.contains("foot") || tr.link_name.contains("toe");
        let orig_p = tr.positions.clone();
        let orig_a = tr.angles.clone();
        let orig_s = tr.scales.clone();
        let orig_sh = tr.shears.clone();
        for fi in 0..nf {
            let si = map_idx(fi);
            let mut p = orig_p[si];
            if !is_foot {
                p += shake(fi);
            }
            tr.positions[fi] = p;
            tr.angles[fi] = orig_a[si];
            tr.scales[fi] = orig_s[si];
            tr.shears[fi] = orig_sh[si];
        }
    }

    for track in &mut clip.cloth_tracks {
        rearrange(&mut track.frames, |fi| (map_idx(fi), shake(fi)));
    }
    clip.holds = hold_frames_of(&clip.holds, nf, map_idx);
    let times = clip.times.clone();
    clip.move_marks(&|t| time_after_hold(&times, hit_idx, &map_idx, t));
    let t_start = clip.times[hit_idx];
    let t_end = clip.times[(hit_idx + hold).min(nf - 1)];
    clip.events.push(AnimEvent {
        name: "hitstop_start".into(),
        time: t_start,
        value: Some(format!("frames={hold}")),
    });
    clip.events.push(AnimEvent {
        name: "hitstop_end".into(),
        time: t_end,
        value: None,
    });
}

/// Apply parent-acceleration-driven dynamic spring jiggle to selected 3D bones (e.g. chest,
/// pauldrons, head, belly, tail — *God of War Ragnarök* dynamic bone jiggle technique).
///
/// Uses semi-implicit under-damped spring integration with periodic warm-up on looped clips so
/// recoil & overshoot wrap seamlessly across `t = 0 == t = duration`.
pub fn apply_jiggle_bone_3d(
    rig: &RigGraph,
    clip: &mut Clip,
    bone_names: &[String],
    stiffness: f64,
    damping: f64,
    amp: f64,
    gravity_sag: f64,
) {
    let nf = clip.num_frames();
    if nf < 4 {
        return;
    }
    let dt = (clip.duration / ((nf - 1) as f64)).max(1e-4);
    let k = stiffness.clamp(8.0, 400.0);
    let c = damping.clamp(0.5, 40.0);
    let gain = amp.clamp(0.0, 2.0);
    let substeps = 4usize;
    let h = dt / (substeps as f64);
    let warm_cycles = if clip.looped { 2usize } else { 0usize };

    for tr in &mut clip.link_tracks {
        let matched = if bone_names.is_empty() {
            tr.link_name.contains("chest")
                || tr.link_name.contains("head")
                || tr.link_name.contains("tail")
        } else {
            bone_names.iter().any(|b| b == &tr.link_name)
        };
        if !matched || tr.positions.len() < nf || tr.rotations.len() < nf {
            continue;
        }

        // Compute driving inertial acceleration `-a(t)` of the bone
        let mut accel = vec![Vec3::ZERO; nf];
        for fi in 0..nf {
            let im1 = if fi > 0 { fi - 1 } else if clip.looped { nf - 2 } else { 0 };
            let ip1 = if fi + 1 < nf { fi + 1 } else if clip.looped { 1 } else { nf - 1 };
            let a = (tr.positions[ip1] - tr.positions[fi] * 2.0 + tr.positions[im1]) / (dt * dt);
            // Clamp extreme impulses to keep jiggle physically bounded
            let mag = a.length();
            accel[fi] = if mag > 45.0 { a * (45.0 / mag) } else { a };
        }

        let mut x = Vec3::ZERO;
        let mut v = Vec3::ZERO;
        let mut disp = vec![Vec3::ZERO; nf];
        let total_steps = warm_cycles * (nf - 1) + nf;

        for step in 0..total_steps {
            let fi = if clip.looped {
                step % (nf - 1)
            } else {
                step.min(nf - 1)
            };
            let drive = -accel[fi] * gain + Vec3::new(0.0, 0.0, -gravity_sag);
            for _ in 0..substeps {
                let f = drive - x * k - v * c;
                v += f * h;
                x += v * h;
                let len = x.length();
                if len > 0.018 {
                    x *= 0.018 / len;
                }
            }
            if step >= warm_cycles * (nf - 1) {
                let out_i = step - warm_cycles * (nf - 1);
                if out_i < nf {
                    disp[out_i] = x;
                }
            }
        }
        if clip.looped {
            disp[nf - 1] = disp[0];
        }

        let tail = rig.links.get(tr.link_id.0).and_then(|l| l.bone_tail_local);
        for fi in 0..nf {
            tr.positions[fi] += disp[fi];
            // The free end of the part lags too, whichever way it points: up, for a part without a direction.
            let along = tail.map_or(Vec3::Z, |t| tr.rotations[fi].rotate_vec3(t).normalize_or_zero());
            let ang = along.cross(disp[fi]) * 6.0;
            let mag = ang.length();
            if mag > 1e-6 {
                let dq = Quat::from_axis_angle(ang / mag, mag.min(0.35));
                tr.rotations[fi] = dq.mul(tr.rotations[fi]).normalize();
            }
        }
    }
}

/// Apply parent-acceleration-driven dynamic spring jiggle to selected 2D bones.
pub fn apply_jiggle_bone_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    bone_names: &[String],
    stiffness: f64,
    damping: f64,
    amp: f64,
    gravity_sag: f64,
) {
    let nf = clip.num_frames();
    if nf < 4 {
        return;
    }
    let dt = (clip.duration / ((nf - 1) as f64)).max(1e-4);
    let k = stiffness.clamp(8.0, 400.0);
    let c = damping.clamp(0.5, 40.0);
    let gain = amp.clamp(0.0, 2.0);
    let substeps = 4usize;
    let h = dt / (substeps as f64);
    let warm_cycles = if clip.looped { 2usize } else { 0usize };

    for tr in &mut clip.link_tracks {
        let matched = if bone_names.is_empty() {
            tr.link_name.contains("chest")
                || tr.link_name.contains("head")
                || tr.link_name.contains("tail")
        } else {
            bone_names.iter().any(|b| b == &tr.link_name)
        };
        if !matched || tr.positions.len() < nf || tr.angles.len() < nf {
            continue;
        }

        let mut accel = vec![Vec2::ZERO; nf];
        for fi in 0..nf {
            let im1 = if fi > 0 { fi - 1 } else if clip.looped { nf - 2 } else { 0 };
            let ip1 = if fi + 1 < nf { fi + 1 } else if clip.looped { 1 } else { nf - 1 };
            let a = (tr.positions[ip1] - tr.positions[fi] * 2.0 + tr.positions[im1]) / (dt * dt);
            let mag = a.length();
            accel[fi] = if mag > 45.0 { a * (45.0 / mag) } else { a };
        }

        let mut x = Vec2::ZERO;
        let mut v = Vec2::ZERO;
        let mut disp = vec![Vec2::ZERO; nf];
        let total_steps = warm_cycles * (nf - 1) + nf;

        for step in 0..total_steps {
            let fi = if clip.looped {
                step % (nf - 1)
            } else {
                step.min(nf - 1)
            };
            let drive = -accel[fi] * gain + Vec2::new(0.0, -gravity_sag);
            for _ in 0..substeps {
                let f = drive - x * k - v * c;
                v += f * h;
                x += v * h;
                let len = x.length();
                if len > 0.018 {
                    x *= 0.018 / len;
                }
            }
            if step >= warm_cycles * (nf - 1) {
                let out_i = step - warm_cycles * (nf - 1);
                if out_i < nf {
                    disp[out_i] = x;
                }
            }
        }
        if clip.looped {
            disp[nf - 1] = disp[0];
        }

        let is_bone = rig.links.get(tr.link_id.0).is_some_and(|l| l.bone_length.is_some());
        for fi in 0..nf {
            tr.positions[fi] += disp[fi];
            let along = if is_bone { Rot2::from_angle(tr.angles[fi]).rotate(Vec2::X) } else { Vec2::Y };
            tr.angles[fi] += (along.cross(disp[fi]) * 5.0).clamp(-0.35, 0.35);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bonedry_core::{Link, LinkId, LinkTrack, MassProperties, SkinBinding, Transform};

    fn make_dummy_clip() -> (RigGraph, Clip) {
        let mut rig = RigGraph::new("test");
        rig.links.push(Link {
            id: LinkId(0),
            name: "pelvis".into(),
            rest_world: Transform::IDENTITY,
            inertial: MassProperties::default(),
            mesh: None,
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            is_static: false,
            bone_tail_local: None,
            tags: Vec::new(),
            skin: SkinBinding::Rigid { link_id: LinkId(0) },
        });
        rig.links.push(Link {
            id: LinkId(1),
            name: "chest".into(),
            rest_world: Transform {
                pos: Vec3::new(0.0, 0.0, 0.5),
                ..Transform::IDENTITY
            },
            inertial: MassProperties::default(),
            mesh: None,
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            is_static: false,
            bone_tail_local: None,
            tags: Vec::new(),
            skin: SkinBinding::Rigid { link_id: LinkId(1) },
        });
        let mut clip = Clip::new("bounce", 1.0, 30.0, true);
        let nf = clip.num_frames();
        let mut p0 = Vec::with_capacity(nf);
        let mut p1 = Vec::with_capacity(nf);
        for &t in &clip.times {
            let z = 0.2 * (2.0 * std::f64::consts::PI * t).sin();
            p0.push(Vec3::new(t, 0.0, z));
            p1.push(Vec3::new(t, 0.0, 0.5 + z));
        }
        clip.link_tracks.push(LinkTrack {
            link_id: LinkId(0),
            link_name: "pelvis".into(),
            positions: p0,
            rotations: vec![Quat::IDENTITY; nf],
            scales: vec![Vec3::ONE; nf],
        });
        clip.link_tracks.push(LinkTrack {
            link_id: LinkId(1),
            link_name: "chest".into(),
            positions: p1,
            rotations: vec![Quat::IDENTITY; nf],
            scales: vec![Vec3::ONE; nf],
        });
        (rig, clip)
    }

    #[test]
    fn squash_stretch_preserves_exact_unit_volume() {
        let (rig, mut clip) = make_dummy_clip();
        apply_squash_stretch_3d(&rig, &mut clip, &[], 0.25, Some(0.5), 0.25);
        for sc in &clip.link_tracks[1].scales {
            let vol = sc.x * sc.y * sc.z;
            assert!((vol - 1.0).abs() < 1e-9, "volume must be preserved: {vol}");
        }
    }

    #[test]
    fn stepped_and_hitstop_mark_stylized_flag() {
        let (rig, mut clip) = make_dummy_clip();
        apply_stepped_3d(&rig, &mut clip, 12.0, true);
        assert!(clip.is_stylized_stepped);
        apply_hitstop_3d(&mut clip, 0.4, 3, 0.01);
        assert!(clip.events.iter().any(|e| e.name == "hitstop_start"));
    }

    #[test]
    fn jiggle_bone_stays_bounded_and_periodic() {
        let (rig, mut clip) = make_dummy_clip();
        apply_jiggle_bone_3d(&rig, &mut clip, &["chest".into()], 80.0, 6.0, 0.4, 0.0);
        let tr = &clip.link_tracks[1];
        let (_, before) = make_dummy_clip();
        let moved: Vec<Vec3> = tr.positions.iter().zip(&before.link_tracks[1].positions).map(|(p, q)| *p - *q).collect();
        let most = moved.iter().map(|m| m.length()).fold(0.0, f64::max);
        assert!(most > 1e-4 && most < 0.0181, "the most it moved is {most} m");
        assert!((moved[0] - moved[moved.len() - 1]).length() < 1e-9, "the loop does not close");
    }
}
