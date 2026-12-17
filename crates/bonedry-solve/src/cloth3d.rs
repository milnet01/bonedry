//! 3D Müller / Macklin XPBD Cloth Physics Solver (`bonedry-solve::cloth3d`).
//!
//! Solves stretch distance constraints, isometric cross-hinge bending constraints, aerodynamic
//! triangle drag/lift + wind gusts + travel slipstream, 3D character body capsule collisions with
//! Coulomb friction, ground-plane collisions, tinyNeDO Planar-DAT self and inter-garment
//! contacts, and periodic warm-up for seamless looped clips.

mod planar_dat;

use bonedry_core::{Clip, ClothGarment3D, ClothTrack3D, RigGraph, Transform, Vec3};
use std::collections::HashMap;
use std::f64::consts::PI;

/// Simulation parameters for 3D XPBD cloth.
#[derive(Debug, Clone)]
pub struct ClothSim3DConfig {
    pub gravity: Vec3,
    /// Ambient world wind velocity in `m/s` (canonical Z-up).
    pub wind: Vec3,
    /// Peak harmonic gust amplitude in `m/s`.
    pub gust_amp: f64,
    /// Gust frequency in Hz.
    pub gust_hz: f64,
    pub substeps: usize,
    pub iterations: usize,
    pub collide_body: bool,
    pub ground_z: Option<f64>,
}

impl Default for ClothSim3DConfig {
    fn default() -> Self {
        Self {
            gravity: Vec3::new(0.0, 0.0, -9.81),
            wind: Vec3::ZERO,
            gust_amp: 0.45,
            gust_hz: 1.0,
            substeps: 8,
            iterations: 6,
            collide_body: true,
            ground_z: Some(0.0),
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct EdgeConstraint {
    a: usize,
    b: usize,
    rest_len: f64,
}

#[derive(Debug, Clone, Copy)]
struct BodyCapsule3D {
    a: Vec3,
    b: Vec3,
    radius: f64,
}

fn closest_point_on_segment_3d(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let ab = b - a;
    let len_sq = ab.length_sq();
    if len_sq < 1e-12 {
        return a;
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    a + ab * t
}

impl BodyCapsule3D {
    fn project(&self, point: &mut Vec3, old: Vec3, thickness: f64, friction: f64) {
        let q = closest_point_on_segment_3d(*point, self.a, self.b);
        let delta = *point - q;
        let radius = self.radius + thickness;
        if delta.length_sq() >= radius * radius {
            return;
        }
        let n = if delta.length_sq() > 1e-16 {
            delta.normalize_or_zero()
        } else if self.a != self.b {
            (self.b - self.a).any_orthogonal()
        } else {
            -Vec3::X
        };
        *point = q + n * radius;
        let dp = *point - old;
        *point -= (dp - n * dp.dot(n)) * (friction * 0.25).clamp(0.0, 0.5);
    }

    fn sweep(&self, before: &Self, old: Vec3, point: &mut Vec3, thickness: f64) {
        let radius = self.radius + thickness;
        // In the vertex's frame the capsule axis moves linearly. Advance
        // until its nearer supporting plane reaches the contact radius.
        let da = (self.a - before.a) - (*point - old);
        let db = (self.b - before.b) - (*point - old);
        let mut t = 0.0;
        for _ in 0..12 {
            let a = before.a + da * t;
            let b = before.b + db * t;
            let offset = old - closest_point_on_segment_3d(old, a, b);
            let distance = offset.length();
            if distance < 1e-10 {
                return;
            }
            let n = offset / distance;
            let approach = n.dot(da).max(n.dot(db));
            if approach <= 0.0 {
                return;
            }
            let gap = distance - radius;
            if gap <= 1e-8 {
                // Stop a through-crossing at impact. Projecting the full
                // remaining travel onto the tangent can launch a fast sheet.
                let end_offset = *point - closest_point_on_segment_3d(*point, self.a, self.b);
                if end_offset.dot(n) < 0.0 {
                    *point = old.lerp(*point, t);
                }
                let correction = radius + n.dot(self.a - *point).max(n.dot(self.b - *point));
                *point += n * correction.max(0.0);
                return;
            }
            t += gap / approach;
            if t >= 1.0 {
                return;
            }
        }
    }
}

fn extract_body_capsules_3d(rig: &RigGraph, poses: &[Transform]) -> Vec<BodyCapsule3D> {
    let mut caps = Vec::with_capacity(rig.links.len());
    for link in &rig.links {
        let tf = &poses[link.id.0];
        let lname = link.name.to_ascii_lowercase();
        if lname.contains("tail") || lname.contains("cape") {
            continue;
        }
        if let Some(tail_local) = link.bone_tail_local {
            let a = tf.pos;
            let b = tf.transform_point(tail_local);
            let r = if lname.contains("chest") || lname.contains("spine") || lname.contains("torso") {
                0.105
            } else if lname.contains("pelvis") {
                0.115
            } else if lname.contains("head") {
                0.095
            } else if lname.contains("thigh") {
                0.068
            } else if lname.contains("shin") {
                0.052
            } else if lname.contains("arm") {
                0.048
            } else {
                0.042
            };
            caps.push(BodyCapsule3D { a, b, radius: r });
        } else if let Some(ref mesh) = link.mesh {
            let bb = mesh.aabb();
            let c = tf.transform_point(bb.center());
            let ext = bb.max - bb.min;
            let r = (0.35 * ext.x.min(ext.y).min(ext.z)).max(0.03);
            caps.push(BodyCapsule3D { a: c, b: c, radius: r });
        }
    }
    caps
}

fn build_constraints_3d(garment: &ClothGarment3D) -> (Vec<f64>, Vec<EdgeConstraint>, Vec<EdgeConstraint>) {
    let n = garment.rest_positions.len();
    let mut mass = vec![0.0f64; n];
    let density = garment.material.density_kg_m2.max(0.02);

    // Map undirected edge (min, max) -> opposite vertices of incident triangles
    let mut edge_opp: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for &[i0, i1, i2] in &garment.triangles {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        let p0 = garment.rest_positions[a];
        let p1 = garment.rest_positions[b];
        let p2 = garment.rest_positions[c];
        let area = 0.5 * (p1 - p0).cross(p2 - p0).length();
        let m_share = (area * density) / 3.0;
        mass[a] += m_share;
        mass[b] += m_share;
        mass[c] += m_share;

        for (u, v, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
            let key = if u < v { (u, v) } else { (v, u) };
            edge_opp.entry(key).or_default().push(opp);
        }
    }

    let mut inv_mass: Vec<f64> = mass
        .into_iter()
        .map(|m| if m > 1e-9 { 1.0 / m } else { 1.0 / 0.005 })
        .collect();
    for pin in &garment.pins {
        if pin.vertex < n {
            inv_mass[pin.vertex] = 0.0;
        }
    }

    let mut stretch_edges = Vec::with_capacity(edge_opp.len());
    let mut bend_edges = Vec::new();
    for ((u, v), opps) in &edge_opp {
        let rest_len = garment.rest_positions[*u].distance(garment.rest_positions[*v]);
        if rest_len > 1e-6 {
            stretch_edges.push(EdgeConstraint { a: *u, b: *v, rest_len });
        }
        if opps.len() == 2 && opps[0] != opps[1] {
            let oa = opps[0];
            let ob = opps[1];
            let b_len = garment.rest_positions[oa].distance(garment.rest_positions[ob]);
            if b_len > 1e-6 {
                bend_edges.push(EdgeConstraint { a: oa, b: ob, rest_len: b_len });
            }
        }
    }
    stretch_edges.sort_by_key(|e| (e.a, e.b));
    bend_edges.sort_by_key(|e| (e.a, e.b));

    (inv_mass, stretch_edges, bend_edges)
}

fn solve_edge_xpbd_3d(
    pos: &mut [Vec3],
    inv_mass: &[f64],
    e: EdgeConstraint,
    alpha_tilde: f64,
) {
    let wa = inv_mass[e.a];
    let wb = inv_mass[e.b];
    let w_sum = wa + wb;
    if w_sum <= 1e-12 {
        return;
    }
    let d = pos[e.b] - pos[e.a];
    let len = d.length();
    if len <= 1e-9 {
        return;
    }
    let c = len - e.rest_len;
    let dl = -c / (w_sum + alpha_tilde);
    let corr = (d / len) * dl;
    if wa > 0.0 {
        pos[e.a] -= corr * wa;
    }
    if wb > 0.0 {
        pos[e.b] += corr * wb;
    }
}

struct Panel<'a> {
    garment: &'a ClothGarment3D,
    vertices: std::ops::Range<usize>,
    stretch: Vec<EdgeConstraint>,
    bend: Vec<EdgeConstraint>,
    damping: f64,
}

impl Panel<'_> {
    fn project_environment(
        &self,
        pos: &mut [Vec3],
        old: &[Vec3],
        inv_mass: &[f64],
        capsules: &[BodyCapsule3D],
        ground_z: Option<f64>,
    ) {
        let material = self.garment.material;
        for (i, point) in pos.iter_mut().enumerate() {
            if inv_mass[i] == 0.0 {
                continue;
            }
            for cap in capsules {
                cap.project(point, old[i], material.thickness, material.friction);
            }
            if let Some(z) = ground_z {
                let floor = z + material.thickness;
                if point.z < floor {
                    let f = (material.friction * 0.5).clamp(0.0, 0.85);
                    point.x -= (point.x - old[i].x) * f;
                    point.y -= (point.y - old[i].y) * f;
                    point.z = floor;
                }
            }
        }
    }
}

/// Simulate all [`ClothGarment3D`]s attached to `rig` over `clip` and populate `clip.cloth_tracks`.
pub fn simulate_cloth_3d(rig: &RigGraph, clip: &mut Clip, cfg: &ClothSim3DConfig) {
    if rig.cloths.is_empty() || clip.times.is_empty() {
        return;
    }
    let n_frames = clip.num_frames();
    let substeps = cfg.substeps.max(1);
    let iters = cfg.iterations.max(1);
    let dt_frame = (clip.duration / ((n_frames - 1).max(1) as f64)).max(1e-5);
    let h = dt_frame / (substeps as f64);

    // Character travel slipstream (walking +X creates apparent wind along -X!)
    let travel_wind = Vec3::new(-clip.declared_speed_mps.unwrap_or(0.0), 0.0, 0.0);

    // Pre-sample rig poses for every clip frame
    let frame_poses: Vec<Vec<Transform>> = (0..n_frames)
        .map(|fi| clip.sample_all_links(rig, clip.times[fi]))
        .collect();

    // A single pool lets the contact pass see every garment at the same time.
    let mut panels = Vec::new();
    let mut pos = Vec::new();
    let mut inv_mass = Vec::new();
    let mut contacts = planar_dat::PlanarDat::default();
    for garment in &rig.cloths {
        let count = garment.rest_positions.len();
        if count == 0 {
            continue;
        }
        let start = pos.len();
        pos.extend_from_slice(&garment.rest_positions);
        let (weights, stretch, bend) = build_constraints_3d(garment);
        inv_mass.extend(weights);
        for pin in &garment.pins {
            if pin.vertex < count {
                pos[start + pin.vertex] =
                    frame_poses[0][pin.link.0].transform_point(pin.local_offset);
            }
        }
        contacts.add_garment(count, &garment.triangles, garment.material.thickness);
        panels.push(Panel {
            garment,
            vertices: start..pos.len(),
            stretch,
            bend,
            damping: (-garment.material.damping * h).exp(),
        });
    }
    let mut vel = vec![Vec3::ZERO; pos.len()];
    let mut forces = vec![Vec3::ZERO; pos.len()];
    let mut prev_pos = pos.clone();
    let mut prev_capsules = if cfg.collide_body {
        extract_body_capsules_3d(rig, &frame_poses[0])
    } else {
        Vec::new()
    };
    let project_environment = |positions: &mut [Vec3], old: &[Vec3], capsules: &[BodyCapsule3D]| {
        for panel in &panels {
            let range = panel.vertices.clone();
            panel.project_environment(
                &mut positions[range.clone()],
                &old[range.clone()],
                &inv_mass[range],
                capsules,
                cfg.ground_z,
            );
        }
    };
    project_environment(&mut pos, &prev_pos, &prev_capsules);
    let mut step_frame = |fi_prev: usize, fi_curr: usize, t_base: f64, pos: &mut [Vec3]| {
        let p_prev = &frame_poses[fi_prev];
        let p_curr = &frame_poses[fi_curr];
        for s in 0..substeps {
            let frac = ((s + 1) as f64) / (substeps as f64);
            let t_now = t_base + frac * dt_frame;

            // Interpolated link poses for pins & body capsules
            let interp_poses: Vec<Transform> = p_prev
                .iter()
                .zip(p_curr.iter())
                .map(|(a, b)| Transform {
                    pos: a.pos.lerp(b.pos, frac),
                    rot: a.rot.slerp(b.rot, frac),
                    scale: a.scale.lerp(b.scale, frac),
                })
                .collect();
            let capsules = if cfg.collide_body {
                extract_body_capsules_3d(rig, &interp_poses)
            } else {
                Vec::new()
            };

            // Ambient wind + periodic gust + travel slipstream
            let gust_omega = if clip.looped {
                2.0 * PI * (cfg.gust_hz * clip.duration).round().max(1.0) / clip.duration
            } else {
                2.0 * PI * cfg.gust_hz
            };
            let gust_x = cfg.gust_amp * (gust_omega * t_now).sin();
            let gust_y = 0.45 * cfg.gust_amp * (gust_omega * t_now * 1.5 + 0.9).cos();
            let v_wind = cfg.wind + travel_wind + Vec3::new(gust_x, gust_y, 0.15 * gust_x);

            prev_pos.copy_from_slice(pos);
            forces.fill(Vec3::ZERO);
            for panel in &panels {
                let garment = panel.garment;
                let n_verts = panel.vertices.len();
                let pos = &mut pos[panel.vertices.clone()];
                let prev_pos = &prev_pos[panel.vertices.clone()];
                let vel = &mut vel[panel.vertices.clone()];
                let inv_mass = &inv_mass[panel.vertices.clone()];
                let forces = &mut forces[panel.vertices.clone()];
                let alpha_s = garment.material.stretch_compliance / (h * h);
                let alpha_b = garment.material.bend_compliance / (h * h);
                let rho_air = 1.225;
                // Compute per-vertex forces (gravity + aerodynamic drag & lift on faces)
                for i in 0..n_verts {
                    if inv_mass[i] > 0.0 {
                        forces[i] += cfg.gravity / inv_mass[i];
                    }
                }
                for &[i0, i1, i2] in &garment.triangles {
                    let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
                    let e1 = pos[b] - pos[a];
                    let e2 = pos[c] - pos[a];
                    let cross = e1.cross(e2);
                    let area2 = cross.length();
                    if area2 < 1e-10 {
                        continue;
                    }
                    let normal = cross / area2;
                    let area = 0.5 * area2;
                    let v_tri = (vel[a] + vel[b] + vel[c]) / 3.0;
                    let v_rel = v_tri - v_wind;
                    let speed = v_rel.length();
                    if speed > 1e-6 {
                        let vn = v_rel.dot(normal);
                        let f_drag =
                            normal * (-0.5 * rho_air * area * garment.material.drag * vn * speed);
                        let f_lift = (v_rel - normal * vn)
                            * (-0.25 * rho_air * area * garment.material.lift * speed);
                        let f_share = (f_drag + f_lift) / 3.0;
                        forces[a] += f_share;
                        forces[b] += f_share;
                        forces[c] += f_share;
                    }
                }

                // Predict positions
                for i in 0..n_verts {
                    if inv_mass[i] > 0.0 {
                        vel[i] += forces[i] * (inv_mass[i] * h);
                        pos[i] += vel[i] * h;
                    }
                }

                // Project pins
                for pin in &garment.pins {
                    if pin.vertex < n_verts {
                        pos[pin.vertex] =
                            interp_poses[pin.link.0].transform_point(pin.local_offset);
                    }
                }

                // XPBD constraint iterations + body capsule & ground collision projection
                let thick = garment.material.thickness;
                for _ in 0..iters {
                    for &e in &panel.stretch {
                        solve_edge_xpbd_3d(pos, inv_mass, e, alpha_s);
                    }
                    for &e in &panel.bend {
                        solve_edge_xpbd_3d(pos, inv_mass, e, alpha_b);
                    }
                    panel.project_environment(pos, prev_pos, inv_mass, &capsules, cfg.ground_z);
                }

                // Endpoint projection alone misses vertices crossing a whole
                // capsule. Test the proposed substep relative to the body.
                for i in 0..n_verts {
                    if inv_mass[i] > 0.0 {
                        for (before, after) in prev_capsules.iter().zip(&capsules) {
                            after.sweep(before, prev_pos[i], &mut pos[i], thick);
                        }
                    }
                }
            }
            contacts.truncate(&prev_pos, pos, &inv_mass);
            // A moving body may occupy a vertex's truncated position.
            project_environment(pos, &prev_pos, &capsules);
            // Use accepted displacements, including any contact corrections.
            for panel in &panels {
                for i in panel.vertices.clone() {
                    if inv_mass[i] > 0.0 {
                        vel[i] = (pos[i] - prev_pos[i]) * (panel.damping / h);
                    }
                }
            }
            prev_capsules = capsules;
        }
    };

    if clip.looped {
        for _ in 0..2 {
            for fi in 1..n_frames {
                step_frame(fi - 1, fi, clip.times[fi - 1], &mut pos);
            }
        }
    }
    let mut frames = Vec::with_capacity(n_frames);
    frames.push(pos.clone());
    for fi in 1..n_frames {
        step_frame(fi - 1, fi, clip.times[fi - 1], &mut pos);
        frames.push(pos.clone());
    }

    if clip.looped && n_frames >= 2 {
        // Treat seam blending as another proposed motion. Keep the exact
        // first pose at the seam and protect intermediate samples from folds.
        let first = frames[0].clone();
        let last = frames[n_frames - 1].clone();
        for (fi, frame) in frames.iter_mut().enumerate().skip(1) {
            let u = fi as f64 / (n_frames - 1) as f64;
            let blend = u * u * (3.0 - 2.0 * u);
            prev_pos.copy_from_slice(frame);
            for i in 0..frame.len() {
                if inv_mass[i] > 0.0 {
                    frame[i] -= (last[i] - first[i]) * blend;
                }
            }
            if fi + 1 < n_frames {
                contacts.truncate(&prev_pos, frame, &inv_mass);
                let capsules = if cfg.collide_body {
                    extract_body_capsules_3d(rig, &frame_poses[fi])
                } else {
                    Vec::new()
                };
                project_environment(frame, &prev_pos, &capsules);
            }
        }
    }
    let mut tracks: Vec<_> = panels
        .iter()
        .map(|panel| ClothTrack3D {
            garment_name: panel.garment.name.clone(),
            frames: Vec::with_capacity(n_frames),
        })
        .collect();
    // Consume frames incrementally to avoid duplicating the whole clip.
    for frame in frames {
        for (panel, track) in panels.iter().zip(&mut tracks) {
            track.frames.push(frame[panel.vertices.clone()].to_vec());
        }
    }
    clip.cloth_tracks = tracks;
}
