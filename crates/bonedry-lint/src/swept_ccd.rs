use crate::bvh::{mesh_min_distance, MeshBvh};
use bonedry_core::{
    Aabb, Clip, Link, LinkId, LintIssue, LintReport, LintSeverity, Quat, RigGraph, SweptCollision,
    Transform, TriMesh, Vec3,
};
use std::borrow::Cow;
use std::f64::consts::PI;

struct LinkMotion {
    com0: Vec3,
    rot0: Quat,
    vel: Vec3,
    omega: Vec3,
    omega_norm: f64,
    r_max: f64,
    com_to_link: Transform,
    swept_aabb: Aabb,
}

impl LinkMotion {
    fn from_interval(
        tf0: Transform,
        tf1: Transform,
        dt: f64,
        com_local: Vec3,
        r_max: f64,
        local_aabb: &Aabb,
    ) -> Self {
        let link_to_com = Transform::from_pos(com_local);
        let com_to_link = Transform::from_pos(-com_local);
        let com0 = tf0.compose(&link_to_com).pos;
        let com1 = tf1.compose(&link_to_com).pos;
        let rot0 = tf0.rot.normalize();
        let rot1 = tf1.rot.normalize().align_hemisphere(rot0);
        let vel = (com1 - com0) / dt;
        let dq = rot1.mul(rot0.conjugate()).normalize();
        let omega = dq.log_so3() / dt;
        let omega_norm = omega.length();

        // Exact anisotropic rotational broadphase bound:
        // Since Δr = R(u, θ)r - r is strictly orthogonal to rotation axis u = ω/|ω|,
        // |Δr · e_k| <= |Δr| * sqrt(1 - u_k^2) <= 2 * r_max * sin(min(pi/2, |ω|*dt/2)) * sqrt(1 - u_k^2).
        // Zero false broadphase padding along the spin axis (e.g. stacked gears/arms along Z),
        // while remaining 100% mathematically conservative for arbitrary 3D tumbling motion.
        let half_ang = (0.5 * omega_norm * dt).min(0.5 * PI);
        let max_chord = 2.0 * r_max * half_ang.sin();
        let pad = if omega_norm > 1e-12 {
            let u = omega / omega_norm;
            Vec3::new(
                max_chord * (1.0 - u.x * u.x).max(0.0).sqrt() + 1e-4,
                max_chord * (1.0 - u.y * u.y).max(0.0).sqrt() + 1e-4,
                max_chord * (1.0 - u.z * u.z).max(0.0).sqrt() + 1e-4,
            )
        } else {
            Vec3::splat(1e-4)
        };
        let mut swept_aabb = local_aabb
            .transformed(&tf0)
            .union(&local_aabb.transformed(&tf1));
        swept_aabb.min -= pad;
        swept_aabb.max += pad;

        Self { com0, rot0, vel, omega, omega_norm, r_max, com_to_link, swept_aabb }
    }

    #[inline]
    fn link_transform_at(&self, s: f64) -> Transform {
        let com_s = self.com0 + self.vel * s;
        let rot_s = Quat::exp_so3(self.omega * s).mul(self.rot0).normalize();
        Transform::from_pos_rot(com_s, rot_s).compose(&self.com_to_link)
    }
}

/// One solid of a link.
struct CcdShape<'a> {
    mesh: Cow<'a, TriMesh>,
    bvh: MeshBvh,
    convex: bool,
}

/// What a link is made of, in its own frame. A link without shapes touches nothing.
struct Body<'a> {
    shapes: Vec<CcdShape<'a>>,
    com: Vec3,
    /// How far the shapes reach from `com`.
    r_max: f64,
    aabb: Aabb,
}

impl<'a> Body<'a> {
    /// A link with convex collision hulls (`UCX_*`, from Hullyeah and Forma) is checked by those: they are faster, and
    /// what runtime physics uses.
    fn new(link: &'a Link) -> Self {
        let mut shapes: Vec<CcdShape> = link
            .collision_hulls
            .iter()
            .map(|h| CcdShape { mesh: Cow::Borrowed(&**h), bvh: MeshBvh::build(h), convex: true })
            .collect();
        let com = link.inertial.com_local;
        let mut r_max = link.inertial.max_radius_from_com;
        let corners = shapes.iter().flat_map(|s| &s.mesh.positions);
        r_max = corners.fold(r_max, |r, &p| r.max((p - com).length()));
        if let Some(m) = link.mesh.as_deref().filter(|_| shapes.is_empty()) {
            let bvh = MeshBvh::build(m);
            shapes.push(CcdShape { mesh: Cow::Borrowed(m), convex: is_convex(m, &bvh), bvh });
        }
        let aabb = shapes.iter().fold(Aabb::EMPTY, |all, s| all.union(&s.mesh.aabb()));
        Self { shapes, com, r_max, aabb }
    }

    /// The same body drawn out along its own axes: as it is at both ends of a frame, where they differ, and at sizes
    /// between them so close that a solid block overlaps its next size. The walls of a hollow part can still step over
    /// something thinner than their way from size to size, as can a thin part far from its own origin.
    fn stretched(&self, from: Vec3, to: Vec3) -> Body<'static> {
        let change = (to - from).abs();
        let steps = self.shapes.iter().map(|s| {
            // A part that starts from nothing would need steps without end.
            let (box3, least) = (s.mesh.aabb(), from.min(to).max(from.max(to) / 8.0));
            let (moves, wide) = (box3.min.abs().max(box3.max.abs()).comp_mul(change), box3.extents().comp_mul(least));
            [(moves.x, wide.x), (moves.y, wide.y), (moves.z, wide.z)].into_iter().filter(|m| m.0 > 1e-9).map(|(m, w)| m / w).fold(0.0, f64::max)
        });
        let steps = steps.fold(0.0, f64::max).ceil().min(MAX_SIZES) as usize;
        let mut sizes = vec![from];
        sizes.extend((1..=steps).map(|k| from.lerp(to, k as f64 / steps as f64)));
        let shapes: Vec<CcdShape<'static>> = sizes
            .iter()
            .flat_map(|by| self.shapes.iter().map(move |s| (s, *by)))
            .map(|(s, by)| {
                let mesh = TriMesh::new(s.mesh.name.clone(), s.mesh.positions.iter().map(|p| p.comp_mul(by)).collect(), s.mesh.indices.clone());
                CcdShape { bvh: MeshBvh::build(&mesh), mesh: Cow::Owned(mesh), convex: s.convex }
            })
            .collect();
        let aabb = shapes.iter().fold(Aabb::EMPTY, |all, s| all.union(&s.mesh.aabb()));
        let com = self.com.comp_mul(from);
        let reach = |s: &CcdShape| s.mesh.positions.iter().map(|p| p.distance(com)).fold(0.0, f64::max);
        let r_max = shapes.iter().map(reach).fold(0.0, f64::max);
        Body { shapes, com, r_max, aabb }
    }
}

/// The moment two solids touch, `s` seconds into an interval.
struct Hit {
    s: f64,
    distance: f64,
    point: Vec3,
    normal: Vec3,
}

/// How much of the view from `p` the mesh fills, in steradians: a closed one all of it from inside, and none from outside.
fn solid_angle(mesh: &TriMesh, p: Vec3) -> f64 {
    let of = |t: &[u32; 3]| {
        let [a, b, c] = t.map(|i| mesh.positions[i as usize] - p);
        let (la, lb, lc) = (a.length(), b.length(), c.length());
        2.0 * a.dot(b.cross(c)).atan2(la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb)
    };
    mesh.indices.iter().map(of).sum()
}

/// True when the mesh has no hole. By how it looks from a point outside, off every line of symmetry, so that a surface
/// cut into pieces that meet is closed too.
fn is_closed(mesh: &TriMesh) -> bool {
    let around = mesh.aabb();
    let beside = around.max + Vec3::new(0.37, 0.53, 0.71) * around.diagonal();
    solid_angle(mesh, beside).abs() < 1e-6
}

/// True for a closed mesh with no point in front of one of its triangles.
fn is_convex(mesh: &TriMesh, bvh: &MeshBvh) -> bool {
    let tol = 1e-6 * mesh.aabb().extents().length();
    is_closed(mesh)
        && mesh.indices.iter().all(|t| {
            let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
            !bvh.reaches_beyond(mesh, a, (b - a).cross(c - a).normalize_or_zero(), tol)
        })
}

/// A point of `inner`, in the world, when it lies within `outer`, which has no inside unless it is closed.
///
/// The two surfaces must be apart; then one point speaks for all.
fn point_inside(inner: &TriMesh, tf_in: &Transform, outer: &TriMesh, tf_out: &Transform) -> Option<Vec3> {
    let point = tf_in.transform_point(*inner.positions.first()?);
    let p = tf_out.inverse_rigid().transform_point(point);
    let around = outer.aabb();
    if p.max(around.min) != p || p.min(around.max) != p {
        return None;
    }
    (solid_angle(outer, p).abs() > 2.0 * PI && is_closed(outer)).then_some(point)
}

/// The most steps between the sizes at which a part that grows is checked between two frames.
const MAX_SIZES: f64 = 32.0;
/// Steps with the exact bound before a pair that only grazes is sampled instead.
const EXACT_STEPS: usize = 96;
/// The longest sampled step, as a part of the frame.
const SAMPLED_STEP: f64 = 1.0 / 512.0;

/// Conservative advancement of two solids over `[0, until]` of a frame of length `dt`.
///
/// Each step is no longer than the gap divided by the fastest approach, so it cannot jump over a contact.
/// Two solids that run along each other with hardly a gap would take steps without end: after [`EXACT_STEPS`] a
/// step is at least [`SAMPLED_STEP`], and only a touch shorter than that can go unseen.
fn first_contact(a: (&LinkMotion, &CcdShape), b: (&LinkMotion, &CcdShape), until: f64, dt: f64, eps_tol: f64) -> Option<Hit> {
    let ((ma, sa), (mb, sb)) = (a, b);
    let mut s = 0.0;
    for step in 0.. {
        let q = mesh_min_distance(&sa.mesh, &sa.bvh, &ma.link_transform_at(s), &sb.mesh, &sb.bvh, &mb.link_transform_at(s));
        let normal = (q.point_b - q.point_a).normalize_or_zero();
        if q.distance <= eps_tol {
            return Some(Hit { s, distance: q.distance, point: (q.point_a + q.point_b) * 0.5, normal });
        }
        let relative = ma.vel - mb.vel;
        let fastest = if sa.convex && sb.convex {
            // Two convex solids meet only by closing the gap along its own direction.
            relative.dot(normal).max(0.0) + ma.r_max * ma.omega.cross(normal).length() + mb.r_max * mb.omega.cross(normal).length()
        } else {
            relative.length() + ma.r_max * ma.omega_norm + mb.r_max * mb.omega_norm
        };
        if fastest <= 1e-8 {
            return None;
        }
        let exact = (q.distance - 0.5 * eps_tol).max(1e-6) / fastest;
        s += if step < EXACT_STEPS { exact } else { exact.max(SAMPLED_STEP * dt) };
        if s >= until {
            return None;
        }
    }
    None
}

fn report_hit(report: &mut LintReport, rig: &RigGraph, (i, j): (usize, usize), frame: (f64, f64), fi: usize, hit: Hit, message: String) {
    let names = [i, j].map(|l| rig.links[l].name.clone());
    report.push(LintIssue {
        severity: LintSeverity::Error,
        code: "SWEPT_INTERPENETRATION".into(),
        message,
        time_range: Some(frame),
        links: names.to_vec(),
        contact_point: Some(hit.point),
    });
    let [link_a_name, link_b_name] = names;
    report.collisions.push(SweptCollision {
        link_a: LinkId(i),
        link_b: LinkId(j),
        link_a_name,
        link_b_name,
        toi: frame.0 + hit.s,
        interval_index: fi,
        contact_point: hit.point,
        normal: hit.normal,
        min_distance: hit.distance,
    });
}

/// Rotational Conservative Advancement (Mirtich 1996; Redon 2002; Zhang 2006) over every interval
/// `[t_k, t_{k+1}]`, for parts that touch between two frames, and a look at which parts start inside another.
pub fn check_swept_collisions(rig: &RigGraph, clip: &Clip, eps_tol: f64) -> LintReport {
    let mut report = LintReport::default();
    let n_frames = clip.times.len();
    if n_frames < 2 || rig.links.len() < 2 {
        return report;
    }

    let rest_bodies: Vec<Body> = rig.links.iter().map(Body::new).collect();
    // The last stretch of each link, kept for as long as it lasts.
    let mut drawn: Vec<Option<((Vec3, Vec3), Body)>> = rig.links.iter().map(|_| None).collect();

    // Sample all frame transforms indexed by [frame][link]
    let frame_poses: Vec<Vec<Transform>> = (0..n_frames)
        .map(|fi| {
            rig.links
                .iter()
                .map(|l| {
                    clip.link_tracks
                        .iter()
                        .find(|tr| tr.link_id == l.id)
                        .and_then(|tr| {
                            Some(Transform {
                                pos: *tr.positions.get(fi)?,
                                rot: *tr.rotations.get(fi)?,
                                scale: *tr.scales.get(fi)?,
                            })
                        })
                        .unwrap_or(l.rest_world)
                })
                .collect()
        })
        .collect();

    for fi in 0..(n_frames - 1) {
        let t0 = clip.times[fi];
        let t1 = clip.times[fi + 1];
        let dt = t1 - t0;
        if dt <= 1e-12 {
            continue;
        }

        let poses = |li: usize| (frame_poses[fi][li], frame_poses[fi + 1][li]);
        for (li, kept) in drawn.iter_mut().enumerate().filter(|(li, _)| !rest_bodies[*li].shapes.is_empty()) {
            // A minus sign would turn the faces inside out, so a mirrored part is checked unmirrored.
            let sizes = (poses(li).0.scale.abs(), poses(li).1.scale.abs());
            if (sizes.0 - Vec3::ONE).length() < 1e-6 && (sizes.1 - Vec3::ONE).length() < 1e-6 {
                *kept = None;
            } else if kept.as_ref().is_none_or(|(last, _)| *last != sizes) {
                *kept = Some((sizes, rest_bodies[li].stretched(sizes.0, sizes.1)));
            }
        }
        let bodies: Vec<&Body> = rest_bodies.iter().zip(&drawn).map(|(b, d)| d.as_ref().map_or(b, |d| &d.1)).collect();
        // A part that changes size has the shapes of its first size first.
        let first_shapes = |li: usize| &bodies[li].shapes[..rest_bodies[li].shapes.len()];
        let motions: Vec<LinkMotion> = bodies
            .iter()
            .enumerate()
            .map(|(li, body)| {
                let rigid = |tf: Transform| Transform::from_pos_rot(tf.pos, tf.rot);
                LinkMotion::from_interval(rigid(poses(li).0), rigid(poses(li).1), dt, body.com, body.r_max, &body.aabb)
            })
            .collect();

        for i in 0..rig.links.len() {
            if bodies[i].shapes.is_empty() {
                continue;
            }
            for j in (i + 1)..rig.links.len() {
                if rig.is_contact_excluded(LinkId(i), LinkId(j)) {
                    continue;
                }
                if bodies[j].shapes.is_empty() {
                    continue;
                }

                // Broadphase: swept AABB overlap test
                if !motions[i].swept_aabb.intersects(&motions[j].swept_aabb) {
                    continue;
                }

                let (ma, mb) = (&motions[i], &motions[j]);
                // What starts inside stays inside until it breaks through, so one look is enough.
                if fi == 0 {
                    let (tf_a, tf_b) = (ma.link_transform_at(0.0), mb.link_transform_at(0.0));
                    let inside = |inner: usize, tf_in: &Transform, outer: usize, tf_out: &Transform| {
                        first_shapes(inner).iter().find_map(|a| {
                            first_shapes(outer).iter().find_map(|b| point_inside(&a.mesh, tf_in, &b.mesh, tf_out)).map(|p| (inner, outer, p))
                        })
                    };
                    if let Some((inner, outer, point)) = inside(i, &tf_a, j, &tf_b).or_else(|| inside(j, &tf_b, i, &tf_a)) {
                        let message = format!("'{}' starts inside '{}'", rig.links[inner].name, rig.links[outer].name);
                        report_hit(&mut report, rig, (i, j), (t0, t1), fi, Hit { s: 0.0, distance: 0.0, point, normal: Vec3::ZERO }, message);
                        continue;
                    }
                }

                // Narrowphase, for each pair of shapes up to the earliest contact so far
                let mut first: Option<Hit> = None;
                for a in &bodies[i].shapes {
                    for b in &bodies[j].shapes {
                        let until = first.as_ref().map_or(dt, |h| h.s);
                        first = first_contact((ma, a), (mb, b), until, dt, eps_tol).or(first);
                    }
                }
                // A part that changes size can close round another, or lie within it, without a touch.
                let resized = |li: usize| bodies[li].shapes.len() > rest_bodies[li].shapes.len();
                if first.is_none() && (resized(i) || resized(j)) {
                    let (tf_a, tf_b) = (ma.link_transform_at(0.0), mb.link_transform_at(0.0));
                    let within = |a: &[CcdShape], b: &[CcdShape]| {
                        a.iter().find_map(|a| {
                            b.iter().find_map(|b| point_inside(&a.mesh, &tf_a, &b.mesh, &tf_b).or_else(|| point_inside(&b.mesh, &tf_b, &a.mesh, &tf_a)))
                        })
                    };
                    // What was inside before has been reported.
                    if within(first_shapes(i), first_shapes(j)).is_none() {
                        first = within(&bodies[i].shapes, &bodies[j].shapes).map(|point| Hit { s: 0.0, distance: 0.0, point, normal: Vec3::ZERO });
                    }
                }
                if let Some(hit) = first {
                    let message = format!(
                        "swept collision between '{}' and '{}' at t={:.4}s (gap={:.5}m)",
                        rig.links[i].name, rig.links[j].name, t0 + hit.s, hit.distance
                    );
                    report_hit(&mut report, rig, (i, j), (t0, t1), fi, hit, message);
                }
            }
        }
    }

    report
}
