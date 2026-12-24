//! CPU implementation of [tinyNeDO's contact step](https://github.com/wrong-nebula/tinyNeDO/blob/main/shaders/planar_dat.wgsl),
//! based on [NeDO's Divide and Truncate method](https://github.com/zhojyu/nedo).
//! XPBD supplies the proposed
//! displacement. Each pair limits that displacement using its old separating
//! plane, so even a proposal that ends beyond the other surface is tested.

use super::closest_point_on_segment_3d;
use bonedry_core::{Aabb, Vec3};

const GAMMA: f64 = 0.85;
const MIN_GAP: f64 = 2e-6;

#[derive(Clone, Copy)]
enum Feature {
    Vertex(usize),
    Triangle([usize; 3]),
    Edge([usize; 2]),
}

struct Entry {
    feature: Feature,
    bounds: Aabb,
}

/// Persistent topology and scratch storage shared by all garments.
#[derive(Default)]
pub(super) struct PlanarDat {
    entries: Vec<Entry>,
    radii: Vec<f64>,
    fractions: Vec<f64>,
    moving_planes: Vec<(usize, Vec3, f64)>,
}

impl PlanarDat {
    pub(super) fn add_garment(&mut self, count: usize, triangles: &[[u32; 3]], thickness: f64) {
        let offset = self.radii.len();
        self.radii
            .resize(offset + count, thickness.max(MIN_GAP * 0.5));
        self.fractions.resize(offset + count, 1.0);
        let mut add = |feature| {
            self.entries.push(Entry {
                feature,
                bounds: Aabb::EMPTY,
            })
        };
        for i in offset..offset + count {
            add(Feature::Vertex(i));
        }
        let mut edges = Vec::with_capacity(3 * triangles.len());
        for tri in triangles {
            let [a, b, c] = tri.map(|i| offset + i as usize);
            add(Feature::Triangle([a, b, c]));
            for (i, j) in [(a, b), (b, c), (c, a)] {
                if i != j {
                    edges.push([i.min(j), i.max(j)]);
                }
            }
        }
        bonedry_core::sort::sort_items(&mut edges, Ord::cmp);
        edges.dedup();
        for edge in edges {
            add(Feature::Edge(edge));
        }
    }

    pub(super) fn truncate(&mut self, old: &[Vec3], proposed: &mut [Vec3], inv_mass: &[f64]) {
        if old.is_empty() {
            return;
        }
        self.fractions.fill(1.0);
        self.moving_planes.clear();
        let mut scene = Aabb::EMPTY;
        for entry in &mut self.entries {
            let indices = match &entry.feature {
                Feature::Vertex(i) => std::slice::from_ref(i),
                Feature::Triangle(tri) => tri.as_slice(),
                Feature::Edge(edge) => edge.as_slice(),
            };
            let mut bounds = Aabb::EMPTY;
            for &i in indices {
                bounds.expand_point(old[i]);
                bounds.expand_point(proposed[i]);
            }
            entry.bounds = bounds.expand_scalar(self.radii[indices[0]]);
            scene = scene.union(&bounds);
        }

        // Sweep the longest axis, including the entire substep in each bound.
        let span = scene.max - scene.min;
        let axis = if span.z >= span.x.max(span.y) {
            2
        } else {
            usize::from(span.y > span.x)
        };
        let start = |entry: &Entry| entry.bounds.min.to_array()[axis];
        self.entries
            .sort_unstable_by(|a, b| start(a).total_cmp(&start(b)));
        let mut step = Step {
            old,
            proposed,
            inv_mass,
            fractions: &mut self.fractions,
            moving_planes: &mut self.moving_planes,
            radii: &self.radii,
        };
        for (index, a) in self.entries.iter().enumerate() {
            let end = a.bounds.max.to_array()[axis];
            for b in &self.entries[index + 1..] {
                if start(b) > end {
                    break;
                }
                if !a.bounds.intersects(&b.bounds) {
                    continue;
                }
                match (a.feature, b.feature) {
                    (Feature::Vertex(v), Feature::Triangle(t))
                    | (Feature::Triangle(t), Feature::Vertex(v))
                        if !t.contains(&v) =>
                    {
                        let axis = triangle_offset(old[v], t.map(|i| old[i]));
                        step.divide(&[v], &t, axis);
                    }
                    (Feature::Edge(e), Feature::Edge(f)) if !e.iter().any(|i| f.contains(i)) => {
                        let axis = edge_offset(e.map(|i| old[i]), f.map(|i| old[i]));
                        step.divide(&e, &f, axis);
                    }
                    _ => {}
                }
            }
        }
        for (i, &t) in self.fractions.iter().enumerate() {
            if t < 1.0 && inv_mass[i] > 0.0 {
                proposed[i] = old[i].lerp(proposed[i], t);
            }
        }
        // A kinematic surface can sweep past a stationary vertex. Reducing
        // that vertex's displacement alone cannot keep it on the right side.
        for &(i, dir, plane) in &self.moving_planes {
            let excess = dir.dot(proposed[i]) - plane;
            if excess > 0.0 {
                proposed[i] -= dir * excess;
            }
        }
    }
}

struct Step<'a> {
    old: &'a [Vec3],
    proposed: &'a [Vec3],
    inv_mass: &'a [f64],
    fractions: &'a mut [f64],
    moving_planes: &'a mut Vec<(usize, Vec3, f64)>,
    radii: &'a [f64],
}

impl Step<'_> {
    fn divide(&mut self, a: &[usize], b: &[usize], axis: Vec3) {
        let n = axis.normalize_or_zero();
        let support = |ids: &[usize], dir: Vec3, points: &[Vec3]| {
            ids.iter()
                .map(|&i| dir.dot(points[i]))
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let high = -support(a, -n, self.old);
        let low = support(b, n, self.old);
        let gap = high - low;
        if gap <= 1e-12 {
            return;
        }
        // Do not force an already narrow fold apart. Preserve the available
        // clearance and allow separating and tangential motion.
        let clearance = gap.min(self.radii[a[0]] + self.radii[b[0]]);
        let da = high + support(a, -n, self.proposed);
        let db = support(b, n, self.proposed) - low;
        let room = gap - clearance;
        if da + db <= room + 1e-12 {
            return;
        }

        // Divide the available travel in proportion to approach speed. Give
        // kinematic vertices their full travel before clipping dynamic ones.
        let pinned_travel = |ids: &[usize], dir: Vec3, base: f64| {
            ids.iter()
                .filter(|&&i| self.inv_mass[i] == 0.0)
                .map(|&i| dir.dot(self.proposed[i]) - base)
                .fold(0.0, f64::max)
        };
        let share = room * da.max(0.0) / (da.max(0.0) + db.max(0.0));
        let limit_a = share
            .max(pinned_travel(a, -n, -high))
            .min(room - pinned_travel(b, n, low));
        for (ids, dir, plane) in [(a, -n, -high + limit_a), (b, n, low + room - limit_a)] {
            for &i in ids {
                if self.inv_mass[i] == 0.0 {
                    continue;
                }
                let start = dir.dot(self.old[i]);
                let end = dir.dot(self.proposed[i]);
                if start > plane + 1e-12 {
                    self.moving_planes.push((i, dir, plane));
                } else if end > plane && end > start {
                    let t = GAMMA * ((plane - start) / (end - start)).max(0.0);
                    self.fractions[i] = self.fractions[i].min(t);
                }
            }
        }
    }
}

fn shortest<const N: usize>(offsets: [Vec3; N]) -> Vec3 {
    offsets
        .into_iter()
        .reduce(|a, b| if a.length_sq() < b.length_sq() { a } else { b })
        .unwrap()
}

fn triangle_offset(p: Vec3, [a, b, c]: [Vec3; 3]) -> Vec3 {
    let n = (b - a).cross(c - a);
    let area_sq = n.length_sq();
    if area_sq > 1e-28
        && [(a, b), (b, c), (c, a)]
            .iter()
            .all(|&(u, v)| (v - u).cross(p - u).dot(n) >= 0.0)
    {
        return n * ((p - a).dot(n) / area_sq);
    }
    shortest([
        p - closest_point_on_segment_3d(p, a, b),
        p - closest_point_on_segment_3d(p, b, c),
        p - closest_point_on_segment_3d(p, c, a),
    ])
}

fn edge_offset([a, b]: [Vec3; 2], [c, d]: [Vec3; 2]) -> Vec3 {
    let u = b - a;
    let v = d - c;
    let n = u.cross(v);
    let det = n.length_sq();
    if det > 1e-28 {
        let s = (c - a).cross(v).dot(n) / det;
        let t = (c - a).cross(u).dot(n) / det;
        if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) {
            return n * ((a - c).dot(n) / det);
        }
    }
    shortest([
        a - closest_point_on_segment_3d(a, c, d),
        b - closest_point_on_segment_3d(b, c, d),
        closest_point_on_segment_3d(c, a, b) - c,
        closest_point_on_segment_3d(d, a, b) - d,
    ])
}
