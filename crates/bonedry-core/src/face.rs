//! Face shapes generated from marked areas: a script says where the eyes and mouth are on the
//! rest-pose mesh, and each mesh there gets blink, jaw and smile morph targets, named as in
//! Apple's ARKit face set so an engine that knows those names can drive them.

use crate::math::{Transform, Vec3};
use crate::mesh::{MorphTarget, TriMesh};
use crate::rig::RigGraph;
use std::sync::Arc;

/// Morph target names, in the order the glTF weights channel lists them. Left is the
/// character's own left.
pub const FACE_SHAPE_NAMES: [&str; 5] =
    ["eyeBlinkLeft", "eyeBlinkRight", "jawOpen", "mouthSmileLeft", "mouthSmileRight"];

/// Where on the opening the lids meet: 0 is the middle, 1 the lower rim.
const LID_LINE: f64 = 0.4;
/// How far past the rim lid skin follows, in half heights of the opening: far enough to stretch softly, short of
/// the brow.
const LID_REACH: f64 = 1.2;

/// Eye and mouth areas in world space at rest. Up is +Z.
#[derive(Debug, Clone)]
pub struct FaceMarks {
    /// Horizontal direction the face looks.
    pub forward: Vec3,
    /// Middle of each eye opening, on the skin.
    pub eyes: Vec<Vec3>,
    /// Width and height of an eye opening.
    pub eye_size: (f64, f64),
    /// Middle of the line between the lips, on the skin.
    pub mouth: Option<Vec3>,
    /// Width of the mouth, and how far the lower lip drops at full `jawOpen`.
    pub mouth_size: (f64, f64),
}

/// 0 at or below `lo`, 1 at or above `hi`, smooth between.
fn smoothstep(lo: f64, hi: f64, x: f64) -> f64 {
    let t = ((x - lo) / (hi - lo)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

impl FaceMarks {
    /// Forward and character's-left unit vectors, both horizontal.
    fn axes(&self) -> (Vec3, Vec3) {
        let f = Vec3::new(self.forward.x, self.forward.y, 0.0).normalize_or_zero();
        (f, Vec3::Z.cross(f))
    }

    /// How far `p` moves to close one eye. Lids turn about the eyeball's centre, so they slide
    /// over the ball instead of cutting through it.
    fn blink_offset(&self, eye: Vec3, p: Vec3) -> Vec3 {
        let (f, side) = self.axes();
        let (width, height) = self.eye_size;
        // A round cartoon eye gets a larger ball, which keeps the rim within 40 degrees.
        let ball = (0.5 * width).max(0.78 * height);
        let rel = p - (eye - f * ball);
        let (x, y, z) = (rel.dot(side), rel.z, rel.dot(f));
        let near = 1.0 - smoothstep(1.8, 3.0, rel.length() / ball);
        let u = x / (0.5 * width);
        // Judged at the vertex's own depth: the outer corner sits further back on a curved face.
        let half_open = 0.5 * height * (1.0 - u * u).max(0.0).sqrt();
        let open = half_open.atan2(z.max(0.3 * ball));
        let line = -LID_LINE * open;
        let angle = y.atan2(z);
        let follow = 1.0 - smoothstep(0.0, LID_REACH * 0.5 * height, y.abs() - half_open);
        let turn = if angle > open {
            (line - open) * follow
        } else if angle < -open {
            (line + open) * follow
        } else {
            line - angle
        };
        let (r, closed) = (y.hypot(z), angle + turn * near);
        Vec3::Z * (r * closed.sin() - y) + f * (r * closed.cos() - z)
    }

    /// How far `p` moves at full `jawOpen`. `below` is 1 for the lower lip and jaw, 0 above.
    fn jaw_offset(&self, mouth: Vec3, p: Vec3, below: f64) -> Vec3 {
        let (f, side) = self.axes();
        let (width, drop) = self.mouth_size;
        // In half mouth widths: the chin is about 2 down, the jaw hinge about 3.5 back.
        let rel = (p - mouth) / (0.5 * width);
        let down = (-rel.z).max(0.0);
        let across = rel.dot(side).abs() / (1.0 + 0.8 * down);
        let behind = -rel.dot(f);
        // Fade out under the chin over at least twice the drop, or the skin there folds.
        let throat = 2.0 + (2.0 * drop / (0.5 * width)).max(1.2);
        let w = below
            * (1.0 - smoothstep(0.3, 1.0, across))
            * (1.0 - smoothstep(2.0, throat, down))
            * (1.0 - ((behind - 0.3) / 3.2).clamp(0.0, 1.0));
        (Vec3::Z + f * 0.25) * (-drop * w)
    }

    /// How far `p` moves when one mouth corner, on side `way`, smiles: out, up and slightly back.
    fn smile_offset(&self, mouth: Vec3, way: Vec3, p: Vec3) -> Vec3 {
        let (f, _) = self.axes();
        let width = self.mouth_size.0;
        let w = 1.0 - smoothstep(0.0, 0.75 * width, (p - (mouth + way * (0.5 * width))).length());
        (way * 0.16 + Vec3::Z * 0.14 - f * 0.06) * (w * width)
    }

    /// How much of eye `i`'s blink belongs to the left shape; the right one gets the rest. An eye
    /// in the middle of the face is shared, so both blinks together shut it.
    fn left_share(&self, i: usize) -> f64 {
        let (_, left) = self.axes();
        let mean = self.eyes.iter().fold(Vec3::ZERO, |a, &e| a + e) / self.eyes.len() as f64;
        let off = (self.eyes[i] - self.mouth.unwrap_or(mean)).dot(left);
        if off.abs() < 0.05 * self.eye_size.0 {
            0.5
        } else if off > 0.0 {
            1.0
        } else {
            0.0
        }
    }

    /// Per vertex: 1 where it belongs to the lower lip or jaw, 0 above the mouth, 0.5 where a
    /// closed mouth has no slit. Closed lips touch, so vertices on the line go by their triangles.
    fn below_mouth(&self, mouth: Vec3, world: &[Vec3], mesh: &TriMesh) -> Vec<f64> {
        let on_line = 0.04 * self.mouth_size.0;
        let mut touches = vec![(false, false); world.len()]; // (a triangle below, one above)
        for tri in &mesh.indices {
            let mid = tri.iter().map(|&i| world[i as usize].z).sum::<f64>() / 3.0;
            for &i in tri {
                let t = &mut touches[i as usize];
                if mid < mouth.z { t.0 = true } else { t.1 = true }
            }
        }
        world
            .iter()
            .zip(touches)
            .map(|(p, touch)| match p.z - mouth.z {
                h if h < -on_line => 1.0,
                h if h > on_line => 0.0,
                _ => match touch {
                    (true, false) => 1.0,
                    (true, true) => 0.5,
                    _ => 0.0,
                },
            })
            .collect()
    }

    /// The face shapes for a mesh resting at `rest`, or `None` where the marks miss it.
    fn shapes_for(&self, mesh: &TriMesh, rest: &Transform) -> Option<Vec<MorphTarget>> {
        let world: Vec<Vec3> = mesh.positions.iter().map(|&p| rest.transform_point(p)).collect();
        let mut shapes = FACE_SHAPE_NAMES.map(|_| vec![Vec3::ZERO; world.len()]);
        for (e, &eye) in self.eyes.iter().enumerate() {
            let left = self.left_share(e);
            for (i, &p) in world.iter().enumerate() {
                let o = self.blink_offset(eye, p);
                shapes[0][i] += o * left;
                shapes[1][i] += o * (1.0 - left);
            }
        }
        if let Some(mouth) = self.mouth {
            let (_, left) = self.axes();
            for (i, below) in self.below_mouth(mouth, &world, mesh).into_iter().enumerate() {
                shapes[2][i] = self.jaw_offset(mouth, world[i], below);
                shapes[3][i] = self.smile_offset(mouth, left, world[i]);
                shapes[4][i] = self.smile_offset(mouth, -left, world[i]);
            }
        }
        let (back, s) = (rest.rot.conjugate(), rest.scale);
        let mut moved = false;
        for o in shapes.iter_mut().flatten() {
            if o.length_sq() < 1e-16 {
                *o = Vec3::ZERO; // rounding noise far from the face
                continue;
            }
            moved = true;
            let l = back.rotate_vec3(*o);
            *o = Vec3::new(l.x / s.x, l.y / s.y, l.z / s.z);
        }
        moved.then(|| {
            FACE_SHAPE_NAMES
                .iter()
                .zip(shapes)
                .map(|(name, offsets)| MorphTarget { name: (*name).to_string(), offsets })
                .collect()
        })
    }
}

impl RigGraph {
    /// Give every mesh under `marks` its face shapes, replacing earlier ones. A mark that would
    /// move nothing is an error: it is in the wrong place, or the mesh is too coarse there.
    pub fn mark_face(&mut self, marks: &FaceMarks) -> Result<(), String> {
        let mut meshes: Vec<(&mut Arc<TriMesh>, Transform)> = Vec::new();
        for l in &mut self.links {
            let rest = l.rest_world;
            meshes.extend(l.mesh.as_mut().map(|m| (m, rest)));
        }
        meshes.extend(self.skinned_meshes.iter_mut().map(|sm| (&mut sm.mesh, sm.rest_world)));

        // Inside the opening (or on the lower lip) a vertex moves most; ask for a real movement.
        let moves = |offset: &dyn Fn(Vec3) -> Vec3, least: f64| {
            meshes.iter().any(|(m, rest)| {
                m.positions.iter().any(|&p| offset(rest.transform_point(p)).length() > least)
            })
        };
        for (i, &eye) in marks.eyes.iter().enumerate() {
            if !moves(&|p| marks.blink_offset(eye, p), 0.1 * marks.eye_size.1) {
                return Err(format!("no mesh vertex near eye {} at ({}, {}, {})", i + 1, eye.x, eye.y, eye.z));
            }
        }
        if let Some(mouth) = marks.mouth {
            let below = |p: Vec3| if p.z < mouth.z { 1.0 } else { 0.0 };
            if !moves(&|p| marks.jaw_offset(mouth, p, below(p)), 0.25 * marks.mouth_size.1) {
                return Err(format!("no mesh vertex below the mouth at ({}, {}, {})", mouth.x, mouth.y, mouth.z));
            }
        }
        for (mesh, rest) in meshes {
            let morphs = marks.shapes_for(mesh, &rest).unwrap_or_default();
            if !(morphs.is_empty() && mesh.morphs.is_empty()) {
                Arc::make_mut(mesh).morphs = morphs;
            }
        }
        Ok(())
    }

    /// Whether a face shape whose name starts with `prefix` moves any vertex.
    pub fn has_face_shape(&self, prefix: &str) -> bool {
        let meshes = self.links.iter().filter_map(|l| l.mesh.as_ref());
        meshes
            .chain(self.skinned_meshes.iter().map(|sm| &sm.mesh))
            .flat_map(|m| &m.morphs)
            .any(|m| m.name.starts_with(prefix) && m.offsets.iter().any(|&o| o != Vec3::ZERO))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    /// A 10 cm radius head and neck looking along +X, with vertices every few millimetres.
    fn head() -> TriMesh {
        const AROUND: u32 = 180;
        const ROWS: u32 = 151;
        let at = |i: u32| {
            let a = (i % AROUND) as f64 * std::f64::consts::TAU / AROUND as f64;
            Vec3::new(0.1 * a.cos(), 0.1 * a.sin(), 0.1 - (i / AROUND) as f64 * 0.002)
        };
        let quad = |i: u32| {
            let next = if i % AROUND == AROUND - 1 { i + 1 - AROUND } else { i + 1 };
            [[i, i + AROUND, next], [next, i + AROUND, next + AROUND]]
        };
        TriMesh::new(
            "head",
            (0..AROUND * ROWS).map(at).collect(),
            (0..AROUND * (ROWS - 1)).flat_map(quad).collect(),
        )
    }

    fn marks() -> FaceMarks {
        FaceMarks {
            forward: Vec3::X,
            eyes: vec![Vec3::new(0.0937, 0.035, 0.03), Vec3::new(0.0937, -0.035, 0.03)],
            eye_size: (0.03, 0.012),
            mouth: Some(Vec3::new(0.1, 0.0, -0.04)),
            mouth_size: (0.05, 0.02),
        }
    }

    fn shape(m: &[MorphTarget], name: &str) -> Vec<Vec3> {
        m.iter().find(|t| t.name == name).unwrap().offsets.clone()
    }

    #[test]
    fn blink_brings_the_whole_opening_to_one_line_and_leaves_the_rest_of_the_head() {
        let (mesh, marks) = (head(), marks());
        let blink = shape(&marks.shapes_for(&mesh, &Transform::default()).unwrap(), "eyeBlinkLeft");
        let mut inside = 0;
        for (&p, &o) in mesh.positions.iter().zip(&blink) {
            if p.x < 0.0 || p.y < 0.0 || p.z < -0.02 {
                assert_eq!(o, Vec3::ZERO, "the right eye, back of the head and mouth stay still: {p:?}");
            }
            let (u, v) = ((p.y - 0.035) / 0.015, (p.z - 0.03) / 0.006);
            if p.x > 0.0 && u * u + v * v < 0.8 {
                inside += 1;
                // The lids meet at 0.4 of the way down to the lower rim.
                let line = 0.03 - 0.4 * 0.006 * (1.0 - u * u).sqrt();
                assert!((p.z + o.z - line).abs() < 0.001, "{p:?} closes to {}, not {line}", p.z + o.z);
            }
        }
        assert!(inside >= 10, "the test head must have vertices in the openings, got {inside}");
    }

    #[test]
    fn jaw_open_parts_touching_lips_and_keeps_a_sealed_mouth_whole() {
        let marks = FaceMarks { eyes: vec![], mouth: Some(Vec3::ZERO), ..marks() };
        let y = [-0.03, 0.0, 0.03];
        let row = |z: f64| y.map(|y| Vec3::new(0.0, y, z));
        let strip = |a: u32, b: u32| [[a, a + 1, b], [a + 1, b + 1, b], [a + 1, a + 2, b + 1], [a + 2, b + 2, b + 1]];
        // Upper skin, upper lip edge, lower lip edge (same place), lower skin.
        let slit = TriMesh::new(
            "slit",
            [row(0.02), row(0.0), row(0.0), row(-0.02)].concat(),
            [strip(0, 3), strip(6, 9)].concat(),
        );
        let jaw = shape(&marks.shapes_for(&slit, &Transform::default()).unwrap(), "jawOpen");
        assert_eq!(jaw[4], Vec3::ZERO, "the upper lip stays");
        assert!((jaw[7].z + 0.02).abs() < 1e-9, "the lower lip drops by the mouth's opening: {:?}", jaw[7]);
        assert_eq!(jaw[6], Vec3::ZERO, "the lips stay joined past the corner");

        let sealed = TriMesh::new("sealed", [row(0.02), row(0.0), row(-0.02)].concat(), [strip(0, 3), strip(3, 6)].concat());
        let jaw = shape(&marks.shapes_for(&sealed, &Transform::default()).unwrap(), "jawOpen");
        assert!((jaw[4].z + 0.01).abs() < 1e-9, "a sealed line stretches half way: {:?}", jaw[4]);
    }

    #[test]
    fn no_shape_folds_the_skin_around_the_eyes_and_mouth() {
        let mesh = head();
        // A jaw dropping most of the mouth's width squeezes the throat hardest.
        let wide_open = FaceMarks { mouth_size: (0.05, 0.04), ..marks() };
        let shapes = wide_open.shapes_for(&mesh, &Transform::default()).unwrap();
        for m in &shapes {
            let at = |i: u32| mesh.positions[i as usize] + m.offsets[i as usize];
            let mut worst = 1.0f64;
            for &[a, b, c] in &mesh.indices {
                let p = [a, b, c].map(|i| mesh.positions[i as usize]);
                let flat = (p[1] - p[0]).cross(p[2] - p[0]);
                let n = (at(b) - at(a)).cross(at(c) - at(a));
                worst = worst.min(n.dot(flat) / flat.length_sq());
            }
            // A shut opening is flat, so at the eye corners slivers may tip by a few percent.
            assert!(worst > -0.1, "{} turns a triangle inside out ({worst})", m.name);
        }
    }

    #[test]
    fn a_turned_and_scaled_mesh_gets_the_same_world_shape() {
        let (mesh, marks) = (head(), marks());
        let plain = marks.shapes_for(&mesh, &Transform::default()).unwrap();
        let rest = Transform {
            pos: Vec3::new(1.0, 2.0, 0.5),
            rot: Quat::from_axis_angle(Vec3::Y, 0.7),
            scale: Vec3::splat(2.0),
        };
        let mut local = mesh.clone();
        for p in &mut local.positions {
            *p = rest.rot.conjugate().rotate_vec3(*p - rest.pos) / 2.0;
        }
        let turned = marks.shapes_for(&local, &rest).unwrap();
        for (a, b) in plain.iter().zip(&turned) {
            for (&oa, &ob) in a.offsets.iter().zip(&b.offsets) {
                assert!((oa - rest.rot.rotate_vec3(ob * 2.0)).length() < 1e-7, "{}: {oa:?} vs {ob:?}", a.name);
            }
        }
    }
}
