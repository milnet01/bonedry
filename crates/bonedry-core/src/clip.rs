use crate::cloth::{ClothSim3DConfig, ClothTrack3D, GroomTrack3D};
use crate::gamedev::{
    AnimEvent, ClipTag, FacialTrack, HitboxWindow3D, RootMotionMode, SceneFigure, SmearArc3D, StateMachineSpec,
    CLIP_TAG_NAMES,
};
use crate::math::{Aabb, Quat, Transform, Vec3};
use crate::rig::{JointId, LinkId, RigGraph};
use serde::{Deserialize, Serialize};

/// The frame showing at `t` out of `count` frames shown at `times`, and how far the picture has moved on to the next
/// one, 0 to 1. The first frame holds before its time and the last one after; no frames, no answer.
#[must_use]
pub fn frame_at(times: &[f64], count: usize, t: f64) -> Option<(usize, f64)> {
    let last = times.len().min(count).checked_sub(1)?;
    let next = times[..=last].partition_point(|&tk| tk <= t);
    if next == 0 || next > last {
        return Some((next.min(last), 0.0));
    }
    let (t0, t1) = (times[next - 1], times[next]);
    Some((next - 1, ((t - t0) / (t1 - t0)).clamp(0.0, 1.0)))
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LinkTrack {
    pub link_id: LinkId,
    pub link_name: String,
    pub positions: Vec<Vec3>,
    pub rotations: Vec<Quat>,
    pub scales: Vec<Vec3>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointTrack {
    pub joint_id: JointId,
    pub joint_name: String,
    pub values: Vec<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Clip {
    pub name: String,
    pub duration: f64,
    pub fps: f64,
    pub looped: bool,
    pub declared_speed_mps: Option<f64>,
    /// Horizontal direction of `declared_speed_mps` travel; +X when absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub declared_travel_dir: Option<Vec3>,
    /// Horizontal direction the body faces; the travel direction when absent. A strafe sets it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub declared_facing: Option<Vec3>,
    pub times: Vec<f64>,
    pub link_tracks: Vec<LinkTrack>,
    pub joint_tracks: Vec<JointTrack>,
    #[serde(default)]
    pub cloth_tracks: Vec<ClothTrack3D>,
    /// Sampled per-frame guide-interpolated 3D groom curve CVs (`UsdGeomBasisCurves`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub groom_tracks: Vec<GroomTrack3D>,
    /// How `cloth_sim()` moves the garments and hair; the default settings when absent.
    #[serde(skip)]
    pub cloth_sim: Option<ClothSim3DConfig>,
    /// The frame whose pose each frame holds, after `stepped()` or `hitstop()`; empty when it holds none.
    #[serde(skip)]
    pub holds: Vec<usize>,
    /// The joints that `actuate()` drives. A later drive holds them where the poses have them.
    #[serde(skip)]
    pub motors: Vec<JointId>,
    /// True when intentional stepped ("on-2s"/"on-3s") or hitstop holds were applied.
    #[serde(default)]
    pub is_stylized_stepped: bool,
    /// Optional VFX motion-blur shutter sampling `(subframes, shutter_open, shutter_close)`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shutter: Option<(usize, f64, f64)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub events: Vec<AnimEvent>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hitboxes: Vec<HitboxWindow3D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub smear_arcs: Vec<SmearArc3D>,
    /// Labelled time ranges for motion matching, exported in glTF `extras.bonedry.tags`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tags: Vec<ClipTag>,
    #[serde(default)]
    pub root_motion_mode: RootMotionMode,
    /// Additional clips bundled via `pack_clips([...])` for multi-clip engine export.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub packed_clips: Vec<Clip>,
    /// Optional declarative animation state machine graph for game-engine export.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub state_machine: Option<StateMachineSpec>,
    /// Optional procedural facial blink & lip-sync track (glTF morph targets).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub facial: Option<FacialTrack>,
    /// The figures of a scene that `pair_scene()` made, in the order of their links; empty for one figure.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub figures: Vec<SceneFigure<ClothSim3DConfig>>,
    /// When links fall by themselves: the lint does not ask their feet to stand still then.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub limp: Vec<LimpSpan>,
    pub max_loop_residual_m: f64,
    pub peak_joint_torques: Vec<(String, f64)>,
}

/// A link that falls by itself for a time, in seconds.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LimpSpan {
    pub link: LinkId,
    pub start: f64,
    pub end: f64,
}

/// The most frames a clip may ask for: 27 minutes at 60 fps.
pub const MAX_FRAMES: usize = 100_000;

impl Clip {
    pub fn new(name: impl Into<String>, duration: f64, fps: f64, looped: bool) -> Self {
        let fps = fps.max(1.0);
        let duration = duration.max(1.0 / fps);
        // Capped, so that a stray duration or fps cannot use up the memory.
        let num_frames = ((duration * fps).round() as usize).clamp(2, MAX_FRAMES) + 1;
        let dt = duration / ((num_frames - 1) as f64);
        let fps = if num_frames > MAX_FRAMES { 1.0 / dt } else { fps };
        let times = (0..num_frames).map(|i| i as f64 * dt).collect();
        Self {
            name: name.into(),
            duration,
            fps,
            looped,
            declared_speed_mps: None,
            declared_travel_dir: None,
            declared_facing: None,
            times,
            link_tracks: Vec::new(),
            joint_tracks: Vec::new(),
            cloth_tracks: Vec::new(),
            groom_tracks: Vec::new(),
            cloth_sim: None,
            holds: Vec::new(),
            motors: Vec::new(),
            is_stylized_stepped: false,
            shutter: None,
            events: Vec::new(),
            hitboxes: Vec::new(),
            smear_arcs: Vec::new(),
            tags: Vec::new(),
            root_motion_mode: RootMotionMode::None,
            packed_clips: Vec::new(),
            state_machine: None,
            facial: None,
            figures: Vec::new(),
            limp: Vec::new(),
            max_loop_residual_m: 0.0,
            peak_joint_torques: Vec::new(),
        }
    }

    /// Horizontal unit vector the character travels along; +X unless declared.
    pub fn travel_dir(&self) -> Vec3 {
        let d = self.declared_travel_dir.map_or(Vec3::X, |d| Vec3::new(d.x, d.y, 0.0).normalize_or_zero());
        if d == Vec3::ZERO { Vec3::X } else { d }
    }

    /// Horizontal unit vector the body faces.
    pub fn facing(&self) -> Vec3 {
        self.declared_facing.unwrap_or_else(|| self.travel_dir())
    }

    /// Declared travel the poses do not contain. An in-place cycle moves a planted foot back at
    /// this velocity; after `root_motion("extract")` the poses travel themselves, so it is zero.
    pub fn in_place_velocity(&self) -> Vec3 {
        match self.root_motion_mode {
            RootMotionMode::Extract => Vec3::ZERO,
            _ => self.travel_dir() * self.declared_speed_mps.unwrap_or(0.0),
        }
    }

    /// Move everything the clip times apart from its poses: each time `t` becomes `to(t)`.
    pub fn move_marks(&mut self, to: &dyn Fn(f64) -> f64) {
        let events = self.events.iter_mut().map(|e| &mut e.time);
        let hitboxes = self.hitboxes.iter_mut().flat_map(|h| [&mut h.start_time, &mut h.end_time]);
        let smears = self.smear_arcs.iter_mut().flat_map(|s| [&mut s.start_time, &mut s.end_time]);
        let tags = self.tags.iter_mut().flat_map(|t| [&mut t.start, &mut t.end]);
        let limp = self.limp.iter_mut().flat_map(|s| [&mut s.start, &mut s.end]);
        for t in events.chain(hitboxes).chain(smears).chain(tags).chain(limp) {
            *t = to(*t);
        }
    }

    /// Move this clip and its packed clips by the rigid `by`; see [`crate::RigGraph::turn`].
    pub fn turn(&mut self, by: &Transform) {
        self.declared_facing = self.declared_facing.map(|f| by.transform_dir(f));
        self.declared_travel_dir = Some(by.transform_dir(self.travel_dir()));
        for tr in &mut self.link_tracks {
            for p in &mut tr.positions {
                *p = by.transform_point(*p);
            }
            for r in &mut tr.rotations {
                *r = by.rot.mul(*r);
            }
        }
        for sim in self.cloth_sim.iter_mut().chain(self.figures.iter_mut().filter_map(|f| f.cloth_sim.as_mut())) {
            (sim.wind, sim.gravity) = (by.transform_dir(sim.wind), by.transform_dir(sim.gravity));
        }
        for p in self.soft_frames_mut().flatten().flatten() {
            *p = by.transform_point(*p);
        }
        for c in &mut self.packed_clips {
            c.turn(by);
        }
    }

    /// The points of each garment and each head of hair, frame by frame.
    pub fn soft_frames_mut(&mut self) -> impl Iterator<Item = &mut Vec<Vec<Vec3>>> {
        self.cloth_tracks.iter_mut().map(|t| &mut t.frames).chain(self.groom_tracks.iter_mut().map(|t| &mut t.frames))
    }

    pub fn num_frames(&self) -> usize {
        self.times.len()
    }

    /// Move garments and hair as the first of `clips` that says how.
    pub fn blow_as(&mut self, clips: &[&Clip]) {
        (self.cloth_sim, self.figures) = crate::gamedev::first_winds(clips.iter().map(|c| (&c.cloth_sim, &c.figures[..])));
    }

    /// How the garments and hair of the links in each range move.
    #[must_use]
    pub fn winds(&self) -> Vec<(std::ops::Range<usize>, ClothSim3DConfig)> {
        crate::gamedev::winds(self.cloth_sim.as_ref(), &self.figures)
    }

    /// The face movement of the figure that has `link`.
    #[must_use]
    pub fn face_of(&self, link: LinkId) -> Option<&FacialTrack> {
        crate::gamedev::face_of(self.facial.as_ref(), &self.figures, link)
    }

    /// Return this clip plus any additional clips bundled via `pack_clips([...])`.
    pub fn all_clips(&self) -> Vec<&Clip> {
        let mut out = Vec::with_capacity(1 + self.packed_clips.len());
        out.push(self);
        for c in &self.packed_clips {
            out.push(c);
        }
        out
    }

    /// Tag `[from, to)` of this clip, by default all of it. On a looping clip `from` may be
    /// later than `to`: the range then crosses the loop's seam and is stored as two.
    pub fn add_tag(&mut self, tag: &str, from: Option<f64>, to: Option<f64>) -> Result<(), String> {
        if !CLIP_TAG_NAMES.contains(&tag) {
            return Err(format!("unknown tag '{tag}' (expected {})", CLIP_TAG_NAMES.join(", ")));
        }
        let (Some(&first), Some(&last)) = (self.times.first(), self.times.last()) else {
            return Err(format!("clip '{}' has no frames to tag", self.name));
        };
        if to.is_some_and(|t| !t.is_finite()) {
            return Err("to= is not a finite number".into());
        }
        let start = from.unwrap_or(first);
        let end = to.unwrap_or(last).min(last);
        if !(first..last).contains(&start) {
            return Err(format!("from={start} is outside clip '{}' ({first}..{last} s)", self.name));
        }
        if end < first {
            return Err(format!("to={end} is before clip '{}' starts ({first} s)", self.name));
        }
        if start == end {
            return Err(format!("from={start}, to={end} covers no time"));
        }
        if start > end && !self.looped {
            return Err(format!("from={start} is after to={end}, and clip '{}' does not loop", self.name));
        }
        let mut push = |start, end| self.tags.push(ClipTag { tag: tag.to_string(), start, end });
        if start < end {
            push(start, end);
        } else {
            push(start, last);
            if first < end {
                push(first, end);
            }
        }
        Ok(())
    }

    pub fn sample_link_pose(&self, link_id: LinkId, t: f64) -> Option<Transform> {
        let track = self.link_tracks.iter().find(|tr| tr.link_id == link_id)?;
        let (idx, alpha) = frame_at(&self.times, track.positions.len(), t)?;
        let pose = |i: usize| Transform { pos: track.positions[i], rot: track.rotations[i], scale: track.scales[i] };
        if alpha == 0.0 {
            return Some(pose(idx));
        }
        let (a, b) = (pose(idx), pose(idx + 1));
        Some(Transform { pos: a.pos.lerp(b.pos, alpha), rot: a.rot.slerp(b.rot, alpha), scale: a.scale.lerp(b.scale, alpha) })
    }

    pub fn sample_all_links(&self, rig: &RigGraph, t: f64) -> Vec<Transform> {
        rig.links
            .iter()
            .map(|l| self.sample_link_pose(l.id, t).unwrap_or(l.rest_world))
            .collect()
    }

    /// Sample linearly interpolated 3D cloth vertex positions for `garment_name` at time `t`.
    pub fn sample_cloth_positions(&self, garment_name: &str, t: f64) -> Option<Vec<Vec3>> {
        self.sample_points(&self.cloth_tracks.iter().find(|c| c.garment_name == garment_name)?.frames, t)
    }

    /// Sample linearly interpolated strand points of the hair `groom_name` at time `t`.
    pub fn sample_groom_positions(&self, groom_name: &str, t: f64) -> Option<Vec<Vec3>> {
        self.sample_points(&self.groom_tracks.iter().find(|g| g.groom_name == groom_name)?.frames, t)
    }

    fn sample_points(&self, frames: &[Vec<Vec3>], t: f64) -> Option<Vec<Vec3>> {
        let (idx, alpha) = frame_at(&self.times, frames.len(), t)?;
        if alpha == 0.0 {
            return Some(frames[idx].clone());
        }
        Some(frames[idx].iter().zip(&frames[idx + 1]).map(|(&a, &b)| a.lerp(b, alpha)).collect())
    }

    pub fn swept_world_aabb(&self, rig: &RigGraph) -> Aabb {
        let mut total = Aabb::EMPTY;
        for link in &rig.links {
            let local_bb = link
                .mesh
                .as_ref()
                .map(|m| m.aabb())
                .unwrap_or_else(|| Aabb::from_point(Vec3::ZERO).expand_scalar(0.05));
            if let Some(track) = self.link_tracks.iter().find(|tr| tr.link_id == link.id) {
                for i in 0..track.positions.len() {
                    let tf = Transform {
                        pos: track.positions[i],
                        rot: track.rotations[i],
                        scale: track.scales[i],
                    };
                    total = total.union(&local_bb.transformed(&tf));
                }
            } else {
                total = total.union(&local_bb.transformed(&link.rest_world));
            }
        }
        // Include skinned meshes expanded over root/bone trajectories
        for sm in &rig.skinned_meshes {
            let mesh_bb = sm.mesh.aabb().transformed(&sm.rest_world);
            total = total.union(&mesh_bb);
            if let Some(root_tr) = self.link_tracks.iter().find(|tr| tr.link_id == rig.root) {
                let root_rest = rig.links[rig.root.0].rest_world.pos;
                for &p in &root_tr.positions {
                    let shift = p - root_rest;
                    total = total.union(&Aabb { min: mesh_bb.min + shift, max: mesh_bb.max + shift });
                }
            }
        }
        for ct in &self.cloth_tracks {
            for frame in &ct.frames {
                for &p in frame {
                    total = total.union(&Aabb::from_point(p));
                }
            }
        }
        for c in &rig.cloths {
            total = total.union(&c.aabb());
        }
        for g in &rig.grooms {
            total = total.union(&g.aabb());
        }
        for gt in &self.groom_tracks {
            for frame in &gt.frames {
                for &p in frame {
                    total = total.union(&Aabb::from_point(p));
                }
            }
        }
        if total.is_empty() {
            Aabb { min: Vec3::splat(-0.5), max: Vec3::splat(0.5) }
        } else {
            total
        }
    }
}
