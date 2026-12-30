//! Crisp Scalable Vector Graphics (`.svg` contact sheet & `.anim.svg` animated browser preview).
//! Both draw what the PNG pictures draw, in the same order.

use crate::d2::raster2d::{
    collect_hits_at_time_2d, compute_framing_aabb_2d, sample_cloth_verts_2d, OrthoCamera2D,
};
use bonedry_bind::deform_skinned_mesh_2d;
use bonedry_core::d2::{wrap_angle_pi, DrawItem2D};
use bonedry_core::{xml_escape, Clip2D, LinkId, LintReport, Mesh2D, Rig2D, Shape2D, Transform2D, Vec2};
use std::collections::HashSet;
use std::fmt::Write;

const RED: [f32; 4] = [0.933, 0.188, 0.165, 1.0];
const DARK_RED: [f32; 4] = [0.627, 0.047, 0.047, 1.0];

fn rgba_to_svg_hex(c: [f32; 4]) -> (String, f32) {
    let r = (c[0].clamp(0.0, 1.0) * 255.0).round() as u8;
    let g = (c[1].clamp(0.0, 1.0) * 255.0).round() as u8;
    let b = (c[2].clamp(0.0, 1.0) * 255.0).round() as u8;
    (format!("#{r:02x}{g:02x}{b:02x}"), c[3].clamp(0.0, 1.0))
}

fn outline_vertex_indices(sm: &bonedry_core::SkinnedMesh2D) -> Vec<usize> {
    sm.mesh
        .outline
        .iter()
        .map(|&op| {
            let mut best = 0usize;
            let mut best_d2 = f64::INFINITY;
            for (vi, &vp) in sm.mesh.positions.iter().enumerate() {
                let d2 = (vp - op).length_sq();
                if d2 < best_d2 {
                    best_d2 = d2;
                    best = vi;
                }
            }
            best
        })
        .collect()
}

/// Moments of a clip, or of a figure at rest, to draw a figure at.
struct View<'a> {
    rig: &'a Rig2D,
    clip: Option<&'a Clip2D>,
    cam: OrthoCamera2D,
    times: Vec<f64>,
    /// The place of every link at each of `times`.
    poses: Vec<Vec<Transform2D>>,
    /// The points of every garment at each of `times`.
    cloths: Vec<Vec<Vec<Vec2>>>,
    /// How an animation runs from one of `times` to the next.
    play: String,
    red: HashSet<LinkId>,
}

impl<'a> View<'a> {
    fn new(rig: &'a Rig2D, clip: Option<&'a Clip2D>, cam: OrthoCamera2D, times: Vec<f64>) -> Self {
        let rest = || rig.links.iter().map(|l| l.rest_world).collect();
        let poses = times.iter().map(|&t| clip.map_or_else(rest, |c| c.sample_all_links(rig, t))).collect();
        let cloths = times.iter().map(|&t| sample_cloth_verts_2d(rig, clip, t)).collect();
        View { rig, clip, cam, times, poses, cloths, play: String::new(), red: HashSet::new() }
    }

    fn points(&self, points: impl Iterator<Item = Vec2>) -> String {
        listed(points.map(|p| self.cam.project(p)))
    }

    /// The colours of a shape.
    fn look(&self, fill: Option<[f32; 4]>, stroke: Option<([f32; 4], f64)>) -> String {
        let mut out = fill.map_or(r##"fill="none""##.to_string(), |c| {
            let (hex, alpha) = rgba_to_svg_hex(c);
            format!(r##"fill="{hex}" fill-opacity="{alpha:.2}""##)
        });
        if let Some((colour, width)) = stroke {
            let px = (width * self.cam.scale_px_per_m).clamp(0.8, 3.0);
            let _ = write!(out, r##" stroke="{}" stroke-width="{px:.2}""##, rgba_to_svg_hex(colour).0);
        }
        out
    }

    /// A shape whose points are given for each moment.
    fn polygon(&self, out: &mut String, frames: &[String], look: &str) {
        let _ = write!(out, r##"  <polygon points="{}" {look}"##, frames[0]);
        if frames.iter().any(|f| f != &frames[0]) {
            let _ = writeln!(out, r##"><animate attributeName="points" values="{}" {}/></polygon>"##, frames.join(";"), self.play);
        } else {
            let _ = writeln!(out, "/>");
        }
    }

    /// Draw one thing; with an `id` it is a group that moves by itself.
    fn draw(&self, out: &mut String, item: DrawItem2D, id: Option<&str>) {
        let group = |out: &mut String| {
            if let Some(id) = id {
                let _ = writeln!(out, r##"<g id="{id}">"##);
            }
        };
        match item {
            DrawItem2D::Link(l) => self.rigid(out, id, l, Transform2D::IDENTITY, &|out, place| self.link(out, l, place)),
            DrawItem2D::Prop(k) => {
                let prop = &self.rig.equipped_props[k];
                let held = Transform2D::from_pos_angle(prop.local_offset, prop.local_angle);
                self.rigid(out, id, prop.parent, held, &|out, place| self.outline(out, &prop.mesh, false, place));
            }
            DrawItem2D::Skinned(k) => {
                group(out);
                let sm = &self.rig.skinned_meshes[k];
                let frames: Vec<Vec<Vec2>> = self.poses.iter().map(|p| deform_skinned_mesh_2d(sm, p)).collect();
                let look = self.look(Some(sm.mesh.style.fill), None);
                let at = |corners: &[usize]| -> Vec<String> { frames.iter().map(|v| self.points(corners.iter().map(|&i| v[i]))).collect() };
                for tri in &sm.mesh.indices {
                    self.polygon(out, &at(&tri.map(|i| i as usize)), &look);
                }
                let edge = outline_vertex_indices(sm);
                if sm.mesh.style.stroke.is_some() && edge.len() >= 3 {
                    self.polygon(out, &at(&edge), &self.look(None, sm.mesh.style.stroke));
                }
                if id.is_some() {
                    let _ = writeln!(out, "</g>");
                }
            }
            DrawItem2D::Cloth(k) => {
                group(out);
                let cloth = &self.rig.cloths[k];
                let frames: Vec<String> = self.cloths.iter().map(|v| self.points(cloth.outline_indices.iter().map(|&i| v[k][i]))).collect();
                self.polygon(out, &frames, &self.look(Some(cloth.color), cloth.stroke));
                if id.is_some() {
                    let _ = writeln!(out, "</g>");
                }
            }
        }
    }

    /// Draw a thing that keeps its shape and hangs at `offset` from `link`. `body` draws it, given where its points go.
    fn rigid(&self, out: &mut String, id: Option<&str>, link: LinkId, offset: Transform2D, body: &dyn Fn(&mut String, Place<'_>)) {
        let first = self.poses[0][link.0].compose(&offset);
        let Some(id) = id else {
            return body(out, &|p| self.cam.project(first.transform_point(p)));
        };
        let scale = self.cam.scale_px_per_m;
        let own: Place<'_> = &|p| (p.x * scale, -p.y * scale);
        let Some(c) = self.clip.filter(|_| self.times.len() > 1) else {
            let ((x, y), (turn, slant, sx, sy)) = (self.cam.project(first.pos), turned(&first));
            let skew = if slant == 0.0 { String::new() } else { format!(" skewX({slant:.2})") };
            let deg = -turn.to_degrees();
            let _ = writeln!(out, r##"<g id="{id}" transform="translate({x:.2},{y:.2}) rotate({deg:.2}){skew} scale({sx:.3},{sy:.3})">"##);
            body(out, own);
            let _ = writeln!(out, "</g>");
            return;
        };
        let at = |t: f64| c.sample_link_pose(link, t).unwrap_or(self.rig.links[link.0].rest_world).compose(&offset);
        let step = c.duration / (self.times.len() - 1) as f64;
        let stride = c.num_frames().div_ceil(self.times.len()).max(1);
        let (mut places, mut turns, mut slants, mut scales, mut turn) = (Vec::new(), Vec::new(), Vec::new(), Vec::new(), 0.0);
        for (&t, pose) in self.times.iter().zip(&self.poses) {
            let tf = pose[link.0].compose(&offset);
            let (x, y) = self.cam.project(tf.pos);
            places.push(format!("{x:.2} {y:.2}"));
            // An SVG turns by the difference of two numbers, so the turns are counted, over every frame of the
            // clip. It turns clockwise, in degrees.
            for i in (0..stride).rev() {
                let before = (t - i as f64 * step / stride as f64).max(0.0);
                turn += wrap_angle_pi(turned(&at(before)).0 - turn);
            }
            turns.push(format!("{:.2}", -turn.to_degrees()));
            let (_, slant, sx, sy) = turned(&tf);
            slants.push(format!("{slant:.2}"));
            scales.push(format!("{sx:.3} {sy:.3}"));
        }
        let _ = writeln!(out, r##"<g id="{id}">"##);
        let moves = [("translate", places), ("rotate", turns), ("skewX", slants), ("scale", scales)];
        // Hardly any part slants.
        let moves = moves.iter().filter(|(kind, values)| *kind != "skewX" || values.iter().any(|v| v != "0.00"));
        let mut depth = 1;
        for (kind, values) in moves {
            depth += 1;
            let _ = writeln!(out, r##"<g><animateTransform attributeName="transform" type="{kind}" values="{}" {}/>"##, values.join(";"), self.play);
        }
        body(out, own);
        let _ = writeln!(out, "{}", "</g>".repeat(depth));
    }

    fn outline(&self, out: &mut String, mesh: &Mesh2D, red: bool, place: Place<'_>) {
        let style = &mesh.style;
        let (fill, stroke) = if red { (RED, style.stroke.map(|s| (DARK_RED, s.1))) } else { (style.fill, style.stroke) };
        self.polygon(out, &[listed(mesh.outline.iter().map(|&p| place(p)))], &self.look(Some(fill), stroke));
    }

    fn link(&self, out: &mut String, id: LinkId, place: Place<'_>) {
        let link = &self.rig.links[id.0];
        let circle = |out: &mut String, (x, y): (f64, f64), r: f64, colour: &str| {
            let _ = writeln!(out, r##"  <circle cx="{x:.2}" cy="{y:.2}" r="{r}" fill="{colour}"/>"##);
        };
        let Some(mesh) = &link.mesh else {
            for shape in &link.colliders {
                if let Shape2D::EdgeChain { points, closed } = shape {
                    let kind = if *closed { "polygon" } else { "polyline" };
                    let points = listed(points.iter().map(|&p| place(p)));
                    let _ = writeln!(out, r##"  <{kind} points="{points}" fill="none" stroke="#444c5c" stroke-width="2.8"/>"##);
                }
            }
            return;
        };
        self.outline(out, mesh, self.red.contains(&id), place);
        let is = |what: &str| link.tags.iter().any(|t| t == what);
        if is("wheel") {
            let size = mesh.aabb().size();
            let hub = place(Vec2::ZERO);
            for k in 0..4 {
                let tip = place(Vec2::from_angle(k as f64 * std::f64::consts::FRAC_PI_2) * (0.39 * size.x.min(size.y)));
                let colour = if k == 0 { "#f8c63e" } else { "#bac4d4" };
                let _ = writeln!(out, r##"  <polyline points="{}" stroke="{colour}" stroke-width="2.4"/>"##, listed([hub, tip].into_iter()));
            }
            circle(out, hub, 3.2, "#e6ecf4");
        }
        if is("head") {
            // A head points along its own x axis, so a face that looks right is on its -y side.
            let eye = place(Vec2::new(0.14, -0.065));
            circle(out, eye, 2.4, "#1a1e26");
            circle(out, (eye.0 - 0.6, eye.1 - 0.6), 0.8, "#fafcff");
        }
    }

    /// Whether there is anything to draw; a bone may be a bare line.
    fn shows(&self, item: &DrawItem2D) -> bool {
        let DrawItem2D::Link(l) = item else { return true };
        let link = &self.rig.links[l.0];
        link.mesh.is_some() || link.colliders.iter().any(|c| matches!(c, Shape2D::EdgeChain { .. }))
    }

    /// The name of a thing in the file.
    fn id(&self, item: DrawItem2D) -> String {
        let (kind, name) = match item {
            DrawItem2D::Link(l) => ("", &self.rig.links[l.0].name),
            DrawItem2D::Skinned(k) => ("skinned_", &self.rig.skinned_meshes[k].name),
            DrawItem2D::Cloth(k) => ("cloth_", &self.rig.cloths[k].name),
            DrawItem2D::Prop(k) => ("prop_", &self.rig.equipped_props[k].name),
        };
        format!("{kind}{}", xml_escape(name))
    }
}

/// A pose as an SVG writes it: a turn in radians, a slant in degrees of its `skewX`, and a width and a height.
fn turned(tf: &Transform2D) -> (f64, f64, f64, f64) {
    let slant = tf.shear.y - tf.shear.x;
    (tf.rot.angle() + tf.shear.x, slant.to_degrees(), tf.scale.x, tf.scale.y * slant.cos())
}

/// Where a point of a shape goes in the picture.
type Place<'a> = &'a dyn Fn(Vec2) -> (f64, f64);

fn listed(points: impl Iterator<Item = (f64, f64)>) -> String {
    points.map(|(x, y)| format!("{x:.2},{y:.2}")).collect::<Vec<_>>().join(" ")
}

/// Render an 8-frame (4x2) crisp vector `.svg` contact sheet of a [`Rig2D`] & optional [`Clip2D`].
#[must_use]
pub fn render_svg_contact_sheet_2d(
    rig: &Rig2D,
    clip: Option<&Clip2D>,
    lint: Option<&LintReport>,
) -> String {
    let cols = 4usize;
    let rows = 2usize;
    let tw = 320usize;
    let th = 240usize;
    let total_w = cols * tw;
    let total_h = rows * th;
    let n_tiles = cols * rows;

    let bb = compute_framing_aabb_2d(rig, clip);
    let cam = OrthoCamera2D::fit_aabb(&bb, tw, th, 0.14);
    let duration = clip.map(|c| c.duration).unwrap_or(0.0);
    let half_bin = if n_tiles > 1 && duration > 0.0 {
        0.5 * duration / ((n_tiles - 1) as f64)
    } else {
        0.0
    };

    let mut out = String::with_capacity(8192);
    let _ = writeln!(
        out,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {total_w} {total_h}" width="{total_w}" height="{total_h}">"##
    );
    let _ = writeln!(
        out,
        r##"<rect width="{total_w}" height="{total_h}" fill="#f4f6fa"/>"##
    );

    for ti in 0..n_tiles {
        let t = if let Some(c) = clip {
            c.duration * (ti as f64) / ((n_tiles - 1) as f64)
        } else {
            0.0
        };
        let ox = (ti % cols) * tw;
        let oy = (ti / cols) * th;
        let mut view = View::new(rig, clip, cam, vec![t]);
        let draw_order = match clip {
            Some(c) => c.draw_order_at(rig, t),
            None => rig.draw_order_links(),
        };
        let (red_links, hit_points) = collect_hits_at_time_2d(lint, t, half_bin, false);

        let _ = writeln!(out, r##"<g transform="translate({ox},{oy})">"##);
        let _ = writeln!(
            out,
            r##"<rect x="0" y="0" width="{tw}" height="{th}" fill="#f7f9fc" stroke="#cfd6e2" stroke-width="1"/>"##
        );

        if let Some(gy) = rig.ground_y {
            let p0 = cam.project(Vec2::new(bb.min.x - 1.0, gy));
            let p1 = cam.project(Vec2::new(bb.max.x + 1.0, gy));
            let _ = writeln!(
                out,
                r##"<line x1="0" y1="{:.2}" x2="{tw}" y2="{:.2}" stroke="#7b879a" stroke-width="1.5"/>"##,
                p0.1, p1.1
            );
        }

        view.red = red_links;
        for item in rig.draw_items(&draw_order) {
            view.draw(&mut out, item, None);
        }

        // Joint pins & collision X markers
        for j in &rig.joints {
            let p = cam.project(view.poses[0][j.parent.0].transform_point(j.anchor_parent));
            let _ = writeln!(
                out,
                r##"<circle cx="{:.2}" cy="{:.2}" r="2.2" fill="#fad648" stroke="#1c222c" stroke-width="0.9"/>"##,
                p.0, p.1
            );
        }
        for &hp in &hit_points {
            let p = cam.project(hp);
            let _ = writeln!(
                out,
                r##"<circle cx="{:.2}" cy="{:.2}" r="5.5" fill="none" stroke="#f82622" stroke-width="2.0"/>"##,
                p.0, p.1
            );
        }
        let _ = writeln!(out, "</g>");
    }

    let _ = writeln!(out, "</svg>");
    out
}

/// An order of drawing, and when a clip shows it.
struct DrawingOrder {
    links: Vec<LinkId>,
    /// `visible` or `hidden` from each of `times` on.
    shown: Vec<&'static str>,
    /// Parts of the clip's length, from 0.
    times: Vec<String>,
}

/// Every order in which `clip` draws the links, each once. SVG draws in the order of the file, so a clip that changes
/// the order needs one group for each.
fn drawing_orders(rig: &Rig2D, clip: Option<&Clip2D>) -> Vec<DrawingOrder> {
    let mut changes = vec![(0.0, clip.map_or_else(|| rig.draw_order_links(), |c| c.draw_order_at(rig, 0.0)))];
    if let Some(c) = clip {
        for ev in &c.draw_order_events {
            let order = c.draw_order_at(rig, ev.time);
            if ev.time > 0.0 && ev.time <= c.duration && order != changes[changes.len() - 1].1 {
                changes.push((ev.time / c.duration, order));
            }
        }
    }
    let times: Vec<String> = changes.iter().map(|(t, _)| format!("{t:.4}")).collect();
    let mut orders: Vec<DrawingOrder> = Vec::new();
    for (_, links) in &changes {
        if orders.iter().all(|o| o.links != *links) {
            let shown = changes.iter().map(|(_, l)| if l == links { "visible" } else { "hidden" }).collect();
            orders.push(DrawingOrder { links: links.clone(), shown, times: times.clone() });
        }
    }
    orders
}

/// Render a standalone browser-playable animated vector `.anim.svg` using SMIL `<animateTransform>`.
#[must_use]
pub fn render_animated_svg_2d(rig: &Rig2D, clip: Option<&Clip2D>) -> String {
    let w = 640usize;
    let h = 480usize;
    let bb = compute_framing_aabb_2d(rig, clip);
    let cam = OrthoCamera2D::fit_aabb(&bb, w, h, 0.14);
    let dur = clip.map(|c| c.duration).unwrap_or(1.0).max(0.1);
    let play = if clip.map(|c| c.looped).unwrap_or(true) {
        format!(r##"dur="{dur:.3}s" repeatCount="indefinite""##)
    } else {
        // Without the freeze, everything jumps to the corner of the picture when the clip has played.
        format!(r##"dur="{dur:.3}s" repeatCount="1" fill="freeze""##)
    };

    let mut out = String::with_capacity(8192);
    let _ = writeln!(
        out,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}">"##
    );
    let _ = writeln!(out, r##"<rect width="{w}" height="{h}" fill="#f5f7fb"/>"##);

    if let Some(gy) = rig.ground_y {
        let p = cam.project(Vec2::new(0.0, gy));
        let _ = writeln!(
            out,
            r##"<line x1="0" y1="{:.2}" x2="{w}" y2="{:.2}" stroke="#7b879a" stroke-width="2"/>"##,
            p.1, p.1
        );
    }

    let orders = drawing_orders(rig, clip);
    let n = clip.map_or(1, |c| c.num_frames().min(61)).max(1);
    let mut view = View::new(rig, clip, cam, (0..n).map(|k| clip.map_or(0.0, |c| c.duration) * k as f64 / (n - 1).max(1) as f64).collect());
    view.play = play;
    for (nth, layer) in orders.iter().enumerate() {
        if orders.len() > 1 {
            let _ = writeln!(
                out,
                r##"<g class="order" visibility="{}"><animate attributeName="visibility" calcMode="discrete" values="{}" keyTimes="{}" {}/>"##,
                layer.shown[0],
                layer.shown.join(";"),
                layer.times.join(";"),
                view.play
            );
        }
        for item in rig.draw_items(&layer.links).into_iter().filter(|i| view.shows(i)) {
            // Each order holds everything, so the first one draws it all.
            let id = view.id(item);
            if nth == 0 {
                view.draw(&mut out, item, Some(&id));
            } else {
                let _ = writeln!(out, r##"<use href="#{id}"/>"##);
            }
        }
        if orders.len() > 1 {
            let _ = writeln!(out, "</g>");
        }
    }

    let _ = writeln!(out, "</svg>");
    out
}
