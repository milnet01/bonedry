//! Pure-Rust lightweight SVG vector importer for BoneDry 2D.
//!
//! Parses `<rect>`, `<circle>`, `<ellipse>`, `<polygon>`, `<polyline>`, and `<path d="...">`
//! elements (with `M/m`, `L/l`, `H/h`, `V/v`, `C/c`, `S/s`, `Q/q`, `T/t`, `A/a`, `Z/z`,
//! `fill`, `stroke`, `style`, `<g>` style/transform inheritance, `id`, and multi-subpath paths),
//! flipping SVG Y-down into BoneDry 2D Y-up meters.

use crate::d2::math::Vec2;
use crate::d2::shape::Mesh2D;
use crate::d2::triangulate::{clean_polygon_ccw, polygon_signed_area};
use crate::number::parse_f64;
use std::cell::{Cell, RefCell};
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

/// Options controlling SVG -> BoneDry 2D coordinate scaling.
#[derive(Debug, Clone)]
pub struct SvgImportOptions {
    /// Pixels per meter (`100.0` means `100 px = 1.0 m`).
    pub ppu: f64,
    /// Number of curve subdivisions per cubic/quadratic Bézier segment.
    pub curve_steps: usize,
    /// Optional interior refinement edge length (meters) for deformable meshes.
    pub refine_edge: Option<f64>,
}

impl Default for SvgImportOptions {
    fn default() -> Self {
        Self {
            ppu: 100.0,
            curve_steps: 10,
            refine_edge: None,
        }
    }
}

/// An imported SVG shape with its local `Mesh2D` and world rest center in BoneDry Y-up meters.
#[derive(Debug, Clone)]
pub struct SvgPart {
    pub name: String,
    pub mesh: Mesh2D,
    pub center_world: Vec2,
    pub z_order: i32,
}

fn parse_attr<'a>(tag: &'a str, key: &str) -> Option<&'a str> {
    let bytes = tag.as_bytes();
    let kbytes = key.as_bytes();
    let mut i = 0;
    while i + kbytes.len() + 2 < bytes.len() {
        let prev_ok = i == 0 || bytes[i - 1].is_ascii_whitespace();
        if prev_ok && &bytes[i..i + kbytes.len()] == kbytes {
            let mut j = i + kbytes.len();
            while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                j += 1;
            }
            if j < bytes.len() && bytes[j] == b'=' {
                j += 1;
                while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j < bytes.len() && (bytes[j] == b'"' || bytes[j] == b'\'') {
                    let quote = bytes[j];
                    let start = j + 1;
                    let mut end = start;
                    while end < bytes.len() && bytes[end] != quote {
                        end += 1;
                    }
                    return Some(&tag[start..end]);
                }
            }
        }
        i += 1;
    }
    None
}

/// Every CSS colour name with its value.
const NAMED: &str = "\
    aliceblue f0f8ff antiquewhite faebd7 aqua 00ffff aquamarine 7fffd4 azure f0ffff beige f5f5dc bisque ffe4c4 \
    black 000000 blanchedalmond ffebcd blue 0000ff blueviolet 8a2be2 brown a52a2a burlywood deb887 \
    cadetblue 5f9ea0 chartreuse 7fff00 chocolate d2691e coral ff7f50 cornflowerblue 6495ed cornsilk fff8dc \
    crimson dc143c cyan 00ffff darkblue 00008b darkcyan 008b8b darkgoldenrod b8860b darkgray a9a9a9 \
    darkgreen 006400 darkgrey a9a9a9 darkkhaki bdb76b darkmagenta 8b008b darkolivegreen 556b2f darkorange ff8c00 \
    darkorchid 9932cc darkred 8b0000 darksalmon e9967a darkseagreen 8fbc8f darkslateblue 483d8b \
    darkslategray 2f4f4f darkslategrey 2f4f4f darkturquoise 00ced1 darkviolet 9400d3 deeppink ff1493 \
    deepskyblue 00bfff dimgray 696969 dimgrey 696969 dodgerblue 1e90ff firebrick b22222 floralwhite fffaf0 \
    forestgreen 228b22 fuchsia ff00ff gainsboro dcdcdc ghostwhite f8f8ff gold ffd700 goldenrod daa520 gray 808080 \
    green 008000 greenyellow adff2f grey 808080 honeydew f0fff0 hotpink ff69b4 indianred cd5c5c indigo 4b0082 \
    ivory fffff0 khaki f0e68c lavender e6e6fa lavenderblush fff0f5 lawngreen 7cfc00 lemonchiffon fffacd \
    lightblue add8e6 lightcoral f08080 lightcyan e0ffff lightgoldenrodyellow fafad2 lightgray d3d3d3 \
    lightgreen 90ee90 lightgrey d3d3d3 lightpink ffb6c1 lightsalmon ffa07a lightseagreen 20b2aa \
    lightskyblue 87cefa lightslategray 778899 lightslategrey 778899 lightsteelblue b0c4de lightyellow ffffe0 \
    lime 00ff00 limegreen 32cd32 linen faf0e6 magenta ff00ff maroon 800000 mediumaquamarine 66cdaa \
    mediumblue 0000cd mediumorchid ba55d3 mediumpurple 9370db mediumseagreen 3cb371 mediumslateblue 7b68ee \
    mediumspringgreen 00fa9a mediumturquoise 48d1cc mediumvioletred c71585 midnightblue 191970 mintcream f5fffa \
    mistyrose ffe4e1 moccasin ffe4b5 navajowhite ffdead navy 000080 oldlace fdf5e6 olive 808000 olivedrab 6b8e23 \
    orange ffa500 orangered ff4500 orchid da70d6 palegoldenrod eee8aa palegreen 98fb98 paleturquoise afeeee \
    palevioletred db7093 papayawhip ffefd5 peachpuff ffdab9 peru cd853f pink ffc0cb plum dda0dd powderblue b0e0e6 \
    purple 800080 rebeccapurple 663399 red ff0000 rosybrown bc8f8f royalblue 4169e1 saddlebrown 8b4513 \
    salmon fa8072 sandybrown f4a460 seagreen 2e8b57 seashell fff5ee sienna a0522d silver c0c0c0 skyblue 87ceeb \
    slateblue 6a5acd slategray 708090 slategrey 708090 snow fffafa springgreen 00ff7f steelblue 4682b4 tan d2b48c \
    teal 008080 thistle d8bfd8 tomato ff6347 turquoise 40e0d0 violet ee82ee wheat f5deb3 white ffffff \
    whitesmoke f5f5f5 yellow ffff00 yellowgreen 9acd32 \
    ";

/// What a `fill` or `stroke` says: a colour, or `None` for none.
type Paint = Option<[f32; 4]>;

/// A share written as `0.5` or `50%`.
fn parse_share(s: &str) -> Option<f64> {
    let s = s.trim();
    s.strip_suffix('%').map_or_else(|| parse_f64(s), |p| parse_f64(p.trim()).map(|v| v / 100.0)).filter(|v| v.is_finite())
}

/// A CSS colour, or `None` where the text is not one.
fn parse_color(s: &str) -> Option<[f32; 4]> {
    let s = s.trim().to_ascii_lowercase();
    if s == "transparent" {
        return Some([0.0; 4]);
    }
    if let Some(hex) = s.strip_prefix('#') {
        let digits: Vec<u32> = hex.chars().map(|c| c.to_digit(16)).collect::<Option<_>>()?;
        let bytes: Vec<u32> = match digits.len() {
            3 | 4 => digits.iter().map(|d| d * 17).collect(),
            6 | 8 => digits.chunks(2).map(|d| d[0] * 16 + d[1]).collect(),
            _ => return None,
        };
        let at = |k: usize| bytes.get(k).map_or(1.0, |&b| b as f32 / 255.0);
        return Some([at(0), at(1), at(2), at(3)]);
    }
    if let Some((kind, args)) = s.strip_suffix(')').and_then(|s| s.split_once('(')) {
        let args: Vec<&str> = args.split([',', ' ', '/']).filter(|a| !a.is_empty()).collect();
        if args.len() < 3 {
            return None;
        }
        let alpha = args.get(3).map_or(Some(1.0), |a| parse_share(a))?;
        let share = |k: usize| parse_share(args[k]);
        let rgb = match kind.trim() {
            "rgb" | "rgba" => {
                let channel = |k: usize| share(k).map(|v| if args[k].ends_with('%') { v } else { v / 255.0 });
                [channel(0)?, channel(1)?, channel(2)?]
            }
            "hsl" | "hsla" => {
                let (h, s, l) = (share(0).or_else(|| args[0].strip_suffix("deg").and_then(parse_f64))?, share(1)?, share(2)?);
                let reach = s * l.min(1.0 - l);
                [0.0, 8.0, 4.0].map(|n| {
                    let k = (n + h / 30.0).rem_euclid(12.0);
                    l - reach * (k - 3.0).min(9.0 - k).clamp(-1.0, 1.0)
                })
            }
            _ => return None,
        };
        return Some([rgb[0], rgb[1], rgb[2], alpha].map(|v| v.clamp(0.0, 1.0) as f32));
    }
    let mut words = NAMED.split_whitespace();
    while let (Some(name), Some(hex)) = (words.next(), words.next()) {
        if name == s {
            return parse_color(&format!("#{hex}"));
        }
    }
    None
}

fn parse_f64_list(s: &str) -> Vec<f64> {
    let mut nums = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        while i < bytes.len() && !(bytes[i].is_ascii_digit() || bytes[i] == b'-' || bytes[i] == b'+' || bytes[i] == b'.') {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let start = i;
        if bytes[i] == b'-' || bytes[i] == b'+' {
            i += 1;
        }
        let mut saw_dot = false;
        while i < bytes.len() {
            let b = bytes[i];
            if b.is_ascii_digit() {
                i += 1;
            } else if b == b'.' && !saw_dot {
                saw_dot = true;
                i += 1;
            } else if (b == b'e' || b == b'E') && i > start {
                i += 1;
                if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
                    i += 1;
                }
            } else {
                break;
            }
        }
        if let Some(v) = parse_f64(&s[start..i]) {
            nums.push(v);
        }
    }
    nums
}

/// 2D affine matrix `[a, b, c, d, e, f]` matching SVG `matrix(a b c d e f)`.
#[derive(Debug, Clone, Copy)]
struct SvgMat([f64; 6]);

impl SvgMat {
    const IDENTITY: Self = Self([1.0, 0.0, 0.0, 1.0, 0.0, 0.0]);

    fn mul(self, rhs: Self) -> Self {
        let [a1, b1, c1, d1, e1, f1] = self.0;
        let [a2, b2, c2, d2, e2, f2] = rhs.0;
        Self([
            a1 * a2 + c1 * b2,
            b1 * a2 + d1 * b2,
            a1 * c2 + c1 * d2,
            b1 * c2 + d1 * d2,
            a1 * e2 + c1 * f2 + e1,
            b1 * e2 + d1 * f2 + f1,
        ])
    }

    fn apply(self, p: Vec2) -> Vec2 {
        let [a, b, c, d, e, f] = self.0;
        Vec2::new(a * p.x + c * p.y + e, b * p.x + d * p.y + f)
    }
}

fn parse_svg_transform(s: &str) -> SvgMat {
    let mut acc = SvgMat::IDENTITY;
    let mut rest = s;
    while let Some(open) = rest.find('(') {
        let name = rest[..open].trim().trim_start_matches(',').trim();
        let after = &rest[open + 1..];
        let Some(close) = after.find(')') else {
            break;
        };
        let args = parse_f64_list(&after[..close]);
        let m = match name {
            "translate" if !args.is_empty() => {
                let tx = args[0];
                let ty = args.get(1).copied().unwrap_or(0.0);
                SvgMat([1.0, 0.0, 0.0, 1.0, tx, ty])
            }
            "scale" if !args.is_empty() => {
                let sx = args[0];
                let sy = args.get(1).copied().unwrap_or(sx);
                SvgMat([sx, 0.0, 0.0, sy, 0.0, 0.0])
            }
            "rotate" if !args.is_empty() => {
                let rad = args[0].to_radians();
                let (s, c) = rad.sin_cos();
                let r = SvgMat([c, s, -s, c, 0.0, 0.0]);
                if args.len() >= 3 {
                    let cx = args[1];
                    let cy = args[2];
                    SvgMat([1.0, 0.0, 0.0, 1.0, cx, cy])
                        .mul(r)
                        .mul(SvgMat([1.0, 0.0, 0.0, 1.0, -cx, -cy]))
                } else {
                    r
                }
            }
            "matrix" if args.len() >= 6 => {
                SvgMat([args[0], args[1], args[2], args[3], args[4], args[5]])
            }
            _ => SvgMat::IDENTITY,
        };
        acc = acc.mul(m);
        rest = &after[close + 1..];
    }
    acc
}

fn parse_style_prop<'a>(style: &'a str, key: &str) -> Option<&'a str> {
    for decl in style.split(';') {
        let mut parts = decl.splitn(2, ':');
        let k = parts.next()?.trim();
        let v = parts.next()?.trim();
        if k.eq_ignore_ascii_case(key) && !v.is_empty() {
            return Some(v);
        }
    }
    None
}

/// How an element is drawn, handed down to what it holds.
#[derive(Clone, Copy)]
struct Look {
    mat: SvgMat,
    /// Which of the reader's frames cuts off what lies outside it.
    frame: usize,
    /// Width and height of the view that a share such as `50%` is a share of, where known.
    port: Option<[f64; 2]>,
    color: [f32; 4],
    fill: Paint,
    /// `None` while nothing names a stroke.
    stroke: Option<Paint>,
    stroke_width: f64,
    fill_opacity: f64,
    stroke_opacity: f64,
    opacity: f64,
    visible: bool,
}

/// Sample an SVG elliptical arc per W3C SVG 1.1 Implementation Notes F.6.5.
#[allow(clippy::too_many_arguments)]
fn sample_svg_arc(
    p0: Vec2,
    p1: Vec2,
    rx_in: f64,
    ry_in: f64,
    x_rot_deg: f64,
    large_arc: bool,
    sweep: bool,
    min_steps: usize,
    out: &mut Vec<Vec2>,
) {
    if (p1 - p0).length_sq() < 1e-12 || rx_in.abs() < 1e-9 || ry_in.abs() < 1e-9 {
        out.push(p1);
        return;
    }
    let mut rx = rx_in.abs();
    let mut ry = ry_in.abs();
    let phi = x_rot_deg.to_radians();
    let (sin_p, cos_p) = phi.sin_cos();

    let dx2 = 0.5 * (p0.x - p1.x);
    let dy2 = 0.5 * (p0.y - p1.y);
    let x1p = cos_p * dx2 + sin_p * dy2;
    let y1p = -sin_p * dx2 + cos_p * dy2;

    // Ensure radii are large enough
    let lambda = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
    if lambda > 1.0 {
        let s = lambda.sqrt();
        rx *= s;
        ry *= s;
    }

    let rx2 = rx * rx;
    let ry2 = ry * ry;
    let x1p2 = x1p * x1p;
    let y1p2 = y1p * y1p;
    let num = (rx2 * ry2 - rx2 * y1p2 - ry2 * x1p2).max(0.0);
    let den = (rx2 * y1p2 + ry2 * x1p2).max(1e-18);
    let sign = if large_arc == sweep { -1.0 } else { 1.0 };
    let coef = sign * (num / den).sqrt();
    let cxp = coef * (rx * y1p / ry);
    let cyp = coef * (-ry * x1p / rx);

    let cx = cos_p * cxp - sin_p * cyp + 0.5 * (p0.x + p1.x);
    let cy = sin_p * cxp + cos_p * cyp + 0.5 * (p0.y + p1.y);

    let vec_angle = |ux: f64, uy: f64, vx: f64, vy: f64| -> f64 {
        let dot = ux * vx + uy * vy;
        let det = ux * vy - uy * vx;
        det.atan2(dot)
    };

    let ux = (x1p - cxp) / rx;
    let uy = (y1p - cyp) / ry;
    let vx = (-x1p - cxp) / rx;
    let vy = (-y1p - cyp) / ry;

    let theta1 = vec_angle(1.0, 0.0, ux, uy);
    let mut dtheta = vec_angle(ux, uy, vx, vy);
    if !sweep && dtheta > 0.0 {
        dtheta -= 2.0 * PI;
    } else if sweep && dtheta < 0.0 {
        dtheta += 2.0 * PI;
    }

    let segs = min_steps
        .max((dtheta.abs() / (PI / 8.0)).ceil() as usize)
        .clamp(2, 64);
    for s in 1..=segs {
        let a = theta1 + dtheta * (s as f64) / (segs as f64);
        let (sa, ca) = a.sin_cos();
        let ex = rx * ca;
        let ey = ry * sa;
        out.push(Vec2::new(
            cos_p * ex - sin_p * ey + cx,
            sin_p * ex + cos_p * ey + cy,
        ));
    }
}

fn parse_path_d(d: &str, curve_steps: usize) -> Vec<Vec<Vec2>> {
    let mut subpaths: Vec<Vec<Vec2>> = Vec::new();
    let mut pts: Vec<Vec2> = Vec::new();
    let bytes = d.as_bytes();
    let mut i = 0usize;
    let mut cmd = b'M';
    let mut prev_kind = 0u8;
    let mut cur = Vec2::ZERO;
    let mut start_pt = Vec2::ZERO;
    let mut last_ctrl: Option<Vec2> = None;
    let steps = curve_steps.max(3);

    let skip_sep = |i: &mut usize| {
        while *i < bytes.len() && (bytes[*i].is_ascii_whitespace() || bytes[*i] == b',') {
            *i += 1;
        }
    };
    let read_num = |i: &mut usize| -> Option<f64> {
        skip_sep(i);
        if *i >= bytes.len() {
            return None;
        }
        let st = *i;
        if bytes[*i] == b'+' || bytes[*i] == b'-' {
            *i += 1;
        }
        let mut saw_dot = false;
        while *i < bytes.len() {
            let b = bytes[*i];
            if b.is_ascii_digit() {
                *i += 1;
            } else if b == b'.' && !saw_dot {
                saw_dot = true;
                *i += 1;
            } else if (b == b'e' || b == b'E') && *i > st {
                *i += 1;
                if *i < bytes.len() && (bytes[*i] == b'+' || bytes[*i] == b'-') {
                    *i += 1;
                }
            } else {
                break;
            }
        }
        if *i == st {
            None
        } else {
            parse_f64(&d[st..*i])
        }
    };
    let read_flag = |i: &mut usize| -> Option<bool> {
        skip_sep(i);
        if *i >= bytes.len() {
            return None;
        }
        match bytes[*i] {
            b'0' => {
                *i += 1;
                Some(false)
            }
            b'1' => {
                *i += 1;
                Some(true)
            }
            _ => None,
        }
    };

    while i < bytes.len() {
        skip_sep(&mut i);
        if i >= bytes.len() {
            break;
        }
        if bytes[i].is_ascii_alphabetic() {
            cmd = bytes[i];
            i += 1;
            if cmd == b'Z' || cmd == b'z' {
                cur = start_pt;
                last_ctrl = None;
                continue;
            }
        }
        let from = if cmd.is_ascii_lowercase() { cur } else { Vec2::ZERO };
        let read = |i: &mut usize, count: usize| -> Option<[f64; 6]> {
            let mut out = [0.0; 6];
            for v in &mut out[..count] {
                *v = read_num(i)?;
            }
            Some(out)
        };
        // A smooth curve leaves as the curve of its own kind before it came in.
        let mirrored = |kinds: [u8; 2]| last_ctrl.filter(|_| kinds.contains(&prev_kind)).map_or(cur, |c| cur * 2.0 - c);
        let kind = cmd.to_ascii_lowercase();
        let mut ctrl = None;
        match kind {
            b'm' | b'l' => {
                let Some(v) = read(&mut i, 2) else { break };
                cur = from + Vec2::new(v[0], v[1]);
                if kind == b'm' {
                    if pts.len() >= 3 {
                        subpaths.push(std::mem::take(&mut pts));
                    } else {
                        pts.clear();
                    }
                    start_pt = cur;
                    // More points after a move are lines.
                    cmd = if cmd == b'm' { b'l' } else { b'L' };
                }
                pts.push(cur);
            }
            b'h' | b'v' => {
                let Some(v) = read(&mut i, 1) else { break };
                if kind == b'h' {
                    cur.x = from.x + v[0];
                } else {
                    cur.y = from.y + v[0];
                }
                pts.push(cur);
            }
            b'c' | b's' | b'q' | b't' => {
                let smooth = matches!(kind, b's' | b't');
                let cubic = matches!(kind, b'c' | b's');
                let Some(v) = read(&mut i, 2 + 2 * usize::from(cubic) + 2 * usize::from(!smooth)) else { break };
                let given = |k: usize| from + Vec2::new(v[2 * k], v[2 * k + 1]);
                let p0 = cur;
                let p1 = if !smooth { given(0) } else if cubic { mirrored([b'c', b's']) } else { mirrored([b'q', b't']) };
                let next = usize::from(!smooth);
                let p2 = given(next);
                let p3 = if cubic { given(next + 1) } else { p2 };
                for s in 1..=steps {
                    let t = (s as f64) / (steps as f64);
                    let u = 1.0 - t;
                    pts.push(if cubic {
                        p0 * (u * u * u) + p1 * (3.0 * u * u * t) + p2 * (3.0 * u * t * t) + p3 * (t * t * t)
                    } else {
                        p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t)
                    });
                }
                ctrl = Some(if cubic { p2 } else { p1 });
                cur = p3;
            }
            b'a' => {
                let Some(r) = read(&mut i, 3) else { break };
                let (Some(large_arc), Some(sweep), Some(v)) = (read_flag(&mut i), read_flag(&mut i), read(&mut i, 2)) else { break };
                let p1 = from + Vec2::new(v[0], v[1]);
                sample_svg_arc(cur, p1, r[0], r[1], r[2], large_arc, sweep, steps, &mut pts);
                cur = p1;
            }
            _ => {
                // Skip unknown command token safely
                if read_num(&mut i).is_none() {
                    i += 1;
                }
                continue;
            }
        }
        last_ctrl = ctrl;
        prev_kind = kind;
    }
    if pts.len() >= 3 {
        subpaths.push(pts);
    }
    subpaths
}

/// The outlines of a shape, in its own units; empty for any other element.
fn outlines(tag_name: &str, tag_body: &str, curve_steps: usize, port: Option<[f64; 2]>) -> Vec<Vec<Vec2>> {
    // A share counts of the view's width or height, and that of a circle's radius of both.
    let of = |key: &str, whole: Option<f64>| {
        let bare = || parse_attr(tag_body, key).and_then(|s| parse_f64_list(s).first().copied());
        parse_attr(tag_body, key).and_then(|v| length(Some(v), whole)).or_else(bare).unwrap_or(0.0)
    };
    let wide = |key: &str| of(key, port.map(|p| p[0]));
    let high = |key: &str| of(key, port.map(|p| p[1]));
    let round = |key: &str| of(key, port.map(|p| (p[0].hypot(p[1])) / 2f64.sqrt()));
    match tag_name {
        "rect" => {
            let (x, y, w, h) = (wide("x"), high("y"), wide("width"), high("height"));
            if w > 0.0 && h > 0.0 {
                vec![vec![Vec2::new(x, y), Vec2::new(x + w, y), Vec2::new(x + w, y + h), Vec2::new(x, y + h)]]
            } else {
                Vec::new()
            }
        }
        "circle" | "ellipse" => {
            let (cx, cy) = (wide("cx"), high("cy"));
            let (rx, ry) = if tag_name == "circle" { (round("r"), round("r")) } else { (wide("rx"), high("ry")) };
            if rx > 0.0 && ry > 0.0 {
                let segs = 24usize;
                let at = |k: usize| {
                    let a = 2.0 * PI * (k as f64) / (segs as f64);
                    Vec2::new(cx + rx * a.cos(), cy + ry * a.sin())
                };
                vec![(0..segs).map(at).collect()]
            } else {
                Vec::new()
            }
        }
        "polygon" | "polyline" => parse_attr(tag_body, "points")
            .map(|pstr| {
                let nums = parse_f64_list(pstr);
                vec![nums.chunks_exact(2).map(|c| Vec2::new(c[0], c[1])).collect()]
            })
            .unwrap_or_default(),
        "path" => parse_attr(tag_body, "d")
            .map(|d| parse_path_d(d, curve_steps))
            .unwrap_or_default(),
        _ => Vec::new(),
    }
}

/// One tag of the document: its name, its text without the brackets, and where what follows it starts.
struct Tag<'a> {
    name: &'a str,
    body: &'a str,
    closing: bool,
    self_closing: bool,
    end: usize,
}

/// The next tag at or after `from`. Comments, CDATA and declarations are passed over whole.
fn next_tag(src: &str, mut from: usize) -> Option<Tag<'_>> {
    loop {
        from += src.get(from..)?.find('<')? + 1;
        let rest = &src[from..];
        let close = if rest.starts_with("!--") { "-->" } else if rest.starts_with("![CDATA[") { "]]>" } else { "" };
        if !close.is_empty() {
            from += rest.find(close)? + close.len();
            continue;
        }
        // A `>` inside quotes does not end the tag; with a quote left open, the first one does.
        let mut quote = None;
        let inside = |c: char| {
            match quote {
                Some(q) if q == c => quote = None,
                None if c == '"' || c == '\'' => quote = Some(c),
                None => return c == '>',
                _ => {}
            }
            false
        };
        let gt = rest.find(inside).or_else(|| rest.find('>'))?;
        let raw = rest[..gt].trim();
        let end = from + gt + 1;
        if raw.starts_with(['?', '!']) {
            from = end;
            continue;
        }
        let closing = raw.starts_with('/');
        let body = raw.trim_start_matches('/').trim_end_matches('/').trim();
        let name = body.split_whitespace().next().unwrap_or("");
        return Some(Tag { name, body, closing, self_closing: raw.ends_with('/'), end });
    }
}

/// Where the content of `tag` stops, and where what follows its closing tag starts.
fn content_end(src: &str, tag: &Tag) -> (usize, usize) {
    let (mut at, mut depth) = (tag.end, usize::from(!tag.self_closing));
    let mut content = at;
    while depth > 0 {
        let Some(t) = next_tag(src, at) else { return (src.len(), src.len()) };
        if t.name == tag.name && t.closing {
            depth -= 1;
            content = at;
        } else if t.name == tag.name && !t.self_closing {
            depth += 1;
        }
        at = t.end;
    }
    (content, at)
}

/// Elements that hold shapes for others to use, or no shapes at all.
const NOT_DRAWN: &str = " defs clipPath mask symbol pattern marker linearGradient radialGradient filter style script title desc metadata text foreignObject ";

/// The most shapes a drawing may have.
const MAX_SVG_SHAPES: usize = 20_000;

/// The most tags that may be read again through `<use>`: a few lines can ask for billions.
const MAX_REUSED_TAGS: usize = 1_000_000;

/// The most rules, gradient stops, and corners at the side of a frame that may be looked at.
const MAX_STYLE_WORK: usize = 100_000_000;
const TOO_MUCH_WORK: &str = "SVG document has too many style rules or frames for its shapes";

/// A rule of a style sheet, by one of its selectors.
#[derive(Clone, Copy)]
struct Rule<'a> {
    /// How many ids, classes and elements the selector names. The stronger rule wins, then the later one.
    strength: [usize; 3],
    selector: &'a str,
    decls: &'a str,
}

struct Reader<'a> {
    src: &'a str,
    opts: &'a SvgImportOptions,
    rules: Vec<Rule<'a>>,
    /// The elements around the one being read, the outermost first.
    around: RefCell<Vec<&'a str>>,
    /// The last tag asked about, with the rules for it.
    matched: RefCell<(&'a str, Vec<Rule<'a>>)>,
    /// Rules and gradient stops looked at.
    work: Cell<usize>,
    /// Where the tag with each id starts.
    ids: HashMap<&'a str, usize>,
    /// Left, top and height of the view, once known.
    view: Option<(f64, f64, f64)>,
    /// Convex, counter-clockwise and in world metres; the first one is empty and cuts nothing off.
    frames: Vec<Vec<Vec2>>,
    parts: Vec<SvgPart>,
    names: HashSet<String>,
    /// How often each name was asked for.
    asked: HashMap<String, usize>,
    unnamed: usize,
    /// Tags read through a `<use>`.
    reused: usize,
    /// Where the content of an element stops, by where it starts.
    stops: HashMap<usize, usize>,
}

impl<'a> Reader<'a> {
    /// Go into or out of elements, which other rules may name.
    fn step(&self, change: impl FnOnce(&mut Vec<&'a str>)) {
        change(&mut self.around.borrow_mut());
        *self.matched.borrow_mut() = ("", Vec::new());
    }

    /// A property of an element: its own style, then the style sheets, then its attribute. What a sheet calls
    /// important goes before a style that does not.
    fn prop(&self, tag: &'a str, key: &str) -> Option<&'a str> {
        let important = |v: &str| v.trim_end().strip_suffix("important").is_some_and(|v| v.trim_end().ends_with('!'));
        let own = parse_attr(tag, "style").and_then(|s| parse_style_prop(s, key));
        let sheet = || {
            let mut matched = self.matched.borrow_mut();
            if !std::ptr::eq(matched.0, tag) {
                *matched = (tag, self.rules.iter().filter(|r| applies(r.selector, tag, &self.around.borrow(), &self.work)).copied().collect());
            }
            self.work.set(self.work.get() + matched.1.len());
            let said = matched.1.iter().filter_map(|r| Some((r.strength, parse_style_prop(r.decls, key)?)));
            said.max_by_key(|s| (important(s.1), s.0)).map(|s| s.1)
        };
        let v = match own {
            Some(own) if important(own) => own,
            Some(own) => sheet().filter(|v| important(v)).unwrap_or(own),
            None => sheet().or_else(|| parse_attr(tag, key))?,
        };
        let v = v.trim();
        Some(if important(v) { v[..v.rfind('!')?].trim_end() } else { v }).filter(|v| *v != "inherit" && !v.is_empty())
    }

    /// Where what follows an element starts.
    fn stop(&mut self, tag: &Tag) -> usize {
        let src = self.src;
        *self.stops.entry(tag.end).or_insert_with(|| content_end(src, tag).1)
    }

    fn number(&self, tag: &'a str, key: &str) -> Option<f64> {
        self.prop(tag, key).and_then(|s| parse_f64_list(s).first().copied())
    }

    /// The paint a value names, or `None` where no viewer could read it.
    fn paint(&self, value: &str, color: [f32; 4]) -> Option<Paint> {
        if value.eq_ignore_ascii_case("none") {
            return Some(None);
        }
        if value.eq_ignore_ascii_case("currentColor") {
            return Some(Some(color));
        }
        if let Some((id, fallback)) = value.strip_prefix("url(").and_then(|v| v.split_once(')')) {
            let id = id.trim_matches(['"', '\'', ' ']).trim_start_matches('#');
            return match self.gradient(id, 0) {
                Some(rgba) => Some(Some(rgba)),
                None if fallback.trim().is_empty() => Some(None),
                None => self.paint(fallback.trim(), color),
            };
        }
        parse_color(value).map(Some)
    }

    /// The mean colour of a gradient's stops: a part has one colour.
    fn gradient(&self, id: &str, depth: usize) -> Option<[f32; 4]> {
        let tag = next_tag(self.src, *self.ids.get(id)?)?;
        if !tag.name.ends_with("Gradient") || depth > 8 {
            return None;
        }
        let (stop_at, _) = content_end(self.src, &tag);
        let (mut at, mut sum, mut n) = (tag.end, [0.0f32; 4], 0.0f32);
        while let Some(t) = next_tag(self.src, at).filter(|t| t.end <= stop_at) {
            at = t.end;
            // A stop takes as long to read as many rules.
            self.work.set(self.work.get() + 20);
            if t.name == "stop" && !t.closing {
                let mut c = self.prop(t.body, "stop-color").and_then(parse_color).unwrap_or([0.0, 0.0, 0.0, 1.0]);
                c[3] *= self.prop(t.body, "stop-opacity").and_then(parse_share).unwrap_or(1.0) as f32;
                sum.iter_mut().zip(c).for_each(|(s, c)| *s += c);
                n += 1.0;
            }
        }
        if n > 0.0 {
            return Some(sum.map(|s| s / n));
        }
        self.gradient(target_id(tag.body)?, depth + 1)
    }

    fn look(&self, tag: &'a str, held: &Look) -> Look {
        let color = self.prop(tag, "color").and_then(parse_color).unwrap_or(held.color);
        let paint = |key: &str| self.prop(tag, key).and_then(|v| self.paint(v, color));
        let share = |key: &str| self.prop(tag, key).and_then(parse_share).map(|v| v.clamp(0.0, 1.0));
        Look {
            frame: held.frame,
            port: held.port,
            mat: held.mat.mul(parse_attr(tag, "transform").map_or(SvgMat::IDENTITY, parse_svg_transform)),
            color,
            fill: paint("fill").unwrap_or(held.fill),
            stroke: paint("stroke").or(held.stroke),
            stroke_width: self.number(tag, "stroke-width").unwrap_or(held.stroke_width),
            fill_opacity: share("fill-opacity").unwrap_or(held.fill_opacity),
            stroke_opacity: share("stroke-opacity").unwrap_or(held.stroke_opacity),
            opacity: held.opacity * share("opacity").unwrap_or(1.0),
            visible: self.prop(tag, "visibility").map_or(held.visible, |v| v == "visible"),
        }
    }

    /// The look inside a `<svg>` or a `<symbol>`: its view is fitted into its frame, whose size a `<use>` may set.
    /// `None` for a frame of no size, or one that lies outside the frame around it: it shows nothing.
    fn framed(&mut self, tag: &'a str, used: Option<&'a str>, look: Look) -> Option<Look> {
        let whole = |k: usize| look.port.map(|p| p[k]);
        let size = |key: &str, k: usize| length(used.and_then(|u| self.prop(u, key)).or_else(|| self.prop(tag, key)), whole(k));
        let (w, h) = (size("width", 0), size("height", 1));
        if [w, h].iter().flatten().any(|v| *v <= 0.0) {
            return None;
        }
        let at = |key: &str, k: usize| length(self.prop(tag, key).or(Some("0")), whole(k)).unwrap_or(0.0);
        let mut mat = look.mat.mul(SvgMat([1.0, 0.0, 0.0, 1.0, at("x", 0), at("y", 1)]));
        let mut port = w.zip(h).map(|(w, h)| [w, h]);
        let mut frame = look.frame;
        if let Some([w, h]) = port.filter(|_| !matches!(self.prop(tag, "overflow"), Some("visible" | "auto"))) {
            let mut corners = [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)].map(|(x, y)| self.world(mat.apply(Vec2::new(x, y)))).to_vec();
            if polygon_signed_area(&corners) < 0.0 {
                corners.reverse();
            }
            let shown = self.cut(corners, frame);
            if !polygon_signed_area(&shown).is_normal() {
                return None;
            }
            frame = self.frames.len();
            self.frames.push(shown);
        }
        if let (Some([w, h]), Some([left, top, vw, vh])) = (port, view_box(tag)) {
            let fit = parse_attr(tag, "preserveAspectRatio").unwrap_or("");
            let (sx, sy) = (w / vw, h / vh);
            let (sx, sy) = match fit {
                f if f.contains("none") => (sx, sy),
                f if f.contains("slice") => (sx.max(sy), sx.max(sy)),
                _ => (sx.min(sy), sx.min(sy)),
            };
            let start = |least: &str, most: &str, room: f64| room * if fit.contains(least) { 0.0 } else if fit.contains(most) { 1.0 } else { 0.5 };
            mat = mat.mul(SvgMat([sx, 0.0, 0.0, sy, start("xMin", "xMax", w - sx * vw) - sx * left, start("YMin", "YMax", h - sy * vh) - sy * top]));
            port = Some([vw, vh]);
        }
        Some(Look { mat, port, frame, ..look })
    }

    /// Read what is drawn from `at` to `end`. `used` is the `<use>` that the first element is there for.
    fn walk(&mut self, mut at: usize, end: usize, held: Look, depth: usize, mut used: Option<&'a str>) -> Result<(), String> {
        let mut inside: Vec<(&'a str, Look)> = Vec::new();
        let outer = self.around.borrow().len();
        while let Some(tag) = next_tag(self.src, at).filter(|t| t.end <= end) {
            at = tag.end;
            self.reused += usize::from(depth > 0);
            if self.reused > MAX_REUSED_TAGS {
                return Err("SVG document uses its symbols too often".into());
            }
            if self.work.get() > MAX_STYLE_WORK {
                return Err(TOO_MUCH_WORK.into());
            }
            if tag.closing {
                if let Some(k) = inside.iter().rposition(|(n, _)| *n == tag.name) {
                    inside.truncate(k);
                    self.step(|around| around.truncate(outer + k));
                }
                continue;
            }
            let hidden = NOT_DRAWN.contains(&format!(" {} ", tag.name)) && !(used.is_some() && tag.name == "symbol");
            let user = used.take();
            if hidden || self.prop(tag.body, "display") == Some("none") {
                at = self.stop(&tag);
                continue;
            }
            let mut look = self.look(tag.body, inside.last().map_or(&held, |(_, l)| l));
            match tag.name {
                "svg" | "g" | "a" | "switch" | "symbol" => {
                    if tag.name == "svg" && self.view.is_none() {
                        let nums = parse_attr(tag.body, "viewBox").map(parse_f64_list).filter(|n| n.len() >= 4);
                        let height = || parse_attr(tag.body, "height").and_then(|h| parse_f64_list(h).first().copied());
                        self.view = nums.map(|n| (n[0], n[1], n[3])).or_else(|| Some((0.0, 0.0, height().unwrap_or(0.0))));
                        let side = |key: &str| length(Some(parse_attr(tag.body, key)?), None);
                        look.port = view_box(tag.body).map(|v| [v[2], v[3]]).or_else(|| Some([side("width")?, side("height")?]));
                    } else if matches!(tag.name, "svg" | "symbol") {
                        let Some(inner) = self.framed(tag.body, user, look) else {
                            at = self.stop(&tag);
                            continue;
                        };
                        look = inner;
                    }
                    if !tag.self_closing {
                        inside.push((tag.name, look));
                        self.step(|around| around.push(tag.body));
                    }
                }
                "use" => {
                    let Some(&start) = target_id(tag.body).and_then(|id| self.ids.get(id)) else { continue };
                    let Some(target) = next_tag(self.src, start) else { continue };
                    let to = |key: &str| self.number(tag.body, key).unwrap_or(0.0);
                    let mat = look.mat.mul(SvgMat([1.0, 0.0, 0.0, 1.0, to("x"), to("y")]));
                    // One that uses itself stops here.
                    if depth < 16 {
                        let stop = self.stop(&target);
                        self.walk(start, stop, Look { mat, ..look }, depth + 1, Some(tag.body))?;
                    }
                }
                _ => self.shape(&tag, &look)?,
            }
        }
        self.step(|around| around.truncate(outer));
        Ok(())
    }

    /// A place in the drawing in BoneDry's metres, which go up where SVG goes down.
    fn world(&self, q: Vec2) -> Vec2 {
        let inv_ppu = 1.0 / self.opts.ppu.max(1e-3);
        let (left, bottom) = self.view.map_or((0.0, 0.0), |(x, y, h)| (x, y + h));
        Vec2::new((q.x - left) * inv_ppu, (bottom - q.y) * inv_ppu)
    }

    /// What of `shape` a frame shows, one side of the frame after the other.
    fn cut(&self, mut shape: Vec<Vec2>, frame: usize) -> Vec<Vec2> {
        let sides = &self.frames[frame];
        for (i, &a) in sides.iter().enumerate() {
            // A corner looked at counts as a rule, so that frames in frames in frames come to an end.
            self.work.set(self.work.get() + shape.len());
            let along = sides[(i + 1) % sides.len()] - a;
            // How far inside a point is; a rounding error outside still counts as on the side.
            let inside = |p: Vec2| Some(along.cross(p - a)).filter(|d| d.abs() > 1e-9 * along.length_sq()).unwrap_or(0.0);
            if shape.iter().all(|&p| inside(p) >= 0.0) {
                continue;
            }
            let mut kept = Vec::with_capacity(shape.len() + 1);
            for (k, &q) in shape.iter().enumerate() {
                let p = shape[(k + shape.len() - 1) % shape.len()];
                let (dp, dq) = (inside(p), inside(q));
                if dp * dq < 0.0 {
                    kept.push(p.lerp(q, dp / (dp - dq)));
                }
                if dq >= 0.0 {
                    kept.push(q);
                }
            }
            shape = kept;
        }
        shape
    }

    fn shape(&mut self, tag: &Tag<'a>, look: &Look) -> Result<(), String> {
        let seen = |paint: Paint, share: f64| {
            paint.map(|[r, g, b, a]| [r, g, b, a * (share * look.opacity) as f32]).filter(|c| c[3] > 0.0)
        };
        let fill = seen(look.fill, look.fill_opacity);
        let stroke = look.stroke.map(|s| seen(s, look.stroke_opacity));
        if !look.visible || (fill.is_none() && stroke.flatten().is_none()) {
            return Ok(());
        }
        let inv_ppu = 1.0 / self.opts.ppu.max(1e-3);
        let raw_subpaths = outlines(tag.name, tag.body, self.opts.curve_steps, look.port);
        let multi = raw_subpaths.len() > 1;
        let base_id = parse_attr(tag.body, "id").filter(|s| !s.is_empty()).map(crate::clean_name);
        for (sp_idx, svg_pts) in raw_subpaths.into_iter().enumerate().filter(|(_, p)| p.len() >= 3) {
            if self.parts.len() >= MAX_SVG_SHAPES {
                return Err(format!("SVG document draws more than {MAX_SVG_SHAPES} shapes"));
            }
            // Apply SVG affine matrix and flip Y-down into BoneDry Y-up meters
            let world_pts: Vec<Vec2> = svg_pts
                .into_iter()
                .map(|p| self.world(look.mat.apply(p)))
                .collect();
            let shown = self.cut(world_pts.clone(), look.frame);
            let whole = self.frames[look.frame].is_empty() || shown == world_pts;
            if self.work.get() > MAX_STYLE_WORK {
                return Err(TOO_MUCH_WORK.into());
            }
            // A shape that goes round its frame, or past it, leaves only lines along the sides.
            let (low, high) = shown.iter().fold((Vec2::splat(f64::INFINITY), Vec2::splat(f64::NEG_INFINITY)), |(a, b), &p| (a.min(p), b.max(p)));
            if !whole && (shown.is_empty() || polygon_signed_area(&shown).abs() <= 1e-9 * (high - low).length_sq()) {
                continue;
            }

            // Center vertices around AABB center so link rest_world sits cleanly at the shape center
            let mut min_p = Vec2::splat(f64::INFINITY);
            let mut max_p = Vec2::splat(f64::NEG_INFINITY);
            for &p in &world_pts {
                min_p = min_p.min(p);
                max_p = max_p.max(p);
            }
            let mut center = (min_p + max_p) * 0.5;
            let local_pts: Vec<Vec2> = world_pts.iter().map(|&p| p - center).collect();

            let base = match &base_id {
                Some(id) if multi => format!("{id}_{}", sp_idx + 1),
                Some(id) => id.clone(),
                None => {
                    self.unnamed += 1;
                    format!("svg_part_{}", self.unnamed)
                }
            };
            // The same id twice, as a shape used again has, gets a number.
            let mut name = base.clone();
            while self.names.contains(&name) {
                let k = self.asked.entry(base.clone()).or_insert(1);
                *k += 1;
                name = format!("{base}_{k}");
            }

            let mut mesh = if let Some(edge) = self.opts.refine_edge {
                Mesh2D::make_polygon_refined(&name, &local_pts, edge)
            } else {
                Mesh2D::make_polygon(&name, &local_pts)
            };
            if mesh.indices.is_empty() {
                continue;
            }
            mesh.style.fill = fill.unwrap_or([0.0; 4]);
            // With no stroke named, a part keeps the thin outline every BoneDry part has.
            if let Some(paint) = stroke {
                let [a, b, c, d, ..] = look.mat.0;
                let width = look.stroke_width * (a * d - b * c).abs().sqrt() * inv_ppu;
                mesh.style.stroke = paint.map(|rgba| (rgba, width.max(1e-4)));
            }
            if !whole {
                // Triangle by triangle: the outline of a shape cut in several pieces crosses itself.
                let (mut positions, mut indices) = (Vec::new(), Vec::new());
                // Pieces that meet share their corners, but for a rounding error.
                let grain = 1e-9 * (high - low).length();
                let mut corners: HashMap<[i64; 2], u32> = HashMap::new();
                for tri in &mesh.indices {
                    let piece = self.cut(tri.map(|i| mesh.positions[i as usize] + center).to_vec(), look.frame);
                    let mut corner = |p: Vec2| {
                        *corners.entry([p.x - low.x, p.y - low.y].map(|v| (v / grain).round() as i64)).or_insert_with(|| {
                            positions.push(p);
                            positions.len() as u32 - 1
                        })
                    };
                    let mut piece: Vec<u32> = piece.into_iter().map(&mut corner).collect();
                    piece.dedup();
                    if piece.len() > 1 && piece.first() == piece.last() {
                        piece.pop();
                    }
                    indices.extend((2..piece.len()).map(|i| [piece[0], piece[i - 1], piece[i]]));
                }
                let style = mesh.style;
                mesh = Mesh2D::from_parts(&name, positions, indices, clean_polygon_ccw(&shown));
                mesh.style = style;
                center = mesh.aabb().center();
                mesh.positions.iter_mut().chain(&mut mesh.outline).for_each(|p| *p -= center);
            }
            self.names.insert(name.clone());
            let z_order = self.parts.len() as i32;
            self.parts.push(SvgPart { name, mesh, center_world: center, z_order });
        }
        Ok(())
    }
}

/// A length such as `24`, `24px`, `2em` or `50%`, or the whole where none is given.
fn length(value: Option<&str>, whole: Option<f64>) -> Option<f64> {
    let read = |v: &str| {
        let number = v.trim_end().trim_end_matches(|c: char| c == '%' || c.is_ascii_alphabetic());
        Some((*parse_f64_list(number).first()?, v[number.len()..].trim_end().to_ascii_lowercase()))
    };
    let Some((n, unit)) = value.and_then(read) else { return whole };
    match unit.as_str() {
        "%" => whole.map(|w| w * n / 100.0),
        // Of letters as large as a viewer draws them where nothing says how large.
        "em" | "rem" => Some(n * 16.0),
        "ex" => Some(n * 8.0),
        _ => Some(n),
    }
}

/// Left, top, width and height of an element's own view.
fn view_box(tag: &str) -> Option<[f64; 4]> {
    let v = parse_f64_list(parse_attr(tag, "viewBox")?);
    (v.len() >= 4 && v[2] > 0.0 && v[3] > 0.0).then(|| [v[0], v[1], v[2], v[3]])
}

/// The id a `<use>` or a gradient points to.
fn target_id(tag: &str) -> Option<&str> {
    parse_attr(tag, "href").or_else(|| parse_attr(tag, "xlink:href"))?.trim().strip_prefix('#')
}

/// How strong a selector is: its ids, then its classes, then its elements. `None` for one that is not read, such as
/// `a + b` or `a:hover`.
fn strength(selector: &str) -> Option<[usize; 3]> {
    let read = |c: char| c.is_alphanumeric() || c.is_ascii_whitespace() || matches!(c, '-' | '_' | '.' | '#' | '*' | '>');
    let count = |c: char| selector.matches(c).count();
    let names = || selector.split(|c: char| c.is_ascii_whitespace() || c == '>').filter(|n| !n.is_empty());
    let whole = names().next().is_some() && !selector.starts_with('>') && !selector.ends_with('>') && selector.chars().all(read);
    whole.then(|| [count('#'), count('.'), names().filter(|n| !n.starts_with(['.', '#', '*'])).count()])
}

/// True when a selector such as `.a rect` or `g > .b` names this element, which stands inside those `around` it, the
/// outermost first. Each look at one of those counts as `work`; past the most work allowed nothing is named.
fn applies(selector: &str, tag: &str, around: &[&str], work: &Cell<usize>) -> bool {
    // Reading a long tag, or a long list of classes, takes longer than reading a short one.
    let reading = |tag: &str| 1 + tag.len() / 8;
    work.set(work.get() + reading(tag));
    if work.get() > MAX_STYLE_WORK {
        return false;
    }
    let own = selector.rsplit(|c: char| c.is_ascii_whitespace() || c == '>').next().unwrap_or(selector);
    if !is_named(own, tag) {
        return false;
    }
    // The names before it, each with whether the one after it stands directly inside it.
    let mut outer: Vec<(&str, bool)> = Vec::new();
    for word in selector[..selector.len() - own.len()].split_ascii_whitespace() {
        for (k, name) in word.split('>').enumerate() {
            if let Some(last) = outer.last_mut().filter(|_| k > 0) {
                last.1 = true;
            }
            if !name.is_empty() {
                outer.push((name, false));
            }
        }
    }
    let Some(&(_, directly)) = outer.last() else { return true };
    // Whether the names up to each one are found, with that one at the element just passed, or at any before it.
    let (mut here, mut before) = (vec![false; outer.len()], vec![false; outer.len()]);
    for element in around {
        work.set(work.get() + outer.len() * reading(element));
        if work.get() > MAX_STYLE_WORK {
            return false;
        }
        for k in (0..outer.len()).rev() {
            let led_to = k == 0 || if outer[k - 1].1 { here[k - 1] } else { before[k - 1] };
            here[k] = led_to && is_named(outer[k].0, element);
            before[k] |= here[k];
        }
    }
    let found = if directly { here } else { before };
    found[outer.len() - 1]
}

/// True when a name such as `rect`, `.a`, `#b` or `rect.a.c` is this element's.
fn is_named(name: &str, tag: &str) -> bool {
    // What stands before a name says what it names: nothing for an element.
    let mut mark = ' ';
    name.split_inclusive(['.', '#']).all(|part| {
        let name = part.trim_end_matches(['.', '#']);
        let before = std::mem::replace(&mut mark, if part.ends_with('#') { '#' } else { '.' });
        match before {
            ' ' => name.is_empty() || name == "*" || tag.split_whitespace().next() == Some(name),
            '#' => parse_attr(tag, "id") == Some(name),
            _ => parse_attr(tag, "class").is_some_and(|c| c.split_whitespace().any(|n| n == name)),
        }
    })
}

/// True for a list of media that has a screen in it, such as `print, screen`, and for none at all.
fn for_screens(media: &str) -> bool {
    media.split(',').any(|m| matches!(m.trim(), "" | "all" | "screen" | "only screen"))
}

/// The next brace of a style sheet from `at` on that is in no comment.
fn next_brace(css: &str, mut at: usize) -> Option<usize> {
    loop {
        let brace = at + css[at..].find(['{', '}'])?;
        let Some(comment) = css[at..brace].find("/*") else { return Some(brace) };
        let text = at + comment + 2;
        at = text + css[text..].find("*/")? + 2;
    }
}

/// The rules of the document's style sheets. Of the at-rules, only `@media` for every medium or any screen counts.
fn style_rules(src: &str) -> Vec<Rule<'_>> {
    let mut rules = Vec::new();
    let mut at = 0;
    while let Some(tag) = next_tag(src, at) {
        at = tag.end;
        if tag.name != "style" || tag.closing || tag.self_closing {
            continue;
        }
        let end = src[at..].find("</style").map_or(src.len(), |e| at + e);
        if !parse_attr(tag.body, "media").is_none_or(for_screens) {
            at = end;
            continue;
        }
        let css = &src[at..end];
        let mut from = 0;
        while let Some(open) = next_brace(css, from) {
            let head = &css[from..open];
            from = open + 1;
            if css[open..].starts_with('}') {
                // The end of an `@media` block that was gone into.
                continue;
            }
            // What stands before the last comment, CDATA opening or at-rule is no selector.
            let names = head.rsplit(['/', '[', ';']).next().unwrap_or(head).trim();
            if let Some(media) = names.strip_prefix("@media") {
                if for_screens(media) {
                    continue;
                }
            }
            let mut depth = 1;
            let close = loop {
                let Some(brace) = next_brace(css, from) else {
                    from = css.len();
                    break from;
                };
                from = brace + 1;
                depth = if css[brace..].starts_with('{') { depth + 1 } else { depth - 1 };
                if depth == 0 {
                    break brace;
                }
            };
            if names.starts_with('@') {
                continue;
            }
            let decls = &css[open + 1..close];
            rules.extend(names.split(',').map(str::trim).filter_map(|selector| Some(Rule { strength: strength(selector)?, selector, decls })));
        }
        at = end;
    }
    rules
}

/// Parse an SVG document into named BoneDry 2D `SvgPart`s in canonical Y-up meters, with what a viewer shows:
/// no helper shapes, no hidden ones, and each `<use>` where it stands.
///
/// # Errors
/// Returns an error if the SVG draws no closed shape, or more than `MAX_SVG_SHAPES`.
pub fn parse_svg_str(svg: &str, opts: &SvgImportOptions) -> Result<Vec<SvgPart>, String> {
    let mut ids = HashMap::new();
    let mut at = 0;
    while let Some(tag) = next_tag(svg, at) {
        if let Some(id) = parse_attr(tag.body, "id").filter(|_| !tag.closing) {
            ids.entry(id).or_insert(at);
        }
        at = tag.end;
    }
    let mut reader = Reader {
        src: svg,
        opts,
        rules: style_rules(svg),
        around: RefCell::default(),
        matched: RefCell::default(),
        work: Cell::new(0),
        ids,
        view: None,
        parts: Vec::new(),
        names: HashSet::new(),
        asked: HashMap::new(),
        unnamed: 0,
        reused: 0,
        frames: vec![Vec::new()],
        stops: HashMap::new(),
    };
    let black = [0.0, 0.0, 0.0, 1.0];
    let start = Look {
        mat: SvgMat::IDENTITY,
        frame: 0,
        port: None,
        color: black,
        fill: Some(black),
        stroke: None,
        stroke_width: 1.0,
        fill_opacity: 1.0,
        stroke_opacity: 1.0,
        opacity: 1.0,
        visible: true,
    };
    reader.walk(0, svg.len(), start, 0, None)?;
    if reader.parts.is_empty() {
        return Err("SVG document contained no valid closed 2D vector shapes".into());
    }
    Ok(reader.parts)
}
