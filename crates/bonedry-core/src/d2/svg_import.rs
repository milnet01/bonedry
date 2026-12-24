//! Pure-Rust lightweight SVG vector importer for BoneDry 2D.
//!
//! Parses `<rect>`, `<circle>`, `<ellipse>`, `<polygon>`, `<polyline>`, and `<path d="...">`
//! elements (with `M/m`, `L/l`, `H/h`, `V/v`, `C/c`, `S/s`, `Q/q`, `T/t`, `A/a`, `Z/z`,
//! `fill`, `stroke`, `style`, `<g>` style/transform inheritance, `id`, and multi-subpath paths),
//! flipping SVG Y-down into BoneDry 2D Y-up meters.

use crate::d2::math::Vec2;
use crate::d2::shape::Mesh2D;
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
    s.strip_suffix('%').map_or_else(|| s.parse().ok(), |p| p.trim().parse().ok().map(|v: f64| v / 100.0)).filter(|v| v.is_finite())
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
                let (h, s, l) = (share(0).or_else(|| args[0].strip_suffix("deg")?.parse().ok())?, share(1)?, share(2)?);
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
        if let Ok(v) = s[start..i].parse::<f64>() {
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
    let mut prev_cmd = 0u8;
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
            d[st..*i].parse::<f64>().ok()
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
                prev_cmd = cmd;
                continue;
            }
        }
        match cmd {
            b'M' | b'm' => {
                let (Some(x), Some(y)) = (read_num(&mut i), read_num(&mut i)) else { break };
                if pts.len() >= 3 {
                    subpaths.push(std::mem::take(&mut pts));
                } else {
                    pts.clear();
                }
                cur = if cmd == b'm' { cur + Vec2::new(x, y) } else { Vec2::new(x, y) };
                start_pt = cur;
                pts.push(cur);
                last_ctrl = None;
                prev_cmd = cmd;
                cmd = if cmd == b'm' { b'l' } else { b'L' };
            }
            b'L' | b'l' => {
                let (Some(x), Some(y)) = (read_num(&mut i), read_num(&mut i)) else { break };
                cur = if cmd == b'l' { cur + Vec2::new(x, y) } else { Vec2::new(x, y) };
                pts.push(cur);
                last_ctrl = None;
                prev_cmd = cmd;
            }
            b'H' | b'h' => {
                let Some(x) = read_num(&mut i) else { break };
                cur.x = if cmd == b'h' { cur.x + x } else { x };
                pts.push(cur);
                last_ctrl = None;
                prev_cmd = cmd;
            }
            b'V' | b'v' => {
                let Some(y) = read_num(&mut i) else { break };
                cur.y = if cmd == b'v' { cur.y + y } else { y };
                pts.push(cur);
                last_ctrl = None;
                prev_cmd = cmd;
            }
            b'C' | b'c' => {
                let (Some(x1), Some(y1), Some(x2), Some(y2), Some(x3), Some(y3)) = (
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                ) else {
                    break;
                };
                let p0 = cur;
                let (p1, p2, p3) = if cmd == b'c' {
                    (p0 + Vec2::new(x1, y1), p0 + Vec2::new(x2, y2), p0 + Vec2::new(x3, y3))
                } else {
                    (Vec2::new(x1, y1), Vec2::new(x2, y2), Vec2::new(x3, y3))
                };
                for s in 1..=steps {
                    let t = (s as f64) / (steps as f64);
                    let u = 1.0 - t;
                    let pt = p0 * (u * u * u)
                        + p1 * (3.0 * u * u * t)
                        + p2 * (3.0 * u * t * t)
                        + p3 * (t * t * t);
                    pts.push(pt);
                }
                last_ctrl = Some(p2);
                cur = p3;
                prev_cmd = cmd;
            }
            b'S' | b's' => {
                let (Some(x2), Some(y2), Some(x3), Some(y3)) = (
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                ) else {
                    break;
                };
                let p0 = cur;
                let p1 = if matches!(prev_cmd, b'C' | b'c' | b'S' | b's') {
                    last_ctrl.map(|c| p0 * 2.0 - c).unwrap_or(p0)
                } else {
                    p0
                };
                let (p2, p3) = if cmd == b's' {
                    (p0 + Vec2::new(x2, y2), p0 + Vec2::new(x3, y3))
                } else {
                    (Vec2::new(x2, y2), Vec2::new(x3, y3))
                };
                for s in 1..=steps {
                    let t = (s as f64) / (steps as f64);
                    let u = 1.0 - t;
                    let pt = p0 * (u * u * u)
                        + p1 * (3.0 * u * u * t)
                        + p2 * (3.0 * u * t * t)
                        + p3 * (t * t * t);
                    pts.push(pt);
                }
                last_ctrl = Some(p2);
                cur = p3;
                prev_cmd = cmd;
            }
            b'Q' | b'q' => {
                let (Some(x1), Some(y1), Some(x2), Some(y2)) = (
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                ) else {
                    break;
                };
                let p0 = cur;
                let (p1, p2) = if cmd == b'q' {
                    (p0 + Vec2::new(x1, y1), p0 + Vec2::new(x2, y2))
                } else {
                    (Vec2::new(x1, y1), Vec2::new(x2, y2))
                };
                for s in 1..=steps {
                    let t = (s as f64) / (steps as f64);
                    let u = 1.0 - t;
                    let pt = p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t);
                    pts.push(pt);
                }
                last_ctrl = Some(p1);
                cur = p2;
                prev_cmd = cmd;
            }
            b'T' | b't' => {
                let (Some(x2), Some(y2)) = (read_num(&mut i), read_num(&mut i)) else {
                    break;
                };
                let p0 = cur;
                let p1 = if matches!(prev_cmd, b'Q' | b'q' | b'T' | b't') {
                    last_ctrl.map(|c| p0 * 2.0 - c).unwrap_or(p0)
                } else {
                    p0
                };
                let p2 = if cmd == b't' {
                    p0 + Vec2::new(x2, y2)
                } else {
                    Vec2::new(x2, y2)
                };
                for s in 1..=steps {
                    let t = (s as f64) / (steps as f64);
                    let u = 1.0 - t;
                    let pt = p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t);
                    pts.push(pt);
                }
                last_ctrl = Some(p1);
                cur = p2;
                prev_cmd = cmd;
            }
            b'A' | b'a' => {
                let (Some(rx), Some(ry), Some(rot), Some(large_arc), Some(sweep), Some(x), Some(y)) = (
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_flag(&mut i),
                    read_flag(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                ) else {
                    break;
                };
                let p1 = if cmd == b'a' {
                    cur + Vec2::new(x, y)
                } else {
                    Vec2::new(x, y)
                };
                sample_svg_arc(cur, p1, rx, ry, rot, large_arc, sweep, steps, &mut pts);
                last_ctrl = None;
                cur = p1;
                prev_cmd = cmd;
            }
            _ => {
                // Skip unknown command token safely
                if read_num(&mut i).is_none() {
                    i += 1;
                }
            }
        }
    }
    if pts.len() >= 3 {
        subpaths.push(pts);
    }
    subpaths
}

/// The outlines of a shape, in its own units; empty for any other element.
fn outlines(tag_name: &str, tag_body: &str, curve_steps: usize) -> Vec<Vec<Vec2>> {
    match tag_name {
        "rect" => {
            let x = parse_attr(tag_body, "x").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            let y = parse_attr(tag_body, "y").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            let w = parse_attr(tag_body, "width").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            let h = parse_attr(tag_body, "height").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            if w > 0.0 && h > 0.0 {
                vec![vec![
                    Vec2::new(x, y),
                    Vec2::new(x + w, y),
                    Vec2::new(x + w, y + h),
                    Vec2::new(x, y + h),
                ]]
            } else {
                Vec::new()
            }
        }
        "circle" => {
            let cx = parse_attr(tag_body, "cx").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            let cy = parse_attr(tag_body, "cy").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            let r = parse_attr(tag_body, "r").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            if r > 0.0 {
                let segs = 24usize;
                vec![(0..segs)
                    .map(|k| {
                        let a = 2.0 * PI * (k as f64) / (segs as f64);
                        Vec2::new(cx + r * a.cos(), cy + r * a.sin())
                    })
                    .collect()]
            } else {
                Vec::new()
            }
        }
        "ellipse" => {
            let cx = parse_attr(tag_body, "cx").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            let cy = parse_attr(tag_body, "cy").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            let rx = parse_attr(tag_body, "rx").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            let ry = parse_attr(tag_body, "ry").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
            if rx > 0.0 && ry > 0.0 {
                let segs = 24usize;
                vec![(0..segs)
                    .map(|k| {
                        let a = 2.0 * PI * (k as f64) / (segs as f64);
                        Vec2::new(cx + rx * a.cos(), cy + ry * a.sin())
                    })
                    .collect()]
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

struct Reader<'a> {
    src: &'a str,
    opts: &'a SvgImportOptions,
    /// Each `.class` of the style sheets with its declarations.
    classes: Vec<(&'a str, &'a str)>,
    /// Where the tag with each id starts.
    ids: HashMap<&'a str, usize>,
    /// Left, top and height of the view, once known.
    view: Option<(f64, f64, f64)>,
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
    /// A property of an element: its own style, then its classes, then its attribute.
    fn prop(&self, tag: &'a str, key: &str) -> Option<&'a str> {
        let own = parse_attr(tag, "style").and_then(|s| parse_style_prop(s, key));
        let class = || {
            let names = parse_attr(tag, "class")?;
            let has = |c: &str| names.split_whitespace().any(|n| n == c);
            self.classes.iter().rev().filter(|(c, _)| has(c)).find_map(|(_, decls)| parse_style_prop(decls, key))
        };
        let v = own.or_else(class).or_else(|| parse_attr(tag, key))?;
        let v = v.trim();
        Some(v.strip_suffix("!important").map_or(v, str::trim_end)).filter(|v| *v != "inherit" && !v.is_empty())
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

    /// Read what is drawn from `at` to `end`. `used` says the first element is there for a `<use>`.
    fn walk(&mut self, mut at: usize, end: usize, held: Look, depth: usize, mut used: bool) -> Result<(), String> {
        let mut inside: Vec<(&'a str, Look)> = Vec::new();
        while let Some(tag) = next_tag(self.src, at).filter(|t| t.end <= end) {
            at = tag.end;
            self.reused += usize::from(depth > 0);
            if self.reused > MAX_REUSED_TAGS {
                return Err("SVG document uses its symbols too often".into());
            }
            if tag.closing {
                if let Some(k) = inside.iter().rposition(|(n, _)| *n == tag.name) {
                    inside.truncate(k);
                }
                continue;
            }
            let hidden = NOT_DRAWN.contains(&format!(" {} ", tag.name)) && !(used && tag.name == "symbol");
            used = false;
            if hidden || self.prop(tag.body, "display") == Some("none") {
                at = self.stop(&tag);
                continue;
            }
            let look = self.look(tag.body, inside.last().map_or(&held, |(_, l)| l));
            match tag.name {
                "svg" | "g" | "a" | "switch" | "symbol" => {
                    if tag.name == "svg" && self.view.is_none() {
                        let nums = parse_attr(tag.body, "viewBox").map(parse_f64_list).filter(|n| n.len() >= 4);
                        let height = || parse_attr(tag.body, "height").and_then(|h| parse_f64_list(h).first().copied());
                        self.view = nums.map(|n| (n[0], n[1], n[3])).or_else(|| height().map(|h| (0.0, 0.0, h)));
                    }
                    if !tag.self_closing {
                        inside.push((tag.name, look));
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
                        self.walk(start, stop, Look { mat, ..look }, depth + 1, true)?;
                    }
                }
                _ => self.shape(&tag, &look)?,
            }
        }
        Ok(())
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
        let raw_subpaths = outlines(tag.name, tag.body, self.opts.curve_steps);
        let multi = raw_subpaths.len() > 1;
        let base_id = parse_attr(tag.body, "id").filter(|s| !s.is_empty()).map(crate::clean_name);
        for (sp_idx, svg_pts) in raw_subpaths.into_iter().enumerate().filter(|(_, p)| p.len() >= 3) {
            if self.parts.len() >= MAX_SVG_SHAPES {
                return Err(format!("SVG document draws more than {MAX_SVG_SHAPES} shapes"));
            }
            // Apply SVG affine matrix and flip Y-down into BoneDry Y-up meters
            let world_pts: Vec<Vec2> = svg_pts
                .into_iter()
                .map(|p| {
                    let q = look.mat.apply(p);
                    let (left, bottom) = self.view.map_or((0.0, 0.0), |(x, y, h)| (x, y + h));
                    Vec2::new((q.x - left) * inv_ppu, (bottom - q.y) * inv_ppu)
                })
                .collect();

            // Center vertices around AABB center so link rest_world sits cleanly at the shape center
            let mut min_p = Vec2::splat(f64::INFINITY);
            let mut max_p = Vec2::splat(f64::NEG_INFINITY);
            for &p in &world_pts {
                min_p = min_p.min(p);
                max_p = max_p.max(p);
            }
            let center = (min_p + max_p) * 0.5;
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
            self.names.insert(name.clone());
            let z_order = self.parts.len() as i32;
            self.parts.push(SvgPart { name, mesh, center_world: center, z_order });
        }
        Ok(())
    }
}

/// The id a `<use>` or a gradient points to.
fn target_id(tag: &str) -> Option<&str> {
    parse_attr(tag, "href").or_else(|| parse_attr(tag, "xlink:href"))?.trim().strip_prefix('#')
}

/// The `.class { ... }` rules of the document's style sheets.
fn style_classes(src: &str) -> Vec<(&str, &str)> {
    let mut classes = Vec::new();
    let mut at = 0;
    while let Some(tag) = next_tag(src, at) {
        at = tag.end;
        if tag.name != "style" || tag.closing || tag.self_closing {
            continue;
        }
        let end = src[at..].find("</style").map_or(src.len(), |e| at + e);
        for rule in src[at..end].split('}') {
            let Some((names, decls)) = rule.split_once('{') else { continue };
            // What stands before the last comment, CDATA opening or at-rule is no selector.
            let names = names.rsplit(['/', '[', ';']).next().unwrap_or(names);
            classes.extend(names.split(',').filter_map(|n| n.trim().strip_prefix('.')).map(|n| (n, decls)));
        }
        at = end;
    }
    classes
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
        classes: style_classes(svg),
        ids,
        view: None,
        parts: Vec::new(),
        names: HashSet::new(),
        asked: HashMap::new(),
        unnamed: 0,
        reused: 0,
        stops: HashMap::new(),
    };
    let black = [0.0, 0.0, 0.0, 1.0];
    let start = Look {
        mat: SvgMat::IDENTITY,
        color: black,
        fill: Some(black),
        stroke: None,
        stroke_width: 1.0,
        fill_opacity: 1.0,
        stroke_opacity: 1.0,
        opacity: 1.0,
        visible: true,
    };
    reader.walk(0, svg.len(), start, 0, false)?;
    if reader.parts.is_empty() {
        return Err("SVG document contained no valid closed 2D vector shapes".into());
    }
    Ok(reader.parts)
}
