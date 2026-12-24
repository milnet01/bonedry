use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::ops::{Add, AddAssign, Div, Mul, MulAssign, Neg, Sub, SubAssign};

/// 2D Euclidean vector in `f64` (right-handed `+X` right, `+Y` up).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    pub const ZERO: Self = Self { x: 0.0, y: 0.0 };
    pub const ONE: Self = Self { x: 1.0, y: 1.0 };
    pub const X: Self = Self { x: 1.0, y: 0.0 };
    pub const Y: Self = Self { x: 0.0, y: 1.0 };

    #[inline]
    #[must_use]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    #[inline]
    #[must_use]
    pub const fn splat(v: f64) -> Self {
        Self { x: v, y: v }
    }

    #[inline]
    #[must_use]
    pub fn from_angle(rad: f64) -> Self {
        let (s, c) = rad.sin_cos();
        Self { x: c, y: s }
    }

    #[inline]
    #[must_use]
    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }

    #[inline]
    #[must_use]
    pub fn to_array(self) -> [f64; 2] {
        [self.x, self.y]
    }

    #[inline]
    #[must_use]
    pub fn to_f32_array(self) -> [f32; 2] {
        [self.x as f32, self.y as f32]
    }

    #[inline]
    #[must_use]
    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y
    }

    /// 2D scalar cross product (`a.x * b.y - a.y * b.x`).
    #[inline]
    #[must_use]
    pub fn cross(self, rhs: Self) -> f64 {
        self.x * rhs.y - self.y * rhs.x
    }

    /// 90-degree CCW perpendicular vector `(-y, x)`.
    #[inline]
    #[must_use]
    pub fn perp(self) -> Self {
        Self { x: -self.y, y: self.x }
    }

    /// Scalar-vector cross product `w x v = (-w * v.y, w * v.x)`.
    #[inline]
    #[must_use]
    pub fn cross_scalar_vec(w: f64, v: Self) -> Self {
        Self { x: -w * v.y, y: w * v.x }
    }

    /// Vector-scalar cross product `v x w = (w * v.y, -w * v.x)`.
    #[inline]
    #[must_use]
    pub fn cross_vec_scalar(v: Self, w: f64) -> Self {
        Self { x: w * v.y, y: -w * v.x }
    }

    #[inline]
    #[must_use]
    pub fn length_sq(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    #[must_use]
    pub fn length(self) -> f64 {
        self.length_sq().sqrt()
    }

    #[inline]
    #[must_use]
    pub fn distance(self, rhs: Self) -> f64 {
        (self - rhs).length()
    }

    #[inline]
    #[must_use]
    pub fn distance_sq(self, rhs: Self) -> f64 {
        (self - rhs).length_sq()
    }

    #[inline]
    #[must_use]
    pub fn normalize_or_zero(self) -> Self {
        let len = self.length();
        if len > 1e-15 {
            self / len
        } else {
            Self::ZERO
        }
    }

    #[inline]
    #[must_use]
    pub fn lerp(self, rhs: Self, t: f64) -> Self {
        self + (rhs - self) * t
    }

    #[inline]
    #[must_use]
    pub fn min(self, rhs: Self) -> Self {
        Self { x: self.x.min(rhs.x), y: self.y.min(rhs.y) }
    }

    #[inline]
    #[must_use]
    pub fn max(self, rhs: Self) -> Self {
        Self { x: self.x.max(rhs.x), y: self.y.max(rhs.y) }
    }

    #[inline]
    #[must_use]
    pub fn abs(self) -> Self {
        Self { x: self.x.abs(), y: self.y.abs() }
    }

    #[inline]
    #[must_use]
    pub fn comp_mul(self, rhs: Self) -> Self {
        Self { x: self.x * rhs.x, y: self.y * rhs.y }
    }

    #[inline]
    #[must_use]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }
}

impl Add for Vec2 {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self { x: self.x + rhs.x, y: self.y + rhs.y }
    }
}

impl AddAssign for Vec2 {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        self.x += rhs.x;
        self.y += rhs.y;
    }
}

impl Sub for Vec2 {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self { x: self.x - rhs.x, y: self.y - rhs.y }
    }
}

impl SubAssign for Vec2 {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) {
        self.x -= rhs.x;
        self.y -= rhs.y;
    }
}

impl Mul<f64> for Vec2 {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: f64) -> Self {
        Self { x: self.x * rhs, y: self.y * rhs }
    }
}

impl Mul<Vec2> for f64 {
    type Output = Vec2;
    #[inline]
    fn mul(self, rhs: Vec2) -> Vec2 {
        Vec2 { x: self * rhs.x, y: self * rhs.y }
    }
}

impl MulAssign<f64> for Vec2 {
    #[inline]
    fn mul_assign(&mut self, rhs: f64) {
        self.x *= rhs;
        self.y *= rhs;
    }
}

impl Div<f64> for Vec2 {
    type Output = Self;
    #[inline]
    fn div(self, rhs: f64) -> Self {
        let inv = 1.0 / rhs;
        Self { x: self.x * inv, y: self.y * inv }
    }
}

impl Neg for Vec2 {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        Self { x: -self.x, y: -self.y }
    }
}

/// Wrap an angle in radians into `(-pi, pi]`.
#[inline]
#[must_use]
pub fn wrap_angle_pi(a: f64) -> f64 {
    if a > -PI && a <= PI {
        return a;
    }
    let turned = a.rem_euclid(2.0 * PI);
    if turned > PI { turned - 2.0 * PI } else { turned }
}

/// Signed shortest angular difference `target - from` in `(-pi, pi]`.
#[inline]
#[must_use]
pub fn angle_diff(from: f64, target: f64) -> f64 {
    wrap_angle_pi(target - from)
}

/// 2D planar rotation stored as a unit complex number `(cos, sin)` on `SO(2)`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Rot2 {
    pub c: f64,
    pub s: f64,
}

impl Default for Rot2 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Rot2 {
    pub const IDENTITY: Self = Self { c: 1.0, s: 0.0 };

    #[inline]
    #[must_use]
    pub fn from_angle(rad: f64) -> Self {
        let (s, c) = rad.sin_cos();
        Self { c, s }
    }

    #[inline]
    #[must_use]
    pub fn angle(self) -> f64 {
        self.s.atan2(self.c)
    }

    #[inline]
    #[must_use]
    pub fn normalize(self) -> Self {
        let n = (self.c * self.c + self.s * self.s).sqrt();
        if n > 1e-15 {
            Self { c: self.c / n, s: self.s / n }
        } else {
            Self::IDENTITY
        }
    }

    #[inline]
    #[must_use]
    pub fn inverse(self) -> Self {
        Self { c: self.c, s: -self.s }
    }

    #[inline]
    #[must_use]
    #[allow(clippy::should_implement_trait)]
    pub fn mul(self, rhs: Self) -> Self {
        Self {
            c: self.c * rhs.c - self.s * rhs.s,
            s: self.s * rhs.c + self.c * rhs.s,
        }
    }

    #[inline]
    #[must_use]
    pub fn rotate(self, v: Vec2) -> Vec2 {
        Vec2 {
            x: self.c * v.x - self.s * v.y,
            y: self.s * v.x + self.c * v.y,
        }
    }

    #[inline]
    #[must_use]
    pub fn unrotate(self, v: Vec2) -> Vec2 {
        Vec2 {
            x: self.c * v.x + self.s * v.y,
            y: -self.s * v.x + self.c * v.y,
        }
    }

    #[inline]
    #[must_use]
    pub fn slerp(self, rhs: Self, t: f64) -> Self {
        let a0 = self.angle();
        let da = angle_diff(a0, rhs.angle());
        Self::from_angle(a0 + da * t)
    }

    #[inline]
    #[must_use]
    pub fn is_finite(self) -> bool {
        self.c.is_finite() && self.s.is_finite()
    }
}

/// Column-major 2x2 matrix.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Mat2 {
    pub cols: [Vec2; 2],
}

impl Default for Mat2 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Mat2 {
    pub const IDENTITY: Self = Self { cols: [Vec2::X, Vec2::Y] };
    pub const ZERO: Self = Self { cols: [Vec2::ZERO, Vec2::ZERO] };

    #[inline]
    #[must_use]
    pub const fn from_cols(c0: Vec2, c1: Vec2) -> Self {
        Self { cols: [c0, c1] }
    }

    #[inline]
    #[must_use]
    pub fn from_rot(r: Rot2) -> Self {
        Self::from_cols(Vec2::new(r.c, r.s), Vec2::new(-r.s, r.c))
    }

    #[inline]
    #[must_use]
    pub fn det(self) -> f64 {
        self.cols[0].cross(self.cols[1])
    }

    #[inline]
    #[must_use]
    pub fn transpose(self) -> Self {
        Self::from_cols(
            Vec2::new(self.cols[0].x, self.cols[1].x),
            Vec2::new(self.cols[0].y, self.cols[1].y),
        )
    }

    #[inline]
    #[must_use]
    pub fn inverse(self) -> Option<Self> {
        let d = self.det();
        if d.abs() < 1e-15 {
            return None;
        }
        let inv = 1.0 / d;
        Some(Self::from_cols(
            Vec2::new(self.cols[1].y * inv, -self.cols[0].y * inv),
            Vec2::new(-self.cols[1].x * inv, self.cols[0].x * inv),
        ))
    }

    #[inline]
    #[must_use]
    pub fn mul_vec2(self, v: Vec2) -> Vec2 {
        self.cols[0] * v.x + self.cols[1] * v.y
    }

    #[inline]
    #[must_use]
    pub fn mul_mat2(self, rhs: Self) -> Self {
        Self::from_cols(self.mul_vec2(rhs.cols[0]), self.mul_vec2(rhs.cols[1]))
    }
}

/// 2D TRS + Shear transform (`SE(2)` when `scale == ONE` and `shear == ZERO`).
///
/// `shear` stores `(shear_x, shear_y)` in radians matching Spine/Godot 2D bone conventions:
/// the local X basis points along `angle + shear_x` and local Y points along `angle + pi/2 + shear_y`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Transform2D {
    pub pos: Vec2,
    pub rot: Rot2,
    pub scale: Vec2,
    pub shear: Vec2,
}

impl Default for Transform2D {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Transform2D {
    pub const IDENTITY: Self = Self {
        pos: Vec2::ZERO,
        rot: Rot2::IDENTITY,
        scale: Vec2::ONE,
        shear: Vec2::ZERO,
    };

    #[inline]
    #[must_use]
    pub const fn from_pos(pos: Vec2) -> Self {
        Self { pos, rot: Rot2::IDENTITY, scale: Vec2::ONE, shear: Vec2::ZERO }
    }

    #[inline]
    #[must_use]
    pub fn from_pos_angle(pos: Vec2, angle_rad: f64) -> Self {
        Self {
            pos,
            rot: Rot2::from_angle(angle_rad),
            scale: Vec2::ONE,
            shear: Vec2::ZERO,
        }
    }

    #[inline]
    #[must_use]
    pub const fn from_pos_rot(pos: Vec2, rot: Rot2) -> Self {
        Self { pos, rot, scale: Vec2::ONE, shear: Vec2::ZERO }
    }

    /// The transform at `pos` whose linear part is `m`. A flip is kept in the second axis.
    #[must_use]
    pub fn from_pos_mat2(pos: Vec2, m: Mat2) -> Self {
        let [x, y] = m.cols;
        let side = if x.cross(y) < 0.0 { -1.0 } else { 1.0 };
        Self {
            pos,
            rot: Rot2::from_angle(x.angle()),
            scale: Vec2::new(x.length().max(1e-12), side * y.length().max(1e-12)),
            shear: Vec2::new(0.0, angle_diff(x.angle() + 0.5 * PI, (y * side).angle())),
        }
    }

    /// Linear 2x2 part incorporating rotation, scale, and shear.
    #[inline]
    #[must_use]
    pub fn linear_mat2(&self) -> Mat2 {
        if self.shear.x.abs() < 1e-12 && self.shear.y.abs() < 1e-12 {
            let c = self.rot.c;
            let s = self.rot.s;
            Mat2::from_cols(
                Vec2::new(c * self.scale.x, s * self.scale.x),
                Vec2::new(-s * self.scale.y, c * self.scale.y),
            )
        } else {
            let a = self.rot.angle();
            let ax = Vec2::from_angle(a + self.shear.x) * self.scale.x;
            let ay = Vec2::from_angle(a + 0.5 * PI + self.shear.y) * self.scale.y;
            Mat2::from_cols(ax, ay)
        }
    }

    #[inline]
    #[must_use]
    pub fn transform_point(&self, p: Vec2) -> Vec2 {
        self.pos + self.linear_mat2().mul_vec2(p)
    }

    #[inline]
    #[must_use]
    pub fn transform_dir(&self, d: Vec2) -> Vec2 {
        self.rot.rotate(d)
    }

    /// True when one axis is turned over, as in a mirrored figure.
    #[inline]
    #[must_use]
    pub fn is_flipped(&self) -> bool {
        self.scale.x * self.scale.y < 0.0
    }

    /// This bone as seen in a mirror that swaps left and right.
    #[must_use]
    pub fn mirrored(&self) -> Self {
        Self {
            pos: Vec2::new(-self.pos.x, self.pos.y),
            rot: Rot2::from_angle(PI - self.rot.angle()),
            scale: Vec2::new(self.scale.x, -self.scale.y),
            shear: -self.shear,
        }
    }

    #[inline]
    #[must_use]
    pub fn compose(&self, child: &Self) -> Self {
        // On a flipped parent, what turns left in its own space turns right in the world.
        let (rot, shear) = if self.is_flipped() { (child.rot.inverse(), -child.shear) } else { (child.rot, child.shear) };
        Self {
            pos: self.transform_point(child.pos),
            rot: self.rot.mul(rot).normalize(),
            scale: self.scale.comp_mul(child.scale),
            shear: self.shear + shear,
        }
    }

    /// `first` applied, then this one, for any mix of turns, scales and shears. Unlike [`Self::compose`], where a
    /// child's own axes take its parent's scale, as the tree of bones has it.
    #[must_use]
    pub fn product(&self, first: &Self) -> Self {
        let together = self.compose(first);
        if self.is_even() {
            return together;
        }
        together.with_linear(self.linear_mat2().mul_mat2(first.linear_mat2()))
    }

    /// Where the bone at `world` sits on this one: `self.compose(&self.local_of(&world))` is `world`.
    #[must_use]
    pub fn local_of(&self, world: &Self) -> Self {
        let (rot, shear) = if self.is_flipped() {
            (self.rot.mul(world.rot.inverse()), self.shear - world.shear)
        } else {
            (self.rot.inverse().mul(world.rot), world.shear - self.shear)
        };
        Self {
            pos: self.inverse().transform_point(world.pos),
            rot: rot.normalize(),
            scale: self.inverse_scale().comp_mul(world.scale),
            shear,
        }
    }

    /// True when turns pass through this transform unchanged: both axes as long, and at a right angle.
    fn is_even(&self) -> bool {
        self.shear.x.abs() < 1e-12 && self.shear.y.abs() < 1e-12 && self.scale.x.abs() == self.scale.y.abs()
    }

    /// One over each scale. A scale of zero counts as one.
    fn inverse_scale(&self) -> Vec2 {
        let over = |s: f64| if s.abs() > 1e-12 { 1.0 / s } else { 1.0 };
        Vec2::new(over(self.scale.x), over(self.scale.y))
    }

    /// The same place, turn and flips with the linear part `m`: what the turn does not explain becomes scale and shear.
    fn with_linear(&self, m: Mat2) -> Self {
        let turn = self.rot.angle();
        let axis = |v: Vec2, scale: f64, right_angle: f64| {
            let side = if scale < 0.0 { -1.0 } else { 1.0 };
            (side * v.length(), angle_diff(turn + right_angle, (v * side).angle()))
        };
        let (sx, hx) = axis(m.cols[0], self.scale.x, 0.0);
        let (sy, hy) = axis(m.cols[1], self.scale.y, 0.5 * PI);
        Self { scale: Vec2::new(sx, sy), shear: Vec2::new(hx, hy), ..*self }
    }

    /// Exact affine inverse (falls back to rigid inverse if linear part is singular).
    #[must_use]
    pub fn inverse(&self) -> Self {
        let inv_rot = self.rot.inverse();
        let turned_back = Self {
            pos: inv_rot.rotate(-self.pos).comp_mul(self.inverse_scale()),
            rot: if self.is_flipped() { self.rot } else { inv_rot },
            scale: self.inverse_scale(),
            shear: Vec2::ZERO,
        };
        if self.is_even() {
            return turned_back;
        }
        match self.linear_mat2().inverse() {
            Some(m) => Self { pos: m.mul_vec2(-self.pos), ..turned_back.with_linear(m) },
            None => Self::from_pos_rot(inv_rot.rotate(-self.pos), inv_rot),
        }
    }

    #[inline]
    #[must_use]
    pub fn lerp_slerp(&self, other: &Self, t: f64) -> Self {
        Self {
            pos: self.pos.lerp(other.pos, t),
            rot: self.rot.slerp(other.rot, t),
            scale: self.scale.lerp(other.scale, t),
            shear: self.shear.lerp(other.shear, t),
        }
    }

    #[inline]
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.pos.is_finite()
            && self.rot.is_finite()
            && self.scale.is_finite()
            && self.shear.is_finite()
    }
}

/// 2D axis-aligned bounding box.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Aabb2 {
    pub min: Vec2,
    pub max: Vec2,
}

impl Aabb2 {
    pub const EMPTY: Self = Self {
        min: Vec2::splat(f64::INFINITY),
        max: Vec2::splat(f64::NEG_INFINITY),
    };

    #[inline]
    #[must_use]
    pub fn from_point(p: Vec2) -> Self {
        Self { min: p, max: p }
    }

    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y
    }

    #[inline]
    pub fn expand_point(&mut self, p: Vec2) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    #[inline]
    #[must_use]
    pub fn expand_scalar(&self, s: f64) -> Self {
        Self {
            min: self.min - Vec2::splat(s),
            max: self.max + Vec2::splat(s),
        }
    }

    #[inline]
    #[must_use]
    pub fn union(&self, other: &Self) -> Self {
        if self.is_empty() {
            return *other;
        }
        if other.is_empty() {
            return *self;
        }
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    #[inline]
    #[must_use]
    pub fn intersects(&self, other: &Self) -> bool {
        !(self.max.x < other.min.x
            || self.min.x > other.max.x
            || self.max.y < other.min.y
            || self.min.y > other.max.y)
    }

    #[inline]
    #[must_use]
    pub fn center(&self) -> Vec2 {
        (self.min + self.max) * 0.5
    }

    #[inline]
    #[must_use]
    pub fn size(&self) -> Vec2 {
        self.max - self.min
    }

    #[inline]
    #[must_use]
    pub fn diagonal(&self) -> f64 {
        self.size().length()
    }

    #[must_use]
    pub fn transformed(&self, tf: &Transform2D) -> Self {
        if self.is_empty() {
            return Self::EMPTY;
        }
        let corners = [
            Vec2::new(self.min.x, self.min.y),
            Vec2::new(self.max.x, self.min.y),
            Vec2::new(self.max.x, self.max.y),
            Vec2::new(self.min.x, self.max.y),
        ];
        let mut bb = Self::EMPTY;
        for c in corners {
            bb.expand_point(tf.transform_point(c));
        }
        bb
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Turned, squashed, mirrored and sheared, in every mix.
    fn many() -> Vec<Transform2D> {
        let mut all = Vec::new();
        for angle in [0.0, 0.4, 2.0, -1.3] {
            for scale in [Vec2::ONE, Vec2::splat(1.7), Vec2::new(1.4, 0.7), Vec2::new(0.8, -0.8), Vec2::new(-1.3, 0.6)] {
                for shear in [Vec2::ZERO, Vec2::new(0.2, -0.1)] {
                    all.push(Transform2D { pos: Vec2::new(0.3, -1.1), rot: Rot2::from_angle(angle), scale, shear });
                }
            }
        }
        all
    }

    const POINTS: [Vec2; 3] = [Vec2::new(0.0, 0.0), Vec2::new(0.7, 0.2), Vec2::new(-0.4, 1.5)];

    #[test]
    fn the_inverse_undoes_the_transform() {
        for tf in many() {
            for p in POINTS {
                let back = tf.inverse().transform_point(tf.transform_point(p));
                assert!(back.distance(p) < 1e-12, "{tf:?}: {p:?} came back as {back:?}");
            }
        }
    }

    #[test]
    fn a_product_is_one_transform_after_the_other() {
        for a in many() {
            for b in many() {
                let ab = a.product(&b);
                for p in POINTS {
                    let (got, want) = (ab.transform_point(p), a.transform_point(b.transform_point(p)));
                    assert!(got.distance(want) < 1e-12, "{a:?} after {b:?}: {p:?} to {got:?}, not {want:?}");
                }
            }
        }
    }

    /// A child put back on its parent is where, and how, it was.
    #[test]
    fn a_child_keeps_its_place_on_its_parent() {
        for parent in many() {
            for child in many() {
                let world = parent.compose(&child);
                let back = parent.compose(&parent.local_of(&world));
                assert!(back.pos.distance(world.pos) < 1e-12, "{parent:?}, {child:?}");
                assert!(angle_diff(back.rot.angle(), world.rot.angle()).abs() < 1e-12, "{parent:?}, {child:?}");
                assert!(back.scale.distance(world.scale) < 1e-12 && back.shear.distance(world.shear) < 1e-12, "{parent:?}, {child:?}");
            }
        }
    }
}
