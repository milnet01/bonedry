//! Müller et al. (2020) Rigid-Body XPBD Physics Solver in `SE(2)`.
//!
//! Supports revolute (limits + position/velocity motors + torque recovery), prismatic,
//! distance, spring, wheel suspension, weld, closed-loop pin/weld linkages (`< 1e-6 m`),
//! gear ratios, hydraulic pistons, 2-point contact manifolds, Coulomb friction, and restitution.

use crate::d2::collision::{ColliderSet2D, ContactManifold2D};
use bonedry_core::d2::{angle_diff, wrap_angle_pi};
use bonedry_core::{
    EqualityConstraint2D, Joint2D, JointId, JointKind2D, LinkId, Rig2D, Rot2, Transform2D, Vec2,
};
use std::collections::HashMap;

/// Configuration for [`XpbdSolver2D`].
#[derive(Debug, Clone)]
pub struct XpbdConfig2D {
    pub substeps: usize,
    pub iterations_per_substep: usize,
    pub velocity_damping: f64,
    pub angular_damping: f64,
    pub gravity: Vec2,
    pub enable_contacts: bool,
    pub collision_margin: f64,
    pub contact_compliance: f64,
}

impl Default for XpbdConfig2D {
    fn default() -> Self {
        Self {
            substeps: 12,
            iterations_per_substep: 6,
            velocity_damping: 0.02,
            angular_damping: 0.04,
            gravity: Vec2::new(0.0, -9.81),
            enable_contacts: true,
            collision_margin: 0.0,
            contact_compliance: 0.0,
        }
    }
}

/// Motor drive target for a 2D joint.
#[derive(Debug, Clone, Copy)]
pub enum JointDrive2D {
    Position { target: f64, compliance: f64 },
    Velocity { target_vel: f64, max_torque: f64 },
}

/// Per-step diagnostics from [`XpbdSolver2D::step`].
#[derive(Debug, Clone, Default)]
pub struct XpbdStepReport2D {
    pub max_loop_residual_m: f64,
    pub max_joint_anchor_error_m: f64,
    pub joint_values: Vec<f64>,
    pub joint_torques_nm: Vec<(JointId, f64)>,
    pub active_contacts: usize,
}

#[derive(Debug, Clone)]
struct Body2D {
    pos: Vec2,
    angle: f64,
    prev_pos: Vec2,
    prev_angle: f64,
    vel: Vec2,
    omega: f64,
    inv_mass: f64,
    inv_inertia: f64,
    /// Offset of CoM in link-local space.
    com_local: Vec2,
    scale: Vec2,
}

impl Body2D {
    #[inline]
    fn rot(&self) -> Rot2 {
        Rot2::from_angle(self.angle)
    }

    #[inline]
    fn link_world_transform(&self) -> Transform2D {
        let r = self.rot();
        let link_pos = self.pos - r.rotate(self.com_local);
        Transform2D { pos: link_pos, rot: r, scale: self.scale, shear: Vec2::ZERO }
    }

    #[inline]
    fn world_point_from_com_local(&self, r_com: Vec2) -> Vec2 {
        self.pos + self.rot().rotate(r_com)
    }

    #[inline]
    fn world_r_from_com_local(&self, r_com: Vec2) -> Vec2 {
        self.rot().rotate(r_com)
    }

    #[inline]
    fn point_velocity(&self, r_world: Vec2) -> Vec2 {
        self.vel + Vec2::cross_scalar_vec(self.omega, r_world)
    }

    #[inline]
    fn generalized_inv_mass(&self, r_world: Vec2, normal: Vec2) -> f64 {
        if self.inv_mass == 0.0 {
            return 0.0;
        }
        let rn = r_world.cross(normal);
        self.inv_mass + rn * rn * self.inv_inertia
    }

    #[inline]
    fn apply_positional_impulse(&mut self, impulse: Vec2, r_world: Vec2) {
        if self.inv_mass == 0.0 {
            return;
        }
        self.pos += impulse * self.inv_mass;
        self.angle += r_world.cross(impulse) * self.inv_inertia;
    }

    #[inline]
    fn apply_velocity_impulse(&mut self, impulse: Vec2, r_world: Vec2) {
        if self.inv_mass == 0.0 {
            return;
        }
        self.vel += impulse * self.inv_mass;
        self.omega += r_world.cross(impulse) * self.inv_inertia;
    }
}

#[derive(Debug, Clone)]
struct JointRuntime2D {
    r_parent_com: Vec2,
    r_child_com: Vec2,
    axis_parent: Vec2,
    prev_wrapped: f64,
    unwrapped: f64,
    initial_angle: f64,
}

/// One thing that a joint asks for: that `error` goes to zero.
#[derive(Debug, Clone, Copy, Default)]
struct Row {
    error: f64,
    /// How much the error has changed since the start of the substep, which damping resists.
    moved: f64,
    /// 1 / stiffness.
    compliance: f64,
    /// Force for each unit of speed.
    damping: f64,
    /// The largest force or torque.
    most: Option<f64>,
}

impl Row {
    /// What to push now. `pushed` is what the row pushed before in this substep: the sum decides how far a spring
    /// has given way and whether a motor is at its limit, so the number of passes does not.
    /// (Macklin et al. 2016, equations 18 and 26.)
    fn solve(self, weight: f64, h: f64, pushed: &mut f64) -> f64 {
        let soft = self.compliance / (h * h);
        let drag = self.compliance * self.damping / h;
        let denom = (1.0 + drag) * weight + soft;
        if denom <= 1e-15 {
            return 0.0;
        }
        let mut sum = *pushed - (self.error + soft * *pushed + drag * self.moved) / denom;
        if let Some(most) = self.most {
            let most = most.abs() * h * h;
            sum = sum.clamp(-most, most);
        }
        let push = sum - *pushed;
        *pushed = sum;
        push
    }
}

/// How far a value lies outside a range: below zero under it, above zero over it.
fn beyond(value: f64, (lo, hi): (f64, f64)) -> f64 {
    if value < lo {
        value - lo
    } else if value > hi {
        value - hi
    } else {
        0.0
    }
}

/// What the rows of one joint or loop have pushed since the substep began, and where it stood then.
#[derive(Debug, Clone, Copy, Default)]
struct JointWork {
    start: (f64, f64),
    pin: Vec2,
    turn: f64,
    along: f64,
    across: f64,
    motor: f64,
    limit: f64,
}

#[derive(Debug, Clone)]
struct ActiveContact {
    link_a: usize,
    link_b: Option<usize>,
    r_a_local: Vec2,
    r_b_local: Vec2,
    world_b_static: Vec2,
    normal: Vec2,
    friction: f64,
    restitution: f64,
    lambda_n: f64,
    pre_vn: f64,
    /// The gap to reach in this substep.
    gap: f64,
}

/// The fastest that two parts are pushed out of each other, in m/s. Parts that overlap at the start would be flung apart.
const PART_SPEED: f64 = 1.0;

/// Pure-Rust `SE(2)` Rigid-Body XPBD Physics & Closed-Loop Mechanism Solver.
pub struct XpbdSolver2D {
    bodies: Vec<Body2D>,
    joint_rt: Vec<JointRuntime2D>,
    colliders: ColliderSet2D,
    pub config: XpbdConfig2D,
}

impl XpbdSolver2D {
    #[must_use]
    pub fn from_rig(rig: &Rig2D, config: XpbdConfig2D) -> Self {
        // Propagate static flag across Fixed joints anchored to a static parent
        let mut eff_static: Vec<bool> = rig.links.iter().map(|l| l.is_static).collect();
        let mut changed = true;
        while changed {
            changed = false;
            for j in &rig.joints {
                if matches!(j.kind, JointKind2D::Fixed)
                    && eff_static[j.parent.0]
                    && !eff_static[j.child.0]
                {
                    eff_static[j.child.0] = true;
                    changed = true;
                }
            }
        }

        let mut bodies = Vec::with_capacity(rig.links.len());
        for (li, link) in rig.links.iter().enumerate() {
            let com_w = link.rest_world.transform_point(link.inertial.com_local);
            let ang = link.rest_world.rot.angle();
            let (inv_mass, inv_inertia) = if eff_static[li] || link.inertial.mass <= 1e-12 {
                (0.0, 0.0)
            } else {
                (
                    1.0 / link.inertial.mass,
                    if link.inertial.inertia_z > 1e-15 {
                        1.0 / link.inertial.inertia_z
                    } else {
                        0.0
                    },
                )
            };
            bodies.push(Body2D {
                pos: com_w,
                angle: ang,
                prev_pos: com_w,
                prev_angle: ang,
                vel: Vec2::ZERO,
                omega: 0.0,
                inv_mass,
                inv_inertia,
                com_local: link.inertial.com_local,
                scale: link.rest_world.scale,
            });
        }

        let mut joint_rt = Vec::with_capacity(rig.joints.len());
        for j in &rig.joints {
            let bp = &bodies[j.parent.0];
            let bc = &bodies[j.child.0];
            let r_parent_com = j.anchor_parent - bp.com_local;
            let r_child_com = j.anchor_child - bc.com_local;
            let rel = wrap_angle_pi(bc.angle - bp.angle - j.rest_rel_angle);
            joint_rt.push(JointRuntime2D {
                r_parent_com,
                r_child_com,
                axis_parent: j.axis_parent.normalize_or_zero(),
                prev_wrapped: rel,
                unwrapped: rel,
                initial_angle: rel,
            });
        }

        let colliders = ColliderSet2D::from_rig(rig);
        Self { bodies, joint_rt, colliders, config }
    }

    pub fn set_link_velocity(&mut self, link_id: LinkId, vel: Vec2, omega: f64) {
        if let Some(b) = self.bodies.get_mut(link_id.0) {
            if b.inv_mass > 0.0 {
                b.vel = vel;
                b.omega = omega;
            }
        }
    }

    pub fn apply_link_impulse(&mut self, link_id: LinkId, impulse: Vec2, angular_impulse: f64) {
        if let Some(b) = self.bodies.get_mut(link_id.0) {
            if b.inv_mass > 0.0 {
                b.vel += impulse * b.inv_mass;
                b.omega += angular_impulse * b.inv_inertia;
            }
        }
    }

    #[must_use]
    pub fn link_transforms(&self) -> Vec<Transform2D> {
        self.bodies.iter().map(Body2D::link_world_transform).collect()
    }

    #[must_use]
    pub fn link_angles(&self) -> Vec<f64> {
        self.bodies.iter().map(|b| b.angle).collect()
    }

    fn update_joint_angle_tracking(&mut self, rig: &Rig2D) {
        for (ji, j) in rig.joints.iter().enumerate() {
            let bp = &self.bodies[j.parent.0];
            let bc = &self.bodies[j.child.0];
            let wrapped = wrap_angle_pi(bc.angle - bp.angle - j.rest_rel_angle);
            let delta = wrap_angle_pi(wrapped - self.joint_rt[ji].prev_wrapped);
            self.joint_rt[ji].unwrapped += delta;
            self.joint_rt[ji].prev_wrapped = wrapped;
        }
    }

    /// Bring the two anchors together. `pushed` is what this joint has pushed so far in this substep.
    #[allow(clippy::too_many_arguments)]
    fn pin(bodies: &mut [Body2D], a: usize, ra_com: Vec2, b: usize, rb_com: Vec2, compliance: f64, h: f64, pushed: &mut Vec2) {
        let ra = bodies[a].world_r_from_com_local(ra_com);
        let rb = bodies[b].world_r_from_com_local(rb_com);
        let soft = compliance / (h * h);
        let error = bodies[a].pos + ra - bodies[b].pos - rb + *pushed * soft;
        let size = error.length();
        if size < 1e-12 {
            return;
        }
        let n = error / size;
        let weight = bodies[a].generalized_inv_mass(ra, n) + bodies[b].generalized_inv_mass(rb, n) + soft;
        if weight <= 1e-15 {
            return;
        }
        let p = n * (-size / weight);
        *pushed += p;
        bodies[a].apply_positional_impulse(p, ra);
        bodies[b].apply_positional_impulse(-p, rb);
    }

    /// Turn `b` against `a`.
    fn turn(bodies: &mut [Body2D], a: usize, b: usize, row: Row, h: f64, pushed: &mut f64) {
        let (wa, wb) = (bodies[a].inv_inertia, bodies[b].inv_inertia);
        let push = row.solve(wa + wb, h, pushed);
        bodies[a].angle -= push * wa;
        bodies[b].angle += push * wb;
    }

    /// Move `b` along the unit vector `n` against `a`, at two points given from their centres of mass.
    #[allow(clippy::too_many_arguments)]
    fn shift(bodies: &mut [Body2D], a: usize, ra: Vec2, b: usize, rb: Vec2, n: Vec2, row: Row, h: f64, pushed: &mut f64) {
        let weight = bodies[a].generalized_inv_mass(ra, n) + bodies[b].generalized_inv_mass(rb, n);
        let p = n * row.solve(weight, h, pushed);
        bodies[a].apply_positional_impulse(-p, ra);
        bodies[b].apply_positional_impulse(p, rb);
    }

    /// The anchors of a joint from the two centres of mass, and the way from the parent's to the child's.
    fn anchors(&self, ji: usize, j: &Joint2D) -> (Vec2, Vec2, Vec2) {
        let (parent, child) = (&self.bodies[j.parent.0], &self.bodies[j.child.0]);
        let ra = parent.world_r_from_com_local(self.joint_rt[ji].r_parent_com);
        let rb = child.world_r_from_com_local(self.joint_rt[ji].r_child_com);
        (ra, rb, child.pos + rb - parent.pos - ra)
    }

    /// How far a joint is turned, and how far its anchors are apart: along its axis if it slides, else in a straight line.
    fn stand(&self, ji: usize, j: &Joint2D) -> (f64, f64) {
        let apart = self.anchors(ji, j).2;
        let along = match j.kind {
            JointKind2D::Prismatic { .. } | JointKind2D::Wheel { .. } => apart.dot(self.axis(ji, j)),
            _ => apart.length(),
        };
        (self.bodies[j.child.0].angle - self.bodies[j.parent.0].angle, along)
    }

    fn axis(&self, ji: usize, j: &Joint2D) -> Vec2 {
        self.bodies[j.parent.0].rot().rotate(self.joint_rt[ji].axis_parent).normalize_or_zero()
    }

    /// One pass over a joint. Motors and springs go first, so that limits and pins have the last word.
    fn solve_joint(&mut self, ji: usize, j: &Joint2D, drive: Option<JointDrive2D>, h: f64, work: &mut JointWork) {
        let (ip, ic) = (j.parent.0, j.child.0);
        let (r_p, r_c) = (self.joint_rt[ji].r_parent_com, self.joint_rt[ji].r_child_com);
        let off_rest = |s: &Self| wrap_angle_pi(s.bodies[ic].angle - s.bodies[ip].angle - j.rest_rel_angle);
        // How far the motor has the joint from where it should be at the end of this substep. A place past the end of
        // the range is never reached, and the motor would fight the limit on every pass.
        let within = |target: f64| j.range().map_or(target, |(lo, hi)| target.max(lo).min(hi));
        let motor = |value: f64, start: f64| {
            drive.map(|d| match d {
                JointDrive2D::Position { target, compliance } => Row { error: value - within(target), compliance, most: j.max_torque, ..Row::default() },
                JointDrive2D::Velocity { target_vel, max_torque } => {
                    let own = if max_torque > 0.0 { max_torque } else { f64::INFINITY };
                    let most = own.min(j.max_torque.unwrap_or(f64::INFINITY));
                    Row { error: value - start - target_vel * h, most: Some(most).filter(|m| m.is_finite()), ..Row::default() }
                }
            })
        };
        match j.kind {
            JointKind2D::Fixed | JointKind2D::Weld { .. } => {
                let compliance = if let JointKind2D::Weld { compliance } = j.kind { compliance } else { 0.0 };
                let row = Row { error: off_rest(self), compliance, ..Row::default() };
                Self::turn(&mut self.bodies, ip, ic, row, h, &mut work.turn);
                Self::pin(&mut self.bodies, ip, r_p, ic, r_c, compliance, h, &mut work.pin);
            }
            JointKind2D::Revolute { range } => {
                let angle = |s: &Self| s.joint_rt[ji].unwrapped + wrap_angle_pi(off_rest(s) - s.joint_rt[ji].prev_wrapped);
                if let Some(row) = motor(angle(self), self.joint_rt[ji].unwrapped) {
                    Self::turn(&mut self.bodies, ip, ic, row, h, &mut work.motor);
                }
                if let Some(error) = range.map(|r| beyond(angle(self), r)).filter(|e| *e != 0.0) {
                    Self::turn(&mut self.bodies, ip, ic, Row { error, ..Row::default() }, h, &mut work.limit);
                }
                Self::pin(&mut self.bodies, ip, r_p, ic, r_c, 0.0, h, &mut work.pin);
            }
            JointKind2D::Prismatic { range, .. } | JointKind2D::Wheel { range, .. } => {
                let spring = if let JointKind2D::Wheel { suspension_stiffness, suspension_damping, .. } = j.kind {
                    Some((1.0 / suspension_stiffness.max(1e-3), suspension_damping))
                } else {
                    let row = Row { error: off_rest(self), ..Row::default() };
                    Self::turn(&mut self.bodies, ip, ic, row, h, &mut work.turn);
                    None
                };
                // A speed is that of the wheel's turning; a position is that of the suspension, or of the slide.
                let spins = spring.is_some() && matches!(drive, Some(JointDrive2D::Velocity { .. }));
                if spins {
                    if let Some(row) = motor(self.stand(ji, j).0, work.start.0) {
                        Self::turn(&mut self.bodies, ip, ic, row, h, &mut work.motor);
                    }
                }
                let (ra, rb, _) = self.anchors(ji, j);
                let (axis, along) = (self.axis(ji, j), self.stand(ji, j).1);
                if let Some(row) = motor(along, work.start.1).filter(|_| !spins) {
                    Self::shift(&mut self.bodies, ip, ra, ic, rb, axis, row, h, &mut work.motor);
                } else if let Some((compliance, damping)) = spring {
                    let row = Row { error: along, moved: along - work.start.1, compliance, damping, most: None };
                    Self::shift(&mut self.bodies, ip, ra, ic, rb, axis, row, h, &mut work.along);
                }
                let (ra, rb, _) = self.anchors(ji, j);
                let (axis, along) = (self.axis(ji, j), self.stand(ji, j).1);
                if let Some(error) = range.map(|r| beyond(along, r)).filter(|e| *e != 0.0) {
                    Self::shift(&mut self.bodies, ip, ra, ic, rb, axis, Row { error, ..Row::default() }, h, &mut work.limit);
                }
                // Nothing moves across the axis.
                let (ra, rb, apart) = self.anchors(ji, j);
                let across = self.axis(ji, j).perp();
                let row = Row { error: apart.dot(across), ..Row::default() };
                Self::shift(&mut self.bodies, ip, ra, ic, rb, across, row, h, &mut work.across);
            }
            JointKind2D::Distance { min, max, compliance } => {
                let row = |d: f64| Row { error: beyond(d, (min, max)), compliance, ..Row::default() };
                self.solve_length(ji, j, row, h, work);
            }
            JointKind2D::Spring { rest_len, stiffness, damping } => {
                let start = work.start.1;
                let compliance = 1.0 / stiffness.max(1e-3);
                let row = |d: f64| Row { error: d - rest_len, moved: d - start, compliance, damping, most: None };
                self.solve_length(ji, j, row, h, work);
            }
        }
    }

    fn solve_length(&mut self, ji: usize, j: &Joint2D, row: impl Fn(f64) -> Row, h: f64, work: &mut JointWork) {
        let (ra, rb, apart) = self.anchors(ji, j);
        let d = apart.length();
        if d > 1e-12 {
            Self::shift(&mut self.bodies, j.parent.0, ra, j.child.0, rb, apart / d, row(d), h, &mut work.along);
        }
    }

    /// Advance the 2D physics & mechanism state by `dt` seconds with optional joint drives.
    pub fn step(
        &mut self,
        rig: &Rig2D,
        dt: f64,
        drives: &HashMap<JointId, JointDrive2D>,
    ) -> XpbdStepReport2D {
        let substeps = self.config.substeps.max(1);
        let h = (dt / (substeps as f64)).max(1e-5);
        let iters = self.config.iterations_per_substep.max(1);
        let mut peak_torques = vec![0.0f64; rig.joints.len()];
        let mut last_contact_count = 0usize;

        for _ in 0..substeps {
            let mut joint_work: Vec<JointWork> = rig
                .joints
                .iter()
                .enumerate()
                .map(|(ji, j)| JointWork { start: self.stand(ji, j), ..JointWork::default() })
                .collect();
            let mut loop_work = vec![JointWork::default(); rig.equalities.len()];

            // 1. Predict positions & angles under gravity
            for b in &mut self.bodies {
                b.prev_pos = b.pos;
                b.prev_angle = b.angle;
                if b.inv_mass > 0.0 {
                    b.vel += self.config.gravity * h;
                    b.pos += b.vel * h;
                    b.angle += b.omega * h;
                }
            }

            // 2. Collect contacts once per substep (with pre-solve normal velocity for restitution)
            let mut active_contacts: Vec<ActiveContact> = Vec::new();
            if self.config.enable_contacts {
                let poses = self.link_transforms();
                let manifolds: Vec<ContactManifold2D> =
                    self.colliders.detect_contacts(rig, &poses, self.config.collision_margin);
                for m in manifolds {
                    for cp in m.points {
                        let ia = m.link_a.0;
                        let r_a_w = cp.point_a - self.bodies[ia].pos;
                        let r_a_local = self.bodies[ia].rot().unrotate(r_a_w);
                        let (r_b_local, r_b_w, v_b) = if let Some(lb) = m.link_b {
                            let rb_w = cp.point_b - self.bodies[lb.0].pos;
                            let rb_l = self.bodies[lb.0].rot().unrotate(rb_w);
                            (rb_l, rb_w, self.bodies[lb.0].point_velocity(rb_w))
                        } else {
                            (Vec2::ZERO, Vec2::ZERO, Vec2::ZERO)
                        };
                        let v_a = self.bodies[ia].point_velocity(r_a_w);
                        let pre_vn = (v_a - v_b).dot(cp.normal);
                        let _ = r_b_w;
                        let before = |b: &Body2D, r: Vec2| b.prev_pos + Rot2::from_angle(b.prev_angle).rotate(r);
                        let other = m.link_b.map_or(cp.point_b, |lb| before(&self.bodies[lb.0], r_b_local));
                        let gap_before = (before(&self.bodies[ia], r_a_local) - other).dot(cp.normal);
                        active_contacts.push(ActiveContact {
                            link_a: ia,
                            link_b: m.link_b.map(|id| id.0),
                            r_a_local,
                            r_b_local,
                            world_b_static: cp.point_b,
                            normal: cp.normal,
                            friction: m.friction,
                            restitution: m.restitution,
                            lambda_n: 0.0,
                            pre_vn,
                            gap: self.config.collision_margin.min(gap_before + PART_SPEED * h),
                        });
                    }
                }
            }
            last_contact_count = last_contact_count.max(active_contacts.len());

            // 3. Gauss-Seidel XPBD constraint iterations
            for _ in 0..iters {
                // 3a. Joints
                for (ji, (j, work)) in rig.joints.iter().zip(&mut joint_work).enumerate() {
                    self.solve_joint(ji, j, drives.get(&j.id).copied(), h, work);
                }

                // 3b. Closed-loop equalities, gears, pistons
                for (eq, work) in rig.equalities.iter().zip(&mut loop_work) {
                    match eq {
                        EqualityConstraint2D::PinConnect {
                            link_a,
                            anchor_a,
                            link_b,
                            anchor_b,
                            compliance,
                            ..
                        } => {
                            let ra = *anchor_a - self.bodies[link_a.0].com_local;
                            let rb = *anchor_b - self.bodies[link_b.0].com_local;
                            Self::pin(&mut self.bodies, link_a.0, ra, link_b.0, rb, *compliance, h, &mut work.pin);
                        }
                        EqualityConstraint2D::WeldConnect {
                            link_a,
                            anchor_a,
                            link_b,
                            anchor_b,
                            rel_angle,
                            compliance,
                            ..
                        } => {
                            let ra = *anchor_a - self.bodies[link_a.0].com_local;
                            let rb = *anchor_b - self.bodies[link_b.0].com_local;
                            Self::pin(&mut self.bodies, link_a.0, ra, link_b.0, rb, *compliance, h, &mut work.pin);
                            let err = wrap_angle_pi(
                                self.bodies[link_b.0].angle - self.bodies[link_a.0].angle - *rel_angle,
                            );
                            let row = Row { error: err, compliance: *compliance, ..Row::default() };
                            Self::turn(&mut self.bodies, link_a.0, link_b.0, row, h, &mut work.turn);
                        }
                        EqualityConstraint2D::GearCouple {
                            master_joint,
                            slave_joint,
                            ratio,
                            phase_offset,
                            compliance,
                            ..
                        } => {
                            let jm = &rig.joints[master_joint.0];
                            let js = &rig.joints[slave_joint.0];
                            let rtm = &self.joint_rt[master_joint.0];
                            let rts = &self.joint_rt[slave_joint.0];
                            let wm = wrap_angle_pi(
                                self.bodies[jm.child.0].angle
                                    - self.bodies[jm.parent.0].angle
                                    - jm.rest_rel_angle,
                            );
                            let ang_m = rtm.unwrapped + wrap_angle_pi(wm - rtm.prev_wrapped);
                            let ws = wrap_angle_pi(
                                self.bodies[js.child.0].angle
                                    - self.bodies[js.parent.0].angle
                                    - js.rest_rel_angle,
                            );
                            let ang_s = rts.unwrapped + wrap_angle_pi(ws - rts.prev_wrapped);
                            let target_s = rts.initial_angle
                                + *ratio * (ang_m - rtm.initial_angle)
                                + *phase_offset;
                            let err = ang_s - target_s;
                            let row = Row { error: err, compliance: *compliance, ..Row::default() };
                            Self::turn(&mut self.bodies, js.parent.0, js.child.0, row, h, &mut work.turn);
                        }
                        EqualityConstraint2D::Piston {
                            base_link,
                            base_anchor,
                            target_link,
                            target_anchor,
                            stroke_range,
                            compliance,
                            ..
                        } => {
                            let ra_c = *base_anchor - self.bodies[base_link.0].com_local;
                            let rb_c = *target_anchor - self.bodies[target_link.0].com_local;
                            let ra_w = self.bodies[base_link.0].world_r_from_com_local(ra_c);
                            let rb_w = self.bodies[target_link.0].world_r_from_com_local(rb_c);
                            let apart = self.bodies[target_link.0].pos + rb_w - self.bodies[base_link.0].pos - ra_w;
                            let d = apart.length();
                            if d > 1e-12 {
                                let row = Row { error: beyond(d, *stroke_range), compliance: *compliance, ..Row::default() };
                                Self::shift(&mut self.bodies, base_link.0, ra_w, target_link.0, rb_w, apart / d, row, h, &mut work.along);
                            }
                        }
                    }
                }

                // 3c. Unilateral rigid contacts + static Coulomb friction
                let alpha_c = self.config.contact_compliance / (h * h);
                for ac in &mut active_contacts {
                    let ra_w = self.bodies[ac.link_a].world_r_from_com_local(ac.r_a_local);
                    let pa = self.bodies[ac.link_a].pos + ra_w;
                    let (pb, rb_w, w2) = if let Some(ib) = ac.link_b {
                        let rb = self.bodies[ib].world_r_from_com_local(ac.r_b_local);
                        let w = self.bodies[ib].generalized_inv_mass(rb, ac.normal);
                        (self.bodies[ib].pos + rb, rb, w)
                    } else {
                        (ac.world_b_static, Vec2::ZERO, 0.0)
                    };
                    let sep = (pa - pb).dot(ac.normal);
                    let pen = ac.gap - sep;
                    if pen <= 0.0 {
                        continue;
                    }
                    let w1 = self.bodies[ac.link_a].generalized_inv_mass(ra_w, ac.normal);
                    let denom = w1 + w2 + alpha_c;
                    if denom <= 1e-15 {
                        continue;
                    }
                    let dlambda = (pen - alpha_c * ac.lambda_n) / denom;
                    ac.lambda_n += dlambda;
                    let pn = ac.normal * dlambda;
                    self.bodies[ac.link_a].apply_positional_impulse(pn, ra_w);
                    if let Some(ib) = ac.link_b {
                        self.bodies[ib].apply_positional_impulse(-pn, rb_w);
                    }

                    // Static Coulomb friction on tangential displacement since substep start
                    if ac.friction > 0.0 {
                        let prev_pa = self.bodies[ac.link_a].prev_pos
                            + Rot2::from_angle(self.bodies[ac.link_a].prev_angle)
                                .rotate(ac.r_a_local);
                        let cur_pa = self.bodies[ac.link_a].world_point_from_com_local(ac.r_a_local);
                        let dp_a = cur_pa - prev_pa;
                        let dp_b = if let Some(ib) = ac.link_b {
                            let prev_pb = self.bodies[ib].prev_pos
                                + Rot2::from_angle(self.bodies[ib].prev_angle)
                                    .rotate(ac.r_b_local);
                            let cur_pb = self.bodies[ib].world_point_from_com_local(ac.r_b_local);
                            cur_pb - prev_pb
                        } else {
                            Vec2::ZERO
                        };
                        let dp = dp_a - dp_b;
                        let tang = ac.normal.perp();
                        let slip = dp.dot(tang);
                        let wt1 = self.bodies[ac.link_a].generalized_inv_mass(ra_w, tang);
                        let wt2 = if let Some(ib) = ac.link_b {
                            self.bodies[ib].generalized_inv_mass(rb_w, tang)
                        } else {
                            0.0
                        };
                        if wt1 + wt2 > 1e-15 {
                            let dlambda_t = -slip / (wt1 + wt2);
                            let max_t = ac.friction * ac.lambda_n;
                            if dlambda_t.abs() <= max_t {
                                let pt = tang * dlambda_t;
                                self.bodies[ac.link_a].apply_positional_impulse(pt, ra_w);
                                if let Some(ib) = ac.link_b {
                                    self.bodies[ib].apply_positional_impulse(-pt, rb_w);
                                }
                            }
                        }
                    }
                }
            }

            for ((peak, work), j) in peak_torques.iter_mut().zip(&joint_work).zip(&rig.joints) {
                // What pushes along a slide or a suspension is a force, not a torque.
                let torque = match (&j.kind, drives.get(&j.id)) {
                    (JointKind2D::Revolute { .. }, _) => work.motor.abs().max(work.limit.abs()),
                    (JointKind2D::Wheel { .. }, Some(JointDrive2D::Velocity { .. })) => work.motor.abs(),
                    _ => 0.0,
                };
                *peak = peak.max(torque / (h * h));
            }

            // 4. Derive velocities from position/angle deltas (XPBD §3.3)
            let inv_h = 1.0 / h;
            let lin_damp = (1.0 - self.config.velocity_damping * h).clamp(0.0, 1.0);
            let ang_damp = (1.0 - self.config.angular_damping * h).clamp(0.0, 1.0);
            for b in &mut self.bodies {
                if b.inv_mass > 0.0 {
                    b.vel = (b.pos - b.prev_pos) * inv_h * lin_damp;
                    b.omega = (b.angle - b.prev_angle) * inv_h * ang_damp;
                } else {
                    b.vel = Vec2::ZERO;
                    b.omega = 0.0;
                }
            }

            // 5. Velocity-level restitution & dynamic Coulomb friction (Müller 2020 §3.5)
            let bounce_thresh = 2.0 * self.config.gravity.length() * h;
            for ac in &active_contacts {
                if ac.lambda_n <= 0.0 {
                    continue;
                }
                let ra_w = self.bodies[ac.link_a].world_r_from_com_local(ac.r_a_local);
                let va = self.bodies[ac.link_a].point_velocity(ra_w);
                let (rb_w, vb) = if let Some(ib) = ac.link_b {
                    let rb = self.bodies[ib].world_r_from_com_local(ac.r_b_local);
                    (rb, self.bodies[ib].point_velocity(rb))
                } else {
                    (Vec2::ZERO, Vec2::ZERO)
                };
                let v_rel = va - vb;
                let vn = v_rel.dot(ac.normal);
                let tang = ac.normal.perp();
                let vt = v_rel.dot(tang);

                // Dynamic friction impulse
                if ac.friction > 0.0 && vt.abs() > 1e-9 {
                    let wt1 = self.bodies[ac.link_a].generalized_inv_mass(ra_w, tang);
                    let wt2 = if let Some(ib) = ac.link_b {
                        self.bodies[ib].generalized_inv_mass(rb_w, tang)
                    } else {
                        0.0
                    };
                    if wt1 + wt2 > 1e-15 {
                        let fn_mag = ac.lambda_n / h;
                        let max_dv_t = (ac.friction * fn_mag * (wt1 + wt2)).min(vt.abs());
                        let jt = -vt.signum() * max_dv_t / (wt1 + wt2);
                        let imp = tang * jt;
                        self.bodies[ac.link_a].apply_velocity_impulse(imp, ra_w);
                        if let Some(ib) = ac.link_b {
                            self.bodies[ib].apply_velocity_impulse(-imp, rb_w);
                        }
                    }
                }

                // Restitution impulse along normal
                let e = if ac.pre_vn.abs() <= bounce_thresh {
                    0.0
                } else {
                    ac.restitution.clamp(0.0, 1.0)
                };
                let target_vn = (-e * ac.pre_vn).max(0.0);
                let dv_n = target_vn - vn;
                if dv_n > 1e-9 {
                    let wn1 = self.bodies[ac.link_a].generalized_inv_mass(ra_w, ac.normal);
                    let wn2 = if let Some(ib) = ac.link_b {
                        self.bodies[ib].generalized_inv_mass(rb_w, ac.normal)
                    } else {
                        0.0
                    };
                    if wn1 + wn2 > 1e-15 {
                        let jn = dv_n / (wn1 + wn2);
                        let imp = ac.normal * jn;
                        self.bodies[ac.link_a].apply_velocity_impulse(imp, ra_w);
                        if let Some(ib) = ac.link_b {
                            self.bodies[ib].apply_velocity_impulse(-imp, rb_w);
                        }
                    }
                }
            }

            // 6. Damping of hinges
            for j in &rig.joints {
                if j.damping <= 0.0 {
                    continue;
                }
                let ip = j.parent.0;
                let ic = j.child.0;
                let w1 = self.bodies[ip].inv_inertia;
                let w2 = self.bodies[ic].inv_inertia;
                if w1 + w2 > 1e-15 && matches!(j.kind, JointKind2D::Revolute { .. }) {
                    let rel_w = self.bodies[ic].omega - self.bodies[ip].omega;
                    let damp_frac = (j.damping * h).min(0.95);
                    let j_ang = -rel_w * damp_frac / (w1 + w2);
                    self.bodies[ip].omega -= j_ang * w1;
                    self.bodies[ic].omega += j_ang * w2;
                }
            }

            self.update_joint_angle_tracking(rig);
        }

        // Compute residuals and report
        let mut max_loop_residual_m = 0.0f64;
        let mut max_joint_anchor_error_m = 0.0f64;
        for (ji, j) in rig.joints.iter().enumerate() {
            if matches!(j.kind, JointKind2D::Fixed | JointKind2D::Revolute { .. } | JointKind2D::Weld { .. }) {
                let pa = self.bodies[j.parent.0].world_point_from_com_local(self.joint_rt[ji].r_parent_com);
                let pb = self.bodies[j.child.0].world_point_from_com_local(self.joint_rt[ji].r_child_com);
                let err = pa.distance(pb);
                max_joint_anchor_error_m = max_joint_anchor_error_m.max(err);
                if j.is_loop_closure {
                    max_loop_residual_m = max_loop_residual_m.max(err);
                }
            }
        }
        for eq in &rig.equalities {
            match eq {
                EqualityConstraint2D::PinConnect { link_a, anchor_a, link_b, anchor_b, .. }
                | EqualityConstraint2D::WeldConnect { link_a, anchor_a, link_b, anchor_b, .. } => {
                    let pa = self.bodies[link_a.0]
                        .world_point_from_com_local(*anchor_a - self.bodies[link_a.0].com_local);
                    let pb = self.bodies[link_b.0]
                        .world_point_from_com_local(*anchor_b - self.bodies[link_b.0].com_local);
                    max_loop_residual_m = max_loop_residual_m.max(pa.distance(pb));
                }
                _ => {}
            }
        }

        let joint_values: Vec<f64> = rig
            .joints
            .iter()
            .enumerate()
            .map(|(ji, j)| match j.kind {
                JointKind2D::Prismatic { .. } | JointKind2D::Wheel { .. } => {
                    let pa = self.bodies[j.parent.0]
                        .world_point_from_com_local(self.joint_rt[ji].r_parent_com);
                    let pb = self.bodies[j.child.0]
                        .world_point_from_com_local(self.joint_rt[ji].r_child_com);
                    let ax = self.bodies[j.parent.0]
                        .rot()
                        .rotate(self.joint_rt[ji].axis_parent)
                        .normalize_or_zero();
                    (pb - pa).dot(ax)
                }
                _ => self.joint_rt[ji].unwrapped,
            })
            .collect();

        let joint_torques_nm = rig
            .joints
            .iter()
            .enumerate()
            .map(|(ji, j)| (j.id, peak_torques[ji]))
            .collect();

        let _ = angle_diff;
        XpbdStepReport2D {
            max_loop_residual_m,
            max_joint_anchor_error_m,
            joint_values,
            joint_torques_nm,
            active_contacts: last_contact_count,
        }
    }
}
