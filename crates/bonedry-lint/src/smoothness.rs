use bonedry_core::sort::sort_numbers;
use crate::LintConfig;
use bonedry_core::{Clip, Joint, JointKind, LinkId, LintIssue, LintReport, LintSeverity, RigGraph, Transform, Vec3};

/// Compute Log Dimensionless Jerk (LDLJ) and peak jerk magnitude using a 7-point (or 5-point)
/// Savitzky-Golay cubic polynomial 3rd-derivative filter to prevent 1/dt^6 noise explosion.
pub fn compute_savitzky_golay_ldlj(times: &[f64], positions: &[Vec3]) -> Option<(f64, f64)> {
    let n = positions.len().min(times.len());
    if n < 5 {
        return None;
    }
    let duration = times[n - 1] - times[0];
    if duration <= 1e-9 {
        return None;
    }
    let h = duration / ((n - 1) as f64);

    // Path length L
    let mut path_len = 0.0f64;
    for i in 1..n {
        path_len += (positions[i] - positions[i - 1]).length();
    }
    if path_len < 1e-3 {
        return None; // Static or pure in-place rotating link (< 1 mm total CoM travel)
    }

    let h3 = h * h * h;
    let mut integral_j2 = 0.0f64;
    let mut peak_jerk = 0.0f64;

    if n >= 7 {
        // Exact 7-point cubic Savitzky-Golay 3rd derivative:
        // p'''(0) = (-y[-3] + y[-2] + y[-1] - y[1] - y[2] + y[3]) / (6 * h^3)
        let denom = 6.0 * h3;
        for i in 3..(n - 3) {
            let j = (-positions[i - 3]
                + positions[i - 2]
                + positions[i - 1]
                - positions[i + 1]
                - positions[i + 2]
                + positions[i + 3])
                / denom;
            let j2 = j.length_sq();
            integral_j2 += j2 * h;
            peak_jerk = peak_jerk.max(j2.sqrt());
        }
    } else {
        // Exact 5-point cubic Savitzky-Golay 3rd derivative:
        // p'''(0) = (-y[-2] + 2*y[-1] - 2*y[1] + y[2]) / (2 * h^3)
        let denom = 2.0 * h3;
        for i in 2..(n - 2) {
            let j = (-positions[i - 2] + positions[i - 1] * 2.0 - positions[i + 1] * 2.0
                + positions[i + 2])
                / denom;
            let j2 = j.length_sq();
            integral_j2 += j2 * h;
            peak_jerk = peak_jerk.max(j2.sqrt());
        }
    }

    let dimless = (duration.powi(5) / (path_len * path_len)) * integral_j2;
    let ldlj = -(dimless.max(1e-12)).ln();
    Some((ldlj, peak_jerk))
}

/// True for a movement too rough over its whole length, or with one very hard jolt.
pub(crate) fn is_jerky(ldlj: f64, peak_jerk: f64, cfg: &LintConfig) -> bool {
    (ldlj < cfg.ldlj_min_threshold && peak_jerk > cfg.max_peak_jerk_mps3) || peak_jerk > cfg.max_peak_jerk_mps3 * 16.0
}

pub fn check_smoothness_and_limits(rig: &RigGraph, clip: &Clip, cfg: &LintConfig) -> LintReport {
    let mut report = LintReport::default();
    let n = clip.times.len();

    // 1. Loop closure & seam velocity/rotation continuity
    if cfg.check_loops && clip.looped && n >= 3 {
        let dt_start = (clip.times[1] - clip.times[0]).max(1e-6);
        let dt_end = (clip.times[n - 1] - clip.times[n - 2]).max(1e-6);

        for tr in &clip.link_tracks {
            if tr.positions.len() < n || tr.rotations.len() < n {
                continue;
            }
            let pos_err = (tr.positions[n - 1] - tr.positions[0]).length();
            let rot_err = tr.rotations[n - 1].angle_between(tr.rotations[0]);
            if pos_err > cfg.loop_pos_tol_m || rot_err > cfg.loop_rot_tol_rad {
                report.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "LOOP_CLOSURE".into(),
                    message: format!(
                        "loop closure drift on '{}': dpos={:.4}m, drot={:.2}deg",
                        tr.link_name,
                        pos_err,
                        rot_err.to_degrees()
                    ),
                    time_range: Some((clip.times[0], clip.times[n - 1])),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
            }

            // 2nd-order one-sided endpoint velocities, calibrated against the track's own
            // interior 2nd-order forward-vs-backward stencil discretization floor (p75).
            // Smooth high-frequency periodic curves (e.g. cos(4*pi*u) at 30 fps) have matching
            // interior and seam O(h^3 f'''') stencils -> 0 excess; genuine C^0 kinks stand out cleanly.
            let (v_out, v_in) = if n >= 4 {
                let vo = (tr.positions[0] * -3.0 + tr.positions[1] * 4.0 - tr.positions[2])
                    / (2.0 * dt_start);
                let vi = (tr.positions[n - 1] * 3.0 - tr.positions[n - 2] * 4.0
                    + tr.positions[n - 3])
                    / (2.0 * dt_end);
                (vo, vi)
            } else {
                (
                    (tr.positions[1] - tr.positions[0]) / dt_start,
                    (tr.positions[n - 1] - tr.positions[n - 2]) / dt_end,
                )
            };
            let dv_raw = (v_out - v_in).length();
            let dv_floor = if n >= 7 {
                let mut interior: Vec<f64> = Vec::with_capacity(n - 4);
                for k in 2..(n - 2) {
                    let dtl = (clip.times[k] - clip.times[k - 1]).max(1e-9);
                    let dtr = (clip.times[k + 1] - clip.times[k]).max(1e-9);
                    let vr = (tr.positions[k] * -3.0 + tr.positions[k + 1] * 4.0
                        - tr.positions[k + 2])
                        / (2.0 * dtr);
                    let vl = (tr.positions[k] * 3.0 - tr.positions[k - 1] * 4.0
                        + tr.positions[k - 2])
                        / (2.0 * dtl);
                    interior.push((vr - vl).length());
                }
                sort_numbers(&mut interior);
                let p90 = interior[(interior.len() * 9) / 10];
                1.25 * p90
            } else {
                0.0
            };
            let dv = (dv_raw - dv_floor).max(0.0);
            if !clip.is_stylized_stepped && dv > cfg.loop_vel_tol_mps {
                report.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "LOOP_SEAM_VEL".into(),
                    message: format!(
                        "loop seam velocity jump on '{}': dv={:.3} m/s (> {:.3} m/s)",
                        tr.link_name, dv, cfg.loop_vel_tol_mps
                    ),
                    time_range: Some((clip.times[n - 1], clip.times[0])),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
            }

            let (w_out, w_in) = if n >= 4 {
                let d1 = tr.rotations[1].mul(tr.rotations[0].conjugate()).log_so3();
                let d2 = tr.rotations[2].mul(tr.rotations[0].conjugate()).log_so3();
                let wo = (d1 * 4.0 - d2) / (2.0 * dt_start);

                let b1 = tr.rotations[n - 2]
                    .mul(tr.rotations[n - 1].conjugate())
                    .log_so3();
                let b2 = tr.rotations[n - 3]
                    .mul(tr.rotations[n - 1].conjugate())
                    .log_so3();
                let wi = (b1 * -4.0 + b2) / (2.0 * dt_end);
                (wo, wi)
            } else {
                (
                    tr.rotations[1].mul(tr.rotations[0].conjugate()).log_so3() / dt_start,
                    tr.rotations[n - 1]
                        .mul(tr.rotations[n - 2].conjugate())
                        .log_so3()
                        / dt_end,
                )
            };
            let dw_raw = (w_out - w_in).length();
            let dw_floor = if n >= 7 {
                let mut interior: Vec<f64> = Vec::with_capacity(n - 4);
                for k in 2..(n - 2) {
                    let dtl = (clip.times[k] - clip.times[k - 1]).max(1e-9);
                    let dtr = (clip.times[k + 1] - clip.times[k]).max(1e-9);
                    let qk_inv = tr.rotations[k].conjugate();
                    let wr = (tr.rotations[k + 1].mul(qk_inv).log_so3() * 4.0
                        - tr.rotations[k + 2].mul(qk_inv).log_so3())
                        / (2.0 * dtr);
                    let wl = (tr.rotations[k - 1].mul(qk_inv).log_so3() * -4.0
                        + tr.rotations[k - 2].mul(qk_inv).log_so3())
                        / (2.0 * dtl);
                    interior.push((wr - wl).length());
                }
                sort_numbers(&mut interior);
                let p90 = interior[(interior.len() * 9) / 10];
                1.25 * p90
            } else {
                0.0
            };
            let dw = (dw_raw - dw_floor).max(0.0);
            if !clip.is_stylized_stepped && dw > cfg.loop_rot_vel_tol_radps {
                report.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "LOOP_SEAM_ROT".into(),
                    message: format!(
                        "loop seam angular-velocity jump on '{}': dw={:.2} deg/s (> {:.2} deg/s)",
                        tr.link_name,
                        dw.to_degrees(),
                        cfg.loop_rot_vel_tol_radps.to_degrees()
                    ),
                    time_range: Some((clip.times[n - 1], clip.times[0])),
                    links: vec![tr.link_name.clone()],
                    contact_point: None,
                });
            }
        }
    }

    // 2. Savitzky-Golay LDLJ jerk metric (intentionally stepped/hitstop clips hold poses deliberately)
    if cfg.check_ldlj && !clip.is_stylized_stepped {
        for tr in &clip.link_tracks {
            if let Some((ldlj, peak_jerk)) = compute_savitzky_golay_ldlj(&clip.times, &tr.positions)
            {
                report.max_ldlj = Some(report.max_ldlj.map_or(ldlj, |cur| cur.min(ldlj)));
                if is_jerky(ldlj, peak_jerk, cfg) {
                    report.push(LintIssue {
                        severity: LintSeverity::Warning,
                        code: "LDLJ_JERK_SPIKE".into(),
                        message: format!(
                            "unphysical jerk on '{}': LDLJ={:.2}, peak={:.1} m/s^3",
                            tr.link_name, ldlj, peak_jerk
                        ),
                        time_range: Some((clip.times[0], clip.times[n - 1])),
                        links: vec![tr.link_name.clone()],
                        contact_point: None,
                    });
                }
            }
        }
    }

    // 3. Joint limits, loop closure residuals, actuator overload
    if cfg.check_joint_limits {
        if clip.max_loop_residual_m > cfg.loop_residual_tol_m {
            report.push(LintIssue {
                severity: LintSeverity::Error,
                code: "LOOP_CLOSURE_RESIDUAL".into(),
                message: format!(
                    "closed-loop pin residual {:.6} m exceeds tolerance {:.6} m",
                    clip.max_loop_residual_m, cfg.loop_residual_tol_m
                ),
                time_range: None,
                links: Vec::new(),
                contact_point: None,
            });
        }

        for j in &rig.joints {
            let limits = JointLimits::of(j);
            if limits.is_empty() {
                continue;
            }
            // A generated or solved clip has poses and no joint curves.
            let curve = clip.joint_tracks.iter().find(|t| t.joint_id == j.id && !t.values.is_empty());
            let tol = 1e-2;
            let outside = (0..clip.num_frames()).find_map(|fi| {
                let values = match curve {
                    Some(t) if limits.ball.is_none() => vec![("value", *t.values.get(fi)?, limits.single?)],
                    _ => {
                        let pose = |l: LinkId| clip.sample_link_pose(l, clip.times[fi]).unwrap_or(rig.links[l.0].rest_world);
                        limits.measured(j, &pose(j.parent), &pose(j.child))
                    }
                };
                values.into_iter().find(|&(_, v, (lo, hi))| v < lo - tol || v > hi + tol).map(|out| (fi, out))
            });
            if let Some((fi, (what, val, (lo, hi)))) = outside {
                report.push(LintIssue {
                    severity: LintSeverity::Error,
                    code: "JOINT_LIMIT_VIOLATION".into(),
                    message: format!("joint '{}' {what} {val:.4} outside [{lo:.4}, {hi:.4}] at frame {fi}", j.name),
                    time_range: clip.times.get(fi).map(|&t| (t, t)),
                    links: vec![rig.links[j.parent.0].name.clone(), rig.links[j.child.0].name.clone()],
                    contact_point: None,
                });
            }
        }

        for (jname, peak_tau) in &clip.peak_joint_torques {
            if let Some(j) = rig.joint_by_name(jname) {
                if let Some(limit) = j.max_torque {
                    if *peak_tau > limit {
                        report.push(LintIssue {
                            severity: LintSeverity::Warning,
                            code: "ACTUATOR_OVERLOAD".into(),
                            message: format!(
                                "joint '{}' peak torque {:.2} N*m exceeds max_torque {:.2} N*m",
                                jname, peak_tau, limit
                            ),
                            time_range: None,
                            links: vec![
                                rig.links[j.parent.0].name.clone(),
                                rig.links[j.child.0].name.clone(),
                            ],
                            contact_point: None,
                        });
                    }
                }
            }
        }
    }

    report
}

/// What a joint may do, in radians or metres.
struct JointLimits {
    /// Of a hinge or a slider.
    single: Option<(f64, f64)>,
    /// Of a ball joint: the widest swing, and the twist.
    ball: Option<(Option<f64>, Option<(f64, f64)>)>,
}

impl JointLimits {
    fn of(j: &Joint) -> Self {
        match j.kind {
            JointKind::Hinge { range, .. } | JointKind::Slider { range, .. } => Self { single: range, ball: None },
            JointKind::Ball { swing_limit, twist_limit } => Self { single: None, ball: Some((swing_limit, twist_limit)) },
            JointKind::Fixed => Self { single: None, ball: None },
        }
    }

    fn is_empty(&self) -> bool {
        self.single.is_none() && matches!(self.ball, None | Some((None, None)))
    }

    /// Where the joint stands between two poses, beside each limit it has. The ball joint is measured as the
    /// solver does it, so a figure that the solver holds within its limits passes.
    fn measured(&self, j: &Joint, parent: &Transform, child: &Transform) -> Vec<(&'static str, f64, (f64, f64))> {
        let (a1, a2) = (parent.rot.rotate_vec3(j.axis_parent), child.rot.rotate_vec3(j.axis_child));
        let turn_about = |axis: Vec3| {
            let flat = |v: Vec3| (v - axis * v.dot(axis)).normalize_or_zero();
            let (r1, r2) = (flat(parent.rot.rotate_vec3(j.ref_parent)), flat(child.rot.rotate_vec3(j.ref_child)));
            r1.cross(r2).dot(axis).atan2(r1.dot(r2))
        };
        let mut out = Vec::new();
        if let Some(range) = self.single {
            let value = if matches!(j.kind, JointKind::Slider { .. }) {
                (child.transform_point(j.anchor_child) - parent.transform_point(j.anchor_parent)).dot(a1)
            } else {
                same_turn_near(turn_about(a1), range)
            };
            out.push(("value", value, range));
        }
        if let Some((swing, twist)) = self.ball {
            if let Some(widest) = swing {
                out.push(("swing", a1.dot(a2).clamp(-1.0, 1.0).acos(), (0.0, widest)));
            }
            let middle = (a1 + a2).normalize_or_zero();
            if let Some(range) = twist.filter(|_| middle.length_sq() > 0.5) {
                out.push(("twist", same_turn_near(turn_about(middle), range), range));
            }
        }
        out
    }
}

/// The angle that shows the same turn as `angle` and lies nearest to the middle of `range`.
pub(crate) fn same_turn_near(angle: f64, range: (f64, f64)) -> f64 {
    let middle = 0.5 * (range.0 + range.1);
    middle + bonedry_core::d2::wrap_angle_pi(angle - middle)
}
