//! 2D physics against the formulas in a textbook (BONEDRY-0067).

use bonedry_bind::{bind_rigid_2d, build_ragdoll_2d, PartInput2D};
use bonedry_core::{JointId, JointKind2D, LinkId, Rig2D, Shape2D, Transform2D, Vec2};
use bonedry_solve::{JointDrive2D, XpbdConfig2D, XpbdSolver2D};
use std::collections::HashMap;

const G: f64 = 9.81;
const FRAME: f64 = 1.0 / 60.0;

fn part(name: &str, shape: Shape2D, at: Vec2, is_static: bool) -> PartInput2D {
    PartInput2D {
        name: name.into(),
        mesh: None,
        colliders: vec![shape],
        rest_world: Transform2D::from_pos(at),
        z_order: 0,
        is_static,
        restitution: 0.0,
        friction: 0.5,
        density: Some(100.0),
        tags: Vec::new(),
    }
}

fn block(width: f64, height: f64) -> Shape2D {
    Shape2D::Rect { center: Vec2::ZERO, half_extents: Vec2::new(0.5 * width, 0.5 * height) }
}

/// A block of 4 kg that hangs from a fixed one by a joint of the kind given, both of them at the origin.
fn hung(kind: JointKind2D) -> (Rig2D, JointId) {
    let parts = [part("base", block(0.1, 0.1), Vec2::ZERO, true), part("load", block(0.2, 0.2), Vec2::ZERO, false)];
    let mut rig = bind_rigid_2d("rig", Some("base"), &parts, 100.0, Vec2::ZERO, None, 100.0).unwrap();
    assert!((rig.links[1].inertial.mass - 4.0).abs() < 1e-9);
    let id = rig.add_joint_world("j", LinkId(0), LinkId(1), kind, Vec2::ZERO, Vec2::Y, 0.0);
    (rig, id)
}

fn config(iterations: usize, gravity: f64) -> XpbdConfig2D {
    XpbdConfig2D {
        iterations_per_substep: iterations,
        velocity_damping: 0.0,
        angular_damping: 0.0,
        gravity: Vec2::new(0.0, -gravity),
        ..XpbdConfig2D::default()
    }
}

/// What the joint shows after each frame.
fn values(rig: &Rig2D, config: XpbdConfig2D, drives: &HashMap<JointId, JointDrive2D>, frames: usize) -> Vec<f64> {
    let mut solver = XpbdSolver2D::from_rig(rig, config);
    (0..frames).map(|_| solver.step(rig, FRAME, drives).joint_values[0]).collect()
}

fn wheel(stiffness: f64, damping: f64) -> JointKind2D {
    JointKind2D::Wheel { axis: Vec2::Y, suspension_stiffness: stiffness, suspension_damping: damping, range: None }
}

#[test]
fn a_box_rests_anywhere_on_a_long_floor_line() {
    let floor = Shape2D::EdgeChain { points: vec![Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0)], closed: false };
    let beam = Shape2D::Capsule { a: Vec2::new(-2.0, -0.05), b: Vec2::new(2.0, -0.05), radius: 0.05 };
    for (what, ground) in [("line", floor), ("capsule", beam)] {
        for x in [-1.8, -1.0, -0.3, 0.0, 0.7, 1.4] {
            for tilt in [0.0, 0.3] {
                let mut parts = [part("ground", ground.clone(), Vec2::ZERO, true), part("box", block(0.4, 0.2), Vec2::new(x, 0.35), false)];
                parts[1].rest_world = Transform2D::from_pos_angle(Vec2::new(x, 0.35), tilt);
                let rig = bind_rigid_2d("rig", Some("ground"), &parts, 100.0, Vec2::ZERO, None, 100.0).unwrap();
                let mut solver = XpbdSolver2D::from_rig(&rig, config(6, G));
                for _ in 0..150 {
                    solver.step(&rig, FRAME, &HashMap::new());
                }
                let end = solver.link_transforms()[1];
                assert!((end.pos.y - 0.1).abs() < 0.005, "{what}, x = {x}, tilt = {tilt}: at {:?}", end.pos);
                assert!(end.rot.angle().abs() < 0.02, "{what}, x = {x}, tilt = {tilt}: turned {}", end.rot.angle());
            }
        }
    }
}

#[test]
fn a_motor_reaches_its_speed_and_keeps_it() {
    for (kind, speed) in [(JointKind2D::Revolute { range: None }, 8.0), (JointKind2D::Prismatic { axis: Vec2::Y, range: None }, 0.5)] {
        let (rig, id) = hung(kind);
        let drives = HashMap::from([(id, JointDrive2D::Velocity { target_vel: speed, max_torque: 500.0 })]);
        let v = values(&rig, config(6, 0.0), &drives, 60);
        assert!((v[59] - speed).abs() < 0.02 * speed, "after a second: {}", v[59]);
        assert!((v[59] - v[58] - speed * FRAME).abs() < 1e-3 * speed);
    }
    let (rig, id) = hung(wheel(1e4, 100.0));
    let drives = HashMap::from([(id, JointDrive2D::Velocity { target_vel: 8.0, max_torque: 500.0 })]);
    let mut solver = XpbdSolver2D::from_rig(&rig, config(6, 0.0));
    for _ in 0..60 {
        solver.step(&rig, FRAME, &drives);
    }
    assert!((solver.link_angles()[1] - 8.0).abs() < 0.2, "the wheel turned {}", solver.link_angles()[1]);
}

#[test]
fn a_suspension_goes_where_it_is_driven() {
    let (rig, id) = hung(wheel(1e4, 100.0));
    let drives = HashMap::from([(id, JointDrive2D::Position { target: 0.05, compliance: 0.0 })]);
    let end = *values(&rig, config(6, G), &drives, 60).last().unwrap();
    assert!((end - 0.05).abs() < 1e-4, "{end}");
}

/// Torque = moment of inertia times angular acceleration, however often the solver goes over it.
#[test]
fn a_motor_pushes_with_its_torque_and_no_more() {
    for iterations in [1, 6, 30] {
        let (rig, id) = hung(JointKind2D::Revolute { range: None });
        let drives = HashMap::from([(id, JointDrive2D::Velocity { target_vel: 1000.0, max_torque: 0.05 })]);
        let turned = *values(&rig, config(iterations, 0.0), &drives, 60).last().unwrap();
        let expected = 0.5 * 0.05 / rig.links[1].inertial.inertia_z;
        assert!((turned - expected).abs() < 0.02 * expected, "{iterations} iterations: {turned}, not {expected}");
    }
}

/// A spring stretches by weight / stiffness, however often the solver goes over it.
#[test]
fn a_spring_is_as_stiff_as_it_says() {
    for iterations in [1, 6, 30] {
        let sag = |kind| -> f64 { *values(&hung(kind).0, config(iterations, G), &HashMap::new(), 600).last().unwrap() };
        let expected = -4.0 * G / 800.0;
        let s = sag(wheel(800.0, 60.0));
        assert!((s - expected).abs() < 1e-3, "suspension, {iterations} iterations: {s}, not {expected}");

        let mut parts = [part("base", block(0.1, 0.1), Vec2::ZERO, true), part("load", block(0.2, 0.2), Vec2::new(0.0, -0.5), false)];
        parts[0].colliders.clear();
        let mut rig = bind_rigid_2d("rig", Some("base"), &parts, 100.0, Vec2::ZERO, None, 100.0).unwrap();
        rig.links[0].is_static = true;
        let kind = JointKind2D::Spring { rest_len: 0.5, stiffness: 800.0, damping: 60.0 };
        rig.add_joint_world("j", LinkId(0), LinkId(1), kind, Vec2::ZERO, Vec2::Y, 0.0);
        rig.joints[0].anchor_child = Vec2::ZERO;
        let mut solver = XpbdSolver2D::from_rig(&rig, config(iterations, G));
        for _ in 0..600 {
            solver.step(&rig, FRAME, &HashMap::new());
        }
        let y = solver.link_transforms()[1].pos.y;
        assert!((y + 0.5 - expected).abs() < 1e-3, "spring, {iterations} iterations: {y}");
    }
}

/// The swing of a damped spring shrinks by e^(-damping * time / (2 * mass)).
#[test]
fn a_suspension_is_damped_as_it_says() {
    let highest_after = |damping: f64| {
        let v = values(&hung(wheel(800.0, damping)).0, XpbdConfig2D { substeps: 100, ..config(4, G) }, &HashMap::new(), 90);
        let sag = -4.0 * G / 800.0;
        v[60..].iter().fold(0.0, |m: f64, s| m.max((s - sag).abs())) / sag.abs()
    };
    let free = highest_after(0.0);
    assert!(free > 0.85, "{free}");
    let damped = highest_after(8.0);
    assert!(damped < 0.40 && damped > 0.25, "e^-1 a second, so 0.37 at most: {damped}");
}

/// It came down only with some settings, and flew off with others.
#[test]
fn a_ragdoll_falls_and_stays_whole() {
    let rig = build_ragdoll_2d("doll");
    for (substeps, iterations) in [(5, 3), (10, 6), (20, 6), (10, 30), (30, 2)] {
        let mut solver = XpbdSolver2D::from_rig(&rig, XpbdConfig2D { substeps, iterations_per_substep: iterations, ..XpbdConfig2D::default() });
        let torso = rig.link_id("torso").unwrap();
        solver.set_link_velocity(torso, Vec2::new(0.8, 0.2), 0.0);
        let start = solver.link_transforms()[torso.0].pos.y;
        for frame in 0..108 {
            let report = solver.step(&rig, FRAME, &HashMap::new());
            assert!(solver.link_transforms()[torso.0].pos.y < start + 0.05, "{substeps}/{iterations}: it rises in frame {frame}");
            assert!(report.max_joint_anchor_error_m < 0.01, "{substeps}/{iterations}: {} apart in frame {frame}", report.max_joint_anchor_error_m);
        }
    }
}

/// Overlapping at the start, they are eased apart.
#[test]
fn two_blocks_in_one_place_are_not_flung_apart() {
    let parts = [part("a", block(0.4, 0.4), Vec2::ZERO, true), part("b", block(0.4, 0.4), Vec2::new(0.1, 0.0), false)];
    let rig = bind_rigid_2d("rig", Some("a"), &parts, 100.0, Vec2::ZERO, None, 100.0).unwrap();
    let mut solver = XpbdSolver2D::from_rig(&rig, config(6, 0.0));
    for _ in 0..60 {
        solver.step(&rig, FRAME, &HashMap::new());
    }
    let x = solver.link_transforms()[1].pos.x;
    assert!((0.39..1.2).contains(&x), "after a second: {x}");
}

/// A slider asked to go past its end stops there, straight, and what it pushes with is no torque.
#[test]
fn a_slider_driven_past_its_end_stops_there() {
    let parts = [part("base", block(0.1, 0.1), Vec2::ZERO, true), part("load", block(0.05, 0.5), Vec2::new(0.0, 0.3), false)];
    let mut rig = bind_rigid_2d("rig", Some("base"), &parts, 100.0, Vec2::ZERO, None, 100.0).unwrap();
    let id = rig.add_joint_world("j", LinkId(0), LinkId(1), JointKind2D::Prismatic { axis: Vec2::X, range: Some((0.0, 0.3)) }, Vec2::new(0.0, 0.05), Vec2::X, 0.0);
    let drives = HashMap::from([(id, JointDrive2D::Position { target: 1.0, compliance: 0.0 })]);
    let mut solver = XpbdSolver2D::from_rig(&rig, config(6, 0.0));
    for _ in 0..30 {
        let report = solver.step(&rig, FRAME, &drives);
        assert!((report.joint_values[0] - 0.3).abs() < 1e-2, "it stands at {}", report.joint_values[0]);
        assert!(solver.link_angles()[1].abs() < 1e-2, "it turned by {}", solver.link_angles()[1]);
        assert_eq!(report.joint_torques_nm[0].1, 0.0);
    }
}

#[test]
fn a_hard_landing_is_no_torque_of_the_wheel() {
    let (rig, id) = hung(JointKind2D::Wheel { axis: Vec2::Y, suspension_stiffness: 1.0, suspension_damping: 0.0, range: Some((-0.01, 0.01)) });
    let drives = HashMap::from([(id, JointDrive2D::Velocity { target_vel: 1000.0, max_torque: 0.05 })]);
    let mut solver = XpbdSolver2D::from_rig(&rig, config(6, G));
    for _ in 0..30 {
        let torque = solver.step(&rig, FRAME, &drives).joint_torques_nm[0].1;
        assert!((torque - 0.05).abs() < 1e-6, "{torque} Nm");
    }
}
