use bonedry_core::{
    xml_escape,
    EqualityConstraint, ExportArtifact, ExportContext, ExporterAddon, Joint, JointId, JointKind, LinkId, PistonSpec,
    RigGraph, Transform, Vec3,
};
use std::collections::HashMap;
use std::fmt::Write;

/// Shortest round-trip decimal for `x`: the parser reads back the exact same f64.
fn fmt_f(x: f64) -> String {
    if x == 0.0 {
        "0".into()
    } else {
        format!("{x}")
    }
}

fn fmt_vec3(v: Vec3) -> String {
    format!("{} {} {}", fmt_f(v.x), fmt_f(v.y), fmt_f(v.z))
}

fn fmt_quat_wxyz(q: bonedry_core::Quat) -> String {
    let q = q.normalize();
    format!("{} {} {} {}", fmt_f(q.w), fmt_f(q.x), fmt_f(q.y), fmt_f(q.z))
}

/// Emit a complete MuJoCo MJCF `.xml` from BoneDry's canonical Z-up MJCF-superset `RigGraph`.
pub fn emit_mjcf_xml(rig: &RigGraph) -> String {
    // A piston drawn in 2D has no halves, only two ends that stay between two distances: a tendon with limits.
    let (halved, bare): (Vec<&PistonSpec>, Vec<&PistonSpec>) = rig.pistons.iter().partition(|p| p.has_halves());
    let mut xml = String::with_capacity(4096);
    let _ = writeln!(xml, "<mujoco model=\"{}\">", xml_escape(&rig.name));
    let _ = writeln!(xml, "  <compiler angle=\"radian\" coordinate=\"local\" inertiafromgeom=\"false\"/>");
    let _ = writeln!(xml, "  <option timestep=\"0.002\" integrator=\"implicitfast\"/>");

    // Assets: inline vertex/face mesh data (or box geom proxy)
    let _ = writeln!(xml, "  <asset>");
    for link in &rig.links {
        if let Some(ref mesh) = link.mesh {
            let verts: Vec<String> = mesh
                .positions
                .iter()
                .map(|p| format!("{:.5} {:.5} {:.5}", p.x, p.y, p.z))
                .collect();
            let faces: Vec<String> = mesh
                .indices
                .iter()
                .map(|t| format!("{} {} {}", t[0], t[1], t[2]))
                .collect();
            let _ = writeln!(
                xml,
                "    <mesh name=\"mesh_{}\" vertex=\"{}\" face=\"{}\"/>",
                xml_escape(&link.name),
                verts.join(" "),
                faces.join(" ")
            );
        }
        for (hi, hull) in link.collision_hulls.iter().enumerate() {
            let verts: Vec<String> = hull
                .positions
                .iter()
                .map(|p| format!("{:.5} {:.5} {:.5}", p.x, p.y, p.z))
                .collect();
            let faces: Vec<String> = hull
                .indices
                .iter()
                .map(|t| format!("{} {} {}", t[0], t[1], t[2]))
                .collect();
            let _ = writeln!(
                xml,
                "    <mesh name=\"ucx_{}_{:02}\" vertex=\"{}\" face=\"{}\"/>",
                xml_escape(&link.name),
                hi,
                verts.join(" "),
                faces.join(" ")
            );
        }
    }
    let _ = writeln!(xml, "  </asset>");

    // Build spanning tree adjacency for nested <body> emission
    let (tree_joints, loop_joints) = rig.partition_spanning_tree();
    let mut children_map: HashMap<LinkId, Vec<(LinkId, String)>> = HashMap::new();
    for jid in &tree_joints {
        let j = &rig.joints[jid.0];
        children_map.entry(j.parent).or_default().push((j.child, joint_xml(j)));
    }
    // A piston's cylinder turns about its mount and its rod slides in the cylinder; the rod's far end is pinned below.
    for p in &halved {
        let [base, target, cyl, rod] = [p.base_link, p.target_link, p.cylinder_link, p.rod_link].map(|l| rig.links[l.0].rest_world);
        let from = base.transform_point(p.base_anchor);
        let along = target.transform_point(p.target_anchor) - from;
        let name = xml_escape(&p.name);
        let mount = format!("<joint name=\"{name}_mount\" type=\"ball\" pos=\"{}\" damping=\"0.01\"/>", fmt_vec3(cyl.inverse_rigid().transform_point(from)));
        let slide = format!(
            "<joint name=\"{name}_slide\" type=\"slide\" axis=\"{}\" limited=\"true\" range=\"{} {}\"/>",
            fmt_vec3(if along.length() > 1e-9 { rod.rot.conjugate().rotate_vec3(along.normalize_or_zero()) } else { Vec3::Z }),
            fmt_f(p.stroke_range.0 - along.length()),
            fmt_f(p.stroke_range.1 - along.length())
        );
        children_map.entry(p.base_link).or_default().push((p.cylinder_link, mount));
        children_map.entry(p.cylinder_link).or_default().push((p.rod_link, slide));
    }
    // What no joint holds stands where it rests, as the root does, unless a constraint can move it.
    let mut held = vec![false; rig.links.len()];
    children_map.values().flatten().for_each(|c| held[c.0 .0] = true);
    let mut pulled = vec![false; rig.links.len()];
    for eq in &rig.equalities {
        if let EqualityConstraint::Connect { link_a, link_b, .. } | EqualityConstraint::Weld { link_a, link_b, .. } = eq {
            (pulled[link_a.0], pulled[link_b.0]) = (true, true);
        }
    }
    loop_joints.iter().map(|j| &rig.joints[j.0]).for_each(|j| (pulled[j.parent.0], pulled[j.child.0]) = (true, true));
    rig.tendons.iter().flat_map(|t| &t.via_sites).for_each(|s| pulled[s.0 .0] = true);
    rig.pistons.iter().for_each(|p| (pulled[p.base_link.0], pulled[p.target_link.0]) = (true, true));

    let _ = writeln!(xml, "  <worldbody>");
    for l in rig.links.iter().filter(|l| !held[l.id.0]) {
        let free = pulled[l.id.0] && !l.is_static && l.id != rig.root;
        emit_bodies(&mut xml, rig, l.id, if free { "<freejoint/>" } else { "" }, &children_map);
    }
    let _ = writeln!(xml, "  </worldbody>");

    // Equality constraints: closed-loop joints + Connect/Weld + GearCouple
    // MuJoCo refuses a file that names a joint it does not hold; a loop joint is a <connect>, a fixed one is nothing.
    let drivable = |j: JointId| tree_joints.contains(&j) && matches!(rig.joints[j.0].kind, JointKind::Hinge { .. } | JointKind::Slider { .. });
    let left_out = |what: &str, name: &str, why: &str| format!("    <!-- {what} '{}' left out: {} -->", xml_escape(name).replace('-', "_"), xml_escape(why).replace("--", "__"));
    let has_eq = !loop_joints.is_empty() || !rig.equalities.is_empty() || !halved.is_empty();
    if has_eq {
        let _ = writeln!(xml, "  <equality>");
        for jid in &loop_joints {
            let j = &rig.joints[jid.0];
            let la = &rig.links[j.parent.0].name;
            let lb = &rig.links[j.child.0].name;
            let _ = writeln!(
                xml,
                "    <connect name=\"{}\" body1=\"{}\" body2=\"{}\" anchor=\"{}\"/>",
                xml_escape(&j.name),
                xml_escape(la),
                xml_escape(lb),
                fmt_vec3(j.anchor_parent)
            );
        }
        for p in &halved {
            let pin = rig.links[p.target_link.0].rest_world.transform_point(p.target_anchor);
            let _ = writeln!(
                xml,
                "    <connect name=\"{}\" body1=\"{}\" body2=\"{}\" anchor=\"{}\"/>",
                xml_escape(&p.name),
                xml_escape(&rig.links[p.rod_link.0].name),
                xml_escape(&rig.links[p.target_link.0].name),
                fmt_vec3(rig.links[p.rod_link.0].rest_world.inverse_rigid().transform_point(pin))
            );
        }
        for eq in &rig.equalities {
            match eq {
                EqualityConstraint::GearCouple { name, master_joint, slave_joint, .. } if !drivable(*master_joint) || !drivable(*slave_joint) => {
                    let _ = writeln!(xml, "{}", left_out("gear", name, "one of its joints is fixed, a ball or closes a loop"));
                }
                EqualityConstraint::Connect { name, link_a, anchor_a, link_b, .. } => {
                    let _ = writeln!(
                        xml,
                        "    <connect name=\"{}\" body1=\"{}\" body2=\"{}\" anchor=\"{}\"/>",
                        xml_escape(name),
                        xml_escape(&rig.links[link_a.0].name),
                        xml_escape(&rig.links[link_b.0].name),
                        fmt_vec3(*anchor_a)
                    );
                }
                EqualityConstraint::Weld { name, link_a, link_b, .. } => {
                    let _ = writeln!(
                        xml,
                        "    <weld name=\"{}\" body1=\"{}\" body2=\"{}\"/>",
                        xml_escape(name),
                        xml_escape(&rig.links[link_a.0].name),
                        xml_escape(&rig.links[link_b.0].name)
                    );
                }
                EqualityConstraint::GearCouple {
                    name,
                    master_joint,
                    slave_joint,
                    ratio,
                    phase_offset,
                    ..
                } => {
                    let mj = &rig.joints[master_joint.0].name;
                    let sj = &rig.joints[slave_joint.0].name;
                    // MuJoCo joint equality: q1 = polycoef[0] + polycoef[1] * q2
                    let _ = writeln!(
                        xml,
                        "    <joint name=\"{}\" joint1=\"{}\" joint2=\"{}\" polycoef=\"{:.6} {:.6} 0 0 0\"/>",
                        xml_escape(name),
                        xml_escape(sj),
                        xml_escape(mj),
                        phase_offset,
                        ratio
                    );
                }
            }
        }
        let _ = writeln!(xml, "  </equality>");
    }

    // Tendons
    if !rig.tendons.is_empty() || !bare.is_empty() {
        let _ = writeln!(xml, "  <tendon>");
        let mut spatial = |name: &str, about: &str, via: &[(LinkId, Vec3)]| {
            let name = xml_escape(name);
            let _ = writeln!(xml, "    <spatial name=\"{name}\" {about}>");
            for (idx, (lid, _)) in via.iter().enumerate() {
                let _ = writeln!(xml, "      <site site=\"{name}_site_{}_{idx}\"/>", xml_escape(&rig.links[lid.0].name));
            }
            let _ = writeln!(xml, "    </spatial>");
        };
        for td in rig.tendons.iter().filter(|td| td.via_sites.len() >= 2) {
            spatial(&td.name, &format!("stiffness=\"{:.4}\" damping=\"{:.4}\"", td.stiffness, td.damping), &td.via_sites);
        }
        for p in &bare {
            spatial(&p.name, &format!("limited=\"true\" range=\"{} {}\"", fmt_f(p.stroke_range.0), fmt_f(p.stroke_range.1)), &piston_ends(p));
        }
        for td in rig.tendons.iter().filter(|td| td.via_sites.len() < 2) {
            let _ = writeln!(xml, "{}", left_out("tendon", &td.name, "it needs two points"));
        }
        let _ = writeln!(xml, "  </tendon>");
    }

    // Actuators
    let _ = writeln!(xml, "  <actuator>");
    if !rig.actuators.is_empty() {
        for act in &rig.actuators {
            let jname = &rig.joints[act.joint.0].name;
            if !drivable(act.joint) {
                let _ = writeln!(xml, "{}", left_out("motor", &act.name, &format!("joint '{jname}' is fixed, a ball or closes a loop")));
                continue;
            }
            let ctrl = act
                .ctrl_range
                .map(|(lo, hi)| format!(" ctrlrange=\"{:.6} {:.6}\"", lo, hi))
                .unwrap_or_default();
            let _ = writeln!(
                xml,
                "    <position name=\"{}\" joint=\"{}\" kp=\"{:.3}\" gear=\"{:.4}\"{}/>",
                xml_escape(&act.name),
                xml_escape(jname),
                act.kp,
                act.gear,
                ctrl
            );
        }
    } else {
        for j in &rig.joints {
            if drivable(j.id) {
                let _ = writeln!(
                    xml,
                    "    <motor name=\"act_{}\" joint=\"{}\" gear=\"1\"/>",
                    xml_escape(&j.name),
                    xml_escape(&j.name)
                );
            }
        }
    }
    let _ = writeln!(xml, "  </actuator>");

    // Parent/child & explicit contact exclusions
    if !rig.contact_excludes.is_empty() {
        let _ = writeln!(xml, "  <contact>");
        for &(a, b) in &rig.contact_excludes {
            let _ = writeln!(
                xml,
                "    <exclude body1=\"{}\" body2=\"{}\"/>",
                xml_escape(&rig.links[a.0].name),
                xml_escape(&rig.links[b.0].name)
            );
        }
        let _ = writeln!(xml, "  </contact>");
    }

    let _ = writeln!(xml, "</mujoco>");
    xml
}

/// The element that lets a body move in its parent; empty for a fixed joint.
fn joint_xml(j: &Joint) -> String {
    let limits = |range: Option<(f64, f64)>| range.map(|(lo, hi)| format!(" limited=\"true\" range=\"{} {}\"", fmt_f(lo), fmt_f(hi))).unwrap_or_default();
    let (kind, lim) = match j.kind {
        JointKind::Fixed => return String::new(),
        JointKind::Hinge { range, .. } => ("hinge", limits(range)),
        JointKind::Slider { range, .. } => ("slide", limits(range)),
        JointKind::Ball { swing_limit, .. } => ("ball", swing_limit.map(|s| format!(" limited=\"true\" range=\"0 {s:.6}\"")).unwrap_or_default()),
    };
    let axis = if kind == "ball" { String::new() } else { format!(" axis=\"{}\"", fmt_vec3(j.axis_child)) };
    let arm = if j.armature > 0.0 { format!(" armature=\"{:.6}\"", j.armature) } else { String::new() };
    format!("<joint name=\"{}\" type=\"{kind}\" pos=\"{}\"{axis}{lim} damping=\"{:.4}\"{arm}/>", xml_escape(&j.name), fmt_vec3(j.anchor_child), j.damping)
}

fn piston_ends(p: &PistonSpec) -> [(LinkId, Vec3); 2] {
    [(p.base_link, p.base_anchor), (p.target_link, p.target_anchor)]
}

/// The start and the end of a body, waiting to be written.
enum Step<'a> {
    Open { link: LinkId, joint: &'a str, parent_world: Transform, depth: usize },
    Close { depth: usize },
}

/// As far as the lines are indented: a skeleton may be thousands of bones deep.
fn indent(depth: usize) -> String {
    "  ".repeat(depth.min(40))
}

/// The body of `first` with all that hangs from it.
fn emit_bodies(xml: &mut String, rig: &RigGraph, first: LinkId, joint: &str, children_map: &HashMap<LinkId, Vec<(LinkId, String)>>) {
    let mut todo = vec![Step::Open { link: first, joint, parent_world: Transform::IDENTITY, depth: 2 }];
    while let Some(step) = todo.pop() {
        match step {
            Step::Close { depth } => {
                let _ = writeln!(xml, "{}</body>", indent(depth));
            }
            Step::Open { link, joint, parent_world, depth } => {
                emit_body_start(xml, rig, link, joint, &parent_world, &indent(depth));
                todo.push(Step::Close { depth });
                let children = children_map.get(&link).into_iter().flatten().rev();
                todo.extend(children.map(|(child, joint)| Step::Open { link: *child, joint, parent_world: rig.links[link.0].rest_world, depth: depth + 1 }));
            }
        }
    }
}

fn emit_body_start(xml: &mut String, rig: &RigGraph, link_id: LinkId, joint: &str, parent_world: &Transform, ind: &str) {
    let link = &rig.links[link_id.0];
    let local_tf = parent_world.inverse_rigid().compose(&link.rest_world);

    let _ = writeln!(
        xml,
        "{ind}<body name=\"{}\" pos=\"{}\" quat=\"{}\">",
        xml_escape(&link.name),
        fmt_vec3(local_tf.pos),
        fmt_quat_wxyz(local_tf.rot)
    );

    let mp = &link.inertial;
    let _ = writeln!(
        xml,
        "{ind}  <inertial pos=\"{}\" quat=\"{}\" mass=\"{:.6}\" diaginertia=\"{}\"/>",
        fmt_vec3(mp.com_local),
        fmt_quat_wxyz(mp.principal_quat),
        mp.mass.max(1e-6),
        fmt_vec3(mp.diag_inertia)
    );

    if !joint.is_empty() {
        let _ = writeln!(xml, "{ind}  {joint}");
    }

    if let Some(ref mesh) = link.mesh {
        let c = mesh.material.base_color;
        if link.collision_hulls.is_empty() {
            let _ = writeln!(
                xml,
                "{ind}  <geom name=\"geom_{}\" type=\"mesh\" mesh=\"mesh_{}\" rgba=\"{:.3} {:.3} {:.3} {:.3}\"/>",
                xml_escape(&link.name),
                xml_escape(&link.name),
                c[0], c[1], c[2], c[3]
            );
        } else {
            // Visual-only mesh geom; collision delegated to per-part convex UCX_* hulls
            let _ = writeln!(
                xml,
                "{ind}  <geom name=\"geom_{}\" type=\"mesh\" mesh=\"mesh_{}\" contype=\"0\" conaffinity=\"0\" group=\"1\" rgba=\"{:.3} {:.3} {:.3} {:.3}\"/>",
                xml_escape(&link.name),
                xml_escape(&link.name),
                c[0], c[1], c[2], c[3]
            );
            for hi in 0..link.collision_hulls.len() {
                let _ = writeln!(
                    xml,
                    "{ind}  <geom name=\"col_{}_{:02}\" type=\"mesh\" mesh=\"ucx_{}_{:02}\" group=\"3\" rgba=\"0.200 0.800 0.250 0.250\"/>",
                    xml_escape(&link.name),
                    hi,
                    xml_escape(&link.name),
                    hi
                );
            }
        }
    }

    // Emit tendon via sites attached to this link
    let mut sites = |name: &str, via: &[(LinkId, Vec3)]| {
        for (idx, (_, at)) in via.iter().enumerate().filter(|(_, s)| s.0 == link_id) {
            let _ = writeln!(xml, "{ind}  <site name=\"{}_site_{}_{idx}\" pos=\"{}\" size=\"0.005\"/>", xml_escape(name), xml_escape(&link.name), fmt_vec3(*at));
        }
    };
    rig.tendons.iter().for_each(|td| sites(&td.name, &td.via_sites));
    rig.pistons.iter().filter(|p| !p.has_halves()).for_each(|p| sites(&p.name, &piston_ends(p)));
}

pub struct MjcfExporter;

impl ExporterAddon for MjcfExporter {
    fn id(&self) -> &str {
        "robotics.mjcf"
    }

    fn extensions(&self) -> &[&str] {
        &[".mjcf", ".xml"]
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let xml = emit_mjcf_xml(ctx.rig);
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes: xml.into_bytes(),
            mime: "application/xml".into(),
        }])
    }
}
