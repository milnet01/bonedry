#!/usr/bin/env python3
"""The benchmark graders and export checkers accept good files and reject broken ones.

    uv run --python 3.12 --with pygltflib --with trimesh --with tiktoken \\
        --with numpy --with scipy python -m unittest bench/test_graders.py

Cases that use real exports are skipped when no `bonedry` program is found.
"""
import contextlib
import io
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import types
import unittest
import zlib
from pathlib import Path
from unittest import mock

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "bench"))
import grade_ablation  # noqa: E402
import oracle  # noqa: E402
import verify_external  # noqa: E402
import verify_iso9283  # noqa: E402

BUILT = ROOT / "target" / "release" / "bonedry"
BONEDRY = str(BUILT) if BUILT.is_file() else shutil.which("bonedry")
FRAMES = 61
TIMES = np.linspace(0.0, 2.0, FRAMES)
STILL = (0.0, 0.0, 0.0, 1.0)


def box(size):
    """Vertices and outward triangles of a box centred on its node."""
    v = np.array([[x, y, z] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]) * size
    f = [0, 1, 3, 0, 3, 2, 4, 6, 7, 4, 7, 5, 0, 4, 5, 0, 5, 1, 2, 3, 7, 2, 7, 6, 0, 2, 6, 0, 6, 4, 1, 5, 7, 1, 7, 3]
    return v, np.array(f)


def write_glb(path, nodes, times=TIMES, skin_weights=None):
    """Write a flat glTF scene from Z-up data.

    Each node is a dict: name, size, optional scale, and either `pos`/`quat` for a
    static node or `poses`, a list of (position, xyzw) for every time.
    `skin_weights` adds a skin over all nodes, one mesh primitive per weight row.
    """
    blob, views, accs = bytearray(), [], []

    def acc(data, ctype, kind):
        arr = np.asarray(data, dtype={5126: "<f4", 5125: "<u4", 5121: "u1"}[ctype])
        while len(blob) % 4:
            blob.append(0)
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": arr.nbytes})
        blob.extend(arr.tobytes())
        accs.append({"bufferView": len(views) - 1, "componentType": ctype, "count": len(arr), "type": kind})
        return len(accs) - 1

    def yup(v):
        v = np.asarray(v, dtype=float).reshape(-1, 3)
        return np.column_stack([v[:, 0], v[:, 2], -v[:, 1]])

    def yq(q):
        q = np.asarray(q, dtype=float).reshape(-1, 4)
        return np.column_stack([q[:, 0], q[:, 2], -q[:, 1], q[:, 3]])

    doc = {"asset": {"version": "2.0"}, "nodes": [], "meshes": []}
    samplers, channels = [], []
    t_acc = acc(times, 5126, "SCALAR")
    for i, n in enumerate(nodes):
        v, f = box(n["size"])
        prim = {"attributes": {"POSITION": acc(yup(v), 5126, "VEC3")}, "indices": acc(f, 5125, "SCALAR")}
        doc["meshes"].append({"primitives": [prim]})
        poses = n.get("poses")
        pos, quat = poses[0] if poses else (n["pos"], n.get("quat", STILL))
        node = {"name": n["name"], "mesh": i, "translation": yup(pos)[0].tolist(), "rotation": yq(quat)[0].tolist()}
        if "scale" in n:
            s = n["scale"]
            node["scale"] = [s[0], s[2], s[1]]
        doc["nodes"].append(node)
        if poses:
            for k, (which, kind, conv) in enumerate((("translation", "VEC3", yup), ("rotation", "VEC4", yq))):
                samplers.append({"input": t_acc, "output": acc(conv([p[k] for p in poses]), 5126, kind)})
                channels.append({"sampler": len(samplers) - 1, "target": {"node": i, "path": which}})
    doc["animations"] = [{"samplers": samplers, "channels": channels}]
    if skin_weights is not None:
        joints = list(range(len(nodes)))
        doc["skins"] = [{"joints": joints, "inverseBindMatrices": acc([np.eye(4).ravel()] * len(joints), 5126, "MAT4")}]
        prims = []
        for row in skin_weights:
            v, f = box((0.1, 0.1, 0.1))
            attrs = {
                "POSITION": acc(v, 5126, "VEC3"),
                "JOINTS_0": acc([[0, 1, 2, 3]] * len(v), 5121, "VEC4"),
                "WEIGHTS_0": acc([row] * len(v), 5126, "VEC4"),
            }
            prims.append({"attributes": attrs, "indices": acc(f, 5125, "SCALAR")})
        doc["meshes"].append({"primitives": prims})
        doc["nodes"].append({"name": "body", "mesh": len(doc["meshes"]) - 1, "skin": 0})
    doc.update(bufferViews=views, accessors=accs, buffers=[{"byteLength": len(blob)}])
    text = json.dumps(doc).encode()
    text += b" " * (-len(text) % 4)
    blob.extend(b"\0" * (-len(blob) % 4))
    path.write_bytes(
        b"glTF" + struct.pack("<II", 2, 28 + len(text) + len(blob))
        + struct.pack("<II", len(text), 0x4E4F534A) + text
        + struct.pack("<II", len(blob), 0x004E4942) + bytes(blob)
    )
    return path


def about_y(angle):
    return Rotation.from_euler("y", angle).as_quat()


def about_z(angle):
    return Rotation.from_euler("z", angle).as_quat()


# ── T1: four-bar ──────────────────────────────────────────────────────────
A, D = np.array([0.0, 0.0, 0.04]), np.array([0.24, 0.0, 0.04])


def four_bar(theta):
    """(crank, coupler, rocker) poses at crank angle theta."""
    b = A + Rotation.from_euler("y", theta).apply([0.0, 0.0, 0.10])
    bd = D - b
    dist = np.linalg.norm(bd)
    along = (0.26**2 - 0.20**2 + dist**2) / (2 * dist)
    height = math.sqrt(0.26**2 - along**2)
    unit = bd / dist
    c = b + along * unit + height * np.array([-unit[2], 0.0, unit[0]])
    tilt = math.atan2(-(c - b)[2], (c - b)[0])
    swing = math.atan2((c - D)[0], (c - D)[2])
    return (
        ((A + b) / 2, about_y(theta)),
        ((b + c) / 2, about_y(tilt)),
        ((D + c) / 2, about_y(swing)),
    )


def four_bar_nodes(links, ground=None):
    g = {"name": "ground", "size": (0.32, 0.04, 0.04), "pos": (0.12, 0.0, 0.02)}
    if ground:
        g["poses"] = ground
    sizes = {"crank": (0.025, 0.025, 0.10), "coupler": (0.26, 0.025, 0.025), "rocker": (0.025, 0.025, 0.20)}
    return [g] + [{"name": n, "size": s, "poses": [frame[k] for frame in links]} for k, (n, s) in enumerate(sizes.items())]


TURN = [four_bar(2 * math.pi * k / (FRAMES - 1)) for k in range(FRAMES)]


def welded_turn():
    """The three links spinning about the crank pivot as one rigid piece."""
    frames = []
    for k in range(FRAMES):
        r = Rotation.from_euler("y", 2 * math.pi * k / (FRAMES - 1))
        frames.append([(A + r.apply(p - A), (r * Rotation.from_quat(q)).as_quat()) for p, q in TURN[0]])
    return frames


# ── T3: arm ───────────────────────────────────────────────────────────────
WAYPOINTS = [(0.30, 0.0, 0.32), (0.24, 0.16, 0.40), (0.28, -0.14, 0.26)]


def arm_frames(q):
    """(shoulder, elbow, wrist) poses and the tip for yaw, elbow and wrist angles."""
    yaw = Rotation.from_euler("z", q[0])
    r1 = yaw * Rotation.from_euler("y", q[1])
    r2 = r1 * Rotation.from_euler("y", q[2])
    e0 = np.array([0.0, 0.0, 0.30])
    w0 = e0 + r1.apply([0.24, 0.0, 0.0])
    links = (
        (np.array([0.0, 0.0, 0.18]), yaw.as_quat()),
        (e0 + r1.apply([0.12, 0.0, 0.0]), r1.as_quat()),
        (w0 + r2.apply([0.07, 0.0, 0.0]), r2.as_quat()),
    )
    return links, w0 + r2.apply([0.14, 0.0, 0.0])


def solve(wp):
    return least_squares(lambda q: arm_frames(q)[1] - np.array(wp), [0.0, -0.5, 1.0]).x


def arm_path(order=(0, 1, 2, 0), jump=False):
    keys = [solve(WAYPOINTS[i]) for i in order]
    frames = []
    for k in range(FRAMES):
        leg = min(2, k * 3 // (FRAMES - 1))
        u = k * 3 / (FRAMES - 1) - leg
        if jump:
            u = math.floor(u + 0.5)
        frames.append(arm_frames((1 - u) * keys[leg] + u * keys[leg + 1])[0])
    return frames


def arm_nodes(frames, shift=None):
    """`shift` moves the named link and everything above it off its joint."""
    base = {"name": "base", "size": (0.20, 0.20, 0.06), "pos": (0.0, 0.0, 0.03)}
    sizes = {"shoulder": (0.06, 0.06, 0.24), "elbow": (0.24, 0.05, 0.05), "wrist": (0.14, 0.04, 0.04)}
    names = list(sizes)
    out = [base]
    for k, n in enumerate(names):
        off = np.array([0.0, 0.0, 0.02]) if shift and k >= names.index(shift) else 0.0
        out.append({"name": n, "size": sizes[n], "poses": [(f[k][0] + off, f[k][1]) for f in frames]})
    return out


# ── T4: swept arm ─────────────────────────────────────────────────────────
def sweep_nodes(end_deg, size, scale):
    poses = []
    for k in range(FRAMES):
        r = Rotation.from_euler("z", math.radians(end_deg) * k / (FRAMES - 1))
        poses.append((np.array([0.0, 0.0, 0.10]) + r.apply([0.15, 0.0, 0.0]), r.as_quat()))
    return [
        {"name": "base", "size": (0.14, 0.14, 0.06), "pos": (0.0, 0.0, 0.03)},
        {"name": "arm", "size": size, "scale": scale, "poses": poses},
        {"name": "post", "size": (0.06, 0.06, 0.28), "pos": (0.20, 0.16, 0.14)},
    ]


class Files(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = Path(self._tmp.name)
        self.addCleanup(self._tmp.cleanup)

    def glb(self, nodes, **kw):
        return write_glb(self.tmp / "out.glb", nodes, **kw)

    def text(self, name, body):
        p = self.tmp / name
        p.write_text(body)
        return p

    def export(self, script, *names, extra=()):
        if not BONEDRY:
            self.skipTest("bonedry is not installed")
        outs = [self.tmp / n for n in names]
        cmd = ["nice", BONEDRY, "eval", str(ROOT / script), *extra]
        for o in outs:
            cmd += ["--out", str(o)]
        subprocess.run(cmd, cwd=ROOT, check=True, capture_output=True)
        return outs


class GraderT1(Files):
    def grade(self, nodes):
        return oracle.grade_t1_four_bar(self.glb(nodes))

    def test_good_linkage_passes(self):
        self.assertTrue(self.grade(four_bar_nodes(TURN))["pass"])

    def test_welded_linkage_fails(self):
        self.assertFalse(self.grade(four_bar_nodes(welded_turn()))["pass"])

    def test_tipping_ground_fails(self):
        tip = [((0.12, 0.0, 0.02), Rotation.from_euler("x", 0.3 * math.sin(2 * math.pi * k / 60)).as_quat()) for k in range(FRAMES)]
        self.assertFalse(self.grade(four_bar_nodes(TURN, ground=tip))["pass"])

    def test_crank_rocking_back_and_forth_fails(self):
        frames = [four_bar(math.radians(170) * (1 - abs(1 - k / 30))) for k in range(FRAMES)]
        self.assertFalse(self.grade(four_bar_nodes(frames))["pass"])

    def test_link_without_mesh_reaching_its_pins_fails(self):
        nodes = four_bar_nodes(TURN)
        nodes[2]["size"] = (0.02, 0.02, 0.02)
        self.assertFalse(self.grade(nodes)["pass"])

    def test_real_export_passes(self):
        glb, = self.export("examples/four_bar.bd", "out.glb")
        self.assertTrue(oracle.grade_t1_four_bar(glb)["pass"])


class GraderT3Joints(Files):
    def grade(self, nodes):
        return oracle.grade_t3_ik_arm(self.glb(nodes))

    def test_good_arm_passes(self):
        res = self.grade(arm_nodes(arm_path()))
        self.assertTrue(res["pass"], res)

    def test_elbow_off_its_shoulder_fails(self):
        self.assertFalse(self.grade(arm_nodes(arm_path(), shift="elbow"))["pass"])

    def test_shoulder_off_its_base_fails(self):
        self.assertFalse(self.grade(arm_nodes(arm_path(), shift="shoulder"))["pass"])

    def test_real_export_passes(self):
        glb, = self.export("examples/ik_robot_arm.bd", "out.glb")
        res = oracle.grade_t3_ik_arm(glb)
        self.assertTrue(res["pass"], res)


class GraderT4(Files):
    def grade(self, nodes):
        return oracle.grade_t4_swept_collision_safe(self.glb(nodes))

    def test_scaled_arm_clear_of_the_post_passes(self):
        res = self.grade(sweep_nodes(-60, (1.0, 1.0, 1.0), (0.30, 0.04, 0.04)))
        self.assertTrue(res["pass"], res)

    def test_scaled_arm_through_the_post_fails(self):
        res = self.grade(sweep_nodes(60, (0.03, 0.004, 0.004), (10, 10, 10)))
        self.assertTrue(res["collided"], res)

    def test_real_export_passes(self):
        glb, = self.export("bench/baselines/bonedry_t4_swept.bd", "out.glb")
        self.assertTrue(oracle.grade_t4_swept_collision_safe(glb)["pass"])


class ExportText(Files):
    def xml(self, root, body):
        return verify_external.verify_xml_file(self.text("x.xml", body), root)

    def test_empty_documents_fail(self):
        for root in ("mujoco", "robot", "svg"):
            self.assertTrue(self.xml(root, f"<{root}/>"), root)

    def test_small_good_documents_pass(self):
        self.assertEqual(self.xml("mujoco", '<mujoco><worldbody><body name="a" pos="0 0 0"><joint name="j"/></body></worldbody><actuator><position joint="j"/></actuator></mujoco>'), [])
        self.assertEqual(self.xml("robot", '<robot><link name="a"/><link name="b"/><joint name="j"><parent link="a"/><child link="b"/></joint></robot>'), [])
        self.assertEqual(self.xml("svg", '<svg xmlns="http://www.w3.org/2000/svg"><g><path d="M0 0L1 1"/></g></svg>'), [])

    def test_broken_references_and_numbers_fail(self):
        self.assertTrue(self.xml("robot", '<robot><link name="a"/><joint name="j"><parent link="a"/><child link="gone"/></joint></robot>'))
        self.assertTrue(self.xml("mujoco", '<mujoco><worldbody><body name="a"/></worldbody><actuator><position joint="gone"/></actuator></mujoco>'))
        self.assertTrue(self.xml("mujoco", '<mujoco><worldbody><body name="a" pos="0 nan 0"/></worldbody></mujoco>'))
        self.assertTrue(self.xml("svg", '<svg><line x1="0" y1="-inf" x2="1" y2="1"/></svg>'))

    def test_empty_spine_fails(self):
        p = self.text("x.spine.json", '{"skeleton":{},"bones":[],"slots":[],"skins":[],"animations":{}}')
        self.assertTrue(verify_external.verify_spine_json(p))

    def test_real_exports_pass(self):
        mjcf, urdf = self.export("examples/ik_robot_arm.bd", "a.mjcf", "a.urdf")
        self.assertEqual(verify_external.verify_xml_file(mjcf, "mujoco"), [])
        self.assertEqual(verify_external.verify_xml_file(urdf, "robot"), [])
        spine, svg = self.export("examples/gamedev_2d_duel_pair.bd", "a.spine.json", "a.svg")
        self.assertEqual(verify_external.verify_spine_json(spine), [])
        self.assertEqual(verify_external.verify_xml_file(svg, "svg"), [])


class Iso9283(unittest.TestCase):
    """compare_engine and check_iso_poses on a two-link stand-in engine."""

    def test_failed_cargo_test_with_json_stops_verification(self):
        def run(cmd, **kwargs):
            self.assertEqual(cmd[1], "test", "continued after failed cargo test")
            Path(kwargs["env"]["BONEDRY_ISO9283_OUT"]).write_text("{}")
            return subprocess.CompletedProcess(cmd, 101)

        stderr = io.StringIO()
        with (
            tempfile.TemporaryDirectory() as tmp,
            mock.patch.object(tempfile, "mkdtemp", return_value=tmp),
            mock.patch.object(sys, "argv", ["verify_iso9283"]),
            mock.patch.object(subprocess, "run", run),
            contextlib.redirect_stderr(stderr),
        ):
            self.assertNotEqual(verify_iso9283.main(), 0)
        self.assertIn("cargo test failed", stderr.getvalue())

    def run_engine(self, label="mujoco/mjcf", root_shift=0.0, moved=None):
        sample = lambda tag, x: {
            "tag": tag, "q": [x], "tip": [x + 1.0, 0.0, 0.0], "jac_cols": ["j"], "jac": [[1.0], [0.0], [0.0]], "w": 1.0,
            "links": {n: {"pos": [p, 0.0, 0.0], "quat_wxyz": [1.0, 0.0, 0.0, 0.0]} for n, p in (("root", 0.0), ("arm", x))},
        }
        exp = {
            "root_link": "root", "effector": {"link": "arm", "local_tip": [1.0, 0.0, 0.0]},
            "kinematic_samples": [sample("rest", 0.0), sample("moved", 0.5)],
        }

        class Engine:
            def set_q(self, q):
                self.x = q[0]

            def link_pose(self, link):
                x = self.x if link == "arm" else 0.0
                if moved is not None and link == "arm" and self.x:
                    x = moved
                return np.eye(3), np.array([x + root_shift, 0.0, 0.0])

            def point_jac(self, link, p, cols):
                return np.array([[1.0], [0.0], [0.0]])

        engine = Engine()
        engine.label = label
        return verify_iso9283.compare_engine(engine, exp, True)

    def test_good_engine_passes(self):
        res = self.run_engine()
        self.assertTrue(res["fk_pass"] and res["uncalibrated_pass"], res)

    def test_shifted_mjcf_root_fails_uncalibrated(self):
        self.assertFalse(self.run_engine(root_shift=1.0)["uncalibrated_pass"])

    def test_nan_position_fails_fk(self):
        self.assertFalse(self.run_engine(moved=math.nan)["fk_pass"])

    def pose(self, ap=None, rp=None, failures=0):
        attained = [[0.001, 0.0, 0.0], [0.003, 0.0, 0.0], [0.002, 0.0, 0.0]]
        stats = {"commanded": [0.0, 0.0, 0.0], "ap_p_m": 0.002 if ap is None else ap,
                 "rp_l_m": (0.002 / 3 + math.sqrt(1 / 3) * 0.003) if rp is None else rp}
        return {"pose": "P1", "stats": stats, "attained": attained, "ik_failures": failures, "cycles": 3}

    def test_iso_statistics_are_recomputed(self):
        self.assertEqual(verify_iso9283.check_iso_poses([self.pose()]), [])
        self.assertTrue(verify_iso9283.check_iso_poses([self.pose(ap=0.0)]))
        self.assertTrue(verify_iso9283.check_iso_poses([self.pose(rp=0.0)]))
        self.assertTrue(verify_iso9283.check_iso_poses([self.pose(failures=1)]))


class GraderT2(Files):
    def nodes(self, arm_turns=True):
        def spin(x, z, ratio, size, name, turns=True):
            poses = [((x, 0.0, z), about_z(ratio * 2 * math.pi * k / 60) if turns else STILL) for k in range(FRAMES)]
            return {"name": name, "size": size, "poses": poses}

        return [
            {"name": "base", "size": (0.2, 0.1, 0.02), "pos": (0.04, 0.0, 0.01)},
            spin(0.0, 0.044, 1.0, (0.1, 0.1, 0.02), "drive_gear"),
            spin(0.0885, 0.044, -2.0, (0.05, 0.05, 0.02), "pinion_gear"),
            spin(0.0885, 0.07, -2.0, (0.08, 0.02, 0.02), "output_arm", arm_turns),
        ]

    def urdf(self, swap_gears=False):
        fixture = oracle.trimesh.load(ROOT / "bench" / "fixtures" / "forma_gearbox.glb")
        masses = {name: abs(g.volume) * 7850.0 for name, g in fixture.geometry.items()}
        if swap_gears:
            masses["drive_gear"], masses["pinion_gear"] = masses["pinion_gear"], masses["drive_gear"]
        links = "".join(
            f'<link name="{name}"><inertial><mass value="{mass}"/></inertial></link>'
            for name, mass in masses.items()
        )
        return self.text("out.urdf", f"<robot>{links}</robot>")

    def test_good_gearbox_passes(self):
        res = oracle.grade_t2_forma_gearbox(self.glb(self.nodes()), self.urdf())
        self.assertTrue(res["pass"], res)

    def test_drive_axis_drift_fails(self):
        nodes = self.nodes()
        poses = nodes[1]["poses"]
        poses[30] = ((0.003, 0.0, 0.044), poses[30][1])
        res = oracle.grade_t2_forma_gearbox(self.glb(nodes), self.urdf())
        self.assertFalse(res["pass"], "accepted 3 mm drive shaft drift")
        self.assertAlmostEqual(res["drive_axis_drift_m"], 0.003)

    def test_a_place_that_is_no_number_fails(self):
        nodes = self.nodes()
        poses = nodes[1]["poses"]
        poses[30] = ((float("nan"), 0.0, 0.044), poses[30][1])
        try:
            res = oracle.grade_t2_forma_gearbox(self.glb(nodes), self.urdf())
        except (ValueError, np.linalg.LinAlgError):
            return
        self.assertFalse(res["pass"], "accepted a drive gear that is nowhere")

    def test_swapped_gear_masses_fail(self):
        res = oracle.grade_t2_forma_gearbox(self.glb(self.nodes()), self.urdf(swap_gears=True))
        self.assertFalse(res["pass"], "accepted swapped drive and pinion masses")

    def test_arm_that_does_not_turn_fails(self):
        res = oracle.grade_t2_forma_gearbox(self.glb(self.nodes(arm_turns=False)), self.urdf())
        self.assertFalse(res["pass"], res)

    def test_no_urdf_fails(self):
        self.assertFalse(oracle.grade_t2_forma_gearbox(self.glb(self.nodes()))["pass"])

    def test_real_export_passes(self):
        glb, urdf = self.export(
            "bench/baselines/bonedry_t2_gearbox.bd", "out.glb", "out.urdf",
            extra=("--in", "bench/fixtures/forma_gearbox.glb"),
        )
        res = oracle.grade_t2_forma_gearbox(glb, urdf)
        self.assertTrue(res["pass"], res)


class GraderT3Path(Files):
    def passes(self, frames):
        return oracle.grade_t3_ik_arm(self.glb(arm_nodes(frames)))["pass"]

    def test_waypoints_pass_in_either_order(self):
        self.assertTrue(self.passes(arm_path(order=(0, 2, 1, 0))))

    def test_start_away_from_the_first_waypoint_fails(self):
        self.assertFalse(self.passes(arm_path(order=(1, 2, 0, 1))))

    def test_jumps_between_waypoints_fail(self):
        self.assertFalse(self.passes(arm_path(jump=True)))


class GraderT5(Files):
    GOOD = (0.25, 0.25, 0.25, 0.25)

    def grade(self, *rows):
        nodes = [
            {
                "name": f"j{i}", "size": (0.02, 0.02, 0.02),
                "poses": [((i * 0.1, 0.0, 0.1 * math.sin(math.pi * k / 60)), STILL) for k in range(FRAMES)],
            }
            for i in range(10)
        ]
        return oracle.grade_t5_biped_skin(self.glb(nodes, skin_weights=list(rows)))

    def test_good_skin_passes(self):
        res = self.grade(self.GOOD, self.GOOD)
        self.assertTrue(res["pass"], res)

    def test_one_bad_primitive_fails(self):
        self.assertFalse(self.grade(self.GOOD, (0.5, 0.0, 0.0, 0.0))["pass"])
        self.assertFalse(self.grade((math.nan, 0.0, 0.0, 0.0), self.GOOD)["pass"])


class ExternalJudge(Files):
    def test_png_chunks_and_pixels(self):
        def chunk(kind, data):
            return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

        sig = b"\x89PNG\r\n\x1a\n"
        header = struct.pack(">IIBBBBB", 1, 1, 8, 6, 0, 0, 0)
        start = sig + chunk(b"IHDR", header)
        pixels = zlib.compress(bytes(5))
        data = chunk(b"IDAT", pixels[:3]) + chunk(b"IDAT", pixels[3:])
        end = chunk(b"IEND", b"")
        png = start + data + end
        path = self.tmp / "out.png"
        path.write_bytes(png)
        self.assertEqual(verify_external.verify_png(path), [])
        for fault, raw in {
            "truncated IEND": png[:-1],
            "bad CRC": png[:-1] + b"\0",
            "missing IHDR": sig + data + end,
            "missing IDAT": start + end,
            "trailing bytes": png + b"x",
            "short row": start + chunk(b"IDAT", zlib.compress(bytes(4))) + end,
            "broken stream": start + chunk(b"IDAT", pixels[:-1]) + end,
            "interlaced": sig + chunk(b"IHDR", header[:-1] + b"\1") + data + end,
        }.items():
            with self.subTest(fault=fault):
                path.write_bytes(raw)
                self.assertTrue(verify_external.verify_png(path), f"accepted PNG with {fault}")

    def test_missing_animation_or_skin_fails(self):
        glb = self.glb(arm_nodes(arm_path()))
        self.assertEqual(verify_external.verify_glb_deep(glb, (1, 0)), [])
        self.assertTrue(verify_external.verify_glb_deep(glb, (2, 0)))
        self.assertTrue(verify_external.verify_glb_deep(glb, (1, 1)))

    def test_every_3d_example_states_its_counts(self):
        stems = {Path(e).stem for e in verify_external.EXAMPLES_3D}
        self.assertEqual(set(verify_external.EXPECTED_GLB), stems)

    def test_only_places_on_a_texture_may_have_no_data(self):
        def without_data(attribute, more=0):
            raw = self.glb(arm_nodes(arm_path()), skin_weights=[[1, 0, 0, 0]]).read_bytes()
            size = struct.unpack_from("<I", raw, 12)[0]
            doc = json.loads(raw[20 : 20 + size])
            prim = doc["meshes"][-1]["primitives"][0]["attributes"]
            count = doc["accessors"][prim["POSITION"]]["count"]
            doc["accessors"].append({"componentType": 5126, "type": "VEC3" if attribute == "POSITION" else "VEC2", "count": count + more})
            prim[attribute] = len(doc["accessors"]) - 1
            text = json.dumps(doc).encode()
            text += b" " * (-len(text) % 4)
            glb = self.tmp / "x.glb"
            head = struct.pack("<II", 2, len(raw) - size + len(text)) + struct.pack("<II", len(text), 0x4E4F534A)
            glb.write_bytes(b"glTF" + head + text + raw[20 + size :])
            return verify_external.verify_glb_deep(glb, (1, 1))

        self.assertEqual(without_data("TEXCOORD_0"), [])
        self.assertIn("places on a texture", without_data("TEXCOORD_0", more=1)[0])
        for attribute in ("POSITION", "WEIGHTS_0", "JOINTS_0"):
            self.assertIn("bad bufferView", without_data(attribute)[0])

    def test_real_exports_have_the_stated_counts(self):
        for stem in ("biped_walk", "gamedev_3d_quadruped_gallop", "gamedev_3d_duel_pair"):
            glb, = self.export(f"examples/{stem}.bd", f"{stem}.glb")
            self.assertEqual(verify_external.verify_glb_deep(glb, verify_external.EXPECTED_GLB[stem]), [])

    def test_infinity_in_usd_fails(self):
        for value in ("(inf, 0, 0)", "(0, -inf, 0)", "(0, 0, nan)"):
            p = self.text("x.usda", f'#usda 1.0\ndef Mesh "m" {{\n point3f[] points = [{value}]\n}}\n')
            self.assertTrue(verify_external.verify_usda(p), value)

    def test_the_word_in_a_name_passes(self):
        p = self.text("x.usda", '#usda 1.0\n# inf\ndef Xform "inf" {\n}\n')
        self.assertEqual(verify_external.verify_usda(p), [])

    def test_blender_is_found_on_the_path(self):
        fake = self.text("blender", "#!/bin/sh\n")
        fake.chmod(0o755)
        with mock.patch.dict(os.environ, {"PATH": str(self.tmp)}):
            os.environ.pop("BLENDER", None)
            self.assertEqual(verify_external.find_blender(), fake)


class Ablation(Files):
    def setUp(self):
        super().setUp()
        (self.tmp / "bench" / "results").mkdir(parents=True)
        (self.tmp / "bench" / "fixtures").mkdir()
        self.text("bench/fixtures/part.txt", "part")
        self.out = self.tmp / "bench" / "results" / "llm_ablation.json"
        encoder = types.SimpleNamespace(get_encoding=lambda _: types.SimpleNamespace(encode=str.split))
        for patch in (
            mock.patch.object(grade_ablation, "ROOT", self.tmp),
            mock.patch.object(grade_ablation, "MODELS", ["m"]),
            mock.patch.object(grade_ablation, "TASKS", ["T1", "T3"]),
            mock.patch.object(grade_ablation, "CONDS", ["python_blender"]),
            mock.patch.dict(sys.modules, {"tiktoken": encoder}),
        ):
            patch.start()
            self.addCleanup(patch.stop)

    def trial(self, task, script, cond="python_blender", ext="py"):
        d = self.tmp / ".bench_ablation" / f"m__{task}__{cond}"
        d.mkdir(parents=True)
        (d / f"turn_1.{ext}").write_text(script)
        return d

    def run_main(self):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return grade_ablation.main()

    def test_stale_trial_is_ignored(self):
        stale = self.tmp / "old" / "trial"
        stale.mkdir(parents=True)
        with mock.patch.object(grade_ablation, "Path", return_value=stale.parent):
            expected = self.tmp / ".bench_ablation" / "trial"
            self.assertEqual(grade_ablation.find_trial_dir("trial"), expected, "selected stale trial")

    def test_missing_trial_is_recorded_as_missing(self):
        self.trial("T1", "pass\n")
        self.assertNotEqual(self.run_main(), 0)
        res = json.loads(self.out.read_text())
        missing = res["trials"][1]
        self.assertEqual((missing["status"], missing["pass_at_1"], missing["pass_at_3"]), ("missing", None, None))
        total = res["summary"]["overall"]["python_blender"]
        self.assertEqual((total["n"], total["missing"]), (1, 1))

    def test_no_trials_at_all_writes_nothing(self):
        self.assertNotEqual(self.run_main(), 0)
        self.assertFalse(self.out.exists())

    def test_scripts_run_outside_the_repository(self):
        self.trial("T1", "open('left_behind', 'w').write(open('bench/fixtures/part.txt').read())\n")
        self.trial("T3", "pass\n")
        self.assertEqual(self.run_main(), 0)
        self.assertFalse((self.tmp / "left_behind").exists())
        self.assertEqual(json.loads(self.out.read_text())["trials"][0]["turns"][0]["exit_code"], 0)

    def test_missing_blender_stops_before_grading(self):
        self.trial("T1", "import bpy\n")
        with mock.patch.object(grade_ablation, "BLENDER", str(self.tmp / "none")):
            self.assertNotEqual(self.run_main(), 0)
        self.assertFalse(self.out.exists())

    def test_oracle_without_its_packages_stops_the_run(self):
        self.text("bench/oracle.py", "import package_that_is_not_there\n")
        glb = self.text("out.glb", "x")
        with self.assertRaises(SystemExit):
            grade_ablation.run_oracle("T1", glb)

    def test_a_hanging_bonedry_script_fails_its_turn(self):
        d = self.trial("T1", "x\n", cond="bonedry", ext="bd")
        hang = subprocess.TimeoutExpired("bonedry", 60)
        with mock.patch.object(grade_ablation.subprocess, "run", side_effect=hang):
            turn = grade_ablation.eval_turn(d, "T1", "bonedry", 1)
        self.assertEqual((turn["passed"], turn["exit_code"]), (False, 124))


if __name__ == "__main__":
    unittest.main()
