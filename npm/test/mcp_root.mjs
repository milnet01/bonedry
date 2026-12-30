// `bonedry-mcp --root DIR` keeps every file the server reads or writes inside DIR.
import assert from "node:assert/strict";
import { spawnSync } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";

const SERVER = fileURLToPath(new URL("../bin/bonedry-mcp.mjs", import.meta.url));
const RIG = 'rig = tree_rig("oak", res=12)\nclip = rig | animate(name="a", duration=0.5, fps=10, loop=true) | wind_sway(speed=5)';
const BVH = `HIERARCHY
ROOT Hips
{
  OFFSET 0 0 0
  CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation
  End Site
  {
    OFFSET 0 10 0
  }
}
MOTION
Frames: 2
Frame Time: 0.0333333
0 90 0 0 0 0
0 90 1 0 0 0
`;

const base = fs.realpathSync(fs.mkdtempSync(path.join(os.tmpdir(), "bonedry-npm-root-")));
process.on("exit", () => fs.rmSync(base, { recursive: true, force: true }));
const root = path.join(base, "root");
const outside = path.join(base, "outside");
fs.mkdirSync(root);
fs.mkdirSync(outside);

/** Run the server in `root` with `args`, send the tool calls, return its exit code and replies. */
function mcp(args, calls) {
  const input = calls
    .map((params, id) => JSON.stringify({ jsonrpc: "2.0", id, method: "tools/call", params }) + "\n")
    .join("");
  const run = spawnSync(process.execPath, [SERVER, ...args], { cwd: root, input, encoding: "utf8" });
  const replies = run.stdout.split("\n").filter(Boolean).map((l) => JSON.parse(l));
  return { code: run.status, stderr: run.stderr, replies };
}

const evalCall = (code, out = []) => ({ name: "eval", arguments: { code, out } });
const exportCall = (args) => ({ name: "export", arguments: args });

/** The error text of a reply, or undefined for a success. A failure is a JSON-RPC error or a result with isError. */
const errorOf = (reply) =>
  reply.error?.message ?? (reply.result?.isError ? reply.result.content[0].text : undefined);

function assertFailed(reply, what) {
  assert.ok(reply, `${what}: no reply`);
  assert.ok(errorOf(reply), `${what}: expected an error, got ${JSON.stringify(reply)}`);
}

function assertRefused(reply, what) {
  assertFailed(reply, what);
  assert.ok(errorOf(reply).includes("outside the allowed --root"), `${what}: refused for another reason: ${errorOf(reply)}`);
}

function assertOk(reply, what) {
  assert.ok(reply?.result && errorOf(reply) === undefined, `${what}: ${JSON.stringify(reply)}`);
}

const tests = {
  "a bad option exits 2"() {
    for (const args of [["--root"], ["--root", ""], ["--root="], ["--root", path.join(base, "missing")], ["--rot", root]]) {
      const { code, stderr } = mcp(args, []);
      assert.equal(code, 2, `${JSON.stringify(args)} must exit 2, got ${code}: ${stderr}`);
    }
  },

  "writes stay inside the root, and one bad path stops them all"() {
    const { replies } = mcp(["--root", root], [
      evalCall(RIG, ["in.glb"]),
      evalCall(RIG, ["mixed.glb", path.join(outside, "abs.glb")]),
      evalCall(RIG, ["../rel.glb"]),
      exportCall({ out: ["both.glb"], paths: [path.join(outside, "paths.glb")] }),
      exportCall({ path: path.join(outside, "path.glb") }),
      evalCall(`${RIG}\nexport("rig", "clip", out=["script.glb", "../outside/script.glb"])\n`),
      evalCall(RIG, ["missing/../dotdot.glb"]),
      evalCall(RIG, ["../root-other/sibling.glb"]),
    ]);
    assertOk(replies[0], "a path inside the root");
    assertRefused(replies[1], "eval out, absolute");
    assertRefused(replies[2], "eval out, ../");
    assertRefused(replies[3], "export paths beside out");
    assertRefused(replies[4], "export path");
    assertRefused(replies[5], "the script's own export()");
    assertRefused(replies[6], ".. after a missing folder");
    assertRefused(replies[7], "a sibling folder whose name starts with the root's");
    assert.deepEqual(fs.readdirSync(root).filter((f) => f.endsWith(".glb")), ["in.glb"]);
    assert.deepEqual(fs.readdirSync(outside), []);
    assert.equal(fs.existsSync(path.join(base, "rel.glb")), false);
  },

  "both spellings of --root work, and every folder given is allowed"() {
    const second = path.join(base, "second");
    fs.mkdirSync(second);
    const { replies } = mcp([`--root=${root}`, "--root", second], [
      evalCall(RIG, ["two.glb", path.join(second, "two.glb")]),
      evalCall(RIG, [path.join(outside, "two.glb")]),
    ]);
    assertOk(replies[0], "a write to each root");
    assert.ok(fs.existsSync(path.join(root, "two.glb")) && fs.existsSync(path.join(second, "two.glb")));
    assertRefused(replies[1], "a write to neither root");
  },

  "a refused script export() leaves the session as it was"() {
    const inspect = { name: "inspect", arguments: {} };
    const refused = evalCall(`${RIG.replace("oak", "elm")}\nexport("rig", "clip", out=["../outside/x.glb"])\n`);
    const { replies } = mcp(["--root", root], [refused, exportCall({ path: "after.glb" }), evalCall(RIG), inspect, refused, inspect]);
    assertRefused(replies[0], "script export() in an empty session");
    assertFailed(replies[1], "exporting the refused eval's rig");
    assertRefused(replies[4], "script export() after a good eval");
    assert.deepEqual(replies[5].result, replies[3].result, "the earlier rig must still be the session's");
  },

  "a symlink inside the root cannot lead outside"() {
    fs.symlinkSync(outside, path.join(root, "link"));
    fs.symlinkSync(path.join(outside, "dangling.glb"), path.join(root, "dangling.glb"));
    const { replies } = mcp(["--root", root], [
      evalCall(RIG, ["link/x.glb"]),
      evalCall(RIG, ["dangling.glb"]),
      // On paper this is root/y.glb; on disk it is next to outside/.
      evalCall(RIG, ["link/../y.glb"]),
    ]);
    replies.forEach((r, i) => assertRefused(r, `symlink case ${i}`));
    if (process.platform === "linux") {
      // Node reads the first folder's name as the second's, so the resolved path would open the link.
      fs.mkdirSync(Buffer.concat([Buffer.from(path.join(root, "d")), Buffer.of(0xff)]));
      fs.symlinkSync(Buffer.of(0x64, 0xff), path.join(root, "odd"));
      fs.symlinkSync(outside, path.join(root, "d\u{FFFD}"));
      assertRefused(mcp(["--root", root], [evalCall(RIG, ["odd/x.glb"])]).replies[0], "a name that is not UTF-8");
    }
    assert.deepEqual(fs.readdirSync(outside), []);
    assert.equal(fs.existsSync(path.join(base, "y.glb")), false);
    assert.equal(fs.existsSync(path.join(root, "y.glb")), false);
  },

  "a script cannot read a file outside the root"() {
    fs.writeFileSync(path.join(root, "in.bvh"), BVH);
    fs.writeFileSync(path.join(outside, "out.bvh"), BVH);
    const { replies } = mcp(["--root", root], [
      evalCall('clip = load_bvh("in.bvh")'),
      evalCall(`clip = load_bvh("${path.join(outside, "out.bvh")}")`),
      evalCall('clip = load_bvh("link/out.bvh")'),
      evalCall(`clip = load_bvh("${path.join(outside, "missing.bvh")}")`),
    ]);
    assertOk(replies[0], "a read inside the root");
    for (const i of [1, 2, 3]) assertRefused(replies[i], `read case ${i}`);
    fs.rmSync(path.join(outside, "out.bvh"));
  },

  "a file of an earlier call is not found again"() {
    fs.writeFileSync(path.join(root, "in.bvh"), BVH);
    const { replies } = mcp(["--root", root], [evalCall('clip = load_bvh("in.bvh")'), evalCall('clip = load_bvh("sub/in.bvh")')]);
    assertOk(replies[0], "the file that is there");
    assertFailed(replies[1], "a file of the same name in a folder that has none");
  },

  "an inline drawing is not taken for a path"() {
    const svg = "<svg viewBox='0 0 10 10'><g id='torso'><path d='M0 0L4 0L4 8L0 8Z'/></g></svg>";
    const elsewhere = path.join(base, "second");
    const { replies } = mcp(["--root", elsewhere], [evalCall(`art = load_svg("${svg}", ppu=100)`)]);
    assertOk(replies[0], "inline SVG with the working folder outside the root");
  },

  "without --root, '..' after a symlink is followed as the disk reads it"() {
    const { replies } = mcp([], [evalCall(RIG, ["link/../disk.glb"])]);
    assertOk(replies[0], "no root");
    assert.ok(fs.existsSync(path.join(base, "disk.glb")), "written next to the link's target");
    assert.equal(fs.existsSync(path.join(root, "disk.glb")), false, "not where the path reads on paper");
  },

  "a failed call writes nothing and the server lives on"() {
    fs.writeFileSync(path.join(root, "file"), "");
    const { replies } = mcp([], [
      evalCall(`${RIG}\nexport("rig", "clip", out=["half.glb"])\nx = no_such_op()\n`),
      evalCall(RIG, ["part.glb", "file/x.glb"]),
      { name: "inspect", arguments: {} },
    ]);
    assertFailed(replies[0], "a script with an unknown operation");
    assert.equal(fs.existsSync(path.join(root, "half.glb")), false);
    assertFailed(replies[1], "a write below a file");
    assert.equal(fs.existsSync(path.join(root, "part.glb")), false, "one impossible folder stops the whole call");
    assertOk(replies[2], "the call after a failed write");
  },

  "a line holding null is ignored"() {
    const input = 'null\n{"id":1,"method":"tools/list"}\n';
    const run = spawnSync(process.execPath, [SERVER], { input, encoding: "utf8" });
    assert.equal(run.status, 0, run.stderr);
    assert.equal(JSON.parse(run.stdout).id, 1);
  },
};

let failed = 0;
for (const [name, run] of Object.entries(tests)) {
  try {
    run();
    console.log(`ok   ${name}`);
  } catch (e) {
    failed++;
    console.error(`FAIL ${name}\n     ${e.message}`);
  }
}
if (failed) process.exit(1);
console.log(`bonedry-mcp --root test PASS (${Object.keys(tests).length} cases)`);
