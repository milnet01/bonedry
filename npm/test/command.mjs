// The command line, run as a user runs it: through a pipe.
import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { fileURLToPath } from "node:url";

const CLI = fileURLToPath(new URL("../bin/bonedry.mjs", import.meta.url));

/** Runs the command; `read` is given its output pipe. */
function run(args, read) {
  return new Promise((resolve) => {
    const child = spawn(process.execPath, [CLI, ...args], { stdio: ["ignore", "pipe", "pipe"] });
    const err = [];
    child.stderr.on("data", (b) => err.push(b));
    const out = read(child.stdout);
    child.on("close", (code) => resolve({ code, out, err: Buffer.concat(err).toString() }));
  });
}

/** Lets the pipe fill up before it reads, as a busy program does. */
function slowly(pipe) {
  const got = [];
  pipe.on("data", (b) => got.push(b)).pause();
  setTimeout(() => pipe.resume(), 1500);
  return got;
}

// Far more than a pipe holds.
const big = 'tree_rig("oak", res=48) | animate(name="sway", duration=20.0, fps=60, loop=true) | wind_sway(speed=5.5, gust_hz=0.5)';

{
  const { code, out, err } = await run(["eval", "--out", "-", "-e", big], slowly);
  const glb = Buffer.concat(out);
  assert.equal(code, 0, err);
  assert.equal(glb.subarray(0, 4).toString("ascii"), "glTF");
  const whole = glb.readUInt32LE(8);
  assert.ok(whole > 300_000, `the model is too small to test this: ${whole} bytes`);
  assert.equal(glb.length, whole, "the model was cut short");
  assert.ok(err.includes('"links"'), "the summary goes to stderr");
  console.log(`ok   a slow reader gets all ${whole} bytes`);
}

{
  // `bonedry ... | head`: the reader stops early, which is no fault of the command.
  const { code, err } = await run(["eval", "--out", "-", "-e", big], (pipe) => {
    pipe.once("data", () => pipe.destroy());
  });
  assert.equal(code, 0, err);
  assert.ok(!err.includes("EPIPE"), err);
  assert.ok(err.includes('"links"'), "the summary still goes to stderr");
  console.log("ok   a reader that stops early is no error");
}

{
  // The same with the error text: the failure must still show in the exit code.
  const child = spawn(process.execPath, [CLI, "eval", "-e", "nonsense"], { stdio: ["ignore", "pipe", "pipe"] });
  child.stderr.destroy();
  const code = await new Promise((resolve) => child.on("close", resolve));
  assert.equal(code, 1);
  console.log("ok   a failure nobody reads is still a failure");
}

{
  // Nobody reads the summary: the model must still arrive whole.
  const child = spawn(process.execPath, [CLI, "eval", "--out", "-", "-e", big], { stdio: ["ignore", "pipe", "pipe"] });
  child.stderr.destroy();
  const out = slowly(child.stdout);
  const code = await new Promise((resolve) => child.on("close", resolve));
  const glb = Buffer.concat(out);
  assert.equal(code, 0);
  assert.equal(glb.length, glb.readUInt32LE(8), "the model was cut short");
  console.log("ok   closing one pipe leaves the other whole");
}

console.log("bonedry command test PASS (4 cases)");
