import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Roots, underDir } from "./roots.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const encoder = new TextEncoder();
const decoder = new TextDecoder("utf-8");

export async function createBoneDryWasm(wasmPath) {
  const resolved = wasmPath ?? path.resolve(__dirname, "../wasm/bonedry.wasm");
  const wasmBytes = fs.readFileSync(resolved);
  const { instance } = await WebAssembly.instantiate(wasmBytes, {});
  const ex = instance.exports;
  const sid = ex.bonedry_session_new();

  function writeBytes(bytes) {
    const ptr = ex.bonedry_alloc(bytes.length);
    new Uint8Array(ex.memory.buffer, ptr, bytes.length).set(bytes);
    return { ptr, len: bytes.length };
  }

  function freeBytes(handle) {
    ex.bonedry_dealloc(handle.ptr, handle.len);
  }

  function readUtf8(ptr, len) {
    return decoder.decode(new Uint8Array(ex.memory.buffer, ptr, len));
  }

  function readCopy(ptr, len) {
    return new Uint8Array(ex.memory.buffer.slice(ptr, ptr + len));
  }

  function mountFile(virtualPath, data) {
    const pBuf = writeBytes(encoder.encode(virtualPath));
    const dBuf = writeBytes(data instanceof Uint8Array ? data : new Uint8Array(data));
    const rc = ex.bonedry_mount_file(sid, pBuf.ptr, pBuf.len, dBuf.ptr, dBuf.len);
    freeBytes(pBuf);
    freeBytes(dBuf);
    if (rc !== 0) {
      throw new Error(`bonedry_mount_file failed with code ${rc}`);
    }
  }

  /** Take a mounted file away, so that a later script does not find it. */
  function unmountFile(virtualPath) {
    const pBuf = writeBytes(encoder.encode(virtualPath));
    ex.bonedry_mount_file(sid, pBuf.ptr, pBuf.len, 0, 0);
    freeBytes(pBuf);
  }

  /**
   * Automatically mount any local files referenced by `load`/`load_svg`/`load_anim`/`load_bvh`/`policy_*` in BoneDry-Pipe code.
   * Throws on a reference outside `roots`, whether or not the file exists. Returns the names it mounted.
   * `given` holds the names the caller mounted itself; a file on disk does not replace those.
   */
  function autoMountFromCode(code, baseDir = process.cwd(), roots = new Roots(), given = []) {
    const re =
      /\b(?:(?:load|load_svg|load_anim|load_bvh|policy_rollout|policy_blend)\s*\(\s*"([^"]+)"|(?:path|policy)\s*=\s*"([^"]+)")/g;
    const found = [];
    let m;
    while ((m = re.exec(code)) !== null) {
      const refPath = m[1] || m[2];
      // load_svg also takes the drawing itself instead of a path.
      if (!refPath || refPath === "-" || refPath.trimStart().startsWith("<svg")) continue;
      // The engine finds a file by its bare name too.
      if (given.includes(refPath) || given.includes(path.basename(refPath))) continue;
      const candidates = [...new Set([baseDir, process.cwd()].map((dir) => underDir(dir, refPath)))].map((p) =>
        roots.resolve(p, "input file")
      );
      const diskPath = candidates.find((p) => fs.existsSync(p));
      if (diskPath) found.push([refPath, diskPath]);
    }
    // Mounted only once every reference has passed, so a refused script mounts nothing.
    for (const [refPath, diskPath] of found) mountFile(refPath, fs.readFileSync(diskPath));
    return found.map(([refPath]) => refPath);
  }

  function callJson(reqObj) {
    const payload = encoder.encode(JSON.stringify(reqObj));
    const reqBuf = writeBytes(payload);
    const respLen = ex.bonedry_call_json(sid, reqBuf.ptr, reqBuf.len);
    freeBytes(reqBuf);

    const respPtr = ex.bonedry_response_ptr(sid);
    const resp = JSON.parse(readUtf8(respPtr, respLen));

    const artCount = ex.bonedry_artifact_count(sid);
    const artifacts = [];
    for (let i = 0; i < artCount; i++) {
      const pPtr = ex.bonedry_artifact_path_ptr(sid, i);
      const pLen = ex.bonedry_artifact_path_len(sid, i);
      const dPtr = ex.bonedry_artifact_data_ptr(sid, i);
      const dLen = ex.bonedry_artifact_data_len(sid, i);
      artifacts.push({
        path: readUtf8(pPtr, pLen),
        bytes: readCopy(dPtr, dLen),
      });
    }
    return { resp, artifacts };
  }

  /** Write artifacts to disk. Every path is checked against `roots` first, so one refused path writes nothing. */
  function writeArtifactsToDisk(artifacts, baseDir = process.cwd(), roots = new Roots()) {
    const targets = artifacts.map((art) => roots.resolve(underDir(baseDir, art.path), "output path"));
    for (const target of targets) fs.mkdirSync(path.dirname(target), { recursive: true });
    artifacts.forEach((art, i) => fs.writeFileSync(targets[i], art.bytes));
  }

  return {
    mountFile,
    unmountFile,
    autoMountFromCode,
    callJson,
    writeArtifactsToDisk,
  };
}

/** One-shot helper for evaluating a BoneDry-Pipe script in Node.js / ESM. */
export async function evalPipe(code, options = {}) {
  const { strict = false, denyWarnings = false, out = [], files = {}, wasmPath } = options;
  const rt = await createBoneDryWasm(wasmPath);
  for (const [k, v] of Object.entries(files)) {
    rt.mountFile(k, v);
  }
  rt.autoMountFromCode(code, process.cwd(), new Roots(), Object.keys(files));
  const { resp, artifacts } = rt.callJson({
    cmd: "eval",
    code,
    strict,
    deny_warnings: denyWarnings,
    out,
  });
  if (!resp.ok) {
    throw new Error(resp.error || "BoneDry eval failed");
  }
  return { result: resp.result, artifacts };
}
