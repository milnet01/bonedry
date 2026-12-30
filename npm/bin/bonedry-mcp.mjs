#!/usr/bin/env node
import fs from "node:fs";
import readline from "node:readline";
import { parseRootArgs } from "../lib/roots.mjs";
import { createBoneDryWasm } from "../lib/runtime.mjs";

const PKG_VERSION = JSON.parse(
  fs.readFileSync(new URL("../package.json", import.meta.url), "utf8")
).version;

let roots;
try {
  roots = parseRootArgs(process.argv.slice(2));
} catch (e) {
  console.error(`mcp: ${e.message}`);
  process.exit(2);
}

const rt = await createBoneDryWasm();

/** Every output path a tool call names. The engine ignores export's `paths` beside `out`; it is checked all the same. */
function namedOutputs({ out, paths, path }) {
  return [out, paths, [path]].filter(Array.isArray).flat().filter((p) => typeof p === "string");
}

/** Run one tools/call and write its files. Throws when a file is refused, or cannot be read or written. */
function callTool(params) {
  const args = params.arguments ?? {};
  for (const p of namedOutputs(args)) roots.resolve(p, "output path");
  const mounted = params.name === "eval" && typeof args.code === "string" ? rt.autoMountFromCode(args.code, process.cwd(), roots) : [];
  let resp, artifacts;
  try {
    ({ resp, artifacts } = rt.callJson({ cmd: "mcp_tool", params }));
  } finally {
    // The files belong to this call: the next one reads the disk again.
    mounted.forEach(rt.unmountFile);
  }
  if (!resp.ok) throw new Error(resp.error);
  if (resp.result.isError) return resp.result;
  try {
    rt.writeArtifactsToDisk(artifacts, process.cwd(), roots);
  } catch (e) {
    // The engine has already kept this eval; the native server drops one whose files were not written.
    if (params.name === "eval") {
      rt.callJson({ cmd: "mcp_tool", params: { name: "tx", arguments: { action: "undo" } } });
    }
    throw e;
  }
  return resp.result;
}

const rl = readline.createInterface({ input: process.stdin, crlfDelay: Infinity });

rl.on("line", (line) => {
  const trimmed = line.trim();
  if (!trimmed) return;
  let req;
  try {
    req = JSON.parse(trimmed);
  } catch (e) {
    process.stdout.write(
      JSON.stringify({ jsonrpc: "2.0", id: null, error: { code: -32700, message: String(e) } }) + "\n"
    );
    return;
  }

  if (req === null) return; // Valid JSON, but no request; the native server ignores it too.
  const id = req.id;
  const method = req.method ?? "";
  const params = req.params ?? {};

  if (method === "notifications/initialized") return;

  let response;
  if (method === "initialize") {
    response = {
      jsonrpc: "2.0",
      id,
      result: {
        protocolVersion: "2024-11-05",
        capabilities: { tools: {} },
        serverInfo: { name: "bonedry-wasm", version: PKG_VERSION },
      },
    };
  } else if (method === "tools/list") {
    const { resp } = rt.callJson({ cmd: "tools_list" });
    response = { jsonrpc: "2.0", id, result: resp.result };
  } else if (method === "tools/call") {
    try {
      response = { jsonrpc: "2.0", id, result: callTool(params) };
    } catch (e) {
      response = { jsonrpc: "2.0", id, error: { code: -32000, message: e.message } };
    }
  } else {
    response = { jsonrpc: "2.0", id, error: { code: -32601, message: `unknown method '${method}'` } };
  }

  if (id !== undefined) {
    process.stdout.write(JSON.stringify(response) + "\n");
  }
});
