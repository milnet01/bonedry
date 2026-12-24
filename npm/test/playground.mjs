// The web playground, run on a stand-in for the browser: every run starts clean, the exports work, and names of files
// and clips are text (BONEDRY-0077).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

const page = await readFile(new URL("../../web/index.html", import.meta.url), "utf8");
const wasmBytes = await readFile(new URL("../wasm/bonedry.wasm", import.meta.url));
const script = page.split('<script type="module">')[1].split("</script>")[0];

const downloads = [];
const markup = [];
class El {
  constructor(id = "", dataset = {}) {
    Object.assign(this, { id, dataset, style: {}, listeners: {}, children: [], value: "", textContent: "", width: 640, height: 480 });
    this.classList = { add() {}, remove() {}, toggle() {}, contains: () => false };
  }
  set innerHTML(html) { markup.push(html); this.html = html; }
  get innerHTML() { return this.html ?? ""; }
  addEventListener(kind, fn) { (this.listeners[kind] ??= []).push(fn); }
  fire(kind, event = {}) { return Promise.all((this.listeners[kind] ?? []).map((fn) => fn({ preventDefault() {}, target: this, ...event }))); }
  append(...els) { this.children.push(...els); }
  appendChild(el) { this.children.push(el); return el; }
  replaceChildren(...els) { this.children = els; }
  setAttribute() {}
  setPointerCapture() {}
  remove() {}
  click() { downloads.push(this.download); }
  getContext() { return new Proxy({}, { get: () => () => {}, set: () => true }); }
  get text() { return this.textContent + this.children.map((c) => c.text ?? String(c)).join(""); }
}
const byId = {};
const tags = [...page.matchAll(/<button class="export-btn" data-ext="([^"]+)" data-dim="([^"]+)"/g)];
const exportButtons = tags.map(([, ext, dim]) => new El("", { ext, dim }));
const viewTabs = ["png", "svg", "3d"].map((view) => new El("", { view }));
const document = Object.assign(new El("document"), {
  getElementById: (id) => (byId[id] ??= new El(id)),
  querySelectorAll: (q) => (q.startsWith("#exportBar") ? exportButtons : q.startsWith("#viewTabs") ? viewTabs : []),
  createElement: (tag) => new El(tag),
});
class PageUrl { static createObjectURL() { return "blob:"; } static revokeObjectURL() {} }
const fetchWasm = async () => ({ ok: true, arrayBuffer: async () => wasmBytes.buffer.slice(wasmBytes.byteOffset, wasmBytes.byteOffset + wasmBytes.length) });
// The script is this repository's own page; nothing from outside is run.
const later = (fn) => setTimeout(fn, 0);
new Function("document", "window", "fetch", "URL", "requestAnimationFrame", "setTimeout", script)(
  document, new El("window"), fetchWasm, PageUrl, () => 0, () => 0,
);
while (!byId.consoleEl && !byId.console?.textContent) await new Promise(later);

const run = async (code) => {
  byId.editor.value = code;
  await byId.runBtn.fire("click");
  return byId.console.textContent;
};
const result = async (code) => JSON.parse(await run(code));
const exported = async (ext) => {
  downloads.length = 0;
  await exportButtons.find((b) => b.dataset.ext === ext).fire("click");
  return [...downloads];
};

// Every button of the figure on show gives its file.
const cube = (name) => `a = assembly() | part_box("box", size=(1, 1, 1))\nr = a | rig_from_parts(root="box", name="cube", density=1000)\nc = r | animate(name="${name}", duration=0.5, fps=10) | turntable()`;
const first = await result(cube("spin"));
assert.equal(Math.round(first.total_mass_kg), 1000);
for (const b of exportButtons.filter((b) => b.dataset.dim === "3d")) {
  const files = await exported(b.dataset.ext);
  assert.ok(files.includes(`bonedry_export.${b.dataset.ext}`), `.${b.dataset.ext} gave ${JSON.stringify(files)}: ${byId.console.textContent}`);
}

// What a run leaves behind does not reach the next.
await run(`units("mm")\n${cube("small")}`);
const again = await result(cube("spin"));
assert.deepEqual(again, first, "the run before changed this one");

// The live view shows the clip, and its name is text.
await run(cube("<img src=x onerror=alert(1)>"));
await viewTabs[2].fire("click");
assert.match(byId.l3dClip.text, /<img src=x onerror=alert\(1\)> \(0\.50s\)/);

// 2D buttons, then a dropped drawing whose name is markup. It is still there in the next run.
await run('r = biped_2d("hero")\nc = r | animate(name="walk", duration=0.5, fps=10, loop=true) | walk_cycle()');
for (const b of exportButtons.filter((b) => b.dataset.dim === "2d")) {
  assert.ok((await exported(b.dataset.ext)).length > 0, `.${b.dataset.ext}: ${byId.console.textContent}`);
}
const svg = new TextEncoder().encode('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 9 9"><rect id="a" width="9" height="9" fill="red"/></svg>');
const file = { name: '"<img src=x>\\.svg', arrayBuffer: async () => svg.slice().buffer };
await byId.glbUpload.fire("change", { target: { files: [file] } });
const loaded = JSON.parse(byId.console.textContent);
assert.equal(loaded.links, 1);
assert.deepEqual(await result(byId.editor.value), loaded);

// A script that fails leaves nothing to export.
assert.match(await run("nonsense("), /./);
assert.ok(exportButtons.every((b) => b.disabled), "a failed run can still be exported");

assert.ok(markup.every((html) => !html.includes("<img")), "a name became markup");
console.log(`bonedry playground test PASS (${exportButtons.length} export buttons)`);
