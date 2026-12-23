// `bonedry-mcp --root DIR`: every file the server reads or writes must resolve inside one of
// the given folders. The same rules as the native server's crates/bonedry-cli/src/roots.rs.
//
// A path is resolved, then opened by that resolved name, so a folder swapped for a symlink
// between the two can escape. Exploiting that needs a second writer inside the root.
import fs from "node:fs";
import path from "node:path";

/** Most symlinks followed while resolving one path, as Linux's own limit. */
const MAX_LINK_HOPS = 40;

/** `p` under `baseDir`, joined by hand: path.resolve would collapse ".." without looking at symlinks. */
export function underDir(baseDir, p) {
  return path.isAbsolute(p) ? p : baseDir + path.sep + p;
}

/**
 * Where `p` really points: symlinks (dangling ones too) resolved on the nearest existing
 * ancestor, then the missing tail appended. Returns null for a symlink loop, an unreadable
 * link, or a ".." after a missing folder: collapsing that on paper would skip any symlink
 * before it. Uses realpath(3), as Node's own fs.realpathSync collapses ".." first.
 */
function realPath(p, hops = 0) {
  // "D:foo" on Windows is relative to that drive's own folder, not to ours.
  if (!path.isAbsolute(p) && path.parse(p).root !== "") return null;
  const abs = underDir(process.cwd(), p);
  const top = path.parse(abs).root;
  const parts = abs
    .slice(top.length)
    .split(path.sep === "\\" ? /[\\/]/ : "/")
    .filter((s) => s !== "" && s !== ".");
  const tail = [];
  for (;;) {
    const cur = top + parts.join(path.sep);
    try {
      return path.join(fs.realpathSync.native(cur), ...tail);
    } catch {
      // A dangling link, or a part that does not exist yet.
    }
    let isLink = false;
    try {
      isLink = fs.lstatSync(cur).isSymbolicLink();
    } catch {
      // Does not exist yet.
    }
    if (isLink) {
      if (hops >= MAX_LINK_HOPS) return null;
      let target;
      try {
        target = fs.readlinkSync(cur);
      } catch {
        return null;
      }
      // On Windows a target such as \foo or D:foo is neither relative nor a full path: refuse it.
      const targetRoot = path.parse(target).root;
      if (path.sep === "\\" && targetRoot !== "" && targetRoot.length < 3) return null;
      const dir = top + parts.slice(0, -1).join(path.sep);
      return realPath([underDir(dir, target), ...tail].join(path.sep), hops + 1);
    }
    if (parts.length === 0 || parts[parts.length - 1] === "..") return null;
    tail.unshift(parts.pop());
  }
}

/** The folders a call may touch. An empty list means no limit. */
export class Roots {
  #dirs;

  /**
   * Throws on a value that names no folder: an empty one would allow the whole working
   * folder, and a typo would allow nothing while looking set.
   */
  constructor(dirs = []) {
    this.#dirs = dirs.map((dir) => {
      const isDir = dir !== "" && fs.statSync(dir, { throwIfNoEntry: false })?.isDirectory();
      const real = isDir ? realPath(dir) : null;
      if (real === null) throw new Error(`--root '${dir}' is not a folder`);
      return real;
    });
  }

  /** The path to open for `p`. Throws unless it lies inside a root; `what` names it in the message. */
  resolve(p, what) {
    if (this.#dirs.length === 0) return p;
    const real = realPath(p);
    const inside = (dir) => real === dir || real.startsWith(dir.endsWith(path.sep) ? dir : dir + path.sep);
    // Node puts U+FFFD where a name on disk is not UTF-8, so such a path could open another file.
    if (real !== null && !real.includes("\u{FFFD}") && this.#dirs.some(inside)) return real;
    throw new Error(`${what} '${p}' is outside the allowed --root folder(s): ${this.#dirs.join(", ")}`);
  }
}

/** Read the server's arguments: `--root DIR` or `--root=DIR`, repeatable. Throws on anything else. */
export function parseRootArgs(argv) {
  const dirs = [];
  for (let i = 0; i < argv.length; i++) {
    if (argv[i] === "--root") {
      if (++i >= argv.length) throw new Error("--root needs a folder");
      dirs.push(argv[i]);
    } else if (argv[i].startsWith("--root=")) {
      dirs.push(argv[i].slice("--root=".length));
    } else {
      throw new Error(`unknown option '${argv[i]}'`);
    }
  }
  return new Roots(dirs);
}
