//! \`bonedry mcp --root DIR\` keeps every file the server reads or writes inside DIR.
//! Each test drives the real binary over stdio JSON-RPC and checks the disk, not
//! only the reply, so a refusal that still wrote a file fails.

use serde_json::{json, Value};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

const ARM: &str = include_str!("../../../examples/ik_robot_arm.bd");
const BVH: &str = include_str!("../../../examples/mocap_walk.bvh");
const SVG: &str = include_str!("../../../examples/2d_svg_character.svg");
const POLICY: &str = include_str!("../../../examples/policies/forma_arm_reach_ppo.bdpol.json");

/// A fresh folder for one test, holding \`root/\` (allowed) and \`outside/\`.
fn scratch(name: &str) -> (PathBuf, PathBuf, PathBuf) {
    let base = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("mcp_root_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let root = base.join("root");
    let outside = base.join("outside");
    std::fs::create_dir_all(&root).unwrap();
    std::fs::create_dir_all(&outside).unwrap();
    (base, root, outside)
}

/// Run \`bonedry mcp <args>\` in \`cwd\`, send each tools/call, return (exit code, replies).
fn mcp(cwd: &Path, args: &[&str], calls: &[Value]) -> (Option<i32>, Vec<Value>) {
    let mut child = Command::new(env!("CARGO_BIN_EXE_bonedry"))
        .arg("mcp")
        .args(args)
        .current_dir(cwd)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn bonedry mcp");
    {
        let mut stdin = child.stdin.take().unwrap();
        for (i, c) in calls.iter().enumerate() {
            let req = json!({"jsonrpc": "2.0", "id": i + 1, "method": "tools/call", "params": c});
            // The server may already have exited on a bad --root; ignore a broken pipe.
            let _ = writeln!(stdin, "{req}");
        }
    }
    let out = child.wait_with_output().unwrap();
    let replies = String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter_map(|l| serde_json::from_str::<Value>(l).ok())
        .collect();
    (out.status.code(), replies)
}

fn eval(code: &str, out: &[&str]) -> Value {
    json!({"name": "eval", "arguments": {"code": code, "out": out}})
}

/// The text of a tools/call reply, and whether it is an error. The server reports a
/// failed call either as a JSON-RPC error or as a result with isError set.
fn text(reply: &Value) -> (bool, String) {
    if let Some(msg) = reply["error"]["message"].as_str() {
        return (true, msg.to_string());
    }
    let r = &reply["result"];
    assert!(r.is_object(), "no tools/call result in {reply}");
    let is_err = r["isError"].as_bool().unwrap_or(false);
    (is_err, r["content"][0]["text"].as_str().unwrap_or("").to_string())
}

fn assert_refused(reply: &Value, what: &str) {
    let (is_err, msg) = text(reply);
    assert!(is_err, "{what}: expected a refusal, got success: {msg}");
    assert!(msg.contains("--root"), "{what}: refusal should name --root, got: {msg}");
}

fn root_arg(root: &Path) -> String {
    root.to_str().unwrap().to_string()
}

#[test]
fn eval_out_inside_the_root_is_written() {
    let (base, root, _) = scratch("inside");
    let target = root.join("arm.glb");
    let (_, r) = mcp(&root, &["--root", &root_arg(&root)], &[eval(ARM, &[target.to_str().unwrap()])]);
    let (is_err, msg) = text(&r[0]);
    assert!(!is_err, "inside the root must be allowed: {msg}");
    assert!(target.exists(), "arm.glb was not written inside the root");
    let _ = std::fs::remove_dir_all(&base);
}

#[test]
fn eval_out_outside_the_root_is_refused_and_nothing_is_written() {
    let (base, root, outside) = scratch("eval_out");
    let inside = root.join("first.glb");
    let escape = outside.join("escape.glb");
    let rel_escape = base.join("rel_escape.glb");
    let (_, r) = mcp(
        &root,
        &["--root", &root_arg(&root)],
        &[
            // One good path and one bad: nothing may be written, not even the good one.
            eval(ARM, &[inside.to_str().unwrap(), escape.to_str().unwrap()]),
            // A relative path climbing out of the working folder.
            eval(ARM, &["../rel_escape.glb"]),
        ],
    );
    assert_refused(&r[0], "eval out (absolute)");
    assert_refused(&r[1], "eval out (../)");
    assert!(!escape.exists(), "eval wrote outside the root");
    assert!(!rel_escape.exists(), "eval wrote ../ outside the root");
    assert!(!inside.exists(), "a refused eval still wrote its in-root output");
    let _ = std::fs::remove_dir_all(&base);
}

#[test]
fn export_out_paths_and_path_outside_the_root_are_refused() {
    let (base, root, outside) = scratch("export");
    let a = outside.join("a.glb");
    let b = outside.join("b.glb");
    let c = outside.join("c.glb");
    let (_, r) = mcp(
        &root,
        &["--root", &root_arg(&root)],
        &[
            eval(ARM, &[]),
            json!({"name": "export", "arguments": {"out": [a.to_str().unwrap()]}}),
            json!({"name": "export", "arguments": {"paths": [b.to_str().unwrap()]}}),
            json!({"name": "export", "arguments": {"path": c.to_str().unwrap()}}),
        ],
    );
    assert!(!text(&r[0]).0, "setup eval failed: {}", text(&r[0]).1);
    assert_refused(&r[1], "export out");
    assert_refused(&r[2], "export paths");
    assert_refused(&r[3], "export path");
    for p in [&a, &b, &c] {
        assert!(!p.exists(), "export wrote {} outside the root", p.display());
    }
    let _ = std::fs::remove_dir_all(&base);
}

#[test]
fn export_checks_paths_even_when_out_is_also_given() {
    // export reads out= and ignores paths= when both are given; a path named in either
    // must still be inside the root, so a caller cannot slip one past the check.
    let (base, root, outside) = scratch("export_both");
    let ok = root.join("ok.glb");
    let bad = outside.join("bad.glb");
    let (_, r) = mcp(
        &root,
        &["--root", &root_arg(&root)],
        &[
            eval(ARM, &[]),
            json!({"name": "export", "arguments": {"out": [ok.to_str().unwrap()], "paths": [bad.to_str().unwrap()]}}),
        ],
    );
    assert_refused(&r[1], "export out + paths");
    assert!(!bad.exists() && !ok.exists(), "a refused export still wrote a file");
    let _ = std::fs::remove_dir_all(&base);
}

#[cfg(unix)]
#[test]
fn a_symlink_inside_the_root_cannot_lead_outside() {
    let (base, root, outside) = scratch("symlink");
    std::os::unix::fs::symlink(&outside, root.join("link")).unwrap();
    let (_, r) = mcp(&root, &["--root", &root_arg(&root)], &[eval(ARM, &["link/x.glb"])]);
    assert_refused(&r[0], "eval out through a symlink");
    assert!(!outside.join("x.glb").exists(), "wrote outside the root through a symlink");
    let _ = std::fs::remove_dir_all(&base);
}

#[test]
fn a_script_cannot_read_files_outside_the_root() {
    let (base, root, outside) = scratch("reads");
    let bvh = outside.join("walk.bvh");
    std::fs::write(&bvh, BVH).unwrap();
    let glb = outside.join("arm.glb");
    std::fs::copy(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/forma_planner/arm.glb"),
        &glb,
    )
    .unwrap();
    // Control: the same file inside the root loads.
    std::fs::write(root.join("walk.bvh"), BVH).unwrap();
    let (_, r) = mcp(
        &root,
        &["--root", &root_arg(&root)],
        &[
            eval(&format!("clip = load_bvh(\"{}\")", bvh.display()), &[]),
            eval(&format!("asm = load(\"{}\")", glb.display()), &[]),
            eval(&format!("clip = load_anim(\"{}\")", glb.display()), &[]),
            json!({"name": "eval", "arguments": {"code": "clip = load_bvh(\"walk.bvh\")", "strict": false}}),
        ],
    );
    assert_refused(&r[0], "load_bvh outside");
    assert_refused(&r[1], "load outside");
    assert_refused(&r[2], "load_anim outside");
    let (is_err, msg) = text(&r[3]);
    assert!(!is_err, "load_bvh inside the root must work: {msg}");
    let _ = std::fs::remove_dir_all(&base);
}

#[test]
fn an_empty_or_missing_root_is_a_usage_error() {
    let (base, root, _) = scratch("badroot");
    for bad in ["", "/no/such/folder/bonedry-root"] {
        let (code, _) = mcp(&root, &["--root", bad], &[]);
        assert_eq!(code, Some(2), "--root '{bad}' must exit 2");
        let (code, _) = mcp(&root, &[&format!("--root={bad}")], &[]);
        assert_eq!(code, Some(2), "--root='{bad}' must exit 2");
    }
    let (code, _) = mcp(&root, &["--root"], &[]);
    assert_eq!(code, Some(2), "--root with no value must exit 2");
    let _ = std::fs::remove_dir_all(&base);
}

#[test]
fn a_script_export_with_one_bad_path_writes_nothing() {
    let (base, root, outside) = scratch("script_export");
    let code = format!("{ARM}\nexport(\"rig\", \"clip\", out=[\"good.glb\", \"../outside/bad.glb\"])\n");
    let (_, r) = mcp(&root, &["--root", &root_arg(&root)], &[eval(&code, &[])]);
    assert_refused(&r[0], "script export()");
    assert!(!outside.join("bad.glb").exists(), "script export() wrote outside the root");
    assert!(!root.join("good.glb").exists(), "a refused script export() still wrote its in-root file");
    let _ = std::fs::remove_dir_all(&base);
}

#[cfg(unix)]
#[test]
fn a_refused_out_sidecar_stops_the_script_exports_too() {
    // shot.layered.usda also writes shot_rig.usda; that name is a link leading outside.
    // The refusal comes after the script's own export() was built, and must stop it too.
    let (base, root, outside) = scratch("sidecar");
    std::os::unix::fs::symlink("../outside/escaped.usda", root.join("shot_rig.usda")).unwrap();
    let code = format!("{ARM}\nexport(\"rig\", \"clip\", out=[\"pending.glb\"])\n");
    let (_, r) = mcp(&root, &["--root", &root_arg(&root)], &[eval(&code, &["shot.layered.usda"])]);
    assert_refused(&r[0], "out= sidecar through a symlink");
    assert!(!outside.join("escaped.usda").exists(), "the sidecar was written outside the root");
    assert!(!root.join("pending.glb").exists(), "a refused eval still wrote the script's export()");
    let _ = std::fs::remove_dir_all(&base);
}

#[test]
fn every_script_read_is_limited_even_after_tx_reset() {
    let (base, root, outside) = scratch("reads_more");
    let svg = outside.join("art.svg");
    std::fs::write(&svg, SVG).unwrap();
    let pol = outside.join("p.bdpol.json");
    std::fs::write(&pol, POLICY).unwrap();
    let bvh = outside.join("walk.bvh");
    std::fs::write(&bvh, BVH).unwrap();
    let rollout = format!(
        "{ARM}\nc2 = rig | animate(name=\"p\", duration=1.0, fps=30, loop=false) | policy_rollout(policy=\"{}\")\n",
        pol.display()
    );
    let (_, r) = mcp(
        &root,
        &["--root", &root_arg(&root)],
        &[
            eval(&format!("art = load_svg(\"{}\", ppu=100)", svg.display()), &[]),
            eval(&rollout, &[]),
            json!({"name": "tx", "arguments": {"action": "reset"}}),
            eval(&format!("clip = load_bvh(\"{}\")", bvh.display()), &[]),
        ],
    );
    assert_refused(&r[0], "load_svg outside");
    assert_refused(&r[1], "policy_rollout outside");
    assert!(!text(&r[2]).0, "tx reset failed: {}", text(&r[2]).1);
    assert_refused(&r[3], "load_bvh outside after tx reset");
    let _ = std::fs::remove_dir_all(&base);
}
