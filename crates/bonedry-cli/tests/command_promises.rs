//! The commands do what the guide says: where files land, when a script is refused, and what a rollback forgets.

use bonedry_cli::BoneDryEngine;
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::process::Command;

fn call(engine: &mut BoneDryEngine, name: &str, args: Value) -> Result<Value, String> {
    bonedry_cli::mcp::handle_tool_call(engine, &json!({ "name": name, "arguments": args }))
}

/// --out names a file from where the command runs; export() in a script names one next to the script (BONEDRY-0087).
#[test]
fn a_file_asked_for_on_the_command_line_lands_where_the_command_runs() {
    let base = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("out_{}", std::process::id()));
    std::fs::create_dir_all(base.join("scripts")).unwrap();
    let script = "r = biped_2d(\"k\", height=1.75) | export(out=[\"inner.bd2d.json\"])\n";
    std::fs::write(base.join("scripts/k.bd"), script).unwrap();
    let ran = Command::new(env!("CARGO_BIN_EXE_bonedry")).args(["eval", "--out", "outer.bd2d.json", "scripts/k.bd"]).current_dir(&base).output().unwrap();
    let there = |p: &str| base.join(p).is_file();
    let found = [there("outer.bd2d.json"), there("scripts/outer.bd2d.json"), there("scripts/inner.bd2d.json")];
    std::fs::remove_dir_all(&base).unwrap();
    assert!(ran.status.success(), "{}", String::from_utf8_lossy(&ran.stderr));
    assert_eq!(found, [true, false, true]);
}

const TWO_HITTING: &str = "r = assembly() | part_box(\"base\", size=(0.2,0.2,0.2)) | part_box(\"wall\", size=(0.2,0.2,0.2), at=(0.3,0,0.3)) | part_box(\"arm\", size=(0.1,0.1,0.6), at=(0,0,0.4)) | rig_from_parts(root=\"base\", name=\"bot\") \
    | joint(\"jw\", parent=\"base\", child=\"wall\", type=\"fixed\") | joint(\"ja\", parent=\"base\", child=\"arm\", type=\"hinge\", axis=(0,1,0), anchor=(0,0,0.1))\n\
    c = r | animate(name=\"hit\", duration=0.5, fps=20, loop=false) | actuate(\"ja\", from=0, to=70)\n";

/// The server's own description says that a script is strict unless it is told otherwise (BONEDRY-0087).
#[test]
fn the_server_is_strict_unless_told_otherwise() {
    let mut engine = BoneDryEngine::new_in_memory();
    call(&mut engine, "eval", json!({ "code": TWO_HITTING, "strict": false })).unwrap();
    assert!(!engine.last_lint.as_ref().unwrap().collisions.is_empty(), "the test needs parts that hit each other");
    let refused = call(&mut engine, "eval", json!({ "code": TWO_HITTING }));
    assert!(refused.is_err(), "{refused:?}");
}

#[test]
fn a_rollback_forgets_the_report_of_what_it_undoes() {
    let mut engine = BoneDryEngine::new_in_memory();
    call(&mut engine, "eval", json!({ "code": "r = biped_2d(\"k\", height=1.75)\n", "strict": false })).unwrap();
    call(&mut engine, "tx", json!({ "action": "checkpoint", "tag": "a" })).unwrap();
    for (back, args) in [("rollback", json!({ "action": "rollback", "tag": "a" })), ("undo", json!({ "action": "undo" }))] {
        call(&mut engine, "eval", json!({ "code": TWO_HITTING, "strict": false })).unwrap();
        call(&mut engine, "tx", args).unwrap();
        assert!(engine.last_lint.is_none(), "after {back} the report of the undone script is still there");
    }
}

/// BONEDRY-0088.
#[test]
fn a_2d_clip_can_be_exported_by_name() {
    let run = |script: &str| {
        let mut engine = BoneDryEngine::new_in_memory();
        engine.memory_only = true;
        engine.eval_script(script, false, &[], None).map(|_| engine.take_captured_outputs())
    };
    let start = "r = biped_2d(\"k\", height=1.75)\nw = animate(\"r\", name=\"go\", duration=0.5, fps=20) | walk_cycle()\n";
    let made = run(&format!("{start}x = export(\"r\", \"w\", out=[\"k.bd2d.json\"])\n")).unwrap();
    let file = made.iter().find(|f| f.path == PathBuf::from("k.bd2d.json")).unwrap();
    assert!(String::from_utf8_lossy(&file.bytes).contains("\"go\""), "the file has no clip");
    let refusal = run(&format!("{start}x = export(\"r\", \"walk\", out=[\"k.bd2d.json\"])\n")).map(|_| ()).unwrap_err();
    assert!(refusal.contains("'walk' is not a clip"), "{refusal}");
}
