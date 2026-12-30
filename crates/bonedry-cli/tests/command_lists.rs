//! The list of commands that the guide and the grammar use is the list that the engine knows (BONEDRY-0100).

use bonedry_cli::BoneDryEngine;
use bonedry_core::dsl::OPERATOR_NAMES;
use std::collections::BTreeSet;

/// The commands named in the `matches!` of a routing function: `fn <name>` up to the line that ends it.
fn routed(source: &str, function: &str) -> BTreeSet<String> {
    let from = source.find(&format!("fn {function}(")).unwrap_or_else(|| panic!("no {function}"));
    let body = &source[from..from + source[from..].find("\n}\n").unwrap()];
    body.split('"').skip(1).step_by(2).map(str::to_string).collect()
}

#[test]
fn every_listed_command_is_known_and_every_routed_one_is_listed() {
    let listed: BTreeSet<String> = OPERATOR_NAMES.iter().map(|n| n.to_string()).collect();
    assert_eq!(listed.len(), OPERATOR_NAMES.len(), "a command is listed twice");
    let mut unknown = Vec::new();
    for name in &listed {
        // On its own, on a 3D figure, on a flat one, and on a clip of each.
        let known = ["", "assembly() | ", "biped_2d(\"b\") | ", "humanoid_balance_rig(\"b\") | animate(name=\"c\", duration=0.2, fps=10) | ", "biped_2d(\"b\") | animate(name=\"c\", duration=0.2, fps=10) | "].iter().any(|before| {
            let mut engine = BoneDryEngine::new_in_memory();
            engine.memory_only = true;
            let said = engine.eval_script(&format!("x = {before}{name}()\n"), false, &[], None).err().unwrap_or_default();
            !["unknown BoneDry-Pipe operation", "unsupported 2D operator", "unknown 2D"].iter().any(|u| said.contains(u))
        });
        if !known {
            unknown.push(name.clone());
        }
    }
    assert!(unknown.is_empty(), "listed, but the engine does not know them: {unknown:?}");
    for (source, function) in [
        (include_str!("../src/engine_gamedev.rs"), "is_gamedev_3d_op"),
        (include_str!("../src/engine_2d_gamedev.rs"), "is_gamedev_2d_op"),
    ] {
        let missing: Vec<String> = routed(source, function).difference(&listed).cloned().collect();
        assert!(missing.is_empty(), "{function} knows commands that are not listed: {missing:?}");
    }
}
