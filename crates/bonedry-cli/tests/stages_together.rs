//! What an earlier stage settles still counts after a later one: wind, holds, joint moves, keyframes, units.

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, Clip2D, Rig2D, RigGraph};

fn run(script: &str) -> Result<BoneDryEngine, String> {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.memory_only = true;
    engine.eval_script(script, false, &[], None).map(|_| engine)
}

fn refusal(script: &str) -> String {
    run(script).err().unwrap_or_else(|| panic!("nobody complains about {script}"))
}

/// The arm that the example policy was trained on.
const ARM: &str = r#"rig = assembly() | part_box("base", size=(0.2,0.2,0.08), at=(0,0,0.04)) | part_box("turret", size=(0.1,0.1,0.12), at=(0,0,0.14)) | part_box("upper_arm", size=(0.05,0.05,0.28), at=(0,0,0.34)) | part_box("forearm", size=(0.26,0.04,0.04), at=(0.13,0,0.48)) | part_box("wrist_tool", size=(0.1,0.03,0.03), at=(0.31,0,0.48)) | rig_from_parts(root="base") | joint("j_yaw", parent="base", child="turret", anchor=(0,0,0.082), axis=(0,0,1), range=(-160,160)) | joint("j_shoulder", parent="turret", child="upper_arm", anchor=(0,0,0.2), axis=(0,1,0), range=(-65,85)) | joint("j_elbow", parent="upper_arm", child="forearm", anchor=(0,0,0.48), axis=(0,1,0), range=(-110,95)) | joint("j_wrist", parent="forearm", child="wrist_tool", anchor=(0.26,0,0.48), axis=(0,1,0), range=(-110,110))
"#;

#[test]
fn the_rollout_lines_of_the_reference_work() {
    let spec = bonedry_core::dsl::render_spec(bonedry_core::dsl::SpecTopic::Robotics);
    let lines: Vec<String> = spec.lines().filter(|l| l.trim_start().starts_with("policy_rollout(")).map(|l| l.split("//").next().unwrap().trim().to_string()).collect();
    let examples = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");
    let of = |line: &str, policy: &str| line.replace("policy.bdpol.json", &format!("{examples}/policies/{policy}.bdpol.json")).replace("(x,y,z),...", "(0.3,0.1,0.4)");
    let walker = "r = humanoid_balance_rig(\"walker\")\n";
    assert_eq!(lines.len(), 2, "one line for the balance rig, one for the others: {lines:?}");
    for line in lines {
        let script = if line.contains("shove_scale") {
            format!("{walker}c = r | animate(duration=1, fps=10) | {}\n", of(&line, "balance_ppo"))
        } else {
            format!("{ARM}c = rig | animate(duration=1, fps=10) | {}\n", of(&line, "forma_arm_reach_ppo"))
        };
        assert_eq!(run(&script).err(), None, "{line}");
    }
    let mixed = format!("{walker}c = r | animate(duration=1, fps=10) | policy_rollout(\"{examples}/policies/balance_ppo.bdpol.json\", end_effector=\"pelvis\")\n");
    assert!(refusal(&mixed).contains("'end_effector'"));
}
