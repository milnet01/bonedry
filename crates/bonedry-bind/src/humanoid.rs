use crate::twist::{bake_twist_bones, TwistBakeSpec};
use bonedry_core::{Clip, Link, RigGraph};

/// The bones of a person: the name in Godot and Unity, the name in Unreal, and the names a rig may give it.
const HUMANOID: [(&str, &str, [&str; 2]); 14] = [
    ("Hips", "pelvis", ["pelvis", "hips"]),
    ("Spine", "spine_01", ["spine", "spine_01"]),
    ("Chest", "spine_03", ["chest", "spine_03"]),
    ("Head", "head", ["head", "head"]),
    ("LeftUpperLeg", "thigh_l", ["thigh_L", "thigh_l"]),
    ("LeftLowerLeg", "calf_l", ["shin_L", "calf_l"]),
    ("LeftFoot", "foot_l", ["foot_L", "foot_l"]),
    ("RightUpperLeg", "thigh_r", ["thigh_R", "thigh_r"]),
    ("RightLowerLeg", "calf_r", ["shin_R", "calf_r"]),
    ("RightFoot", "foot_r", ["foot_R", "foot_r"]),
    ("LeftUpperArm", "upperarm_l", ["upper_arm_L", "upperarm_l"]),
    ("LeftLowerArm", "lowerarm_l", ["forearm_L", "lowerarm_l"]),
    ("RightUpperArm", "upperarm_r", ["upper_arm_R", "upperarm_r"]),
    ("RightLowerArm", "lowerarm_r", ["forearm_R", "lowerarm_r"]),
];

/// The humanoid bones this rig has: the name in Godot and Unity, the name in Unreal, and the link.
pub fn humanoid_bones(rig: &RigGraph) -> Vec<(&'static str, &'static str, &Link)> {
    let link = |names: &[&str]| names.iter().find_map(|n| rig.link_by_name(n));
    HUMANOID.iter().filter_map(|(godot, unreal, names)| Some((*godot, *unreal, link(names)?))).collect()
}

/// A copy of the rig and its clip for a game engine, whose skins need twist bones in the arms to keep
/// their thickness, and the names of those bones.
pub fn for_game_engine(rig: &RigGraph, clip: Option<&Clip>) -> Result<(RigGraph, Option<Clip>, Vec<String>), String> {
    let (mut out, mut clip, mut baked) = (rig.clone(), clip.cloned(), Vec::new());
    if !rig.skinned_meshes.is_empty() {
        for (_, _, limb) in humanoid_bones(rig).iter().filter(|(name, ..)| name.ends_with("Arm")) {
            let made = bake_twist_bones(&mut out, clip.as_mut(), &TwistBakeSpec { limb_link: limb.id, count: 2 })?;
            baked.extend(made.iter().map(|id| out.links[id.0].name.clone()));
        }
    }
    Ok((out, clip, baked))
}
