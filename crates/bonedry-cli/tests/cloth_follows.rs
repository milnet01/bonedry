//! Capes and hair hang from the final poses, whatever stage comes last (BONEDRY-0054, 0059).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip, Clip2D, Rig2D, RigGraph};

fn run(script: &str) -> BoneDryEngine {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.eval_script(script, false, &[], None).unwrap_or_else(|e| panic!("{e}\n{script}"));
    engine
}

fn clip_3d(script: &str) -> (RigGraph, Clip) {
    let now = run(script).store.current.clone();
    let clip = &now.clips[now.active_clip.as_ref().unwrap()];
    (now.rig.as_deref().unwrap().clone(), (**clip).clone())
}

fn clip_2d(script: &str) -> (Rig2D, Clip2D) {
    let now = run(script).store.current.clone();
    let clip = &now.clips_2d[now.active_clip_2d.as_ref().unwrap()];
    (now.rig_2d.as_deref().unwrap().clone(), (**clip).clone())
}

/// How far the pinned points of the cape, and the first point of the hair, ever are from the bones that hold them.
fn worst_gap(rig: &RigGraph, clip: &Clip) -> f64 {
    let cape = &rig.cloths[0];
    let hair = &rig.grooms[0];
    assert_eq!((clip.cloth_tracks.len(), clip.groom_tracks.len()), (1, 1), "{}", clip.name);
    let mut worst = 0.0f64;
    for k in 0..clip.num_frames() {
        let poses = clip.sample_all_links(rig, clip.times[k]);
        for pin in &cape.pins {
            worst = worst.max((clip.cloth_tracks[0].frames[k][pin.vertex] - poses[pin.link.0].transform_point(pin.local_offset)).length());
        }
        // A strand starts up to 3 cm beside its place on the head.
        let root = poses[hair.attach_link.0].transform_point(hair.guide_roots_local[0]);
        worst = worst.max((clip.groom_tracks[0].frames[k][0] - root).length() - 0.03);
    }
    worst
}

const HERO: &str = "hero = biped_rig(\"hero\", res=16, cor=false) | cloth_cape() | groom_curves(guides=6, strands=12)\n";

#[test]
fn a_cape_and_hair_follow_every_later_stage() {
    let walk = "hero | animate(name=\"walk\", duration=0.6, fps=30, loop=true) | walk_cycle(stride=0.9, speed=1.2)";
    for stage in [
        "", " | look_at((2, 1, 1.2))", " | foot_lock()", " | polish_motion()", " | smooth(halflife=0.1)", " | root_motion(\"extract\")",
        " | turn(90)", " | stepped(10)", " | hitstop(0.3, frames=4, shake=0.05)", " | jiggle_bone(\"chest\")", " | squash_stretch(0.3)",
        " | cloth_sim(wind=(4,0,0)) | look_at((2, 1, 1.2))", " | mirror_clip()",
    ] {
        let (rig, clip) = clip_3d(&format!("{HERO}w = {walk}{stage}\n"));
        let gap = worst_gap(&rig, &clip);
        assert!(gap < 2e-3, "after '{stage}' the cape or hair is {gap:.4} m off its bone");
        // The same stage on a clip that has its cape already.
        let (rig, clip) = clip_3d(&format!("{HERO}w = {walk}\nv = w{stage}\n"));
        let gap = worst_gap(&rig, &clip);
        assert!(gap < 2e-3, "after '{stage}' on a finished clip the cape or hair is {gap:.4} m off its bone");
    }
}

/// Closing the loop brings a jump back to its start, and the cape with it (BONEDRY-0143).
#[test]
fn a_cleaned_and_looped_jump_keeps_its_cape() {
    let (rig, clip) = clip_3d(&format!("{HERO}j = hero | animate(name=\"j\", duration=1, fps=30) | jump_arc(forward=0.6)\nv = j | clean_mocap(loop_blend=true)\n"));
    let gap = worst_gap(&rig, &clip);
    assert!(gap < 2e-3, "the cape or hair is {gap:.4} m off its bone");
}

#[test]
fn a_layered_body_keeps_its_cape() {
    let (rig, clip) = clip_3d(&format!(
        "{HERO}w = hero | animate(name=\"walk\", duration=0.6, fps=30, loop=true) | walk_cycle(stride=0.9, speed=1.2)\n\
         s = hero | animate(name=\"swing\", duration=0.6, fps=30) | swing_attack()\n\
         l = w | additive_layer(\"s\", mask=[\"spine\",\"chest\",\"head\"])\n"
    ));
    let gap = worst_gap(&rig, &clip);
    assert!(gap < 2e-3, "the cape is {gap:.4} m off its bone");
}

/// The wind of cloth_sim() still blows after a later stage moves the body.
#[test]
fn a_later_stage_keeps_the_wind() {
    let of = |stages: &str| clip_3d(&format!("{HERO}w = hero | animate(name=\"walk\", duration=0.6, fps=30, loop=true) | walk_cycle(){stages}\n")).1;
    let (before, after) = (of(" | cloth_sim(wind=(0,6,0)) | look_at((2, 1, 1.2))"), of(" | look_at((2, 1, 1.2)) | cloth_sim(wind=(0,6,0))"));
    for (a, b) in before.cloth_tracks[0].frames.iter().flatten().zip(after.cloth_tracks[0].frames.iter().flatten()) {
        assert!((*a - *b).length() < 1e-9);
    }
}

#[test]
fn a_2d_cape_follows_every_later_stage() {
    let run = "hero | animate(name=\"run\", duration=0.6, fps=30, loop=true) | run_cycle(speed=2.5, stride=1.0)";
    for stage in [
        "", " | look_at((2, 1))", " | foot_lock()", " | polish_motion()", " | root_motion(\"extract\")", " | stepped(10)",
        " | hitstop(0.3, frames=4, shake=0.05)", " | mirror_clip()",
    ] {
        for script in [format!("w = {run}{stage}\n"), format!("w = {run}\nv = w{stage}\n")] {
            let (rig, clip) = clip_2d(&format!("hero = biped_2d(\"hero\") | cloth_cape_2d()\n{script}"));
            let mut worst = 0.0f64;
            for k in 0..clip.num_frames() {
                let poses = clip.sample_all_links(&rig, clip.times[k]);
                for pin in &rig.cloths[0].pins {
                    worst = worst.max((clip.cloth_tracks[0].frames[k][pin.vertex] - poses[pin.link.0].transform_point(pin.local_offset)).length());
                }
            }
            assert!(worst < 2e-3, "'{script}' leaves the cape {worst:.4} m off its bone");
        }
    }
}

/// The cape of a mirrored 2D runner trails behind, as the runner's own cape does (BONEDRY-0053).
#[test]
fn a_mirrored_2d_cape_trails_behind() {
    let of = |stage: &str| clip_2d(&format!("w = biped_2d(\"hero\") | cloth_cape_2d() | animate(name=\"run\", duration=0.6, fps=30, loop=true) | run_cycle(speed=2.5, stride=1.0){stage}\n")).1;
    let (plain, back) = (of(""), of(" | mirror_clip()"));
    for (a, b) in plain.cloth_tracks[0].frames.iter().flatten().zip(back.cloth_tracks[0].frames.iter().flatten()) {
        assert!((a.x + b.x).hypot(a.y - b.y) < 0.02, "a point at {a:?} went to {b:?}");
    }
}

/// Godot turns the bones over for the mirrored clip, and back for the plain one.
#[test]
fn a_mirrored_2d_clip_is_turned_over_in_godot() {
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let script = "a = biped_2d(\"hero\") | animate(name=\"run\", duration=0.6, fps=30, loop=true) | run_cycle()\nb = a | mirror_clip()\np = pack_clips([a, b])\n";
    engine.eval_script(script, false, &["out.godot2d.tscn".into()], None).unwrap();
    let scene = String::from_utf8(engine.take_captured_outputs().remove(0).bytes).unwrap();
    let mut keys = scene.lines().skip_while(|l| !l.contains(":scale\")")).filter(|l| l.contains("/keys"));
    assert!(keys.next().unwrap().contains("Vector2(1.0000, 1.0000)"));
    assert!(scene.contains("Vector2(1.0000, -1.0000)"));
}

/// Each clip of a pack moves the exported cape (BONEDRY-0059).
#[test]
fn every_packed_clip_moves_the_exported_cape() {
    let mut engine = BoneDryEngine::new();
    engine.memory_only = true;
    let script = format!(
        "{HERO}w = hero | animate(name=\"walk\", duration=0.6, fps=30, loop=true) | walk_cycle(stride=0.9, speed=1.2)\n\
         s = hero | animate(name=\"swing\", duration=0.5, fps=30) | swing_attack()\n\
         p = pack_clips([w, s])\n"
    );
    engine.eval_script(&script, false, &["out.glb".into()], None).unwrap();
    let now = engine.store.current.clone();
    let pack = now.clips[now.active_clip.as_ref().unwrap()].clone();
    let glb = engine.take_captured_outputs().remove(0).bytes;
    let len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let gltf: serde_json::Value = serde_json::from_slice(&glb[20..20 + len]).unwrap();
    let bin = &glb[28 + len..];
    let floats = |accessor: &serde_json::Value| -> Vec<f64> {
        let a = &gltf["accessors"][accessor.as_u64().unwrap() as usize];
        let view = &gltf["bufferViews"][a["bufferView"].as_u64().unwrap() as usize];
        let start = (view["byteOffset"].as_u64().unwrap_or(0) + a["byteOffset"].as_u64().unwrap_or(0)) as usize;
        let count = a["count"].as_u64().unwrap() as usize * if a["type"] == "VEC3" { 3 } else { 1 };
        bin[start..start + 4 * count].chunks(4).map(|b| f64::from(f32::from_le_bytes(b.try_into().unwrap()))).collect()
    };
    let node = gltf["nodes"].as_array().unwrap().iter().position(|n| n["name"].as_str().unwrap().starts_with("cloth_")).unwrap();
    let prim = &gltf["meshes"][gltf["nodes"][node]["mesh"].as_u64().unwrap() as usize]["primitives"][0];
    let rest = floats(&prim["attributes"]["POSITION"]);
    let targets: Vec<Vec<f64>> = prim["targets"].as_array().unwrap().iter().map(|t| floats(&t["POSITION"])).collect();
    for (k, clip) in pack.all_clips().iter().enumerate() {
        let anim = &gltf["animations"][k];
        let weights = anim["channels"].as_array().unwrap().iter()
            .find(|c| c["target"]["node"] == node && c["target"]["path"] == "weights").unwrap_or_else(|| panic!("clip {k} leaves the cape still"));
        let rows = floats(&anim["samplers"][weights["sampler"].as_u64().unwrap() as usize]["output"]);
        let last = clip.num_frames() - 1;
        for frame in [0, last] {
            let row = &rows[frame * targets.len()..(frame + 1) * targets.len()];
            for (v, want) in clip.cloth_tracks[0].frames[frame].iter().enumerate() {
                // glTF is Y-up: (x, z, -y).
                let at = |axis: usize| rest[3 * v + axis] + row.iter().zip(&targets).map(|(w, t)| w * t[3 * v + axis]).sum::<f64>();
                let gap = (at(0) - want.x).abs() + (at(1) - want.z).abs() + (at(2) + want.y).abs();
                assert!(gap < 1e-4, "clip {k}, frame {frame}, point {v}: {gap} m off");
            }
        }
    }
}

/// Hair on a looping clip moves over the loop point as it moves anywhere else (BONEDRY-0074).
#[test]
fn looped_hair_has_no_hitch_where_the_loop_closes() {
    for (time, wind) in [(0.6, ""), (1.0, ""), (0.7, " | cloth_sim(wind=(3,1,0))")] {
        let (_, clip) = clip_3d(&format!(
            "{HERO}w = hero | animate(name=\"walk\", duration={time}, fps=30, loop=true) | walk_cycle(stride=0.9, speed=1.2){wind}\n"
        ));
        let frames = &clip.groom_tracks[0].frames;
        let n = frames.len() - 1;
        // The hardest turn of any point at frame k, with the clip going round.
        let turn = |k: usize| {
            let (a, b, c) = (&frames[(k + n - 1) % n], &frames[k % n], &frames[(k + 1) % n]);
            (0..b.len()).map(|i| (a[i] + c[i] - b[i] * 2.0).length()).fold(0.0, f64::max)
        };
        let usual = (2..n - 1).map(turn).fold(0.0, f64::max);
        let seam = turn(0).max(turn(1)).max(turn(n - 1));
        assert!(seam < 1.15 * usual, "{time} s{wind}: hair turns {seam:.4} m at the seam, at most {usual:.4} m elsewhere");
    }
}
