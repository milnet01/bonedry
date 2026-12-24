//! Canonical lossless BoneDry 2D IR + Clip JSON exporter (`.bd2d.json`).

use bonedry_core::{Clip2D, Rig2D};
use serde_json::{json, Value};

/// Serialize a [`Rig2D`] and optional [`Clip2D`] into a lossless `.bd2d.json` document.
///
/// The rig writes itself, so a new field is never left out; only the shapes, which it holds by reference and does
/// not write, are added here.
pub fn export_bd2d_json_bytes(rig: &Rig2D, clip: Option<&Clip2D>) -> Result<Vec<u8>, String> {
    let failed = |e: serde_json::Error| format!("failed to serialize .bd2d.json: {e}");
    let mut whole = serde_json::to_value(rig).map_err(failed)?;
    let meshes: [(&str, Vec<Value>); 3] = [
        ("links", rig.links.iter().map(|l| json!(l.mesh.as_deref())).collect()),
        ("skinned_meshes", rig.skinned_meshes.iter().map(|s| json!(s.mesh.as_ref())).collect()),
        ("equipped_props", rig.equipped_props.iter().map(|p| json!(p.mesh.as_ref())).collect()),
    ];
    for (kind, meshes) in meshes {
        for (k, mesh) in meshes.into_iter().enumerate() {
            whole[kind][k]["mesh"] = mesh;
        }
    }
    let doc = json!({
        "schema": "bonedry-2d-v1",
        "coords": "rh-yup-meters-ccw-rad",
        "rig": whole,
        "clip": clip,
    });
    serde_json::to_vec_pretty(&doc).map_err(failed)
}
