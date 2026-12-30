//! 2D pictures and animated drawings show the clip as it plays (BONEDRY-0076).

use bonedry_cli::BoneDryEngine;
use bonedry_core::{Clip2D, DrawItem2D, Mesh2D, Rig2D, Shape2D, Vec2};
use bonedry_render::d2::{render_animated_svg_2d, render_svg_contact_sheet_2d, Canvas2D};

fn clip_of(script: &str) -> (Rig2D, Clip2D) {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.eval_script(script, false, &[], None).unwrap_or_else(|e| panic!("{e}\n{script}"));
    let now = engine.store.current.clone();
    let clip = (*now.clips_2d[now.active_clip_2d.as_ref().unwrap()]).clone();
    (now.rig_2d.as_deref().unwrap().clone(), clip)
}

const RIG: &str = "r = assembly_2d() | part_rect(\"torso\", size=(1,1)) | part_rect(\"arm\", size=(1,0.2), at=(0.5,0)) | part_rect(\"hat\", size=(0.4,0.4), at=(0,0.6)) \
    | rig_from_parts(root=\"torso\", name=\"r\") | joint(\"spin\", parent=\"torso\", child=\"arm\", type=\"hinge\", at=(0,0)) | joint(\"j_hat\", parent=\"torso\", child=\"hat\", type=\"hinge\", at=(0,0.5))\n";

/// The numbers in `values` of every animation of `kind`.
fn values(svg: &str, kind: &str) -> Vec<Vec<f64>> {
    svg.lines()
        .filter(|l| l.contains(&format!("type=\"{kind}\"")))
        .map(|l| l.split("values=\"").nth(1).unwrap().split('"').next().unwrap().split(';').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn a_turning_part_never_spins_back() {
    let (rig, clip) = clip_of(&format!("{RIG}c = r | animate(name=\"go\", duration=2, fps=20) | actuate(\"spin\", from=0, to=720, ease=\"linear\")\n"));
    let svg = render_animated_svg_2d(&rig, Some(&clip));
    let turns = values(&svg, "rotate");
    assert!(turns.iter().any(|t| (t[t.len() - 1] - t[0]).abs() > 719.0), "nothing turns twice: {turns:?}");
    for t in turns {
        assert!(t.windows(2).all(|w| (w[1] - w[0]).abs() < 30.0), "it spins back: {t:?}");
    }
}

/// A long clip is drawn with fewer frames than it has; a wheel that goes round twice between two of them still does.
#[test]
fn a_fast_wheel_in_a_long_clip_goes_forward() {
    let (rig, clip) = clip_of(&format!("{RIG}c = r | animate(name=\"go\", duration=20, fps=60) | actuate(\"spin\", from=0, to=36000, ease=\"linear\")\n"));
    let svg = render_animated_svg_2d(&rig, Some(&clip));
    let most = values(&svg, "rotate").iter().map(|t| (t[t.len() - 1] - t[0]).abs()).fold(0.0, f64::max);
    assert!((most - 36000.0).abs() < 1.0, "it turns {most} degrees");
}

#[test]
fn a_clip_that_plays_once_keeps_its_last_pose() {
    let cape = "hero = biped_2d(\"hero\") | cloth_cape_2d()\n";
    for (looped, frozen) in [("false", true), ("true", false)] {
        let (rig, clip) = clip_of(&format!("{cape}c = hero | animate(name=\"go\", duration=0.6, fps=20, loop={looped}) | walk_cycle()\n"));
        let svg = render_animated_svg_2d(&rig, Some(&clip));
        let moving: Vec<&str> = svg.split('<').filter(|tag| tag.starts_with("animate")).collect();
        assert!(moving.len() > 10);
        assert!(moving.iter().all(|tag| tag.contains("fill=\"freeze\"") == frozen), "loop={looped}");
    }
}

#[test]
fn parts_change_places_when_the_clip_says() {
    let (rig, clip) = clip_of(&format!(
        "{RIG}c = r | animate(name=\"go\", duration=1, fps=20, loop=false) | actuate(\"spin\", from=0, to=40) \
         | draw_order(time=0.25, order=[\"hat\", \"arm\", \"torso\"]) | draw_order(time=0.75, order=[\"torso\", \"arm\", \"hat\"])\n"
    ));
    let svg = render_animated_svg_2d(&rig, Some(&clip));
    let layers: Vec<&str> = svg.split("<g class=\"order\"").skip(1).collect();
    assert!(layers.len() >= 2, "one order only");
    for t in [0.0, 0.2, 0.3, 0.7, 0.8, 1.0] {
        let shown: Vec<Vec<&str>> = layers
            .iter()
            .filter(|layer| {
                let list = |key: &str| layer.split(&format!("{key}=\"")).nth(1).unwrap().split('"').next().unwrap().split(';').collect::<Vec<_>>();
                let times = list("keyTimes");
                let now = times.iter().rposition(|k| k.parse::<f64>().unwrap() <= t).unwrap();
                list("values")[now] == "visible"
            })
            .map(|layer| {
                let mut named: Vec<(usize, &str)> = rig
                    .links
                    .iter()
                    .filter_map(|l| {
                        let at = layer.find(&format!("<g id=\"{}\"", l.name)).or_else(|| layer.find(&format!("<use href=\"#{}\"", l.name)));
                        at.map(|at| (at, l.name.as_str()))
                    })
                    .collect();
                named.sort();
                named.into_iter().map(|(_, name)| name).collect()
            })
            .collect();
        let want: Vec<&str> = clip.draw_order_at(&rig, t).iter().map(|l| rig.links[l.0].name.as_str()).collect();
        assert_eq!(shown, [want], "at {t} s");
    }
}

/// The edge of a shape on an empty picture has the colour of the shape, and only fades.
#[test]
fn edges_keep_their_colour() {
    let mut canvas = Canvas2D::new_transparent(4, 4);
    for y in 0..4 {
        canvas.blend_pixel(0, y, [240, 100, 20, 255]);
    }
    let small = canvas.downsample_box_rgba(4);
    assert_eq!(small, [240, 100, 20, 64]);
    assert_eq!(Canvas2D::new_transparent(2, 2).downsample_box_rgba(2), [0, 0, 0, 0]);
}

/// Spine and Godot turn by the difference of two keys as well.
#[test]
fn a_wheel_in_spine_and_godot_goes_on_round() {
    let mut engine = BoneDryEngine::new_in_memory();
    engine.eval_script(&format!("{RIG}c = r | animate(name=\"go\", duration=2, fps=20) | actuate(\"spin\", from=0, to=720, ease=\"linear\", continuous=true) | export(out=[\"w.spine.json\", \"w.godot2d.tscn\"])\n"), false, &[], None).unwrap();
    let files = engine.take_captured_outputs();
    let doc: serde_json::Value = serde_json::from_slice(&files[0].bytes).unwrap();
    let keys = doc["animations"]["go"]["bones"]["arm"]["rotate"].as_array().unwrap();
    let turns: Vec<f64> = keys.iter().map(|k| k["value"].as_f64().unwrap()).collect();
    assert!((turns[turns.len() - 1] - turns[0]).abs() > 700.0, "{turns:?}");
    assert!(turns.windows(2).all(|w| (w[1] - w[0]).abs() < 30.0), "{turns:?}");
    let scene = String::from_utf8(files[1].bytes.clone()).unwrap();
    let track = scene.split("arm:rotation").nth(1).unwrap().split("\"values\": [").nth(1).unwrap().split(']').next().unwrap();
    let turns: Vec<f64> = track.split(", ").map(|v| v.parse().unwrap()).collect();
    assert!(turns.windows(2).all(|w| (w[1] - w[0]).abs() < 0.6), "{turns:?}");
}

/// Held things, bare edges and skins stand in a drawing where they stand in a PNG picture, and a tag, not a name,
/// makes a wheel or a head (BONEDRY-0095).
#[test]
fn a_drawing_holds_what_a_png_picture_holds() {
    let (rig, clip) = clip_of("r = biped_2d(\"hero\") | cloth_cape(\"cape\") | socket(\"grip\", parent=\"forearm_R\", at=(0.24, 0)) | equip(\"sword\", socket=\"grip\")\nc = r | animate(name=\"go\", duration=0.5, fps=10) | walk_cycle()\n");
    let svg = render_animated_svg_2d(&rig, Some(&clip));
    let places: Vec<usize> = rig
        .draw_items(&rig.draw_order_links())
        .into_iter()
        .filter_map(|item| match item {
            DrawItem2D::Link(l) if rig.links[l.0].mesh.is_none() => None,
            DrawItem2D::Link(l) => Some(rig.links[l.0].name.clone()),
            DrawItem2D::Skinned(k) => Some(format!("skinned_{}", rig.skinned_meshes[k].name)),
            DrawItem2D::Cloth(k) => Some(format!("cloth_{}", rig.cloths[k].name)),
            DrawItem2D::Prop(k) => Some(format!("prop_{}", rig.equipped_props[k].name)),
        })
        .map(|id| svg.find(&format!("<g id=\"{id}\"")).unwrap_or_else(|| panic!("no {id}")))
        .collect();
    assert_eq!(rig.equipped_props.len(), 1);
    assert!(places.is_sorted(), "{places:?}");

    let mut rig = Rig2D::new("track");
    let outline = vec![Vec2::new(-0.2, -0.2), Vec2::new(0.2, -0.2), Vec2::new(0.2, 0.2), Vec2::new(-0.2, 0.2)];
    for (name, tag) in [("roller", "wheel"), ("wheel_arch", ""), ("skull", "head"), ("road", "")] {
        let id = rig.add_bone_world(name, None, Vec2::ZERO, Vec2::new(1.0, 0.0), 0, None);
        let link = &mut rig.links[id.0];
        link.tags = vec![tag.into()];
        if name == "road" {
            link.mesh = None;
            link.colliders = vec![Shape2D::EdgeChain { points: outline.clone(), closed: false }];
        } else {
            link.mesh = Some(std::sync::Arc::new(Mesh2D::make_polygon(name, &outline)));
        }
    }
    for svg in [render_animated_svg_2d(&rig, None), render_svg_contact_sheet_2d(&rig, None, None)] {
        let count = |what: &str| svg.matches(what).count();
        let tiles = count("fill=\"#e6ecf4\"");
        assert!(tiles >= 1, "the wheel has no hub");
        assert_eq!([count("<polyline"), count("fill=\"#1a1e26\"")], [5 * tiles, tiles], "4 spokes and the road; one eye");
    }
}

/// A slanted part is slanted in the animated drawing as it is in the pictures.
#[test]
fn a_slanted_part_is_slanted_when_animated() {
    let (rig, clip) = clip_of(&format!("{RIG}c = r | animate(name=\"go\", duration=1, fps=10, loop=false) | keyframe(time=0, link=\"hat\", scale=(1.5,2), shear=(15,-20)) | keyframe(time=1, link=\"hat\", angle=30, scale=(1.5,2), shear=(15,-20))\n"));
    let svg = render_animated_svg_2d(&rig, Some(&clip));
    let hat = &svg[svg.find("<g id=\"hat\"").unwrap()..];
    let first = |kind: &str| values(hat, kind).first().map_or(0.0, |v| v[0]);
    let scale = hat.lines().find(|l| l.contains("type=\"scale\"")).unwrap().split("values=\"").nth(1).unwrap().split(';').next().unwrap();
    let (sx, sy) = scale.split_once(' ').map(|(x, y)| (x.parse::<f64>().unwrap(), y.parse::<f64>().unwrap())).unwrap();
    let pose = clip.sample_link_pose(rig.link_id("hat").unwrap(), 0.0).unwrap();
    for p in [Vec2::new(0.2, 0.2), Vec2::new(-0.2, 0.2)] {
        // As a browser does it: down is positive.
        let (x, y) = (sx * p.x, -sy * p.y);
        let x = x + y * first("skewX").to_radians().tan();
        let (sin, cos) = first("rotate").to_radians().sin_cos();
        let drawn = Vec2::new(cos * x - sin * y, -(sin * x + cos * y));
        let want = pose.transform_point(p) - pose.pos;
        assert!((drawn - want).length() < 0.002, "{p:?} is at {drawn:?}, not at {want:?}");
    }
}
