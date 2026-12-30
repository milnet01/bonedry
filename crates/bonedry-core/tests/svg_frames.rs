//! A symbol and a nested drawing show only what lies in their frame (BONEDRY-0136).

use bonedry_core::d2::svg_import::{parse_svg_str, SvgImportOptions, SvgPart};

fn read(body: &str) -> Vec<SvgPart> {
    let opts = SvgImportOptions { ppu: 1.0, ..Default::default() };
    parse_svg_str(&format!("<svg height='100'>{body}</svg>"), &opts).unwrap()
}

/// `body` draws one part with these bounds (left, top, right, bottom, as SVG counts) and this area.
#[track_caller]
fn check(body: &str, bounds: [f64; 4], area: f64) {
    let parts = read(body);
    assert_eq!(parts.len(), 1, "{body}: {} parts", parts.len());
    let mesh = &parts[0].mesh;
    let (extent, center) = (mesh.aabb(), parts[0].center_world);
    let (lo, hi) = (center + extent.min, center + extent.max);
    let got = [lo.x, 100.0 - hi.y, hi.x, 100.0 - lo.y];
    assert!(got.iter().zip(bounds).all(|(a, b)| (*a - b).abs() < 1e-8), "{body}: bounds {got:?}, not {bounds:?}");
    let turned = |[a, b, c]: [usize; 3]| (mesh.positions[b] - mesh.positions[a]).cross(mesh.positions[c] - mesh.positions[a]) * 0.5;
    let sum: f64 = mesh.indices.iter().map(|t| turned(t.map(|i| i as usize))).sum();
    assert!((sum - area).abs() < 1e-8, "{body}: area {sum}, not {area}");
    let outline = bonedry_core::d2::triangulate::polygon_signed_area(&mesh.outline);
    assert!((outline - area).abs() < 1e-8, "{body}: outline round {outline}, not {area}");
}

fn symbol(attrs: &str, transform: &str) -> String {
    format!("<symbol id='s' {attrs}><rect x='5' width='10' height='4'/></symbol><use href='#s' width='10' height='10' transform='{transform}'/>")
}

#[test]
fn a_symbol_cuts_off_what_lies_outside() {
    check(&symbol("", ""), [5., 0., 10., 4.], 20.);
    let s = 0.5f64.sqrt();
    check(&symbol("", "rotate(45)"), [s, 5.0 * s, 10.0 * s, 14.0 * s], 20.);
    check(&symbol("", "scale(-1 1)"), [-10., 0., -5., 4.], 20.);
}

#[test]
fn what_is_not_shown_makes_no_part_and_takes_no_name() {
    let body = "<svg width='10' height='10'><rect x='11' width='2' height='2'/>\
                <svg x='20' width='5' height='5'><rect x='-20' width='25' height='5'/></svg></svg><rect x='12' width='3' height='4'/>";
    check(body, [12., 0., 15., 4.], 12.);
    assert_eq!(read(body)[0].name, "svg_part_1");
    for transform in ["scale(0)", "scale(1e999)", "rotate(1e999)"] {
        check(&format!("{}<rect width='3' height='2'/>", symbol("", transform)), [0., 0., 3., 2.], 6.);
    }
}

#[test]
fn a_background_far_larger_than_its_frame_fills_it() {
    let nested = |body: &str| format!("<svg width='10' height='10'>{body}</svg>");
    check(&nested("<rect x='-500000' y='-500000' width='1000000' height='1000000'/>"), [0., 0., 10., 10.], 100.);
}

/// Smoothing over a mesh goes from corner to corner, so pieces that meet share their corners.
#[test]
fn the_pieces_of_a_cut_shape_hang_together() {
    let mesh = &read("<svg width='10' height='10'><circle cx='10' cy='5' r='4'/></svg>")[0].mesh;
    let apart = |a: usize, b: usize| (mesh.positions[a] - mesh.positions[b]).length() > 1e-9;
    let n = mesh.positions.len();
    assert!((0..n).all(|a| (a + 1..n).all(|b| apart(a, b))), "{:?}", mesh.positions);
}

#[test]
fn overflow_is_read_from_attribute_style_and_sheet() {
    check(&symbol("overflow='visible'", ""), [5., 0., 15., 4.], 40.);
    check(&symbol("style='overflow:auto'", ""), [5., 0., 15., 4.], 40.);
    check(&symbol("overflow='scroll'", ""), [5., 0., 10., 4.], 20.);
    check(&format!("<style>symbol{{overflow:visible}}</style>{}", symbol("overflow='hidden'", "")), [5., 0., 15., 4.], 40.);
}

#[test]
fn a_shape_inside_its_frame_is_left_as_it_is() {
    let rect = "<rect width='5' height='4'/>";
    let plain = read(rect);
    for frame in ["width='5' height='4'", "width='2'"] {
        let parts = read(&format!("<svg {frame}>{rect}</svg>"));
        assert_eq!(parts[0].mesh.positions, plain[0].mesh.positions, "{frame}");
        assert_eq!(parts[0].mesh.indices, plain[0].mesh.indices, "{frame}");
    }
}

#[test]
fn frames_in_frames_show_what_both_do() {
    check(
        "<svg x='2' width='10' height='10'><svg x='6' y='3' width='9' height='9'><rect x='-5' y='-5' width='20' height='20'/></svg></svg>",
        [8., 3., 12., 10.],
        28.,
    );
}

#[test]
fn the_frame_and_not_the_view_box_cuts() {
    check("<svg width='20' height='10' viewBox='0 0 10 10'><rect x='-8' width='10' height='4'/></svg>", [0., 0., 7., 4.], 28.);
    let slice = "<svg width='20' height='10' viewBox='0 0 10 10' preserveAspectRatio='xMidYMid slice'><rect width='10' height='10'/></svg>";
    check(slice, [0., 0., 20., 10.], 200.);
}

#[test]
fn a_hollow_shape_cut_in_two_stays_one_part() {
    check("<svg width='5' height='10'><path d='M10 0V10H0V8H8V2H0V0Z'/></svg>", [0., 0., 5., 10.], 20.);
}

#[test]
fn frames_without_end_are_refused() {
    // Every frame is turned a little against the one around it, so what is left of them gets ever more sides.
    let deep = "<svg width='9' height='9'><g transform='rotate(1 4.5 4.5)'>".repeat(100_000);
    let err = parse_svg_str(&format!("<svg>{deep}<rect width='9' height='9'/>"), &SvgImportOptions::default()).err();
    assert!(err.as_ref().is_some_and(|e| e.contains("too many")), "{err:?}");
}
