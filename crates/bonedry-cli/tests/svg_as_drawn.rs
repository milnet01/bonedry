//! A drawing comes in with the fills and the shapes a viewer shows (BONEDRY-0056).

use bonedry_core::d2::{parse_svg_str, SvgImportOptions, SvgPart};

fn read(body: &str) -> Vec<SvgPart> {
    parse_svg_str(&format!("<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 100 100\">{body}</svg>"), &SvgImportOptions::default()).unwrap_or_else(|e| panic!("{e}: {body}"))
}

const BOX: &str = "width=\"10\" height=\"10\"";

/// The fill of a square with these attributes, 0 to 255 a channel.
fn fill(attrs: &str) -> [u8; 4] {
    let parts = read(&format!("<rect {BOX} {attrs}/>"));
    parts[0].mesh.style.fill.map(|c| (c * 255.0).round() as u8)
}

#[test]
fn every_way_to_write_a_colour_is_read() {
    for (attrs, want) in [
        ("fill=\"#ff8000\"", [255, 128, 0, 255]),
        ("fill=\"#f80\"", [255, 136, 0, 255]),
        ("fill=\"#ff800080\"", [255, 128, 0, 128]),
        ("fill=\"red\"", [255, 0, 0, 255]),
        ("fill=\"RebeccaPurple\"", [102, 51, 153, 255]),
        ("fill=\"rgb(255, 128, 0)\"", [255, 128, 0, 255]),
        ("fill=\"rgb(100%, 50%, 0%)\"", [255, 128, 0, 255]),
        ("fill=\"rgba(255 128 0 / 50%)\"", [255, 128, 0, 128]),
        ("fill=\"hsl(120, 100%, 25%)\"", [0, 128, 0, 255]),
        ("fill=\"currentColor\" color=\"#010203\"", [1, 2, 3, 255]),
        ("fill=\"#ff8000\" fill-opacity=\"0.5\"", [255, 128, 0, 128]),
        ("fill=\"#ff8000\" opacity=\"50%\"", [255, 128, 0, 128]),
        // A style wins over an attribute.
        ("fill=\"red\" style=\"fill: #00f !important\"", [0, 0, 255, 255]),
        // No fill named, or one no viewer knows, is black.
        ("", [0, 0, 0, 255]),
        ("fill=\"notacolour\"", [0, 0, 0, 255]),
    ] {
        assert_eq!(fill(attrs), want, "{attrs}");
    }
    let inherited = read(&format!("<g fill=\"#0a0b0c\"><rect {BOX}/><rect {BOX} fill=\"inherit\"/><rect {BOX} fill=\"notacolour\"/></g>"));
    assert!(inherited.iter().all(|p| (p.mesh.style.fill[2] * 255.0).round() == 12.0));
}

#[test]
fn a_shape_without_fill_is_an_outline_or_nothing() {
    let parts = read(&format!("<rect id=\"ring\" {BOX} fill=\"none\" stroke=\"#f00\"/><rect id=\"ghost\" {BOX} fill=\"none\"/><g fill=\"none\"><rect id=\"ghost2\" {BOX}/></g><rect id=\"last\" {BOX}/>"));
    assert_eq!(parts.iter().map(|p| p.name.as_str()).collect::<Vec<_>>(), ["ring", "last"]);
    assert_eq!(parts[0].mesh.style.fill[3], 0.0);
    assert!(parts[0].mesh.style.stroke.is_some());
    // stroke="none" on a group means it as well.
    assert!(read(&format!("<g stroke=\"none\"><rect {BOX}/></g>"))[0].mesh.style.stroke.is_none());
}

#[test]
fn a_gradient_gives_its_middle_colour() {
    let grad = "<defs><linearGradient id=\"a\"><stop stop-color=\"#000\"/><stop style=\"stop-color:#fff\"/></linearGradient><radialGradient id=\"b\" xlink:href=\"#a\"/></defs>";
    for id in ["a", "b"] {
        let parts = read(&format!("{grad}<rect {BOX} fill=\"url(#{id})\"/>"));
        assert!((parts[0].mesh.style.fill[0] - 0.5).abs() < 0.01, "{id}: {:?}", parts[0].mesh.style.fill);
    }
    assert_eq!(fill("fill=\"url(#gone) #0f0\""), [0, 255, 0, 255]);
}

#[test]
fn a_class_from_the_style_sheet_colours_its_shapes() {
    let sheet = "<style><![CDATA[ /* art */ .cls-1, .x { fill: #102030; } .cls-2{fill:none;stroke:#f00} ]]></style>";
    let parts = read(&format!("{sheet}<rect {BOX} class=\"big cls-1\" fill=\"red\"/><rect {BOX} class=\"cls-2\"/>"));
    assert_eq!((parts[0].mesh.style.fill[0] * 255.0).round(), 16.0);
    assert_eq!(parts[1].mesh.style.fill[3], 0.0);
}

#[test]
fn helper_shapes_and_hidden_ones_stay_out() {
    let mut body = String::new();
    for tag in ["defs", "clipPath", "mask", "symbol", "pattern", "marker"] {
        body += &format!("<{tag} id=\"h{tag}\"><g><rect id=\"in_{tag}\" {BOX}/></g></{tag}>");
    }
    body += &format!("<!-- <rect id=\"comment\" {BOX}/> --><g display=\"none\"><g><rect id=\"off\" {BOX}/></g></g><rect id=\"off2\" style=\"display:none\" {BOX}/>");
    body += &format!("<g visibility=\"hidden\"><rect id=\"off3\" {BOX}/><rect id=\"on\" visibility=\"visible\" {BOX}/></g><g opacity=\"0\"><rect id=\"off4\" {BOX}/></g><rect id=\"end\" {BOX}/>");
    let names: Vec<String> = read(&body).into_iter().map(|p| p.name).collect();
    assert_eq!(names, ["on", "end"]);
}

#[test]
fn a_symbol_shows_where_it_is_used() {
    let body = format!("<defs><rect id=\"r\" {BOX}/></defs><symbol id=\"s\"><rect id=\"in\" {BOX}/></symbol>\
        <use href=\"#r\" x=\"20\" fill=\"#0000ff\"/><use xlink:href=\"#r\" transform=\"translate(40 0)\"/><use href=\"#s\" y=\"50\"/>");
    let parts = read(&body);
    let at: Vec<(i32, i32)> = parts.iter().map(|p| ((p.center_world.x * 100.0).round() as i32, (p.center_world.y * 100.0).round() as i32)).collect();
    assert_eq!(at, [(25, 95), (45, 95), (5, 45)]);
    assert_eq!(parts[0].mesh.style.fill, [0.0, 0.0, 1.0, 1.0]);
    // Two parts never share a name.
    assert_eq!(parts.iter().map(|p| p.name.as_str()).collect::<Vec<_>>(), ["r", "r_2", "in"]);
}

#[test]
fn a_drawing_that_uses_itself_ends() {
    let opts = SvgImportOptions::default();
    assert!(parse_svg_str(&format!("<svg><g id=\"a\"><rect {BOX}/><use href=\"#a\"/></g></svg>"), &opts).is_ok_and(|p| p.len() < 100));
    // Ten uses of ten uses, twelve deep.
    let mut bomb = format!("<svg><defs><rect id=\"l0\" {BOX}/>");
    for k in 1..12 {
        bomb += &format!("<g id=\"l{k}\">{}</g>", format!("<use href=\"#l{}\"/>", k - 1).repeat(10));
    }
    bomb += "</defs><use href=\"#l11\"/></svg>";
    let started = std::time::Instant::now();
    assert!(parse_svg_str(&bomb, &opts).is_err());
    assert!(started.elapsed().as_secs() < 20);
}

/// Left, top, width and height of each part, in the units of a view 100 high.
fn boxes(body: &str) -> Vec<[i32; 4]> {
    read(body).iter().map(|p| {
        let area = p.mesh.aabb();
        let (lo, hi) = (p.center_world + area.min, p.center_world + area.max);
        [lo.x, 1.0 - hi.y, hi.x - lo.x, hi.y - lo.y].map(|v| (v * 100.0).round() as i32)
    }).collect()
}

#[test]
fn a_symbol_fills_the_frame_it_is_given() {
    let icon = |attrs: &str| format!("<symbol id=\"i\" viewBox=\"0 0 24 24\" {attrs}><rect width=\"24\" height=\"12\"/></symbol>");
    let used = |attrs: &str, frame: &str| boxes(&format!("{}<use href=\"#i\" {frame}/>", icon(attrs)))[0];
    assert_eq!(used("", "width=\"48\" height=\"48\""), [0, 0, 48, 24]);
    assert_eq!(used("", "x=\"10\" y=\"20\" width=\"48\" height=\"48\""), [10, 20, 48, 24]);
    // Without a size it takes the whole view, and a share is a share of the view.
    assert_eq!(used("", ""), [0, 0, 100, 50]);
    assert_eq!(used("", "width=\"50%\" height=\"50%\""), [0, 0, 50, 25]);
    // It keeps its shape in the middle of a wider frame, unless told not to.
    assert_eq!(used("", "width=\"72\" height=\"24\""), [24, 0, 24, 12]);
    assert_eq!(used("preserveAspectRatio=\"xMinYMin\"", "width=\"72\" height=\"24\""), [0, 0, 24, 12]);
    assert_eq!(used("preserveAspectRatio=\"none\"", "width=\"72\" height=\"24\""), [0, 0, 72, 12]);
    assert_eq!(boxes("<svg x=\"10\" y=\"20\" width=\"50\" height=\"50\" viewBox=\"5 5 10 10\"><rect x=\"5\" y=\"5\" width=\"5\" height=\"5\"/></svg>"), [[10, 20, 25, 25]]);
    // A frame of no size shows nothing.
    assert_eq!(boxes(&format!("{}<use href=\"#i\" width=\"0\" height=\"9\"/><rect {BOX}/>", icon(""))), [[0, 0, 10, 10]]);
}

#[test]
fn a_style_sheet_names_shapes_by_kind_id_and_class() {
    let sheet = "<style>#a{fill:#010000} .b{fill:#020000} rect{fill:#030000} rect.c{fill:#040000} circle.b{fill:#050000} .b.c{fill:#060000} *{fill:#070000} g .b{fill:#080000}</style>";
    for (attrs, want) in [("id=\"a\" class=\"b\"", 1), ("class=\"b\"", 2), ("", 3), ("class=\"c\"", 4), ("class=\"b c\"", 6), ("id=\"z\"", 3)] {
        assert_eq!((read(&format!("{sheet}<rect {BOX} {attrs}/>"))[0].mesh.style.fill[0] * 255.0).round(), f32::from(want as u8), "{attrs}");
    }
    assert_eq!((read(&format!("{sheet}<polygon points=\"0,0 9,0 0,9\"/>"))[0].mesh.style.fill[0] * 255.0).round(), 7.0);
}

/// Files made to keep the reader busy are refused, or read, in good time.
#[test]
fn a_heavy_style_sheet_or_gradient_does_not_hang() {
    let started = std::time::Instant::now();
    let opts = SvgImportOptions::default();
    let stops = "<stop stop-color=\"#fff\"/>".repeat(20_000);
    let grads = format!("<svg><linearGradient id=\"g\">{stops}</linearGradient>{}<rect {BOX}/></svg>", "<g fill=\"url(#g)\"/>".repeat(40_000));
    let _ = parse_svg_str(&grads, &opts);
    let rules = format!("<svg><style>{}</style>{}</svg>", "rect{x:y}".repeat(50_000), format!("<rect {BOX}/>").repeat(15_000));
    let _ = parse_svg_str(&rules, &opts);
    // A selector that fails at its outermost name, and one as long as the drawing is deep.
    let nested = |names: usize, deep: usize| format!("<svg><style>x {}rect{{fill:red}}</style>{}<rect {BOX}/>{}</svg>", "g ".repeat(names), "<g>".repeat(deep), "</g>".repeat(deep));
    assert!(parse_svg_str(&nested(20, 40), &opts).is_ok());
    let _ = parse_svg_str(&nested(100_000, 100_000), &opts);
    assert!(started.elapsed().as_secs() < 20, "{:?}", started.elapsed());
}

#[test]
fn many_rules_for_a_shape_with_many_classes_do_not_hang() {
    let started = std::time::Instant::now();
    let svg = format!("<svg><style>{}</style><rect {BOX} class=\"{}\"/></svg>", ".x{y:z}".repeat(50_000), "a ".repeat(500_000));
    let _ = parse_svg_str(&svg, &SvgImportOptions::default());
    assert!(started.elapsed().as_secs() < 20, "{:?}", started.elapsed());
}

#[test]
fn a_rule_for_print_does_not_reach_the_screen() {
    let red = |sheet: &str| (read(&format!("<style>{sheet}</style><rect {BOX} class=\"a\"/>"))[0].mesh.style.fill[0] * 255.0).round() as i32;
    for (sheet, want) in [
        (".a{fill:#010000} @media print{.a{fill:#ff0000} rect{display:none}} .b{fill:#030000}", 1),
        ("@media print{rect{display:none}} .a{fill:#020000}", 2),
        ("@media screen{.b{fill:#ff0000} .a{fill:#030000}}", 3),
        ("@media all { .a{fill:#040000} }", 4),
        ("@media print, screen { .a{fill:#050000} }", 5),
        (".a{fill:#060000} @media screen and (max-aspect-ratio: 16/9) { .a{fill:#ff0000} rect{display:none} }", 6),
        ("@media print{ /* } */ .a{display:none} } rect{fill:#070000}", 7),
        ("@import url(\"x.css\"); /* art */ @font-face{font-family:x} @keyframes k{from{fill:red} to{fill:red}} .a{fill:#080000}", 8),
        ("@supports (display:grid) { @media print{.a{display:none}} } .a{fill:#090000", 9),
    ] {
        assert_eq!(red(sheet), want, "{sheet}");
    }
}

#[test]
fn a_length_in_em_is_a_length() {
    let icon = "<symbol id=\"i\" viewBox=\"0 0 24 24\"><rect width=\"24\" height=\"12\"/></symbol>";
    let used = |frame: &str| boxes(&format!("{icon}<use href=\"#i\" {frame}/>"))[0];
    assert_eq!(used("width=\"2em\" height=\"2em\""), [0, 0, 32, 16]);
    assert_eq!(used("width=\"1.5ex\" height=\"3EX\""), [0, 6, 12, 6]);
    assert_eq!(used("width=\"24px\" height=\"24px\""), [0, 0, 24, 12]);
    // What nobody can read is not there.
    assert_eq!(used("width=\"wide\" height=\"em\""), [0, 0, 100, 50]);
}

/// BONEDRY-0130.
#[test]
fn a_style_sheet_reaches_the_shapes_it_names() {
    let green = |css: &str, body: &str| {
        let parts = read(&format!("<style{css}</style>{body}"));
        parts[0].mesh.style.fill[1] > 0.9 && parts[0].mesh.style.fill[0] < 0.1
    };
    let nested = format!("<g class=\"a\"><g id=\"b\"><rect {BOX}/></g></g>");
    for css in [">.a rect{fill:#0f0}", ">.a #b rect{fill:#0f0}", ">#b > rect{fill:#0f0}", ">g>g>rect{fill:#0f0}", ">.a > g rect{fill:#0f0}", ">svg .a rect{fill:#0f0}", ">svg > .a>#b>rect{fill:#0f0}", ">rect{fill:#0f0!important} #b rect{fill:red}"] {
        assert!(green(css, &nested), "{css}");
    }
    for css in [">.a > rect{fill:#0f0}", ">#b .a rect{fill:#0f0}", ">.c rect{fill:#0f0}", " media=\"print\">rect{fill:#0f0}", ">@media print{rect{fill:#0f0}}"] {
        assert!(!green(css, &nested), "{css}");
    }
    assert!(green(" media=\"screen\">rect{fill:#0f0}", &nested));
    // An important rule goes before a plain style of the shape itself, and a rule stops at the end of its group.
    let styled = |own: &str| format!("<rect {BOX} style=\"fill:{own}\"/>");
    assert!(green(">rect{fill:#0f0 ! important}", &styled("red")));
    assert!(green(">rect{fill:red !important}", &styled("#0f0 !important")));
    assert!(!green(">.a rect{fill:#0f0}", &format!("<g class=\"a\"/><rect {BOX}/>")));
    assert!(!green(">.a rect{fill:#0f0}", &format!("<g class=\"a\"><path d=\"\"/></g><rect {BOX}/>")));
}

/// BONEDRY-0130.
#[test]
fn sizes_in_letters_and_shares_are_read() {
    assert_eq!(boxes("<rect x=\"1em\" y=\"10%\" width=\"50%\" height=\"2em\"/>"), [[16, 10, 50, 32]]);
    assert_eq!(boxes("<circle cx=\"50%\" cy=\"50%\" r=\"10%\"/>"), [[40, 40, 20, 20]]);
}
