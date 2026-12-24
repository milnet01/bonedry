//! Leaves the unwind tables out of the Linux release program (about 250 KB).
//! That build aborts on a panic (`panic = "abort"` in the workspace Cargo.toml) and catches none,
//! so nothing in it reads them; a panic still prints its message and its place, but no backtrace.
//! Only the program is linked this way, not the tests.

fn main() {
    println!("cargo::rerun-if-changed=build.rs");
    println!("cargo::rerun-if-changed=no-unwind-tables.ld");
    let is = |key: &str, value: &str| std::env::var(key).is_ok_and(|v| v == value);
    if is("PROFILE", "release") && is("CARGO_CFG_TARGET_OS", "linux") {
        let script = concat!(env!("CARGO_MANIFEST_DIR"), "/no-unwind-tables.ld");
        println!("cargo::rustc-link-arg-bins=-Wl,--no-eh-frame-hdr,-T,{script}");
    }
}
