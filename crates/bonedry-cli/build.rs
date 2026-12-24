//! Leaves the unwind tables out of the release program (about 250 KB) when `BONEDRY_NO_UNWIND_TABLES` is
//! set, as the CI and release builds do. That build aborts on a panic (`panic = "abort"` in the workspace
//! Cargo.toml) and catches none, so nothing in it reads them; a panic still prints its message and its
//! place, but no backtrace. Not on by default, as the mold linker cannot read the script, and only for
//! glibc, as musl's start files refer to the tables.

fn main() {
    println!("cargo::rerun-if-changed=build.rs");
    println!("cargo::rerun-if-changed=no-unwind-tables.ld");
    println!("cargo::rerun-if-env-changed=BONEDRY_NO_UNWIND_TABLES");
    let is = |key: &str, value: &str| std::env::var(key).is_ok_and(|v| v == value);
    let glibc = is("CARGO_CFG_TARGET_OS", "linux") && is("CARGO_CFG_TARGET_ENV", "gnu");
    if std::env::var_os("BONEDRY_NO_UNWIND_TABLES").is_some() && is("PROFILE", "release") && glibc {
        let script = concat!(env!("CARGO_MANIFEST_DIR"), "/no-unwind-tables.ld");
        for arg in ["-Wl,--no-eh-frame-hdr", "-T", script] {
            println!("cargo::rustc-link-arg-bins={arg}");
        }
    }
}
