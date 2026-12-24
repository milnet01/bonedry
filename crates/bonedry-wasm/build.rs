fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    let is = |key: &str, value: &str| std::env::var(key).as_deref() == Ok(value);
    // The linker pads each address to five bytes unless told otherwise, and refuses to be told in a debug build.
    if is("CARGO_CFG_TARGET_ARCH", "wasm32") && is("DEBUG", "false") {
        println!("cargo:rustc-link-arg-cdylib=--compress-relocations");
    }
}
