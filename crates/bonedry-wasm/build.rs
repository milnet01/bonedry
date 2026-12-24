fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    // The linker pads each address to five bytes unless told otherwise.
    if std::env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("wasm32") {
        println!("cargo:rustc-link-arg-cdylib=--compress-relocations");
    }
}
