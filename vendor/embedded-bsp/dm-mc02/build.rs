//! Puts this board's memory.x where cortex-m-rt's link.x finds it, for every firmware built on
//! this crate: a dependency's link search path reaches the final link, so no firmware keeps a copy.

#![forbid(unsafe_code)]

use std::{env, fs, path::PathBuf};

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy("memory.x", out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
}
