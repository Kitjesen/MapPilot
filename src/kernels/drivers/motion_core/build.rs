use std::env;
use std::fs;
use std::path::{Path, PathBuf};

fn main() {
    println!("cargo:rerun-if-env-changed=LINGTU_UNITREE_SDK2_PREFIX");
    if env::var_os("CARGO_FEATURE_GO2").is_none() {
        return;
    }

    println!("cargo:rerun-if-changed=cpp/go2_bridge.h");
    println!("cargo:rerun-if-changed=cpp/go2_bridge.cpp");

    let prefix = env::var("LINGTU_UNITREE_SDK2_PREFIX")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| "/opt/unitree_robotics".to_string());
    let prefix_path = PathBuf::from(&prefix);
    let include_root = prefix_path.join("include");
    let lib_dir = prefix_path.join("lib");

    let mut build = cc::Build::new();
    build
        .cpp(true)
        .std("c++17")
        .file("cpp/go2_bridge.cpp")
        .include("cpp")
        .include(&include_root)
        .include(include_root.join("ddscxx"))
        .warnings(true);

    let iceoryx_dir = include_root.join("iceoryx");
    if let Ok(entries) = fs::read_dir(&iceoryx_dir) {
        for entry in entries.flatten() {
            let p = entry.path();
            if p.is_dir() {
                build.include(p);
            }
        }
    }

    build.compile("lingtu_go2_bridge");

    if Path::new(&lib_dir).exists() {
        println!("cargo:rustc-link-search=native={}", lib_dir.display());
    } else {
        println!("cargo:rustc-link-search=native={prefix}/lib");
    }
    println!("cargo:rustc-link-lib=unitree_sdk2");
    println!("cargo:rustc-link-lib=ddscxx");
    println!("cargo:rustc-link-lib=ddsc");
    println!("cargo:rustc-link-lib=pthread");
    println!("cargo:rustc-link-arg-bin=lingtu_driver=-Wl,-rpath,{prefix}/lib");
    println!("cargo:rustc-link-arg-bin=lingtu_driver=-Wl,--disable-new-dtags");
}
