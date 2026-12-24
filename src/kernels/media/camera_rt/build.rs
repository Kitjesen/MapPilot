use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

#[derive(Default)]
struct LinkFlags {
    search_dirs: Vec<String>,
    libs: Vec<String>,
    rpaths: Vec<String>,
}

fn main() {
    println!("cargo:rerun-if-changed=cpp/video_encoder_backend.hpp");
    println!("cargo:rerun-if-changed=cpp/video_encoder_backend.cpp");
    println!("cargo:rerun-if-changed=cpp/video_encoder_c_api.cpp");
    println!("cargo:rerun-if-env-changed=PKG_CONFIG_PATH");
    println!("cargo:rerun-if-env-changed=PKG_CONFIG_SYSROOT_DIR");
    println!("cargo:rerun-if-env-changed=PKG_CONFIG_ALLOW_CROSS");
    println!("cargo:rerun-if-env-changed=LINGTU_HOBOT_ROOT");

    // The C++ H.264 encoder backend (Hobot MediaCodec / V4L2 M2M / libx264) uses Linux APIs.
    if env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("linux") {
        return;
    }

    let mut build = cc::Build::new();
    build
        .cpp(true)
        .std("c++17")
        .file("cpp/video_encoder_backend.cpp")
        .file("cpp/video_encoder_c_api.cpp")
        .include("cpp")
        .warnings(true);

    let is_cross = env::var("TARGET").ok() != env::var("HOST").ok();
    let mut links = LinkFlags::default();
    configure_x264(&mut build, &mut links, is_cross);
    configure_hobot(&mut build, &mut links, is_cross);

    // Emit static archive first so GNU ld resolves downstream shared libraries after it.
    build.compile("lingtu_video_enc_backend");

    for dir in &links.search_dirs {
        println!("cargo:rustc-link-search=native={dir}");
    }
    for lib in &links.libs {
        println!("cargo:rustc-link-lib={lib}");
    }
    println!("cargo:rustc-link-lib=pthread");
    for rpath in &links.rpaths {
        println!("cargo:rustc-link-arg-bin=lingtu_video_enc=-Wl,-rpath,{rpath}");
        println!("cargo:rustc-link-arg-bin=lingtu_video_enc=-Wl,--disable-new-dtags");
    }
}

fn configure_x264(build: &mut cc::Build, links: &mut LinkFlags, is_cross: bool) {
    if is_cross
        && env::var("PKG_CONFIG_SYSROOT_DIR").ok().filter(|s| !s.trim().is_empty()).is_none()
        && env::var("PKG_CONFIG_ALLOW_CROSS").as_deref() != Ok("1")
    {
        return;
    }
    if let Some((includes, lib_dirs, libs)) = probe_pkg_config("x264") {
        build.define("LINGTU_HAS_X264", None);
        for inc in includes {
            build.include(inc);
        }
        links.search_dirs.extend(lib_dirs);
        links.libs.extend(libs);
        return;
    }

    let inc_candidates = ["/usr/include", "/usr/local/include"];
    let lib_candidates = [
        "/usr/lib/aarch64-linux-gnu",
        "/usr/lib/x86_64-linux-gnu",
        "/usr/lib",
        "/usr/local/lib",
        "/usr/lib64",
    ];
    let inc = inc_candidates
        .iter()
        .find(|d| Path::new(d).join("x264.h").is_file());
    let lib_dir = lib_candidates.iter().find(|d| {
        let p = Path::new(d);
        p.join("libx264.so").exists() || p.join("libx264.a").exists()
    });
    if let (Some(inc), Some(lib_dir)) = (inc, lib_dir) {
        build.define("LINGTU_HAS_X264", None);
        build.include(inc);
        links.search_dirs.push((*lib_dir).to_owned());
        links.libs.push("x264".to_owned());
    }
}

fn configure_hobot(build: &mut cc::Build, links: &mut LinkFlags, is_cross: bool) {
    let explicit_root = env::var("LINGTU_HOBOT_ROOT")
        .ok()
        .filter(|s| !s.trim().is_empty());
    if is_cross && explicit_root.is_none() {
        return;
    }
    let root = explicit_root.unwrap_or_else(|| "/usr/hobot".to_owned());
    let hobot_inc = PathBuf::from(&root).join("include");
    let hobot_lib = PathBuf::from(&root).join("lib");

    let inc_dir = [hobot_inc.as_path(), Path::new("/usr/include")]
        .into_iter()
        .find(|d| {
            d.join("hb_media_basic_types.h").is_file() && d.join("hb_media_codec.h").is_file()
        });
    let lib_dir = [
        hobot_lib.as_path(),
        Path::new("/usr/lib"),
        Path::new("/usr/lib/aarch64-linux-gnu"),
    ]
    .into_iter()
    .find(|d| d.join("libmultimedia.so").exists() || d.join("libmultimedia.a").exists());

    if let (Some(inc), Some(lib)) = (inc_dir, lib_dir) {
        let lib_str = lib.display().to_string();
        build.define("LINGTU_HAS_HOBOT_MEDIACODEC", None);
        build.include(inc);
        links.search_dirs.push(lib_str.clone());
        links.libs.push("multimedia".to_owned());
        if lib.join("libhbmem.so").exists() || lib.join("libhbmem.a").exists() {
            links.libs.push("hbmem".to_owned());
        }
        if !lib_str.starts_with("/usr/lib") {
            links.rpaths.push(lib_str);
        }
    }
}

fn probe_pkg_config(pkg: &str) -> Option<(Vec<String>, Vec<String>, Vec<String>)> {
    let ok = Command::new("pkg-config")
        .args(["--exists", pkg])
        .status()
        .ok()?
        .success();
    if !ok {
        return None;
    }
    let out = Command::new("pkg-config")
        .args(["--cflags", "--libs", pkg])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let text = String::from_utf8_lossy(&out.stdout);
    let mut includes = Vec::new();
    let mut lib_dirs = Vec::new();
    let mut libs = Vec::new();
    for tok in text.split_whitespace() {
        if let Some(v) = tok.strip_prefix("-I") {
            if !v.is_empty() {
                includes.push(v.to_owned());
            }
        } else if let Some(v) = tok.strip_prefix("-L") {
            if !v.is_empty() {
                lib_dirs.push(v.to_owned());
            }
        } else if let Some(v) = tok.strip_prefix("-l") {
            if !v.is_empty() {
                libs.push(v.to_owned());
            }
        }
    }
    if libs.is_empty() {
        libs.push(pkg.to_owned());
    }
    Some((includes, lib_dirs, libs))
}
