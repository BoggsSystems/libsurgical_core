use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

fn find_openssl_dirs() -> (Option<PathBuf>, Option<PathBuf>) {
    if let (Ok(inc), Ok(lib)) = (env::var("OPENSSL_INCLUDE_DIR"), env::var("OPENSSL_LIB_DIR")) {
        return (Some(PathBuf::from(inc)), Some(PathBuf::from(lib)));
    }
    if let Ok(dir) = env::var("OPENSSL_DIR") {
        let base = PathBuf::from(dir);
        let inc = base.join("include");
        let lib = base.join("lib");
        if inc.join("openssl/ssl.h").exists() {
            return (Some(inc), Some(lib));
        }
    }

    let candidates = [
        "/opt/homebrew/opt/openssl@3",
        "/usr/local/opt/openssl@3",
        "/opt/homebrew/opt/openssl",
        "/usr/local/opt/openssl",
        "/usr",
    ];
    for prefix in candidates {
        let base = Path::new(prefix);
        let inc = base.join("include");
        if inc.join("openssl/ssl.h").exists() {
            let lib = if base.join("lib").exists() {
                Some(base.join("lib"))
            } else {
                None
            };
            return (Some(inc), lib);
        }
    }
    (None, None)
}

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/tls13_shim.c");
    println!("cargo:rerun-if-env-changed=OPENSSL_DIR");
    println!("cargo:rerun-if-env-changed=OPENSSL_INCLUDE_DIR");
    println!("cargo:rerun-if-env-changed=OPENSSL_LIB_DIR");

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR not set"));
    let (inc_dir, lib_dir) = find_openssl_dirs();

    let cc = env::var("CC").unwrap_or_else(|_| "cc".to_string());
    let obj_path = out_dir.join("tls13_shim.o");
    let lib_path = out_dir.join("libtls13_shim.a");

    let mut cmd = Command::new(&cc);
    cmd.arg("-O2")
        .arg("-fPIC")
        .arg("-Wall")
        .arg("-Wextra")
        .arg("-c")
        .arg("src/tls13_shim.c")
        .arg("-o")
        .arg(&obj_path);

    if let Some(ref inc) = inc_dir {
        cmd.arg(format!("-I{}", inc.display()));
    }
    if let Ok(sysroot) = env::var("SDKROOT") {
        if !sysroot.is_empty() && cfg!(target_os = "macos") {
            cmd.arg("-isysroot").arg(sysroot);
        }
    }

    let status = cmd
        .status()
        .unwrap_or_else(|e| panic!("Failed to invoke C compiler {}: {}", cc, e));
    if !status.success() {
        panic!("C compiler failed compiling src/tls13_shim.c");
    }

    let ar = env::var("AR").unwrap_or_else(|_| "ar".to_string());
    let ar_status = Command::new(&ar)
        .arg("rcs")
        .arg(&lib_path)
        .arg(&obj_path)
        .status()
        .unwrap_or_else(|e| panic!("Failed to invoke ar {}: {}", ar, e));
    if !ar_status.success() {
        panic!("ar failed creating libtls13_shim.a");
    }

    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=tls13_shim");

    if let Some(lib) = lib_dir {
        println!("cargo:rustc-link-search=native={}", lib.display());
    }
    println!("cargo:rustc-link-lib=ssl");
    println!("cargo:rustc-link-lib=crypto");
}
