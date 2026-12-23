use std::{env, fs, path::PathBuf, process::Command};

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=assets/app.rc");
    println!("cargo:rerun-if-changed=assets/app.ico");
    println!("cargo:rerun-if-changed=assets/app.manifest");
    let target = env::var("TARGET").unwrap();
    if target == "x86_64-pc-windows-gnu" {
        // meshopt asks the linker for -lstdc++. Supply a directory with
        // only static archives ahead of MinGW's import libraries, keeping
        // the program independent of the build machine's DLLs.
        let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
        let cxx = env::var("CXX_x86_64_pc_windows_gnu")
            .unwrap_or_else(|_| "x86_64-w64-mingw32-g++".into());
        for lib in ["libstdc++.a", "libwinpthread.a"] {
            let path = Command::new(&cxx)
                .arg(format!("-print-file-name={lib}"))
                .output()
                .unwrap();
            let src = PathBuf::from(String::from_utf8(path.stdout).unwrap().trim());
            if src.is_file() {
                fs::copy(src, out.join(lib)).unwrap();
            }
        }
        println!("cargo:rustc-link-search=native={}", out.display());
        println!("cargo:rustc-link-arg=-static-libgcc");
        println!("cargo:rustc-link-arg=-Wl,--no-insert-timestamp");
    }
    if target.contains("windows") && std::path::Path::new("assets/app.rc").is_file() {
        embed_resource::compile("assets/app.rc", embed_resource::NONE)
            .manifest_required()
            .unwrap();
    }
}
