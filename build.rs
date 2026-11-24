use std::{env, path::PathBuf, process::Command};

fn configure_workshop_runner() {
    println!("cargo:rerun-if-changed=native/workshop_runner.c");
    println!("cargo:rustc-check-cfg=cfg(anycubic_workshop_runner)");
    if !env::var("TARGET")
        .unwrap_or_default()
        .starts_with("x86_64-unknown-linux")
    {
        return;
    }
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let exports = out.join("workshop_kernel32.def");
    let import_library = out.join("workshop_kernel32.lib");
    let object = out.join("workshop_runner.obj");
    let binary = out.join("workshop_runner.exe");
    std::fs::write(
        &exports,
        concat!(
            "LIBRARY kernel32.dll\nEXPORTS\nGetStdHandle\nWriteFile\nReadFile\nCreateFileW\n",
            "CloseHandle\nGetFileSize\nGetEnvironmentVariableW\nSetDllDirectoryW\n",
            "LoadLibraryW\nGetProcAddress\nExitProcess\n"
        ),
    )
    .expect("write Workshop import definitions");
    let succeeded = |command: &mut Command| command.status().is_ok_and(|status| status.success());
    if succeeded(
        Command::new("llvm-dlltool")
            .args(["-m", "i386:x86-64", "-d"])
            .arg(exports)
            .arg("-l")
            .arg(&import_library),
    ) && succeeded(
        Command::new("clang")
            .args([
                "--target=x86_64-windows-msvc",
                "-fno-stack-protector",
                "-fno-builtin",
                "-Wall",
                "-Wextra",
                "-c",
                "native/workshop_runner.c",
                "-o",
            ])
            .arg(&object),
    ) && succeeded(
        Command::new("lld-link")
            .args(["/entry:start", "/subsystem:console", "/nodefaultlib"])
            .arg(format!("/out:{}", binary.display()))
            .arg(object)
            .arg(import_library),
    ) {
        println!("cargo:rustc-cfg=anycubic_workshop_runner");
    }
}

fn configure_svg() {
    println!("cargo:rerun-if-changed=native/svg_rasterizer.c");
    println!("cargo:rustc-check-cfg=cfg(anycubic_librsvg)");
    if !env::var("TARGET").unwrap_or_default().contains("linux") {
        println!("cargo:warning=native SVG import is currently enabled only for Linux builds");
        return;
    }
    let Ok(cflags) = Command::new("pkg-config")
        .args(["--cflags", "librsvg-2.0", "cairo"])
        .output()
    else {
        println!("cargo:warning=pkg-config unavailable; SVG import is disabled");
        return;
    };
    if !cflags.status.success() {
        println!("cargo:warning=librsvg/cairo development files not found; SVG import is disabled");
        return;
    }
    let mut build = cc::Build::new();
    build.file("native/svg_rasterizer.c").warnings(true);
    for flag in String::from_utf8_lossy(&cflags.stdout).split_whitespace() {
        build.flag(flag);
    }
    build.compile("anycubic_svg_rasterizer");
    let libraries = Command::new("pkg-config")
        .args(["--libs", "librsvg-2.0", "cairo"])
        .output()
        .expect("pkg-config worked for SVG cflags");
    for flag in String::from_utf8_lossy(&libraries.stdout).split_whitespace() {
        if let Some(path) = flag.strip_prefix("-L") {
            println!("cargo:rustc-link-search=native={path}");
        } else if let Some(library) = flag.strip_prefix("-l") {
            println!("cargo:rustc-link-lib=dylib={library}");
        }
    }
    println!("cargo:rustc-cfg=anycubic_librsvg");
}

fn occt_root() -> Option<PathBuf> {
    let mut candidates = Vec::new();
    if let Some(root) = env::var_os("OPENCASCADE_ROOT") {
        candidates.push(PathBuf::from(root));
    }
    // Local SDK supplied for development. Production/CI builds should set
    // OPENCASCADE_ROOT instead of relying on this machine-specific fallback.
    candidates.push(PathBuf::from("/home/dima/Documents/Code/C/opencascade"));
    candidates.push(PathBuf::from("/home/dima/Documents/VSCode/C/opencascade"));
    candidates.push(PathBuf::from("/usr"));

    candidates.into_iter().find(|root| {
        root.join("include/opencascade/BRepMesh_IncrementalMesh.hxx")
            .is_file()
            && root
                .join("include/opencascade/STEPControl_Reader.hxx")
                .is_file()
            && root
                .join("include/opencascade/IGESControl_Reader.hxx")
                .is_file()
    })
}

fn main() {
    configure_svg();
    configure_workshop_runner();
    println!("cargo:rerun-if-changed=native/occt_tessellator.cpp");
    println!("cargo:rerun-if-env-changed=OPENCASCADE_ROOT");
    println!("cargo:rustc-check-cfg=cfg(anycubic_occt)");

    let target = env::var("TARGET").unwrap_or_default();
    let Some(root) = occt_root().filter(|_| target.contains("linux")) else {
        println!(
            "cargo:warning=complete OpenCascade development SDK not found; CAD import will use gmsh"
        );
        return;
    };
    let include = root.join("include/opencascade");
    let lib = root.join("lib");

    cc::Build::new()
        .cpp(true)
        .std("c++17")
        .warnings(true)
        .include(&include)
        .file("native/occt_tessellator.cpp")
        .compile("anycubic_occt_tessellator");

    println!("cargo:rustc-link-search=native={}", lib.display());
    // Keep binaries usable with a non-system OCCT SDK. Packaged builds can
    // override the root and set their install RPATH afterwards.
    if root.as_path() != std::path::Path::new("/usr") {
        // DT_RPATH is inherited while resolving OCCT's transitive libraries;
        // DT_RUNPATH is not, which breaks self-contained SDK installations.
        println!("cargo:rustc-link-arg=-Wl,--disable-new-dtags");
        println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib.display());
    }
    for library in [
        "TKDESTEP",
        "TKDEIGES",
        "TKDESTL",
        "TKDE",
        "TKXSBase",
        "TKShHealing",
        "TKMesh",
        "TKTopAlgo",
        "TKGeomAlgo",
        "TKBRep",
        "TKGeomBase",
        "TKG3d",
        "TKG2d",
        "TKMath",
        "TKernel",
    ] {
        println!("cargo:rustc-link-lib=dylib={library}");
    }
    println!("cargo:rustc-cfg=anycubic_occt");
    println!("cargo:warning=using OpenCascade SDK at {}", root.display());
}
