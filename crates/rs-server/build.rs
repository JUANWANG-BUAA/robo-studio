use std::env;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};

fn mime_for_ext(path: &Path) -> &'static str {
    match path
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .as_deref()
    {
        Some("html") | Some("htm") => "text/html; charset=utf-8",
        Some("js") | Some("mjs") => "application/javascript; charset=utf-8",
        Some("css") => "text/css; charset=utf-8",
        Some("svg") => "image/svg+xml",
        Some("png") => "image/png",
        Some("jpg") | Some("jpeg") => "image/jpeg",
        Some("ico") => "image/x-icon",
        Some("json") => "application/json; charset=utf-8",
        Some("woff2") => "font/woff2",
        Some("wasm") => "application/wasm",
        _ => "application/octet-stream",
    }
}

fn collect_files(root: &Path, dir: &Path, out: &mut Vec<(String, PathBuf)>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
    paths.sort();
    for path in paths {
        if path.is_dir() {
            collect_files(root, &path, out);
        } else if path.is_file() {
            if let Ok(rel) = path.strip_prefix(root) {
                let rel_slash = rel
                    .components()
                    .map(|c| c.as_os_str().to_string_lossy().into_owned())
                    .collect::<Vec<_>>()
                    .join("/");
                println!("cargo:rerun-if-changed={}", path.display());
                out.push((format!("/{rel_slash}"), path));
            }
        }
    }
}

fn main() {
    println!("cargo:rerun-if-changed=../../studio-web/dist");

    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let dist_dir = manifest_dir.join("../../studio-web/dist");
    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    let dest = out_dir.join("embedded_static.rs");

    let mut files = Vec::new();
    if dist_dir.is_dir() {
        collect_files(&dist_dir, &dist_dir, &mut files);
    }

    let mut f = fs::File::create(&dest).expect("create embedded_static.rs");
    if files.is_empty() {
        writeln!(
            f,
            "pub fn lookup(_path: &str) -> Option<(&'static [u8], &'static str)> {{\n    None\n}}"
        )
        .expect("write empty lookup");
        return;
    }

    writeln!(
        f,
        "pub fn lookup(path: &str) -> Option<(&'static [u8], &'static str)> {{"
    )
    .expect("write lookup header");
    writeln!(
        f,
        "    let normalized = match path {{ \"\" | \"/\" => \"/index.html\", other => other }};"
    )
    .expect("write normalize");
    writeln!(f, "    match normalized {{").expect("write match");
    for (url_path, abs_path) in &files {
        let mime = mime_for_ext(abs_path);
        let abs_str = abs_path.to_string_lossy();
        writeln!(
            f,
            "        {url_path:?} => Some((include_bytes!({abs_str:?}), {mime:?})),"
        )
        .expect("write arm");
    }
    writeln!(f, "        _ => None,").expect("write fallback");
    writeln!(f, "    }}\n}}").expect("write closing");
}
