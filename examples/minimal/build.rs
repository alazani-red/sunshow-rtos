use std::env;
use std::fs;
use std::path::PathBuf;
use sunshow_config::RawConfig;

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let workspace_root = manifest_dir
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root");

    let board_dir_name = if env::var_os("CARGO_FEATURE_BOARD_NUCLEO_U5A5ZJ_Q").is_some() {
        "nucleo_u5a5zj_q"
    } else {
        "nucleo_f401re"
    };

    let base_toml_path = workspace_root
        .join("boards")
        .join(board_dir_name)
        .join("board.toml");
    let overlay_toml_path = manifest_dir.join("app.overlay.toml");

    println!("cargo:rerun-if-changed={}", base_toml_path.display());
    println!("cargo:rerun-if-changed={}", overlay_toml_path.display());

    let base_text = fs::read_to_string(&base_toml_path)
        .unwrap_or_else(|e| panic!("failed to read {}: {e}", base_toml_path.display()));
    let overlay_text = fs::read_to_string(&overlay_toml_path)
        .unwrap_or_else(|e| panic!("failed to read {}: {e}", overlay_toml_path.display()));

    let mut cfg = RawConfig::parse_toml(&base_text)
        .unwrap_or_else(|e| panic!("base board TOML error: {e}"));
    let overlay = RawConfig::parse_toml(&overlay_text)
        .unwrap_or_else(|e| panic!("overlay TOML error: {e}"));

    cfg.apply_overlay(&overlay);
    let validated = cfg
        .validate()
        .unwrap_or_else(|e| panic!("board configuration validation failed: {e}"));

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    fs::write(out_dir.join("board_gen.rs"), validated.generate_rust_code())
        .expect("write board_gen.rs");
    fs::write(out_dir.join("memory.x"), validated.generate_memory_x()).expect("write memory.x");
    fs::write(
        out_dir.join("sunshow_link.x"),
        validated.generate_cortex_m_linker_script(),
    )
    .expect("write sunshow_link.x");

    println!("cargo:rustc-link-search={}", out_dir.display());
    if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("arm") {
        println!("cargo:rustc-link-arg-bins=-Tsunshow_link.x");
        println!("cargo:rustc-link-arg-bins=--nmagic");
    }
}
