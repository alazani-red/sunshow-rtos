//! `xtask`: `sunshow-rtos` 開発ワークフロー統合ツール。
//!
//! - `cargo xtask verify`: 副作用なしで VERSION 整合性・全ボード定義・全単体テスト・最小サイズ上限を一括検証
//! - `cargo xtask size`: 最小カーネル構成および Shell 付き構成の ROM/RAM フットプリントを実測・検証し `logs/` へ記録
//! - `cargo xtask version`: 現在のバージョン (`MAJOR.MINOR.PATCH+BUILD`) を表示
//! - `cargo xtask bump <build|patch|minor|major --confirm-major>`: 採番ルールに従い明示更新
//! - `cargo xtask check-embedded`: Cortex-M クロスターゲット向けの `#![no_std]` ビルド検証
//! - `cargo xtask run-qemu`: 実機不要で QEMU Cortex-M33 (`mps2-an505`) 上の MPU 隔離・対話シェルデモを起動
//! - `cargo xtask test-qemu`: QEMU Cortex-M33 上で 3 種のハードウェアフォルト封じ込め＆自動再起動 E2E テストを実行

use std::env;
use std::fmt::Write as _;
use std::fs;
use std::io::Read as _;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::thread;
use std::time::{Duration, Instant};
use sunshow_config::RawConfig;

/// 開発方針書 (第2.1節) で定めた最小カーネル構成のフットプリント上限バジェット。
const MINIMAL_ROM_BUDGET_BYTES: usize = 8 * 1024; // 8 KB (目標: 6〜8 KB 以下)
const MINIMAL_RAM_BUDGET_BYTES: usize = 2 * 1024; // 2 KB (目標: 1〜2 KB 以下)

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct OsVersion {
    major: u32,
    minor: u32,
    patch: u32,
    build: u32,
}

impl OsVersion {
    fn format_semver(self) -> String {
        format!("{}.{}.{}+{}", self.major, self.minor, self.patch, self.build)
    }

    fn format_version_file(self) -> String {
        format!(
            "VERSION_MAJOR = {}\nVERSION_MINOR = {}\nPATCHLEVEL = {}\nVERSION_TWEAK = {}\n",
            self.major, self.minor, self.patch, self.build
        )
    }

    fn parse_version_file(text: &str) -> Result<Self, String> {
        let mut major = None;
        let mut minor = None;
        let mut patch = None;
        let mut build = None;

        for (idx, line) in text.lines().enumerate() {
            let trimmed = line.trim();
            if trimmed.is_empty() || trimmed.starts_with('#') {
                continue;
            }
            let Some((k, v)) = trimmed.split_once('=') else {
                return Err(format!("VERSION {}行目の形式が不正です: `{trimmed}`", idx + 1));
            };
            let val: u32 = v
                .trim()
                .parse()
                .map_err(|_| format!("VERSION {}行目の数値が不正です: `{trimmed}`", idx + 1))?;
            match k.trim() {
                "VERSION_MAJOR" => major = Some(val),
                "VERSION_MINOR" => minor = Some(val),
                "PATCHLEVEL" => patch = Some(val),
                "VERSION_TWEAK" => build = Some(val),
                other => return Err(format!("VERSION に未知のキー `{other}` があります")),
            }
        }

        Ok(Self {
            major: major.ok_or("VERSION_MAJOR が未定義です")?,
            minor: minor.ok_or("VERSION_MINOR が未定義です")?,
            patch: patch.ok_or("PATCHLEVEL が未定義です")?,
            build: build.ok_or("VERSION_TWEAK が未定義です")?,
        })
    }
}

#[derive(Debug, Clone, Copy)]
struct SectionSizes {
    text: usize,
    data: usize,
    bss: usize,
}

impl SectionSizes {
    fn rom_bytes(self) -> usize {
        self.text + self.data
    }

    fn ram_bytes(self) -> usize {
        self.data + self.bss
    }
}

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("workspace root exists")
        .to_path_buf()
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let subcmd = args.first().map(String::as_str).unwrap_or("help");

    let result = match subcmd {
        "version" => cmd_version(),
        "verify" => cmd_verify(),
        "size" => {
            let allow_host = args[1..].iter().any(|a| a == "--allow-host-fallback");
            cmd_size(allow_host)
        }
        "bump" => cmd_bump(&args[1..]),
        "check-embedded" => cmd_check_embedded(),
        "build-qemu" => cmd_build_qemu(false).map(|_| ()),
        "run-qemu" => cmd_run_qemu(),
        "test-qemu" => cmd_test_qemu(),
        "test-template" => cmd_test_template(),
        "build-f446re" => cmd_build_f446re(),
        "flash-f446re" => cmd_flash_f446re(),
        "build-avr4809" => cmd_build_avr4809(&args[1..]),
        "flash-avr4809" => cmd_flash_avr4809(&args[1..]),
        "help" | "--help" | "-h" => {
            print_help();
            Ok(())
        }
        other => Err(format!(
            "未知のサブコマンド `{other}` です。`cargo xtask help` を参照してください。"
        )),
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("[xtask エラー] {err}");
            ExitCode::FAILURE
        }
    }
}

fn print_help() {
    println!(
        "\
sunshow-rtos xtask 開発ワークフロー CLI

使い方:
  cargo xtask verify                     副作用なしで VERSION・ボード設定・全テスト・最小サイズを一括検証
  cargo xtask size                       最小構成の ROM/RAM バイト数を実測しバジェット上限を検証
  cargo xtask version                    現在のバージョン (MAJOR.MINOR.PATCH+BUILD) を表示
  cargo xtask bump <build|patch|minor>   採番ルールに従ってバージョンを明示更新
  cargo xtask check-embedded             Cortex-M (M0+/M4/M33) クロスターゲットビルド確認
  cargo xtask run-qemu                   実機不要で QEMU Cortex-M33 (mps2-an505) 対話シェル＆MPU隔離デモを起動
  cargo xtask test-qemu                  QEMU Cortex-M33 上で MPU/PSPLIM/Watchdog 3種フォルト自動復旧 E2E テストを実行
  cargo xtask test-template              外部アプリ用テンプレート (templates/app-starter) の独立ビルド・テスト検証
  cargo xtask build-f446re               NUCLEO-F446RE 実機書き込み用 ARM ELF / BIN をビルド
  cargo xtask flash-f446re               NUCLEO-F446RE 実機へ st-flash (--connect-under-reset) で書き込み
  cargo xtask build-avr4809 [--debug-info]
                                         ATmega4809 実機用 AVR ELF / HEX をビルド (--debug-info で DWARF 付き生成)
  cargo xtask flash-avr4809 [--programmer <p>] [--port <dev>] [--debug-info]
                                         ATmega4809 実機へ avrdude で UPDI 書き込み (既定: pickit4_updi)"
    );
}

fn read_current_version(root: &Path) -> Result<OsVersion, String> {
    let path = root.join("VERSION");
    let content = fs::read_to_string(&path)
        .map_err(|e| format!("`{}` の読み込みに失敗しました: {e}", path.display()))?;
    OsVersion::parse_version_file(&content)
}

fn verify_cargo_toml_version(root: &Path, expected: OsVersion) -> Result<(), String> {
    let cargo_toml_path = root.join("Cargo.toml");
    let text = fs::read_to_string(&cargo_toml_path)
        .map_err(|e| format!("Cargo.toml の読み込みに失敗: {e}"))?;
    let expected_line = format!("version = \"{}\"", expected.format_semver());
    if !text.lines().any(|line| line.trim() == expected_line) {
        return Err(format!(
            "VERSION ({}) と ルート Cargo.toml の [workspace.package] version が一致していません",
            expected.format_semver()
        ));
    }
    Ok(())
}

fn verify_boards(root: &Path) -> Result<usize, String> {
    let boards_dir = root.join("boards");
    let entries = fs::read_dir(&boards_dir)
        .map_err(|e| format!("`boards/` ディレクトリの読み取りに失敗: {e}"))?;

    let mut board_files = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|e| e.to_string())?;
        let board_toml = entry.path().join("board.toml");
        if board_toml.is_file() {
            board_files.push(board_toml);
        }
    }
    board_files.sort();

    if board_files.is_empty() {
        return Err("`boards/` 配下に検証可能な `board.toml` が見つかりません".into());
    }

    for board_toml in &board_files {
        let content = fs::read_to_string(board_toml)
            .map_err(|e| format!("`{}` の読み込みに失敗: {e}", board_toml.display()))?;
        let raw = RawConfig::parse_toml(&content)
            .map_err(|e| format!("`{}`: {e}", board_toml.display()))?;
        let summary = raw
            .validate()
            .map_err(|e| format!("`{}`: {e}", board_toml.display()))?;
        println!(
            "  [OK] ボード定義 `{}` (MCU: {}, Flash: {}KB, RAM: {}KB, ピン数: {})",
            summary.board_name,
            summary.mcu,
            summary.flash_kb,
            summary.ram_kb,
            summary.assigned_pins.len()
        );
    }
    Ok(board_files.len())
}

const ARM_SIZE_TARGETS: [&str; 3] = [
    "thumbv6m-none-eabi",
    "thumbv7em-none-eabihf",
    "thumbv8m.main-none-eabihf",
];

fn is_rust_target_installed(root: &Path, target: &str) -> bool {
    let Ok(out) = Command::new("rustc")
        .args(["--print", "target-libdir", "--target", target])
        .current_dir(root)
        .output()
    else {
        return false;
    };
    if !out.status.success() {
        return false;
    }
    let dir = PathBuf::from(String::from_utf8_lossy(&out.stdout).trim());
    let Ok(entries) = fs::read_dir(dir) else {
        return false;
    };
    entries.flatten().any(|e| {
        let name = e.file_name();
        let s = name.to_string_lossy();
        s.starts_with("libcore") && s.ends_with(".rlib")
    })
}

fn has_all_arm_size_targets(root: &Path) -> bool {
    ARM_SIZE_TARGETS
        .iter()
        .all(|target| is_rust_target_installed(root, target))
}

fn parse_berkeley_size_elf(elf_path: &Path) -> Result<SectionSizes, String> {
    let candidates = ["arm-none-eabi-size", "llvm-size", "rust-size", "size"];
    let mut size_stdout = None;
    for tool in candidates {
        if let Ok(out) = Command::new(tool).arg(elf_path).output()
            && out.status.success()
        {
            size_stdout = Some(String::from_utf8_lossy(&out.stdout).into_owned());
            break;
        }
    }
    let stdout = size_stdout.ok_or_else(|| {
        "`arm-none-eabi-size` または `size` コマンドの実行に失敗しました".to_string()
    })?;

    let data_line = stdout
        .lines()
        .nth(1)
        .ok_or_else(|| format!("`size` 出力の解析に失敗しました:\n{stdout}"))?;
    let cols: Vec<&str> = data_line.split_whitespace().collect();
    if cols.len() < 3 {
        return Err(format!("`size` 出力列が不足しています: `{data_line}`"));
    }

    let text: usize = cols[0].parse().map_err(|_| "text 数値解析エラー")?;
    let data: usize = cols[1].parse().map_err(|_| "data 数値解析エラー")?;
    let bss: usize = cols[2].parse().map_err(|_| "bss 数値解析エラー")?;
    Ok(SectionSizes { text, data, bss })
}

fn measure_arm_bin_footprint(
    root: &Path,
    target: &str,
    package: &str,
    bin_name: &str,
    features: &[&str],
) -> Result<SectionSizes, String> {
    let mut feat_list = vec!["bare-metal"];
    feat_list.extend_from_slice(features);

    let status = Command::new("cargo")
        .args([
            "build",
            "--release",
            "--target",
            target,
            "-p",
            package,
            "--bin",
            bin_name,
            "--no-default-features",
            "--features",
            &feat_list.join(","),
        ])
        .current_dir(root)
        .status()
        .map_err(|e| format!("ARM リリースビルド起動に失敗: {e}"))?;
    if !status.success() {
        return Err(format!(
            "`{package}` ({bin_name}, target={target}) の ARM リリースビルドに失敗しました"
        ));
    }

    let elf_path = root
        .join("target")
        .join(target)
        .join("release")
        .join(bin_name);
    parse_berkeley_size_elf(&elf_path)
}

fn measure_host_fallback_footprint(
    root: &Path,
    package: &str,
    archive_name: &str,
    entry_symbol: &str,
    features: &[&str],
    extra_undef_symbols: &[&str],
) -> Result<SectionSizes, String> {
    let mut feat_list = vec!["bare-metal"];
    feat_list.extend_from_slice(features);

    let mut cmd = Command::new("cargo");
    cmd.arg("rustc")
        .arg("--release")
        .arg("-p")
        .arg(package)
        .arg("--lib")
        .arg("--crate-type")
        .arg("staticlib")
        .arg("--no-default-features")
        .arg("--features")
        .arg(feat_list.join(","));
    let status = cmd
        .current_dir(root)
        .status()
        .map_err(|e| format!("リリースビルド起動に失敗: {e}"))?;
    if !status.success() {
        return Err(format!("`{package}` のリリースビルドに失敗しました"));
    }

    let archive = root.join("target/release").join(archive_name);
    let linked_elf = root.join("target/release/sunshow_footprint_probe.elf");

    let mut ld = Command::new("ld");
    ld.arg("--gc-sections").arg("-e").arg(entry_symbol);
    for sym in extra_undef_symbols {
        ld.arg("-u").arg(sym);
    }
    ld.arg(&archive).arg("-o").arg(&linked_elf);

    let ld_out = ld
        .output()
        .map_err(|e| format!("`ld` の実行に失敗しました: {e}"))?;
    if !ld_out.status.success() {
        return Err(format!(
            "`ld --gc-sections` リンクに失敗しました:\n{}",
            String::from_utf8_lossy(&ld_out.stderr)
        ));
    }

    let res = parse_berkeley_size_elf(&linked_elf);
    let _ = fs::remove_file(&linked_elf);
    res
}

fn cmd_size(allow_host_fallback: bool) -> Result<(), String> {
    let root = workspace_root();
    let ver = read_current_version(&root)?;
    let arm_ready = has_all_arm_size_targets(&root);

    if !arm_ready && !allow_host_fallback {
        return Err(
            "ARM Cortex-M ターゲット (`thumbv6m-none-eabi`, `thumbv7em-none-eabihf`, `thumbv8m.main-none-eabihf`) が現在の rustc に導入されていません。\n\
             正確な ARM 実機 ELF フットプリント（ベクタテーブル・PendSV アセンブリ込み）を計測するには DevContainer 内で実行するか、\n\
             `rustup target add thumbv6m-none-eabi thumbv7em-none-eabihf thumbv8m.main-none-eabihf` を実行してください\n\
             （ホスト環境での概算のみ確認する場合は `cargo xtask size --allow-host-fallback` を指定できます）。"
                .into(),
        );
    }

    let mut report = String::new();
    let budget_checks: Vec<(&str, SectionSizes)>;

    if arm_ready {
        let kernel_m0 = measure_arm_bin_footprint(
            &root,
            "thumbv6m-none-eabi",
            "sunshow-minimal",
            "minimal_fw",
            &["board-nucleo-f401re"],
        )?;
        let measure_cell = |feature| {
            measure_arm_bin_footprint(
                &root,
                "thumbv6m-none-eabi",
                "sunshow-minimal",
                "kernel_cell_fw",
                &["board-nucleo-f401re", feature],
            )
        };
        let cell = measure_cell("cell-footprint")?;
        let privileged = measure_cell("privileged-cell")?;
        let kernel_f401 = measure_arm_bin_footprint(
            &root,
            "thumbv7em-none-eabihf",
            "sunshow-minimal",
            "minimal_fw",
            &["board-nucleo-f401re"],
        )?;
        let with_shell_f401 = measure_arm_bin_footprint(
            &root,
            "thumbv7em-none-eabihf",
            "sunshow-minimal",
            "minimal_fw",
            &["board-nucleo-f401re", "shell"],
        )?;
        let with_shell_u5 = measure_arm_bin_footprint(
            &root,
            "thumbv8m.main-none-eabihf",
            "sunshow-minimal",
            "minimal_fw",
            &["board-nucleo-u5a5zj-q", "shell"],
        )?;
        let f401_full_app = measure_arm_bin_footprint(
            &root,
            "thumbv7em-none-eabihf",
            "sunshow-nucleo-f401re-app",
            "nucleo_f4_fw",
            &["board-nucleo-f401re"],
        )?;

        let _ = writeln!(
            report,
            "sunshow-rtos v{} ARM Cortex-M 実機リンク済み ELF フットプリントレポート (rust-lld --gc-sections, opt-level=\"z\", Fat LTO)",
            ver.format_semver()
        );
        let _ = writeln!(
            report,
            "---------------------------------------------------------------------------------------"
        );
        let _ = writeln!(
            report,
            "構成 (ターゲット ABI)                            |    ROM (text+data) |    RAM (data+bss)"
        );
        let _ = writeln!(
            report,
            "-------------------------------------------------+--------------------+------------------"
        );
        let rows = [
            ("Minimal Kernel (Cortex-M0+, thumbv6m)", kernel_m0),
            ("KernelCell (M0+, 2 tasks, 1 timer)", cell),
            ("PrivilegedKernelCell (M0+, 2 tasks, 1 timer)", privileged),
            ("Minimal Kernel (F401RE, thumbv7em-hf)", kernel_f401),
            ("Kernel + Shell (F401RE, thumbv7em-hf)", with_shell_f401),
            ("Kernel + Shell + MPU (U5A5, thumbv8m.main)", with_shell_u5),
            ("F401RE Sample App (4-Layer, thumbv7em-hf)", f401_full_app),
        ];
        for (label, sz) in rows {
            let _ = writeln!(
                report,
                "{:<48} | {:>8} B ({:>4.2} KB) | {:>7} B ({:>4.2} KB)",
                label,
                sz.rom_bytes(),
                sz.rom_bytes() as f64 / 1024.0,
                sz.ram_bytes(),
                sz.ram_bytes() as f64 / 1024.0
            );
        }
        let _ = writeln!(
            report,
            "---------------------------------------------------------------------------------------"
        );
        let _ = writeln!(
            report,
            "最小カーネル上限バジェット: ROM <= {} B ({:.1} KB), RAM <= {} B ({:.1} KB)",
            MINIMAL_ROM_BUDGET_BYTES,
            MINIMAL_ROM_BUDGET_BYTES as f64 / 1024.0,
            MINIMAL_RAM_BUDGET_BYTES,
            MINIMAL_RAM_BUDGET_BYTES as f64 / 1024.0
        );

        print!("{report}");

        // ARM 実ターゲットで計測した場合のみ logs/footprint_report.log を正式更新する
        let logs_dir = root.join("logs");
        if logs_dir.is_dir() {
            let _ = fs::write(logs_dir.join("footprint_report.log"), &report);
        }
        // 同じタスク・スタック・タイマー構成で、障害隔離キューを省く効果を実 ELF 上でも守る。
        if privileged.ram_bytes() >= cell.ram_bytes() {
            return Err(format!(
                "Cortex-M0+ で PrivilegedKernelCell の静的 RAM ({} B) が KernelCell ({} B) 未満になっていません",
                privileged.ram_bytes(),
                cell.ram_bytes()
            ));
        }
        budget_checks = vec![
            ("Minimal Kernel (Cortex-M0+)", kernel_m0),
            ("KernelCell (Cortex-M0+)", cell),
            ("PrivilegedKernelCell (Cortex-M0+)", privileged),
            ("Minimal Kernel (Cortex-M4F)", kernel_f401),
        ];
    } else {
        println!(
            "  [WARN] ARM Cortex-M rustlib 未導入環境のためホストフォールバック概算を実行します (logs/footprint_report.log は更新しません)"
        );
        let kernel_only = measure_host_fallback_footprint(
            &root,
            "sunshow-minimal",
            "libsunshow_minimal.a",
            "sunshow_minimal_kernel_entry",
            &["board-nucleo-f401re"],
            &[],
        )?;
        let _ = writeln!(
            report,
            "  [HOST FALLBACK] Minimal Kernel (host staticlib): ROM = {} B ({:.2} KB), RAM = {} B ({:.2} KB)",
            kernel_only.rom_bytes(),
            kernel_only.rom_bytes() as f64 / 1024.0,
            kernel_only.ram_bytes(),
            kernel_only.ram_bytes() as f64 / 1024.0
        );
        print!("{report}");
        budget_checks = vec![("Minimal Kernel (host fallback)", kernel_only)];
    }

    for (label, sz) in budget_checks {
        if sz.rom_bytes() > MINIMAL_ROM_BUDGET_BYTES {
            return Err(format!(
                "`{label}` の ROM サイズ ({} B) が上限バジェット ({} B) を超過しています！",
                sz.rom_bytes(),
                MINIMAL_ROM_BUDGET_BYTES
            ));
        }
        if sz.ram_bytes() > MINIMAL_RAM_BUDGET_BYTES {
            return Err(format!(
                "`{label}` の RAM サイズ ({} B) が上限バジェット ({} B) を超過しています！",
                sz.ram_bytes(),
                MINIMAL_RAM_BUDGET_BYTES
            ));
        }
    }

    if arm_ready {
        println!("  [OK] ARM 実機 ELF フットプリント・バジェット検証クリア (logs/footprint_report.log に記録)");
    } else {
        println!("  [OK] ホストフォールバック・バジェット概算クリア");
    }
    Ok(())
}

fn cmd_version() -> Result<(), String> {
    let root = workspace_root();
    let ver = read_current_version(&root)?;
    println!("{}", ver.format_semver());
    Ok(())
}

fn cmd_verify() -> Result<(), String> {
    let root = workspace_root();
    println!("=== [1/5] バージョン定義の整合性チェック (副作用なし) ===");
    let ver = read_current_version(&root)?;
    verify_cargo_toml_version(&root, ver)?;
    println!("  [OK] sunshow-rtos version {}", ver.format_semver());

    println!("=== [2/5] ボード定義 (TOML) とピン競合の検証 ===");
    let board_count = verify_boards(&root)?;
    println!("  [OK] 全 {board_count} ボードの検証完了");

    println!("=== [3/5] ワークスペース全クレートの単体・統合テスト実行 ===");
    // デフォルトボード (NUCLEO-F401RE) で全ワークスペーステスト
    let status = Command::new("cargo")
        .arg("test")
        .arg("--workspace")
        .current_dir(&root)
        .status()
        .map_err(|e| format!("`cargo test` の起動に失敗: {e}"))?;
    if !status.success() {
        return Err("単体テストが失敗しました".into());
    }
    // NUCLEO-U5A5ZJ-Q (STM32U5A5 / MPU 有効) 汎用評価ボード構成でも sunshow-minimal のコード生成＆統合テストを実行
    let u5_status = Command::new("cargo")
        .args([
            "test",
            "-p",
            "sunshow-minimal",
            "--no-default-features",
            "--features",
            "board-nucleo-u5a5zj-q,shell",
        ])
        .current_dir(&root)
        .status()
        .map_err(|e| format!("NUCLEO-U5A5ZJ-Q 構成のテスト起動に失敗: {e}"))?;
    if !u5_status.success() {
        return Err("NUCLEO-U5A5ZJ-Q (STM32U5A5) ボード構成の統合テストが失敗しました".into());
    }

    // 非 Cortex-M / MPU なし / Syscall なし / FPU なし（AVR・RISC-V 等向けの最小コア構成）の回帰テスト
    for pkg in ["sunshow-arch", "sunshow-kernel", "sunshow-subsys"] {
        let status = Command::new("cargo")
            .args(["test", "-p", pkg, "--no-default-features"])
            .current_dir(&root)
            .status()
            .map_err(|e| format!("`{pkg}` の --no-default-features テスト起動に失敗: {e}"))?;
        if !status.success() {
            return Err(format!(
                "`{pkg}` の --no-default-features（アーキテクチャ中立構成）テストが失敗しました"
            ));
        }
    }

    // 主要フィーチャマトリクス回帰テスト（AVR Arch / HAL ADC+EEPROM / BG95 各プロファイル）
    let matrix_cmds: &[(&str, &[&str])] = &[
        ("sunshow-arch (avr)", &["test", "-p", "sunshow-arch", "--features", "avr"]),
        (
            "sunshow-avr-mega0 (all-features)",
            &["test", "-p", "sunshow-avr-mega0", "--all-features"],
        ),
        (
            "sunshow-drivers (no-default-features)",
            &["test", "-p", "sunshow-drivers", "--no-default-features"],
        ),
        (
            "sunshow-drivers (bg95-session-only)",
            &[
                "test",
                "-p",
                "sunshow-drivers",
                "--no-default-features",
                "--features",
                "bg95-session-only",
            ],
        ),
        (
            "sunshow-drivers (bg95-session-only + auth + GNSS)",
            &[
                "test",
                "-p",
                "sunshow-drivers",
                "--no-default-features",
                "--features",
                "bg95-session-only,bg95-apn-auth,bg95-mqtt-auth,bg95-gnss",
            ],
        ),
        (
            "sunshow-drivers (all-features)",
            &["test", "-p", "sunshow-drivers", "--all-features"],
        ),
    ];
    for (label, args) in matrix_cmds {
        let status = Command::new("cargo")
            .args(*args)
            .current_dir(&root)
            .status()
            .map_err(|e| format!("`{label}` のテスト起動に失敗: {e}"))?;
        if !status.success() {
            return Err(format!("`{label}` のフィーチャマトリクス検証が失敗しました"));
        }
    }

    let py_status = Command::new("python3")
        .args(["-B", "-m", "unittest", "discover", "-s", "tools/updi"])
        .current_dir(&root)
        .status()
        .map_err(|e| format!("`tools/updi` Python 単体テストの起動に失敗: {e}"))?;
    if !py_status.success() {
        return Err("`tools/updi` の Python 単体テストが失敗しました".into());
    }

    println!("=== [4/5] 最小フットプリント (ROM/RAM) バジェット監視 ===");
    cmd_size(true)?;

    println!("=== [5/5] 外部アプリ用スターターテンプレート (Out-of-Tree) 独立検証 ===");
    cmd_test_template()?;

    println!("=== すべての検証が正常に完了しました (作業ツリーへの変更なし) ===");
    Ok(())
}

fn cmd_bump(args: &[String]) -> Result<(), String> {
    let Some(level) = args.first().map(String::as_str) else {
        return Err("更新対象を指定してください: `build`, `patch`, `minor`".into());
    };

    let root = workspace_root();
    let old = read_current_version(&root)?;
    verify_cargo_toml_version(&root, old)?;

    let new_ver = match level {
        "build" => OsVersion {
            build: old.build + 1,
            ..old
        },
        "patch" => OsVersion {
            patch: old.patch + 1,
            build: 0,
            ..old
        },
        "minor" => OsVersion {
            minor: old.minor + 1,
            patch: 0,
            build: 0,
            ..old
        },
        "major" => {
            if !args.iter().any(|a| a == "--confirm-major") {
                return Err(
                    "MAJOR バージョンの更新は後方互換性を損なうため、ユーザーの明示承認後に `bump major --confirm-major` を指定してください"
                        .into(),
                );
            }
            OsVersion {
                major: old.major + 1,
                minor: 0,
                patch: 0,
                build: 0,
            }
        }
        other => {
            return Err(format!(
                "不明な採番レベル `{other}` です (`build`, `patch`, `minor` のいずれかを指定)"
            ));
        }
    };

    fs::write(root.join("VERSION"), new_ver.format_version_file())
        .map_err(|e| format!("VERSION の書き込みに失敗: {e}"))?;

    let cargo_path = root.join("Cargo.toml");
    let cargo_text =
        fs::read_to_string(&cargo_path).map_err(|e| format!("Cargo.toml の読み込みに失敗: {e}"))?;
    let old_needle = format!("version = \"{}\"", old.format_semver());
    let new_needle = format!("version = \"{}\"", new_ver.format_semver());
    let updated_cargo = cargo_text.replacen(&old_needle, &new_needle, 1);
    fs::write(&cargo_path, updated_cargo)
        .map_err(|e| format!("Cargo.toml の更新に失敗: {e}"))?;

    println!(
        "バージョンを更新しました: {} -> {}",
        old.format_semver(),
        new_ver.format_semver()
    );
    Ok(())
}

fn cmd_check_embedded() -> Result<(), String> {
    let root = workspace_root();
    let targets = [
        "thumbv6m-none-eabi",        // Cortex-M0+ (最小ライン検証)
        "thumbv7em-none-eabihf",     // Cortex-M4F (NUCLEO-F401RE)
        "thumbv8m.main-none-eabihf", // Cortex-M33F (NUCLEO-U5A5ZJ-Q / STM32U5A5)
    ];
    let no_std_packages = [
        "sunshow-arch",
        "sunshow-hal",
        "sunshow-journal",
        "sunshow-kernel",
        "sunshow-subsys",
        "sunshow-drivers",
        "sunshow-mps2",
        "sunshow-stm32f4",
        "sunshow-stm32u5",
        "sunshow-minimal",
        "sunshow-nucleo-f401re-app",
        "sunshow-qemu-mpu-demo",
    ];

    for target in targets {
        println!("=== クロスターゲット検証: {target} ===");
        let mut cmd = Command::new("cargo");
        cmd.arg("check").arg("--release").arg("--target").arg(target);
        for pkg in &no_std_packages {
            cmd.arg("-p").arg(pkg);
        }
        let status = cmd
            .current_dir(&root)
            .status()
            .map_err(|e| format!("cargo check の実行に失敗: {e}"))?;
        if !status.success() {
            return Err(format!(
                "ターゲット `{target}` のビルド確認に失敗しました（DevContainer 内、または `rustup target add {target}` 実行後に再試行してください）"
            ));
        }
    }
    println!("=== クロスターゲット検証: 外部スターターテンプレート (thumbv8m.main-none-eabihf) ===");
    verify_template_impl(true)?;

    // RISC-V (CAS 命令非搭載 riscv32imc) ターゲットが導入済みであれば、非 Cortex-M コアクレート群も追加検証する
    // （RISC-V 実 `Arch` 実装前のクロスコンパイル確認のため `unsafe-noop-critical` を明示指定）
    let riscv_target = "riscv32imc-unknown-none-elf";
    if is_rust_target_installed(&root, riscv_target) {
        println!("=== クロスターゲット検証 (非 Cortex-M / CAS 非搭載): {riscv_target} ===");
        let arch_agnostic_packages = [
            "sunshow-arch",
            "sunshow-hal",
            "sunshow-journal",
            "sunshow-kernel",
            "sunshow-subsys",
            "sunshow-drivers",
        ];
        let mut cmd = Command::new("cargo");
        cmd.args([
            "check",
            "--release",
            "--no-default-features",
            "--features",
            "sunshow-arch/unsafe-noop-critical",
            "--target",
            riscv_target,
        ]);
        for pkg in &arch_agnostic_packages {
            cmd.arg("-p").arg(pkg);
        }
        let status = cmd
            .current_dir(&root)
            .status()
            .map_err(|e| format!("`{riscv_target}` の cargo check 実行に失敗: {e}"))?;
        if !status.success() {
            return Err(format!(
                "ターゲット `{riscv_target}` 向けのアーキテクチャ中立ビルド確認に失敗しました"
            ));
        }
    }

    println!("=== 全組み込みターゲットの #![no_std] ビルド検証完了 ===");
    Ok(())
}

fn cmd_build_f446re() -> Result<(), String> {
    let root = workspace_root();
    let target = "thumbv7em-none-eabihf";
    println!("=== NUCLEO-F446RE 実機ファームウェアビルド ({target}) ===");

    let status = Command::new("cargo")
        .args([
            "build",
            "--release",
            "--target",
            target,
            "-p",
            "sunshow-nucleo-f401re-app",
            "--bin",
            "nucleo_f4_fw",
            "--no-default-features",
            "--features",
            "bare-metal,board-nucleo-f446re",
        ])
        .current_dir(&root)
        .status()
        .map_err(|e| format!("cargo build の起動に失敗: {e}"))?;
    if !status.success() {
        return Err("NUCLEO-F446RE 向け ARM ELF ビルドに失敗しました".into());
    }

    let elf_path = root
        .join("target")
        .join(target)
        .join("release")
        .join("nucleo_f4_fw");
    let bin_path = root
        .join("target")
        .join(target)
        .join("release")
        .join("nucleo_f446re.bin");

    // arm-none-eabi-size があれば ARM 実機セクションサイズを表示
    if let Ok(sz_out) = Command::new("arm-none-eabi-size").arg(&elf_path).output()
        && sz_out.status.success()
    {
        print!("{}", String::from_utf8_lossy(&sz_out.stdout));
    }

    // 生バイナリ (.bin) へ変換
    let objcopy_status = Command::new("arm-none-eabi-objcopy")
        .args(["-O", "binary"])
        .arg(&elf_path)
        .arg(&bin_path)
        .status()
        .map_err(|e| format!("arm-none-eabi-objcopy の実行に失敗: {e}"))?;
    if !objcopy_status.success() {
        return Err("ELF から .bin への変換に失敗しました".into());
    }

    let meta = fs::metadata(&bin_path).map_err(|e| format!("生成 .bin の確認に失敗: {e}"))?;
    println!(
        "  [OK] 実機イメージ生成完了: {} ({} bytes)",
        bin_path.display(),
        meta.len()
    );
    Ok(())
}

fn cmd_flash_f446re() -> Result<(), String> {
    cmd_build_f446re()?;
    let root = workspace_root();
    let bin_path = root
        .join("target")
        .join("thumbv7em-none-eabihf")
        .join("release")
        .join("nucleo_f446re.bin");

    println!("=== NUCLEO-F446RE 実機 Flash 書き込み (0x08000000, connect-under-reset) ===");
    let status = Command::new("st-flash")
        .args(["--connect-under-reset", "--reset", "write"])
        .arg(&bin_path)
        .arg("0x08000000")
        .current_dir(&root)
        .status()
        .map_err(|e| format!("`st-flash` の起動に失敗: {e}"))?;
    if !status.success() {
        return Err("NUCLEO-F446RE への Flash 書き込みに失敗しました".into());
    }
    Ok(())
}

fn cmd_build_avr4809(args: &[String]) -> Result<(), String> {
    let mut debug_info = false;
    for arg in args {
        match arg.as_str() {
            "--debug-info" | "-g" => debug_info = true,
            other => {
                return Err(format!(
                    "`build-avr4809` に未知の引数 `{other}` が指定されました（有効なオプション: `--debug-info` / `-g`）"
                ));
            }
        }
    }
    build_avr4809_inner(debug_info).map(|_| ())
}

fn build_avr4809_inner(debug_info: bool) -> Result<(PathBuf, PathBuf), String> {
    let root = workspace_root();
    let target = "avr-none";
    let profile_dir = if debug_info { "avr-debug" } else { "release" };
    println!(
        "=== ATmega4809 実機ファームウェアビルド ({target}, -C target-cpu=atmega4809, profile={profile_dir}) ==="
    );

    let rustflags = "-C target-cpu=atmega4809 -C linker=avr-gcc -C link-arg=-mmcu=atmega4809";
    let mut cmd = Command::new("cargo");
    cmd.env("RUSTFLAGS", rustflags)
        .args(["+nightly", "build", "-Z", "build-std=core"]);
    if debug_info {
        cmd.args(["--profile", "avr-debug"]);
    } else {
        cmd.arg("--release");
    }
    let status = cmd
        .args([
            "--target",
            target,
            "-p",
            "sunshow-atmega4809-app",
            "--bin",
            "atmega4809_fw",
            "--features",
            "bare-metal",
        ])
        .current_dir(&root)
        .status()
        .map_err(|e| format!("`cargo +nightly build` の起動に失敗: {e}"))?;
    if !status.success() {
        return Err(
            "ATmega4809 向け AVR ELF ビルドに失敗しました（`.devcontainer/Dockerfile.avr` 環境または nightly + rust-src + avr-gcc を確認してください）"
                .into(),
        );
    }

    let out_dir = root.join("target").join(target).join(profile_dir);
    let elf_path = if out_dir.join("atmega4809_fw.elf").is_file() {
        out_dir.join("atmega4809_fw.elf")
    } else {
        out_dir.join("atmega4809_fw")
    };
    let hex_path = out_dir.join("atmega4809_fw.hex");

    if let Ok(sz_out) = Command::new("avr-size")
        .args(["--format=avr", "--mcu=atmega4809"])
        .arg(&elf_path)
        .output()
        && sz_out.status.success()
    {
        print!("{}", String::from_utf8_lossy(&sz_out.stdout));
    } else if let Ok(sz_out) = Command::new("avr-size").arg(&elf_path).output()
        && sz_out.status.success()
    {
        print!("{}", String::from_utf8_lossy(&sz_out.stdout));
    }

    let objcopy_status = Command::new("avr-objcopy")
        .args(["-O", "ihex", "-R", ".eeprom"])
        .arg(&elf_path)
        .arg(&hex_path)
        .status()
        .map_err(|e| format!("`avr-objcopy` の実行に失敗: {e}"))?;
    if !objcopy_status.success() {
        return Err("AVR ELF から Intel HEX (.hex) への変換に失敗しました".into());
    }

    let meta = fs::metadata(&hex_path).map_err(|e| format!("生成 .hex の確認に失敗: {e}"))?;
    println!(
        "  [OK] ATmega4809 実機イメージ生成完了: {} ({} bytes)",
        hex_path.display(),
        meta.len()
    );
    if debug_info {
        println!(
            "  [OK] DWARF デバッグシンボル付き ELF: {} (Bloom + avr-gdb 用)",
            elf_path.display()
        );
    }
    Ok((elf_path, hex_path))
}

fn cmd_flash_avr4809(args: &[String]) -> Result<(), String> {
    let mut programmer = String::from("pickit4_updi");
    let mut port: Option<String> = None;
    let mut debug_info = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--programmer" | "-c" => {
                let Some(val) = args.get(i + 1) else {
                    return Err("`--programmer` に値が指定されていません".into());
                };
                programmer = val.clone();
                i += 2;
            }
            "--port" | "-P" => {
                let Some(val) = args.get(i + 1) else {
                    return Err("`--port` に値が指定されていません".into());
                };
                port = Some(val.clone());
                i += 2;
            }
            "--debug-info" | "-g" => {
                debug_info = true;
                i += 1;
            }
            other => {
                return Err(format!(
                    "`flash-avr4809` に未知の引数 `{other}` が指定されました（例: `--programmer pickit4_updi --port usb --debug-info`）"
                ));
            }
        }
    }

    let (_elf_path, hex_path) = build_avr4809_inner(debug_info)?;
    println!("=== ATmega4809 実機 UPDI 書き込み (avrdude -c {programmer} -p m4809) ===");

    let mut flash_arg = std::ffi::OsString::from("flash:w:");
    flash_arg.push(hex_path.as_os_str());
    flash_arg.push(":i");

    let mut cmd = Command::new("avrdude");
    cmd.args(["-c", &programmer, "-p", "m4809"]);
    if let Some(ref p) = port {
        cmd.args(["-P", p]);
    }
    let status = cmd
        .arg("-U")
        .arg(&flash_arg)
        .status()
        .map_err(|e| format!("`avrdude` の起動に失敗しました ({e})。`avrdude 7.x+` が導入されているか確認してください。"))?;
    if !status.success() {
        return Err(format!(
            "ATmega4809 への UPDI 書き込みに失敗しました（PICkit 4 が PIC モードの場合は `avrdude -c {programmer} -P usb -x mode=avr` で AVR モードへ切り替えてください）"
        ));
    }
    Ok(())
}

fn cmd_build_qemu(auto_selftest: bool) -> Result<PathBuf, String> {
    let root = workspace_root();
    let target = "thumbv8m.main-none-eabihf";
    let features = if auto_selftest {
        "bare-metal,auto-selftest"
    } else {
        "bare-metal"
    };
    println!(
        "=== QEMU Arm MPS2+ AN505 (Cortex-M33 + PMSAv8 MPU) ビルド ({target}, features={features}) ==="
    );

    let status = Command::new("cargo")
        .args([
            "build",
            "--release",
            "--target",
            target,
            "-p",
            "sunshow-qemu-mpu-demo",
            "--bin",
            "qemu_an505_fw",
            "--no-default-features",
            "--features",
            features,
        ])
        .current_dir(&root)
        .status()
        .map_err(|e| format!("cargo build の起動に失敗: {e}"))?;
    if !status.success() {
        return Err(format!(
            "QEMU Cortex-M33 向けビルドに失敗しました（`rustup target add {target}` または DevContainer を確認してください）"
        ));
    }

    let elf_path = root
        .join("target")
        .join(target)
        .join("release")
        .join("qemu_an505_fw");

    if let Ok(sz_out) = Command::new("arm-none-eabi-size").arg(&elf_path).output()
        && sz_out.status.success()
    {
        print!("{}", String::from_utf8_lossy(&sz_out.stdout));
    }

    Ok(elf_path)
}

fn cmd_run_qemu() -> Result<(), String> {
    let elf_path = cmd_build_qemu(false)?;
    println!("=== QEMU Cortex-M33 (mps2-an505) 起動中 (終了: `quit` コマンド または `Ctrl+A` -> `X`) ===");

    let status = Command::new("qemu-system-arm")
        .args([
            "-machine",
            "mps2-an505",
            "-cpu",
            "cortex-m33",
            "-nographic",
            "-semihosting-config",
            "enable=on,target=native",
            "-kernel",
        ])
        .arg(&elf_path)
        .status()
        .map_err(|e| {
            format!(
                "`qemu-system-arm` の起動に失敗しました ({e})。`qemu-system-arm` を導入するか DevContainer 内で実行してください。"
            )
        })?;

    if !status.success() {
        return Err(format!("QEMU が異常終了しました: {status}"));
    }
    Ok(())
}

fn cmd_test_qemu() -> Result<(), String> {
    let root = workspace_root();
    let elf_path = cmd_build_qemu(true)?;
    println!("=== QEMU Cortex-M33 ハードウェア MPU / PSPLIM / Watchdog 自動 E2E テスト実行 ===");

    let mut child = Command::new("qemu-system-arm")
        .args([
            "-machine",
            "mps2-an505",
            "-cpu",
            "cortex-m33",
            "-nographic",
            "-semihosting-config",
            "enable=on,target=native",
            "-kernel",
        ])
        .arg(&elf_path)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| {
            format!(
                "`qemu-system-arm` の起動に失敗しました ({e})。`qemu-system-arm` を導入するか DevContainer 内で実行してください。"
            )
        })?;

    let timeout = Duration::from_secs(20);
    let start = Instant::now();
    let exit_status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break status,
            Ok(None) => {
                if start.elapsed() >= timeout {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err("QEMU 自動セルフテストがタイムアウト (20秒) しました".into());
                }
                thread::sleep(Duration::from_millis(25));
            }
            Err(e) => return Err(format!("QEMU プロセス待機エラー: {e}")),
        }
    };

    let mut stdout_buf = String::new();
    if let Some(mut out) = child.stdout.take() {
        let _ = out.read_to_string(&mut stdout_buf);
    }
    let mut stderr_buf = String::new();
    if let Some(mut err) = child.stderr.take() {
        let _ = err.read_to_string(&mut stderr_buf);
    }

    print!("{stdout_buf}");
    if !stderr_buf.trim().is_empty() {
        eprintln!("{stderr_buf}");
    }

    let logs_dir = root.join("logs");
    if logs_dir.is_dir() {
        let _ = fs::write(logs_dir.join("qemu_selftest.log"), &stdout_buf);
    }

    if !exit_status.success() {
        return Err(format!("QEMU セルフテストが失敗コードで終了しました: {exit_status}"));
    }
    if !stdout_buf.contains("[PASS] ALL 3 HARDWARE FAULTS CONTAINED & AUTO-RECOVERED ON CORTEX-M33!")
    {
        return Err("QEMU 出力に `[PASS]` 完了マーカーが確認できませんでした".into());
    }

    println!("  [OK] QEMU Cortex-M33 3種ハードウェアフォルト封じ込め＆自動再起動 E2E 検証クリア！");
    Ok(())
}

fn copy_dir_recursive(src: &Path, dst: &Path) -> Result<(), String> {
    fs::create_dir_all(dst).map_err(|e| format!("ディレクトリ作成失敗 `{}`: {e}", dst.display()))?;
    for entry in fs::read_dir(src).map_err(|e| format!("読み取り失敗 `{}`: {e}", src.display()))? {
        let entry = entry.map_err(|e| e.to_string())?;
        let name = entry.file_name();
        if name == "target" || name == "Cargo.lock" {
            continue;
        }
        let src_path = entry.path();
        let dst_path = dst.join(&name);
        if src_path.is_dir() {
            copy_dir_recursive(&src_path, &dst_path)?;
        } else {
            fs::copy(&src_path, &dst_path)
                .map_err(|e| format!("ファイルコピー失敗 `{}`: {e}", src_path.display()))?;
        }
    }
    Ok(())
}

fn cmd_test_template() -> Result<(), String> {
    verify_template_impl(false)
}

fn verify_template_impl(check_arm_binary: bool) -> Result<(), String> {
    let root = workspace_root();
    let template_dir = root.join("templates/app-starter");
    if !template_dir.join("Cargo.toml").is_file() {
        return Err("`templates/app-starter/Cargo.toml` が見つかりません".into());
    }

    let tmp_dir = env::temp_dir().join(format!("sunshow_template_verify_{}", std::process::id()));
    let _ = fs::remove_dir_all(&tmp_dir);
    copy_dir_recursive(&template_dir, &tmp_dir)?;

    // テンプレート原本が外部ユーザー向けの正規 Git 依存指定を持っていることを検証した上で、
    // 一時コピー側の Cargo.toml のみをローカル作業ツリーのクレートパスへ差し替えてオフライン検証する
    let tmp_cargo_path = tmp_dir.join("Cargo.toml");
    let orig_toml = fs::read_to_string(&tmp_cargo_path).map_err(|e| e.to_string())?;
    let git_spec = "{ git = \"https://github.com/alazani-red/sunshow-rtos.git\", branch = \"main\" }";
    if !orig_toml.contains(git_spec) {
        let _ = fs::remove_dir_all(&tmp_dir);
        return Err("`templates/app-starter/Cargo.toml` に外部 Git 依存定義が見つかりません".into());
    }

    let mut rewritten = String::with_capacity(orig_toml.len() + 256);
    for line in orig_toml.lines() {
        if let Some((pkg_part, _rest)) = line.split_once('=')
            && line.contains(git_spec)
        {
            let crate_name = pkg_part.trim();
            let local_crate_dir = root.join("crates").join(crate_name);
            let _ = writeln!(
                rewritten,
                "{crate_name} = {{ path = {:?} }}",
                local_crate_dir.display()
            );
        } else {
            let _ = writeln!(rewritten, "{line}");
        }
    }
    fs::write(&tmp_cargo_path, rewritten).map_err(|e| e.to_string())?;

    let status = if check_arm_binary {
        Command::new("cargo")
            .args([
                "build",
                "--release",
                "--target",
                "thumbv8m.main-none-eabihf",
                "--bin",
                "firmware",
                "--features",
                "bare-metal",
            ])
            .env("RUSTFLAGS", "-D warnings")
            .current_dir(&tmp_dir)
            .status()
    } else {
        Command::new("cargo")
            .arg("test")
            .env("RUSTFLAGS", "-D warnings")
            .current_dir(&tmp_dir)
            .status()
    };

    let _ = fs::remove_dir_all(&tmp_dir);

    let status = status.map_err(|e| format!("テンプレート検証プロセスの起動に失敗: {e}"))?;
    if !status.success() {
        return Err("外部アプリ用テンプレート `templates/app-starter` の独立ビルド・テストに失敗しました".into());
    }

    if check_arm_binary {
        println!("  [OK] `templates/app-starter` の ARM Cortex-M33 ベアメタル ELF リンク検証完了");
    } else {
        println!("  [OK] `templates/app-starter` のリポジトリ外独立ビルド＆単体テスト完了");
    }
    Ok(())
}
