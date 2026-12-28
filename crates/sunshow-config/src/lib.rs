//! `sunshow-config`: ボード定義（`board.toml`）と機能別 Overlay（`*.overlay.toml`）を
//! 合成し、ビルド時にピン二重割り当てや設定不整合を検証した上で、
//! IDE 補完と所有権排他が効く型安全な `#![no_std]` Rust コードを生成するエンジン。

use std::collections::BTreeMap;
use std::fmt::{self, Write as _};

/// 設定パース・検証・コード生成時のエラー。
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConfigError {
    SyntaxError { line: usize, message: String },
    MissingField { section: String, key: String },
    InvalidValue {
        section: String,
        key: String,
        value: String,
    },
    InvalidIdentifier { section: String, name: String },
    InvalidPinFormat { owner: String, pin: String },
    PinConflict {
        pin: String,
        first_owner: String,
        second_owner: String,
    },
    PartitionOverlap {
        storage: String,
        first_partition: String,
        second_partition: String,
    },
}

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SyntaxError { line, message } => {
                write!(f, "設定ファイルの構文エラー ({line}行目): {message}")
            }
            Self::MissingField { section, key } => {
                write!(f, "必須項目が不足しています: [{section}] の `{key}`")
            }
            Self::InvalidValue {
                section,
                key,
                value,
            } => {
                write!(f, "[{section}] の `{key}` の値 `{value}` が不正です")
            }
            Self::InvalidIdentifier { section, name } => {
                write!(
                    f,
                    "[{section}] の識別子 `{name}` は Rust のフィールド名として使用できません"
                )
            }
            Self::InvalidPinFormat { owner, pin } => {
                write!(f, "`{owner}` のピン指定 `{pin}` が不正です (例: PA2, PC13)")
            }
            Self::PinConflict {
                pin,
                first_owner,
                second_owner,
            } => {
                write!(
                    f,
                    "ピン競合を検出しました: ピン `{pin}` が `{first_owner}` と `{second_owner}` の両方に割り当てられています"
                )
            }
            Self::PartitionOverlap {
                storage,
                first_partition,
                second_partition,
            } => {
                write!(
                    f,
                    "Flash パーティション領域の重複を検出しました (`{storage}`): `{first_partition}` と `{second_partition}` のアドレス範囲が重なっています"
                )
            }
        }
    }
}

impl std::error::Error for ConfigError {}

/// セクション名 -> (キー -> 文字列化値) のフラットな設定マップ。
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct RawConfig {
    pub sections: BTreeMap<String, BTreeMap<String, String>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpioModeSpec {
    OutputPushPull,
    OutputOpenDrain,
    Input,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpioPullSpec {
    None,
    PullUp,
    PullDown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpioIrqEdgeSpec {
    None,
    Rising,
    Falling,
    Both,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GpioSpec {
    pub name: String,
    pub port: char,
    pub pin_num: u8,
    pub mode: GpioModeSpec,
    pub pull: GpioPullSpec,
    pub active_high: bool,
    pub irq_edge: GpioIrqEdgeSpec,
    pub irqn: Option<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UartSpec {
    pub name: String,
    pub peripheral: String,
    pub tx_port: char,
    pub tx_num: u8,
    pub rx_port: char,
    pub rx_num: u8,
    pub af: u8,
    pub baudrate: u32,
    pub irqn: Option<u8>,
    pub tx_buf_bytes: usize,
    pub rx_buf_bytes: usize,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SpiSpec {
    pub name: String,
    pub peripheral: String,
    pub sck_port: char,
    pub sck_num: u8,
    pub miso_port: char,
    pub miso_num: u8,
    pub mosi_port: char,
    pub mosi_num: u8,
    pub cs: Option<(char, u8)>,
    pub af: u8,
    pub freq_hz: u32,
    pub mode: u8,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct I2cSpec {
    pub name: String,
    pub peripheral: String,
    pub scl_port: char,
    pub scl_num: u8,
    pub sda_port: char,
    pub sda_num: u8,
    pub af: u8,
    pub freq_hz: u32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KernelSpec {
    pub tick_hz: u32,
    pub max_tasks: usize,
    pub max_timers: usize,
    pub mpu_enabled: bool,
    pub tickless_idle: bool,
    pub heap_bytes: usize,
    pub min_msp_stack_bytes: usize,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WatchdogSpec {
    pub enabled: bool,
    pub hw_timeout_ms: u32,
    pub task_default_timeout_ticks: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PartitionSpec {
    pub name: String,
    pub storage: String,
    pub offset: u32,
    pub size_kb: u32,
    pub read_only: bool,
}

/// `board.toml` の `[board].arch` から分類されるターゲット CPU アーキテクチャファミリー。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TargetArchFamily {
    /// ARM Cortex-M（`armv6m`, `armv7m`, `armv7em`, `armv8m.base`, `armv8m.main`, `cortex-m*` 等）。
    CortexM,
    /// 32-bit RISC-V（`riscv32`, `riscv32imc`, `riscv32imac` 等）。
    RiscV32,
    /// 8-bit AVR（`avr`, `avr-mega0`, `avrxt` 等）。
    Avr,
    /// 未分類またはカスタムアーキテクチャ。
    Other,
}

impl TargetArchFamily {
    /// `[board].arch` 文字列からアーキテクチャファミリーを分類する（大文字小文字を区別しない）。
    pub fn from_arch_str(arch: &str) -> Self {
        let lower = arch.trim().to_ascii_lowercase();
        if lower.starts_with("armv6m")
            || lower.starts_with("armv7m")
            || lower.starts_with("armv7em")
            || lower.starts_with("armv8m")
            || lower.starts_with("cortex-m")
            || lower.starts_with("thumbv")
        {
            Self::CortexM
        } else if lower.starts_with("riscv32") || lower.starts_with("rv32") {
            Self::RiscV32
        } else if lower == "avr" || lower.starts_with("avr-") || lower.starts_with("avrxt") {
            Self::Avr
        } else {
            Self::Other
        }
    }

    /// システムスタック最低余白（`min_msp_stack_bytes`）の許容下限およびデフォルト値を返す。
    pub const fn stack_headroom_bounds(self, total_ram_bytes: u64) -> (u32, u32) {
        match self {
            Self::Avr => {
                let min_bytes = 64u32;
                let default_bytes = if total_ram_bytes > 512 { 128u32 } else { 64u32 };
                (min_bytes, default_bytes)
            }
            Self::CortexM | Self::RiscV32 | Self::Other => {
                let min_bytes = 256u32;
                let default_bytes = if total_ram_bytes > 1024 {
                    1024u32
                } else {
                    256u32
                };
                (min_bytes, default_bytes)
            }
        }
    }
}

/// 診断シェル／テレメトリ用トランスポート種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShellTransport {
    /// デバッグプローブ（SWD / JTAG / UPDI 等）から共有 SRAM を介してアクセスするメールボックス。
    ProbeMailbox,
}

#[derive(Default)]
struct ShellFlags {
    updi_compat: bool,
    diagnostics: bool,
}

/// バリデーション完了後の構造化ボード＆OS設定。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ValidatedBoardSummary {
    pub board_name: String,
    pub mcu: String,
    pub arch: String,
    pub flash_origin: String,
    pub flash_kb: u32,
    pub ram_origin: String,
    pub ram_kb: u32,
    pub boot_partition: Option<String>,
    pub boot_header_bytes: u32,
    pub shell_transport: Option<ShellTransport>,
    pub kernel: KernelSpec,
    pub watchdog: WatchdogSpec,
    pub gpios: Vec<GpioSpec>,
    pub uarts: Vec<UartSpec>,
    pub spis: Vec<SpiSpec>,
    pub i2cs: Vec<I2cSpec>,
    pub partitions: Vec<PartitionSpec>,
    pub assigned_pins: BTreeMap<String, String>,
}

impl RawConfig {
    /// 軽量 TOML サブセットをパースする。
    pub fn parse_toml(input: &str) -> Result<Self, ConfigError> {
        let mut sections: BTreeMap<String, BTreeMap<String, String>> = BTreeMap::new();
        let mut current_section = String::new();

        for (idx, raw_line) in input.lines().enumerate() {
            let line_no = idx + 1;
            let line = strip_comment(raw_line).trim();
            if line.is_empty() {
                continue;
            }

            if line.starts_with('[') && line.ends_with(']') {
                let sec = line[1..line.len() - 1].trim();
                if sec.is_empty() {
                    return Err(ConfigError::SyntaxError {
                        line: line_no,
                        message: "空のセクション名です".into(),
                    });
                }
                current_section = sec.to_string();
                sections.entry(current_section.clone()).or_default();
                continue;
            }

            let Some((raw_key, raw_val)) = line.split_once('=') else {
                return Err(ConfigError::SyntaxError {
                    line: line_no,
                    message: "`key = value` 形式ではありません".into(),
                });
            };

            if current_section.is_empty() {
                return Err(ConfigError::SyntaxError {
                    line: line_no,
                    message: "セクション `[...]` の外にキーが定義されています".into(),
                });
            }

            let key = raw_key.trim();
            let val = unquote(raw_val.trim());
            if key.is_empty() {
                return Err(ConfigError::SyntaxError {
                    line: line_no,
                    message: "キー名が空です".into(),
                });
            }

            sections
                .entry(current_section.clone())
                .or_default()
                .insert(key.to_string(), val.to_string());
        }

        Ok(Self { sections })
    }

    /// Overlay 設定を上書き合成（マージ）する。
    pub fn apply_overlay(&mut self, overlay: &RawConfig) {
        for (sec_name, kv) in &overlay.sections {
            let target = self.sections.entry(sec_name.clone()).or_default();
            for (k, v) in kv {
                target.insert(k.clone(), v.clone());
            }
        }
    }

    /// 必須フィールドチェックおよび全 GPIO / UART / SPI / I2C のピン競合を検証し、構造化する。
    pub fn validate(&self) -> Result<ValidatedBoardSummary, ConfigError> {
        self.validate_with_shell().map(|(board, _)| board)
    }

    // シェルの詳細（互換 `cfg` 出力判定を含む）も同時に返却する内部検証ルート。
    fn validate_with_shell(&self) -> Result<(ValidatedBoardSummary, ShellFlags), ConfigError> {
        let board_sec = self.sections.get("board").ok_or_else(|| ConfigError::MissingField {
            section: "board".into(),
            key: "name".into(),
        })?;
        let board_name = get_required(board_sec, "board", "name")?.to_string();
        let mcu = get_required(board_sec, "board", "mcu")?.to_string();
        let arch = board_sec
            .get("arch")
            .cloned()
            .unwrap_or_else(|| "unknown".into());
        let arch_family = TargetArchFamily::from_arch_str(&arch);
        let (shell_transport, shell_flags) = self.parse_shell_transport(&mcu, &arch)?;
        let flash_origin = parse_opt_hex_addr(board_sec, "board", "flash_origin", "0x08000000")?;
        let flash_origin_u32 = parse_u32_dec_or_hex("board", "flash_origin", &flash_origin)?;
        let flash_kb = parse_opt_u32(board_sec, "board", "flash_kb", 64)?;
        let ram_origin = parse_opt_hex_addr(board_sec, "board", "ram_origin", "0x20000000")?;
        let ram_kb = parse_opt_u32(board_sec, "board", "ram_kb", 16)?;
        if flash_kb == 0 {
            return Err(ConfigError::InvalidValue {
                section: "board".into(),
                key: "flash_kb".into(),
                value: "0".into(),
            });
        }
        if ram_kb == 0 {
            return Err(ConfigError::InvalidValue {
                section: "board".into(),
                key: "ram_kb".into(),
                value: "0".into(),
            });
        }
        let boot_partition = if let Some(bp) = board_sec.get("boot_partition") {
            validate_ident("board", bp)?;
            Some(bp.clone())
        } else {
            None
        };
        let boot_header_bytes = if let Some(raw_hdr) = board_sec.get("boot_header_bytes") {
            parse_u32_dec_or_hex("board", "boot_header_bytes", raw_hdr)?
        } else {
            0
        };

        let total_ram_bytes = u64::from(ram_kb) * 1024;
        let (min_stack_headroom, default_msp_bytes) =
            arch_family.stack_headroom_bounds(total_ram_bytes);

        let kernel = if let Some(ksec) = self.sections.get("kernel") {
            let tick_hz = parse_opt_u32(ksec, "kernel", "tick_hz", 1000)?;
            if tick_hz == 0 {
                return Err(ConfigError::InvalidValue {
                    section: "kernel".into(),
                    key: "tick_hz".into(),
                    value: "0".into(),
                });
            }
            let max_tasks = parse_opt_u32(ksec, "kernel", "max_tasks", 8)? as usize;
            if max_tasks == 0 || max_tasks > 254 {
                return Err(ConfigError::InvalidValue {
                    section: "kernel".into(),
                    key: "max_tasks".into(),
                    value: max_tasks.to_string(),
                });
            }
            let max_timers = parse_opt_u32(ksec, "kernel", "max_timers", 8)? as usize;
            if max_timers == 0 {
                return Err(ConfigError::InvalidValue {
                    section: "kernel".into(),
                    key: "max_timers".into(),
                    value: "0".into(),
                });
            }
            let min_msp_u32 =
                parse_opt_u32(ksec, "kernel", "min_msp_stack_bytes", default_msp_bytes)?;
            if min_msp_u32 < min_stack_headroom || u64::from(min_msp_u32) >= total_ram_bytes {
                return Err(ConfigError::InvalidValue {
                    section: "kernel".into(),
                    key: "min_msp_stack_bytes".into(),
                    value: min_msp_u32.to_string(),
                });
            }
            KernelSpec {
                tick_hz,
                max_tasks,
                max_timers,
                mpu_enabled: parse_opt_bool(ksec, "kernel", "mpu_enabled", false)?,
                tickless_idle: parse_opt_bool(ksec, "kernel", "tickless_idle", false)?,
                heap_bytes: parse_opt_u32(ksec, "kernel", "heap_bytes", 0)? as usize,
                min_msp_stack_bytes: min_msp_u32 as usize,
            }
        } else {
            if u64::from(default_msp_bytes) >= total_ram_bytes {
                return Err(ConfigError::InvalidValue {
                    section: "board".into(),
                    key: "ram_kb".into(),
                    value: ram_kb.to_string(),
                });
            }
            KernelSpec {
                tick_hz: 1000,
                max_tasks: 8,
                max_timers: 8,
                mpu_enabled: false,
                tickless_idle: false,
                heap_bytes: 0,
                min_msp_stack_bytes: default_msp_bytes as usize,
            }
        };

        let watchdog = if let Some(wsec) = self.sections.get("watchdog") {
            let enabled = parse_opt_bool(wsec, "watchdog", "enabled", false)?;
            let hw_timeout_ms = parse_opt_u32(wsec, "watchdog", "hw_timeout_ms", 1000)?;
            let task_default_timeout_ticks =
                parse_opt_u32(wsec, "watchdog", "task_default_timeout_ticks", 500)? as u64;
            if hw_timeout_ms == 0 {
                return Err(ConfigError::InvalidValue {
                    section: "watchdog".into(),
                    key: "hw_timeout_ms".into(),
                    value: "0".into(),
                });
            }
            if task_default_timeout_ticks == 0 {
                return Err(ConfigError::InvalidValue {
                    section: "watchdog".into(),
                    key: "task_default_timeout_ticks".into(),
                    value: "0".into(),
                });
            }
            WatchdogSpec {
                enabled,
                hw_timeout_ms,
                task_default_timeout_ticks,
            }
        } else {
            WatchdogSpec {
                enabled: false,
                hw_timeout_ms: 1000,
                task_default_timeout_ticks: 500,
            }
        };

        let mut pin_owners: BTreeMap<String, String> = BTreeMap::new();
        let mut gpios = Vec::new();
        let mut uarts = Vec::new();
        let mut spis = Vec::new();
        let mut i2cs = Vec::new();
        let mut partitions: Vec<PartitionSpec> = Vec::new();

        for (sec_name, kv) in &self.sections {
            if kv.get("status").map(String::as_str) == Some("disabled") {
                continue;
            }

            if let Some(gpio_name) = sec_name.strip_prefix("gpio.") {
                validate_ident(sec_name, gpio_name)?;
                let pin = get_required(kv, sec_name, "pin")?;
                let (port, pin_num) = register_pin(&mut pin_owners, sec_name, pin)?;
                let (mode, mode_pull) =
                    match kv.get("mode").map(String::as_str).unwrap_or("output_push_pull") {
                        "output_push_pull" => (GpioModeSpec::OutputPushPull, GpioPullSpec::None),
                        "output_open_drain" => (GpioModeSpec::OutputOpenDrain, GpioPullSpec::None),
                        "input" | "input_floating" => (GpioModeSpec::Input, GpioPullSpec::None),
                        "input_pull_up" => (GpioModeSpec::Input, GpioPullSpec::PullUp),
                        "input_pull_down" => (GpioModeSpec::Input, GpioPullSpec::PullDown),
                        other => {
                            return Err(ConfigError::InvalidValue {
                                section: sec_name.clone(),
                                key: "mode".into(),
                                value: other.into(),
                            });
                        }
                    };
                let pull = if let Some(raw_pull) = kv.get("pull") {
                    match raw_pull.as_str() {
                        "none" | "floating" => GpioPullSpec::None,
                        "up" | "pull_up" => GpioPullSpec::PullUp,
                        "down" | "pull_down" => GpioPullSpec::PullDown,
                        other => {
                            return Err(ConfigError::InvalidValue {
                                section: sec_name.clone(),
                                key: "pull".into(),
                                value: other.into(),
                            });
                        }
                    }
                } else {
                    mode_pull
                };
                let active_high = match kv.get("active").map(String::as_str).unwrap_or("high") {
                    "high" => true,
                    "low" => false,
                    other => {
                        return Err(ConfigError::InvalidValue {
                            section: sec_name.clone(),
                            key: "active".into(),
                            value: other.into(),
                        });
                    }
                };
                let irq_edge = match kv.get("irq_edge").map(String::as_str).unwrap_or("none") {
                    "none" => GpioIrqEdgeSpec::None,
                    "rising" => GpioIrqEdgeSpec::Rising,
                    "falling" => GpioIrqEdgeSpec::Falling,
                    "both" => GpioIrqEdgeSpec::Both,
                    other => {
                        return Err(ConfigError::InvalidValue {
                            section: sec_name.clone(),
                            key: "irq_edge".into(),
                            value: other.into(),
                        });
                    }
                };
                let irqn = parse_opt_irqn(kv, sec_name)?;
                gpios.push(GpioSpec {
                    name: gpio_name.to_string(),
                    port,
                    pin_num,
                    mode,
                    pull,
                    active_high,
                    irq_edge,
                    irqn,
                });
            } else if let Some(uart_name) = sec_name.strip_prefix("uart.") {
                validate_ident(sec_name, uart_name)?;
                let peripheral = get_required(kv, sec_name, "peripheral")?.to_string();
                let tx_pin = get_required(kv, sec_name, "tx")?;
                let rx_pin = get_required(kv, sec_name, "rx")?;
                let (tx_port, tx_num) =
                    register_pin(&mut pin_owners, &format!("{sec_name}.tx"), tx_pin)?;
                let (rx_port, rx_num) =
                    register_pin(&mut pin_owners, &format!("{sec_name}.rx"), rx_pin)?;
                let af = parse_af(kv, sec_name, 0)?;
                let baudrate = parse_opt_u32(kv, sec_name, "baudrate", 115_200)?;
                if baudrate == 0 {
                    return Err(ConfigError::InvalidValue {
                        section: sec_name.clone(),
                        key: "baudrate".into(),
                        value: "0".into(),
                    });
                }
                let irqn = parse_opt_irqn(kv, sec_name)?;
                let tx_buf_bytes = parse_opt_u32(kv, sec_name, "tx_buf_bytes", 64)? as usize;
                let rx_buf_bytes = parse_opt_u32(kv, sec_name, "rx_buf_bytes", 64)? as usize;
                if tx_buf_bytes == 0 || rx_buf_bytes == 0 {
                    return Err(ConfigError::InvalidValue {
                        section: sec_name.clone(),
                        key: "tx_buf_bytes/rx_buf_bytes".into(),
                        value: "0".into(),
                    });
                }
                uarts.push(UartSpec {
                    name: uart_name.to_string(),
                    peripheral,
                    tx_port,
                    tx_num,
                    rx_port,
                    rx_num,
                    af,
                    baudrate,
                    irqn,
                    tx_buf_bytes,
                    rx_buf_bytes,
                });
            } else if let Some(spi_name) = sec_name.strip_prefix("spi.") {
                validate_ident(sec_name, spi_name)?;
                let peripheral = get_required(kv, sec_name, "peripheral")?.to_string();
                let sck_pin = get_required(kv, sec_name, "sck")?;
                let miso_pin = get_required(kv, sec_name, "miso")?;
                let mosi_pin = get_required(kv, sec_name, "mosi")?;
                let (sck_port, sck_num) =
                    register_pin(&mut pin_owners, &format!("{sec_name}.sck"), sck_pin)?;
                let (miso_port, miso_num) =
                    register_pin(&mut pin_owners, &format!("{sec_name}.miso"), miso_pin)?;
                let (mosi_port, mosi_num) =
                    register_pin(&mut pin_owners, &format!("{sec_name}.mosi"), mosi_pin)?;
                let cs = if let Some(cs_pin) = kv.get("cs") {
                    Some(register_pin(
                        &mut pin_owners,
                        &format!("{sec_name}.cs"),
                        cs_pin,
                    )?)
                } else {
                    None
                };
                let af = parse_af(kv, sec_name, 5)?;
                let freq_hz = parse_opt_u32(kv, sec_name, "freq_hz", 1_000_000)?;
                if freq_hz == 0 {
                    return Err(ConfigError::InvalidValue {
                        section: sec_name.clone(),
                        key: "freq_hz".into(),
                        value: "0".into(),
                    });
                }
                let mode_u32 = parse_opt_u32(kv, sec_name, "mode", 0)?;
                if mode_u32 > 3 {
                    return Err(ConfigError::InvalidValue {
                        section: sec_name.clone(),
                        key: "mode".into(),
                        value: mode_u32.to_string(),
                    });
                }
                spis.push(SpiSpec {
                    name: spi_name.to_string(),
                    peripheral,
                    sck_port,
                    sck_num,
                    miso_port,
                    miso_num,
                    mosi_port,
                    mosi_num,
                    cs,
                    af,
                    freq_hz,
                    mode: mode_u32 as u8,
                });
            } else if let Some(i2c_name) = sec_name.strip_prefix("i2c.") {
                validate_ident(sec_name, i2c_name)?;
                let peripheral = get_required(kv, sec_name, "peripheral")?.to_string();
                let scl_pin = get_required(kv, sec_name, "scl")?;
                let sda_pin = get_required(kv, sec_name, "sda")?;
                let (scl_port, scl_num) =
                    register_pin(&mut pin_owners, &format!("{sec_name}.scl"), scl_pin)?;
                let (sda_port, sda_num) =
                    register_pin(&mut pin_owners, &format!("{sec_name}.sda"), sda_pin)?;
                let af = parse_af(kv, sec_name, 4)?;
                let freq_hz = parse_opt_u32(kv, sec_name, "freq_hz", 100_000)?;
                if freq_hz == 0 || freq_hz > 1_000_000 {
                    return Err(ConfigError::InvalidValue {
                        section: sec_name.clone(),
                        key: "freq_hz".into(),
                        value: freq_hz.to_string(),
                    });
                }
                i2cs.push(I2cSpec {
                    name: i2c_name.to_string(),
                    peripheral,
                    scl_port,
                    scl_num,
                    sda_port,
                    sda_num,
                    af,
                    freq_hz,
                });
            } else if let Some(part_name) = sec_name.strip_prefix("partition.") {
                validate_ident(sec_name, part_name)?;
                let storage = kv
                    .get("storage")
                    .cloned()
                    .unwrap_or_else(|| "internal_flash".into());
                validate_ident(sec_name, &storage)?;
                let offset_raw = get_required(kv, sec_name, "offset")?;
                let offset = parse_u32_dec_or_hex(sec_name, "offset", offset_raw)?;
                let size_kb = parse_required_u32(kv, sec_name, "size_kb")?;
                if size_kb == 0 {
                    return Err(ConfigError::InvalidValue {
                        section: sec_name.clone(),
                        key: "size_kb".into(),
                        value: "0".into(),
                    });
                }
                let size_bytes =
                    size_kb
                        .checked_mul(1024)
                        .ok_or_else(|| ConfigError::InvalidValue {
                            section: sec_name.clone(),
                            key: "size_kb".into(),
                            value: size_kb.to_string(),
                        })?;
                let end_offset =
                    offset
                        .checked_add(size_bytes)
                        .ok_or_else(|| ConfigError::InvalidValue {
                            section: sec_name.clone(),
                            key: "offset".into(),
                            value: offset_raw.to_string(),
                        })?;
                if storage == "internal_flash" {
                    let total_flash_bytes = u64::from(flash_kb) * 1024;
                    if u64::from(end_offset) > total_flash_bytes {
                        return Err(ConfigError::InvalidValue {
                            section: sec_name.clone(),
                            key: "size_kb".into(),
                            value: format!(
                                "{size_kb} (offset 0x{offset:08X} + {size_kb}KB exceeds board flash_kb {flash_kb}KB)"
                            ),
                        });
                    }
                }
                let read_only = parse_opt_bool(kv, sec_name, "read_only", false)?;

                for existing in &partitions {
                    if existing.storage == storage {
                        let ex_start = existing.offset;
                        let ex_end = ex_start + existing.size_kb * 1024;
                        if offset < ex_end && ex_start < end_offset {
                            return Err(ConfigError::PartitionOverlap {
                                storage: storage.clone(),
                                first_partition: format!("partition.{}", existing.name),
                                second_partition: sec_name.clone(),
                            });
                        }
                    }
                }

                partitions.push(PartitionSpec {
                    name: part_name.to_string(),
                    storage,
                    offset,
                    size_kb,
                    read_only,
                });
            }
        }

        if let Some(ref bp_name) = boot_partition {
            let Some(part) = partitions
                .iter()
                .find(|p| p.name == *bp_name && p.storage == "internal_flash")
            else {
                return Err(ConfigError::InvalidValue {
                    section: "board".into(),
                    key: "boot_partition".into(),
                    value: bp_name.clone(),
                });
            };
            let part_bytes = part.size_kb * 1024;
            if boot_header_bytes >= part_bytes {
                return Err(ConfigError::InvalidValue {
                    section: "board".into(),
                    key: "boot_header_bytes".into(),
                    value: boot_header_bytes.to_string(),
                });
            }
            let image_vtor = flash_origin_u32
                .checked_add(part.offset)
                .and_then(|a| a.checked_add(boot_header_bytes))
                .ok_or_else(|| ConfigError::InvalidValue {
                    section: "board".into(),
                    key: "boot_header_bytes".into(),
                    value: boot_header_bytes.to_string(),
                })?;
            // Cortex-M VTOR は最小 128 バイト境界整列が必須。
            if matches!(arch_family, TargetArchFamily::CortexM | TargetArchFamily::Other)
                && image_vtor & 0x7F != 0
            {
                return Err(ConfigError::InvalidValue {
                    section: "board".into(),
                    key: "boot_header_bytes".into(),
                    value: format!(
                        "{boot_header_bytes} (VTOR 0x{image_vtor:08X} is not 128-byte aligned)"
                    ),
                });
            }
        } else if boot_header_bytes != 0 {
            let total_flash_bytes = flash_kb.saturating_mul(1024);
            if boot_header_bytes >= total_flash_bytes {
                return Err(ConfigError::InvalidValue {
                    section: "board".into(),
                    key: "boot_header_bytes".into(),
                    value: boot_header_bytes.to_string(),
                });
            }
            let image_vtor =
                flash_origin_u32
                    .checked_add(boot_header_bytes)
                    .ok_or_else(|| ConfigError::InvalidValue {
                        section: "board".into(),
                        key: "boot_header_bytes".into(),
                        value: boot_header_bytes.to_string(),
                    })?;
            if matches!(arch_family, TargetArchFamily::CortexM | TargetArchFamily::Other)
                && image_vtor & 0x7F != 0
            {
                return Err(ConfigError::InvalidValue {
                    section: "board".into(),
                    key: "boot_header_bytes".into(),
                    value: format!(
                        "{boot_header_bytes} (VTOR 0x{image_vtor:08X} is not 128-byte aligned)"
                    ),
                });
            }
        }

        let board = ValidatedBoardSummary {
            board_name,
            mcu,
            arch,
            flash_origin,
            flash_kb,
            ram_origin,
            ram_kb,
            boot_partition,
            boot_header_bytes,
            shell_transport,
            kernel,
            watchdog,
            gpios,
            uarts,
            spis,
            i2cs,
            partitions,
            assigned_pins: pin_owners,
        };
        Ok((board, shell_flags))
    }

    fn parse_shell_transport(
        &self,
        mcu: &str,
        arch: &str,
    ) -> Result<(Option<ShellTransport>, ShellFlags), ConfigError> {
        let Some(shell) = self.sections.get("shell") else {
            return Ok((None, ShellFlags::default()));
        };
        for key in shell.keys() {
            if !matches!(key.as_str(), "enabled" | "transport" | "diagnostics") {
                return Err(ConfigError::InvalidValue {
                    section: "shell".into(),
                    key: key.clone(),
                    value: "未対応の設定項目".into(),
                });
            }
        }
        let enabled = parse_opt_bool(shell, "shell", "enabled", false)?;
        let diagnostics = parse_opt_bool(shell, "shell", "diagnostics", false)?;
        let is_avr_mega0 = arch.eq_ignore_ascii_case("avr-mega0");
        let mut parsed_transport = None;
        let mut emit_updi_compat = false;
        if enabled || shell.contains_key("transport") {
            let transport = get_required(shell, "shell", "transport")?;
            match transport {
                "probe-mailbox" => {
                    parsed_transport = Some(ShellTransport::ProbeMailbox);
                    emit_updi_compat = enabled && is_avr_mega0;
                }
                "updi" if is_avr_mega0 => {
                    parsed_transport = Some(ShellTransport::ProbeMailbox);
                    emit_updi_compat = enabled;
                }
                _ => {
                    return Err(ConfigError::InvalidValue {
                        section: "shell".into(),
                        key: "transport".into(),
                        value: format!("{transport} (mcu={mcu}, arch={arch})"),
                    });
                }
            }
        }
        if enabled {
            Ok((parsed_transport, ShellFlags {
                updi_compat: emit_updi_compat,
                diagnostics,
            }))
        } else {
            Ok((None, ShellFlags::default()))
        }
    }
}

impl ValidatedBoardSummary {
    /// 検証済み設定から、`#![no_std]` 互換かつ型安全な `BoardResources` Rust コードを生成する。
    pub fn generate_rust_code(&self) -> String {
        let mut out = String::with_capacity(2048);
        let _ = writeln!(
            out,
            "// @generated by sunshow-config — DO NOT EDIT MANUALLY"
        );
        let (image_origin, image_bytes) = self.resolved_flash_image_region();
        let _ = writeln!(out, "pub const BOARD_NAME: &str = {:?};", self.board_name);
        let _ = writeln!(out, "pub const MCU_NAME: &str = {:?};", self.mcu);
        let _ = writeln!(out, "pub const ARCH_NAME: &str = {:?};", self.arch);
        let _ = writeln!(out, "pub const FLASH_KB: u32 = {};", self.flash_kb);
        let _ = writeln!(out, "pub const RAM_KB: u32 = {};", self.ram_kb);
        let _ = writeln!(
            out,
            "pub const FLASH_IMAGE_ORIGIN: u32 = 0x{image_origin:08X};"
        );
        let _ = writeln!(out, "pub const FLASH_IMAGE_BYTES: u32 = {image_bytes};\n");

        let _ = writeln!(out, "pub mod kernel_config {{");
        let _ = writeln!(out, "    pub const TICK_HZ: u32 = {};", self.kernel.tick_hz);
        let _ = writeln!(
            out,
            "    pub const MAX_TASKS: usize = {};",
            self.kernel.max_tasks
        );
        let _ = writeln!(
            out,
            "    pub const MAX_TIMERS: usize = {};",
            self.kernel.max_timers
        );
        let _ = writeln!(
            out,
            "    pub const MPU_ENABLED: bool = {};",
            self.kernel.mpu_enabled
        );
        let _ = writeln!(
            out,
            "    pub const TICKLESS_IDLE: bool = {};",
            self.kernel.tickless_idle
        );
        let _ = writeln!(
            out,
            "    pub const HEAP_BYTES: usize = {};",
            self.kernel.heap_bytes
        );
        let _ = writeln!(
            out,
            "    pub const MIN_MSP_STACK_BYTES: usize = {};",
            self.kernel.min_msp_stack_bytes
        );
        let _ = writeln!(out, "}}\n");

        let _ = writeln!(out, "pub mod shell_config {{");
        let _ = writeln!(
            out,
            "    pub const PROBE_MAILBOX_ENABLED: bool = {};",
            matches!(self.shell_transport, Some(ShellTransport::ProbeMailbox))
        );
        let _ = writeln!(out, "}}\n");

        let _ = writeln!(out, "pub mod watchdog_config {{");
        let _ = writeln!(
            out,
            "    pub const ENABLED: bool = {};",
            self.watchdog.enabled
        );
        let _ = writeln!(
            out,
            "    pub const HW_TIMEOUT_MS: u32 = {};",
            self.watchdog.hw_timeout_ms
        );
        let _ = writeln!(
            out,
            "    pub const TASK_DEFAULT_TIMEOUT_TICKS: u64 = {};",
            self.watchdog.task_default_timeout_ticks
        );
        let _ = writeln!(out, "}}\n");

        let _ = writeln!(out, "pub mod partitions {{");
        for p in &self.partitions {
            let size_bytes = p.size_kb * 1024;
            let _ = writeln!(out, "    pub mod {} {{", p.name);
            let _ = writeln!(out, "        pub const STORAGE: &str = {:?};", p.storage);
            let _ = writeln!(out, "        pub const OFFSET: u32 = 0x{:08X};", p.offset);
            let _ = writeln!(out, "        pub const SIZE_KB: u32 = {};", p.size_kb);
            let _ = writeln!(out, "        pub const SIZE_BYTES: u32 = {};", size_bytes);
            let _ = writeln!(out, "        pub const READ_ONLY: bool = {};", p.read_only);
            let _ = writeln!(out, "    }}");
        }
        let _ = writeln!(out, "}}\n");

        // GPIO ごとの静的構成メタデータ（極性・内部プル抵抗・EXTI エッジ・NVIC IRQn）
        let _ = writeln!(out, "#[allow(dead_code)]");
        let _ = writeln!(out, "pub mod gpio_config {{");
        for g in &self.gpios {
            let pull_expr = match g.pull {
                GpioPullSpec::None => "::sunshow_hal::GpioPull::None",
                GpioPullSpec::PullUp => "::sunshow_hal::GpioPull::PullUp",
                GpioPullSpec::PullDown => "::sunshow_hal::GpioPull::PullDown",
            };
            let edge_expr = match g.irq_edge {
                GpioIrqEdgeSpec::None => "None",
                GpioIrqEdgeSpec::Rising => "Some(::sunshow_hal::ExtiEdge::Rising)",
                GpioIrqEdgeSpec::Falling => "Some(::sunshow_hal::ExtiEdge::Falling)",
                GpioIrqEdgeSpec::Both => "Some(::sunshow_hal::ExtiEdge::Both)",
            };
            let _ = writeln!(out, "    pub mod {} {{", g.name);
            let _ = writeln!(out, "        pub const PORT: char = {:?};", g.port);
            let _ = writeln!(out, "        pub const PIN: u8 = {};", g.pin_num);
            let _ = writeln!(
                out,
                "        pub const ACTIVE_HIGH: bool = {};",
                g.active_high
            );
            let _ = writeln!(
                out,
                "        pub const PULL: ::sunshow_hal::GpioPull = {pull_expr};"
            );
            let _ = writeln!(
                out,
                "        pub const IRQ_EDGE: Option<::sunshow_hal::ExtiEdge> = {edge_expr};"
            );
            let _ = writeln!(out, "        pub const IRQN: Option<u8> = {:?};", g.irqn);
            let _ = writeln!(out, "    }}");
        }
        let _ = writeln!(out, "}}\n");

        // GPIO 構造体定義
        let _ = writeln!(out, "pub struct BoardGpio {{");
        for g in &self.gpios {
            let mode_ty = match g.mode {
                GpioModeSpec::OutputPushPull => "::sunshow_hal::OutputPushPull",
                GpioModeSpec::OutputOpenDrain => "::sunshow_hal::OutputOpenDrain",
                GpioModeSpec::Input => "::sunshow_hal::Input",
            };
            let _ = writeln!(
                out,
                "    pub {}: ::sunshow_hal::Pin<{:?}, {}, {mode_ty}>,",
                g.name, g.port, g.pin_num
            );
        }
        let _ = writeln!(out, "}}\n");

        // UART ごとのリソース構造体定義
        for u in &self.uarts {
            let struct_name = format!("Uart{}Resources", to_pascal_case(&u.name));
            let _ = writeln!(out, "pub struct {struct_name} {{");
            let _ = writeln!(
                out,
                "    pub tx: ::sunshow_hal::Pin<{:?}, {}, ::sunshow_hal::Alternate<{}>>,",
                u.tx_port, u.tx_num, u.af
            );
            let _ = writeln!(
                out,
                "    pub rx: ::sunshow_hal::Pin<{:?}, {}, ::sunshow_hal::Alternate<{}>>,",
                u.rx_port, u.rx_num, u.af
            );
            let _ = writeln!(out, "    pub baudrate: u32,");
            let _ = writeln!(out, "    pub peripheral: &'static str,");
            let _ = writeln!(out, "}}\n");
            let _ = writeln!(out, "impl {struct_name} {{");
            let _ = writeln!(out, "    pub const AF: u8 = {};", u.af);
            let _ = writeln!(out, "    pub const BAUDRATE: u32 = {};", u.baudrate);
            let _ = writeln!(out, "    pub const IRQN: Option<u8> = {:?};", u.irqn);
            let _ = writeln!(out, "    pub const TX_BUF_BYTES: usize = {};", u.tx_buf_bytes);
            let _ = writeln!(out, "    pub const RX_BUF_BYTES: usize = {};", u.rx_buf_bytes);
            let _ = writeln!(out, "}}\n");
        }

        let _ = writeln!(out, "pub struct BoardUarts {{");
        for u in &self.uarts {
            let struct_name = format!("Uart{}Resources", to_pascal_case(&u.name));
            let _ = writeln!(out, "    pub {}: {struct_name},", u.name);
        }
        let _ = writeln!(out, "}}\n");

        // SPI ごとのリソース構造体定義
        for s in &self.spis {
            let struct_name = format!("Spi{}Resources", to_pascal_case(&s.name));
            let _ = writeln!(out, "pub struct {struct_name} {{");
            let _ = writeln!(
                out,
                "    pub sck: ::sunshow_hal::Pin<{:?}, {}, ::sunshow_hal::Alternate<{}>>,",
                s.sck_port, s.sck_num, s.af
            );
            let _ = writeln!(
                out,
                "    pub miso: ::sunshow_hal::Pin<{:?}, {}, ::sunshow_hal::Alternate<{}>>,",
                s.miso_port, s.miso_num, s.af
            );
            let _ = writeln!(
                out,
                "    pub mosi: ::sunshow_hal::Pin<{:?}, {}, ::sunshow_hal::Alternate<{}>>,",
                s.mosi_port, s.mosi_num, s.af
            );
            if let Some((cs_port, cs_num)) = s.cs {
                let _ = writeln!(
                    out,
                    "    pub cs: ::sunshow_hal::Pin<{:?}, {}, ::sunshow_hal::OutputPushPull>,",
                    cs_port, cs_num
                );
            }
            let _ = writeln!(out, "    pub freq_hz: u32,");
            let _ = writeln!(out, "    pub mode: ::sunshow_hal::SpiMode,");
            let _ = writeln!(out, "    pub peripheral: &'static str,");
            let _ = writeln!(out, "}}\n");
            let _ = writeln!(out, "impl {struct_name} {{");
            let _ = writeln!(out, "    pub const AF: u8 = {};", s.af);
            let _ = writeln!(out, "    pub const FREQ_HZ: u32 = {};", s.freq_hz);
            let _ = writeln!(out, "}}\n");
        }

        let _ = writeln!(out, "pub struct BoardSpis {{");
        for s in &self.spis {
            let struct_name = format!("Spi{}Resources", to_pascal_case(&s.name));
            let _ = writeln!(out, "    pub {}: {struct_name},", s.name);
        }
        let _ = writeln!(out, "}}\n");

        // I2C ごとのリソース構造体定義（オープンドレイン AF 型を自動適用）
        for i in &self.i2cs {
            let struct_name = format!("I2c{}Resources", to_pascal_case(&i.name));
            let _ = writeln!(out, "pub struct {struct_name} {{");
            let _ = writeln!(
                out,
                "    pub scl: ::sunshow_hal::Pin<{:?}, {}, ::sunshow_hal::AlternateOpenDrain<{}>>,",
                i.scl_port, i.scl_num, i.af
            );
            let _ = writeln!(
                out,
                "    pub sda: ::sunshow_hal::Pin<{:?}, {}, ::sunshow_hal::AlternateOpenDrain<{}>>,",
                i.sda_port, i.sda_num, i.af
            );
            let _ = writeln!(out, "    pub freq_hz: u32,");
            let _ = writeln!(out, "    pub peripheral: &'static str,");
            let _ = writeln!(out, "}}\n");
            let _ = writeln!(out, "impl {struct_name} {{");
            let _ = writeln!(out, "    pub const AF: u8 = {};", i.af);
            let _ = writeln!(out, "    pub const FREQ_HZ: u32 = {};", i.freq_hz);
            let _ = writeln!(out, "}}\n");
        }

        let _ = writeln!(out, "pub struct BoardI2cs {{");
        for i in &self.i2cs {
            let struct_name = format!("I2c{}Resources", to_pascal_case(&i.name));
            let _ = writeln!(out, "    pub {}: {struct_name},", i.name);
        }
        let _ = writeln!(out, "}}\n");

        // BoardResources シングルトン取得（二重初期化を型とアトミックフラグで防止）
        let _ = writeln!(out, "pub struct BoardResources {{");
        let _ = writeln!(out, "    pub gpio: BoardGpio,");
        let _ = writeln!(out, "    pub uart: BoardUarts,");
        let _ = writeln!(out, "    pub spi: BoardSpis,");
        let _ = writeln!(out, "    pub i2c: BoardI2cs,");
        let _ = writeln!(out, "}}\n");

        let _ = writeln!(
            out,
            "static BOARD_TAKEN: ::sunshow_arch::PortableAtomicBool = ::sunshow_arch::PortableAtomicBool::new(false);\n"
        );
        let _ = writeln!(out, "impl BoardResources {{");
        let _ = writeln!(
            out,
            "    /// ボード全体のペリフェラル・ピン所有権を単一取得する（2回目以降は `Err(HalError::BusBusy)`）。"
        );
        let _ = writeln!(
            out,
            "    pub fn take() -> Result<Self, ::sunshow_hal::HalError> {{"
        );
        let _ = writeln!(
            out,
            "        if BOARD_TAKEN.swap(true, ::core::sync::atomic::Ordering::AcqRel) {{"
        );
        let _ = writeln!(
            out,
            "            return Err(::sunshow_hal::HalError::BusBusy);"
        );
        let _ = writeln!(out, "        }}");
        let _ = writeln!(out, "        // SAFETY: BOARD_TAKEN によりシステム内で1度だけ生成され、ピン競合は sunshow-config で事前検証済み。");
        let _ = writeln!(out, "        unsafe {{");
        let _ = writeln!(out, "            Ok(Self {{");
        let _ = writeln!(out, "                gpio: BoardGpio {{");
        for g in &self.gpios {
            let conv = match g.mode {
                GpioModeSpec::OutputPushPull => "into_push_pull_output()",
                GpioModeSpec::OutputOpenDrain => "into_open_drain_output()",
                GpioModeSpec::Input => "into_input()",
            };
            let _ = writeln!(
                out,
                "                    {}: ::sunshow_hal::Pin::<{:?}, {}>::summon().{conv},",
                g.name, g.port, g.pin_num
            );
        }
        let _ = writeln!(out, "                }},");
        let _ = writeln!(out, "                uart: BoardUarts {{");
        for u in &self.uarts {
            let struct_name = format!("Uart{}Resources", to_pascal_case(&u.name));
            let _ = writeln!(out, "                    {}: {struct_name} {{", u.name);
            let _ = writeln!(
                out,
                "                        tx: ::sunshow_hal::Pin::<{:?}, {}>::summon().into_alternate::<{}>(),",
                u.tx_port, u.tx_num, u.af
            );
            let _ = writeln!(
                out,
                "                        rx: ::sunshow_hal::Pin::<{:?}, {}>::summon().into_alternate::<{}>(),",
                u.rx_port, u.rx_num, u.af
            );
            let _ = writeln!(out, "                        baudrate: {},", u.baudrate);
            let _ = writeln!(
                out,
                "                        peripheral: {:?},",
                u.peripheral
            );
            let _ = writeln!(out, "                    }},");
        }
        let _ = writeln!(out, "                }},");
        let _ = writeln!(out, "                spi: BoardSpis {{");
        for s in &self.spis {
            let struct_name = format!("Spi{}Resources", to_pascal_case(&s.name));
            let mode_expr = match s.mode {
                0 => "::sunshow_hal::SpiMode::Mode0",
                1 => "::sunshow_hal::SpiMode::Mode1",
                2 => "::sunshow_hal::SpiMode::Mode2",
                _ => "::sunshow_hal::SpiMode::Mode3",
            };
            let _ = writeln!(out, "                    {}: {struct_name} {{", s.name);
            let _ = writeln!(
                out,
                "                        sck: ::sunshow_hal::Pin::<{:?}, {}>::summon().into_alternate::<{}>(),",
                s.sck_port, s.sck_num, s.af
            );
            let _ = writeln!(
                out,
                "                        miso: ::sunshow_hal::Pin::<{:?}, {}>::summon().into_alternate::<{}>(),",
                s.miso_port, s.miso_num, s.af
            );
            let _ = writeln!(
                out,
                "                        mosi: ::sunshow_hal::Pin::<{:?}, {}>::summon().into_alternate::<{}>(),",
                s.mosi_port, s.mosi_num, s.af
            );
            if let Some((cs_port, cs_num)) = s.cs {
                let _ = writeln!(
                    out,
                    "                        cs: ::sunshow_hal::Pin::<{:?}, {}>::summon().into_push_pull_output(),",
                    cs_port, cs_num
                );
            }
            let _ = writeln!(out, "                        freq_hz: {},", s.freq_hz);
            let _ = writeln!(out, "                        mode: {mode_expr},");
            let _ = writeln!(
                out,
                "                        peripheral: {:?},",
                s.peripheral
            );
            let _ = writeln!(out, "                    }},");
        }
        let _ = writeln!(out, "                }},");
        let _ = writeln!(out, "                i2c: BoardI2cs {{");
        for i in &self.i2cs {
            let struct_name = format!("I2c{}Resources", to_pascal_case(&i.name));
            let _ = writeln!(out, "                    {}: {struct_name} {{", i.name);
            let _ = writeln!(
                out,
                "                        scl: ::sunshow_hal::Pin::<{:?}, {}>::summon().into_alternate_open_drain::<{}>(),",
                i.scl_port, i.scl_num, i.af
            );
            let _ = writeln!(
                out,
                "                        sda: ::sunshow_hal::Pin::<{:?}, {}>::summon().into_alternate_open_drain::<{}>(),",
                i.sda_port, i.sda_num, i.af
            );
            let _ = writeln!(out, "                        freq_hz: {},", i.freq_hz);
            let _ = writeln!(
                out,
                "                        peripheral: {:?},",
                i.peripheral
            );
            let _ = writeln!(out, "                    }},");
        }
        let _ = writeln!(out, "                }},");
        let _ = writeln!(out, "            }})");
        let _ = writeln!(out, "        }}");
        let _ = writeln!(out, "    }}");
        let _ = writeln!(out, "}}");

        out
    }

    /// 現在の設定（`boot_partition` / `boot_header_bytes` を含む）に基づく
    /// ファームウェアのベクタテーブル先頭物理アドレスと最大許容サイズ（バイト）を返す。
    pub fn resolved_flash_image_region(&self) -> (u32, u32) {
        let base_origin = parse_u32_dec_or_hex("board", "flash_origin", &self.flash_origin)
            .unwrap_or(0x0800_0000);
        if let Some(ref bp_name) = self.boot_partition
            && let Some(part) = self
                .partitions
                .iter()
                .find(|p| p.name == *bp_name && p.storage == "internal_flash")
        {
            let origin = base_origin
                .saturating_add(part.offset)
                .saturating_add(self.boot_header_bytes);
            let bytes = (part.size_kb * 1024).saturating_sub(self.boot_header_bytes);
            return (origin, bytes);
        }
        let origin = base_origin.saturating_add(self.boot_header_bytes);
        let bytes = (self.flash_kb * 1024).saturating_sub(self.boot_header_bytes);
        (origin, bytes)
    }

    /// 指定した内蔵 Flash パーティション（OTA `slot_a` / `slot_b` や `bootloader`）向けに
    /// `FLASH : ORIGIN / LENGTH` を再配置した `memory.x` を生成する。
    /// `header_offset_bytes` にはスロット先頭の画像ヘッダ領域（VTOR 128B 整列済み、不要なら `0`）を指定する。
    pub fn generate_memory_x_for_partition(
        &self,
        partition_name: &str,
        header_offset_bytes: u32,
    ) -> Result<String, ConfigError> {
        let base_origin = parse_u32_dec_or_hex("board", "flash_origin", &self.flash_origin)?;
        let Some(part) = self
            .partitions
            .iter()
            .find(|p| p.name == partition_name && p.storage == "internal_flash")
        else {
            return Err(ConfigError::InvalidValue {
                section: "board".into(),
                key: "boot_partition".into(),
                value: partition_name.to_string(),
            });
        };
        let part_bytes = part.size_kb * 1024;
        if header_offset_bytes >= part_bytes {
            return Err(ConfigError::InvalidValue {
                section: format!("partition.{partition_name}"),
                key: "boot_header_bytes".into(),
                value: header_offset_bytes.to_string(),
            });
        }
        let origin = base_origin
            .checked_add(part.offset)
            .and_then(|a| a.checked_add(header_offset_bytes))
            .ok_or_else(|| ConfigError::InvalidValue {
                section: format!("partition.{partition_name}"),
                key: "offset".into(),
                value: format!("0x{:08X}", part.offset),
            })?;
        if origin & 0x7F != 0 {
            return Err(ConfigError::InvalidValue {
                section: format!("partition.{partition_name}"),
                key: "boot_header_bytes".into(),
                value: format!("{header_offset_bytes} (VTOR 0x{origin:08X} is not 128-byte aligned)"),
            });
        }
        let length_bytes = part_bytes - header_offset_bytes;
        let flash_len_str = if length_bytes.is_multiple_of(1024) {
            format!("{}K", length_bytes / 1024)
        } else {
            format!("{length_bytes}")
        };
        Ok(format!(
            "/* @generated by sunshow-config for {} ({}, partition={}) */\nMEMORY\n{{\n  FLASH : ORIGIN = 0x{origin:08X}, LENGTH = {flash_len_str}\n  RAM   : ORIGIN = {}, LENGTH = {}K\n}}\n",
            self.board_name,
            self.mcu,
            partition_name,
            self.ram_origin,
            self.ram_kb
        ))
    }

    /// Cortex-M リンカスクリプト用の `memory.x` 定義をボード仕様（`boot_partition` 指定時は該当スロット）から自動生成する。
    pub fn generate_memory_x(&self) -> String {
        if let Some(ref bp_name) = self.boot_partition
            && let Ok(relocated) =
                self.generate_memory_x_for_partition(bp_name, self.boot_header_bytes)
        {
            return relocated;
        }
        if self.boot_header_bytes == 0 {
            format!(
                "/* @generated by sunshow-config for {} ({}) */\nMEMORY\n{{\n  FLASH : ORIGIN = {}, LENGTH = {}K\n  RAM   : ORIGIN = {}, LENGTH = {}K\n}}\n",
                self.board_name,
                self.mcu,
                self.flash_origin,
                self.flash_kb,
                self.ram_origin,
                self.ram_kb
            )
        } else {
            let (origin, length_bytes) = self.resolved_flash_image_region();
            let flash_len_str = if length_bytes.is_multiple_of(1024) {
                format!("{}K", length_bytes / 1024)
            } else {
                format!("{length_bytes}")
            };
            format!(
                "/* @generated by sunshow-config for {} ({}) */\nMEMORY\n{{\n  FLASH : ORIGIN = 0x{origin:08X}, LENGTH = {flash_len_str}\n  RAM   : ORIGIN = {}, LENGTH = {}K\n}}\n",
                self.board_name,
                self.mcu,
                self.ram_origin,
                self.ram_kb
            )
        }
    }

    /// このボードのターゲット CPU アーキテクチャファミリーを返す。
    #[inline]
    pub fn arch_family(&self) -> TargetArchFamily {
        TargetArchFamily::from_arch_str(&self.arch)
    }

    /// ターゲットアーキテクチャに応じたリンカスクリプトを生成する。
    ///
    /// - ARM Cortex-M（および互換 `Other`）：`Some(sunshow_link.x)`
    /// - AVR / RISC-V：ツールチェーン標準またはアーキテクチャ専用リンカスクリプトへ委譲するため `None`（将来拡張ポイント）
    pub fn generate_linker_script(&self) -> Option<String> {
        match self.arch_family() {
            TargetArchFamily::CortexM | TargetArchFamily::Other => {
                Some(self.generate_cortex_m_linker_script())
            }
            TargetArchFamily::Avr | TargetArchFamily::RiscV32 => None,
        }
    }

    /// Cortex-M ベアメタル起動用の最小リンカスクリプト（`sunshow_link.x`）を生成する。
    /// `.uninit` セクションを `.bss` ゼロクリア対象から分離し、リセットを跨ぐ `CrashRecord` 保持に対応するほか、
    /// 例外ハンドラ用 MSP スタック最低余白（`min_msp_stack_bytes`）をリンク時 `ASSERT` で強制保護する。
    pub fn generate_cortex_m_linker_script(&self) -> String {
        format!(
            "\
INCLUDE memory.x

ENTRY(Reset);
EXTERN(Reset);
EXTERN(VECTOR_TABLE);

_stack_start = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{{
  .vector_table ORIGIN(FLASH) :
  {{
    KEEP(*(.vector_table));
  }} > FLASH

  .text :
  {{
    *(.text .text.*);
    . = ALIGN(4);
  }} > FLASH

  .rodata : ALIGN(4)
  {{
    *(.rodata .rodata.*);
    . = ALIGN(4);
  }} > FLASH

  .data : ALIGN(4)
  {{
    _sdata = .;
    *(.data .data.*);
    . = ALIGN(4);
    _edata = .;
  }} > RAM AT > FLASH

  _sidata = LOADADDR(.data);

  .bss (NOLOAD) : ALIGN(4)
  {{
    _sbss = .;
    *(.bss .bss.*);
    *(COMMON);
    . = ALIGN(4);
    _ebss = .;
  }} > RAM

  .uninit (NOLOAD) : ALIGN(4)
  {{
    _suninit = .;
    *(.uninit .uninit.*);
    . = ALIGN(4);
    _euninit = .;
  }} > RAM

  /DISCARD/ :
  {{
    *(.ARM.exidx .ARM.exidx.*);
    *(.ARM.extab .ARM.extab.*);
  }}
}}

ASSERT(_euninit + {} <= _stack_start, \"sunshow-rtos: RAM overflow - insufficient MSP exception stack headroom\");
",
            self.kernel.min_msp_stack_bytes
        )
    }
}

/// OS 標準同梱の汎用評価ボード定義（`board.toml`）を名前で解決して返す。
/// 外部リポジトリから `sunshow-config` を Git 依存で利用する場合でも、`boards/` ディレクトリをコピーせずに
/// 標準評価ボード名（`"qemu_mps2_an505"`, `"nucleo_f446re"` 等）を直接指定できる。
pub fn builtin_board_toml(board_name: &str) -> Option<&'static str> {
    match board_name {
        "atmega4809_curiosity_nano" => Some(include_str!(
            "../../../boards/atmega4809_curiosity_nano/board.toml"
        )),
        "nucleo_f401re" => Some(include_str!("../../../boards/nucleo_f401re/board.toml")),
        "nucleo_f446re" => Some(include_str!("../../../boards/nucleo_f446re/board.toml")),
        "nucleo_u5a5zj_q" => Some(include_str!("../../../boards/nucleo_u5a5zj_q/board.toml")),
        "qemu_mps2_an505" => Some(include_str!("../../../boards/qemu_mps2_an505/board.toml")),
        _ => None,
    }
}

/// アプリケーションの `build.rs` から 1 行で呼び出せる設定検証・型安全 Rust コード＆リンカスクリプト生成ヘルパ。
///
/// - `board_or_path`: 標準ボード名（例: `"qemu_mps2_an505"`, `"nucleo_f446re"`）または
///   アプリパッケージからの相対 TOML パス（例: `"custom_board.toml"`）。
/// - `overlay_rel_path`: 上書き合成する Overlay TOML の相対パス（例: `Some("app.overlay.toml")`、不要なら `None`）。
///
/// 合成後の `[shell]` で `enabled = true` と `transport = "probe-mailbox"`（または
/// `avr-mega0` 互換エイリアス `transport = "updi"`）を指定すると、呼出元アプリの
/// `cfg(sunshow_probe_mailbox_shell)`（互換対象では `cfg(sunshow_updi_shell)` も）が有効になる。既定は無効。
/// `diagnostics = true` を併記すると、有効なシェルにだけ `cfg(sunshow_shell_diagnostics)` を発行する。
pub fn build_firmware_config(board_or_path: &str, overlay_rel_path: Option<&str>) {
    use std::env;
    use std::fs;
    use std::path::PathBuf;

    let manifest_dir = PathBuf::from(
        env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR must be set by Cargo"),
    );

    let base_text = if let Some(embedded) = builtin_board_toml(board_or_path) {
        embedded.to_string()
    } else {
        let custom_path = manifest_dir.join(board_or_path);
        println!("cargo:rerun-if-changed={}", custom_path.display());
        fs::read_to_string(&custom_path).unwrap_or_else(|e| {
            panic!(
                "failed to read board config `{}` (not a built-in board name and file read failed): {e}",
                custom_path.display()
            )
        })
    };

    let mut cfg = RawConfig::parse_toml(&base_text)
        .unwrap_or_else(|e| panic!("base board TOML error ({board_or_path}): {e}"));

    if let Some(rel) = overlay_rel_path {
        let overlay_path = manifest_dir.join(rel);
        println!("cargo:rerun-if-changed={}", overlay_path.display());
        let overlay_text = fs::read_to_string(&overlay_path).unwrap_or_else(|e| {
            panic!(
                "failed to read overlay TOML `{}`: {e}",
                overlay_path.display()
            )
        });
        let overlay = RawConfig::parse_toml(&overlay_text)
            .unwrap_or_else(|e| panic!("overlay TOML error ({rel}): {e}"));
        cfg.apply_overlay(&overlay);
    }

    let (validated, flags) = cfg
        .validate_with_shell()
        .unwrap_or_else(|e| panic!("sunshow-config board validation failed: {e}"));
    println!("cargo:rustc-check-cfg=cfg(sunshow_probe_mailbox_shell)");
    println!("cargo:rustc-check-cfg=cfg(sunshow_updi_shell)");
    if matches!(validated.shell_transport, Some(ShellTransport::ProbeMailbox)) {
        println!("cargo:rustc-cfg=sunshow_probe_mailbox_shell");
    }
    println!("cargo:rustc-check-cfg=cfg(sunshow_shell_diagnostics)");
    if flags.diagnostics {
        println!("cargo:rustc-cfg=sunshow_shell_diagnostics");
    }
    if flags.updi_compat {
        println!("cargo:rustc-cfg=sunshow_updi_shell");
    }

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR must be set by Cargo"));
    fs::write(out_dir.join("board_gen.rs"), validated.generate_rust_code())
        .expect("write OUT_DIR/board_gen.rs");

    if let Some(link_script) = validated.generate_linker_script() {
        fs::write(out_dir.join("memory.x"), validated.generate_memory_x())
            .expect("write OUT_DIR/memory.x");
        fs::write(out_dir.join("sunshow_link.x"), link_script)
            .expect("write OUT_DIR/sunshow_link.x");
    }

    println!("cargo:rustc-link-search={}", out_dir.display());
    if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("arm") {
        println!("cargo:rustc-link-arg-bins=-Tsunshow_link.x");
        println!("cargo:rustc-link-arg-bins=--nmagic");
    }
}

fn get_required<'a>(
    kv: &'a BTreeMap<String, String>,
    section: &str,
    key: &str,
) -> Result<&'a str, ConfigError> {
    kv.get(key)
        .map(String::as_str)
        .ok_or_else(|| ConfigError::MissingField {
            section: section.into(),
            key: key.into(),
        })
}

fn parse_opt_hex_addr(
    kv: &BTreeMap<String, String>,
    section: &str,
    key: &str,
    default: &str,
) -> Result<String, ConfigError> {
    let Some(raw) = kv.get(key) else {
        return Ok(default.to_string());
    };
    let hex = raw
        .strip_prefix("0x")
        .or_else(|| raw.strip_prefix("0X"))
        .ok_or_else(|| ConfigError::InvalidValue {
            section: section.into(),
            key: key.into(),
            value: raw.clone(),
        })?;
    if hex.is_empty() || hex.len() > 8 || !hex.chars().all(|c| c.is_ascii_hexdigit()) {
        return Err(ConfigError::InvalidValue {
            section: section.into(),
            key: key.into(),
            value: raw.clone(),
        });
    }
    Ok(format!("0x{}", hex.to_ascii_uppercase()))
}

fn parse_opt_u32(
    kv: &BTreeMap<String, String>,
    section: &str,
    key: &str,
    default: u32,
) -> Result<u32, ConfigError> {
    let Some(raw) = kv.get(key) else {
        return Ok(default);
    };
    raw.parse::<u32>().map_err(|_| ConfigError::InvalidValue {
        section: section.into(),
        key: key.into(),
        value: raw.clone(),
    })
}

fn parse_required_u32(
    kv: &BTreeMap<String, String>,
    section: &str,
    key: &str,
) -> Result<u32, ConfigError> {
    let raw = get_required(kv, section, key)?;
    raw.parse::<u32>().map_err(|_| ConfigError::InvalidValue {
        section: section.into(),
        key: key.into(),
        value: raw.to_string(),
    })
}

fn parse_u32_dec_or_hex(section: &str, key: &str, raw: &str) -> Result<u32, ConfigError> {
    let cleaned: String = raw.chars().filter(|&c| c != '_').collect();
    if let Some(hex) = cleaned
        .strip_prefix("0x")
        .or_else(|| cleaned.strip_prefix("0X"))
    {
        u32::from_str_radix(hex, 16).map_err(|_| ConfigError::InvalidValue {
            section: section.into(),
            key: key.into(),
            value: raw.to_string(),
        })
    } else {
        cleaned.parse::<u32>().map_err(|_| ConfigError::InvalidValue {
            section: section.into(),
            key: key.into(),
            value: raw.to_string(),
        })
    }
}

fn parse_opt_bool(
    kv: &BTreeMap<String, String>,
    section: &str,
    key: &str,
    default: bool,
) -> Result<bool, ConfigError> {
    let Some(raw) = kv.get(key) else {
        return Ok(default);
    };
    match raw.as_str() {
        "true" => Ok(true),
        "false" => Ok(false),
        _ => Err(ConfigError::InvalidValue {
            section: section.into(),
            key: key.into(),
            value: raw.clone(),
        }),
    }
}

fn parse_af(
    kv: &BTreeMap<String, String>,
    section: &str,
    default: u8,
) -> Result<u8, ConfigError> {
    let af_u32 = parse_opt_u32(kv, section, "af", default as u32)?;
    if af_u32 > 15 {
        return Err(ConfigError::InvalidValue {
            section: section.into(),
            key: "af".into(),
            value: af_u32.to_string(),
        });
    }
    Ok(af_u32 as u8)
}

fn parse_opt_irqn(
    kv: &BTreeMap<String, String>,
    section: &str,
) -> Result<Option<u8>, ConfigError> {
    let Some(raw) = kv.get("irqn") else {
        return Ok(None);
    };
    let val = raw.parse::<u32>().map_err(|_| ConfigError::InvalidValue {
        section: section.into(),
        key: "irqn".into(),
        value: raw.clone(),
    })?;
    if val >= 96 {
        return Err(ConfigError::InvalidValue {
            section: section.into(),
            key: "irqn".into(),
            value: raw.clone(),
        });
    }
    Ok(Some(val as u8))
}

fn validate_ident(section: &str, name: &str) -> Result<(), ConfigError> {
    let mut chars = name.chars();
    let Some(first) = chars.next() else {
        return Err(ConfigError::InvalidIdentifier {
            section: section.into(),
            name: name.into(),
        });
    };
    if !(first.is_ascii_lowercase() || first == '_')
        || !chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
    {
        return Err(ConfigError::InvalidIdentifier {
            section: section.into(),
            name: name.into(),
        });
    }
    Ok(())
}

fn to_pascal_case(snake: &str) -> String {
    let mut out = String::with_capacity(snake.len());
    for part in snake.split('_') {
        let mut chars = part.chars();
        if let Some(first) = chars.next() {
            out.push(first.to_ascii_uppercase());
            for c in chars {
                out.push(c);
            }
        }
    }
    out
}

fn register_pin(
    pin_owners: &mut BTreeMap<String, String>,
    owner: &str,
    pin: &str,
) -> Result<(char, u8), ConfigError> {
    let Some((port, num)) = parse_pin_name(pin) else {
        return Err(ConfigError::InvalidPinFormat {
            owner: owner.into(),
            pin: pin.into(),
        });
    };
    if let Some(existing_owner) = pin_owners.get(pin) {
        return Err(ConfigError::PinConflict {
            pin: pin.into(),
            first_owner: existing_owner.clone(),
            second_owner: owner.into(),
        });
    }
    pin_owners.insert(pin.into(), owner.into());
    Ok((port, num))
}

fn parse_pin_name(pin: &str) -> Option<(char, u8)> {
    let bytes = pin.as_bytes();
    if bytes.len() < 3 || bytes[0] != b'P' || !bytes[1].is_ascii_uppercase() {
        return None;
    }
    let num = pin[2..].parse::<u8>().ok()?;
    if num <= 31 {
        Some((bytes[1] as char, num))
    } else {
        None
    }
}

fn strip_comment(line: &str) -> &str {
    let mut in_quotes = false;
    for (idx, ch) in line.char_indices() {
        if ch == '"' {
            in_quotes = !in_quotes;
        } else if ch == '#' && !in_quotes {
            return &line[..idx];
        }
    }
    line
}

fn unquote(val: &str) -> &str {
    if val.len() >= 2 && val.starts_with('"') && val.ends_with('"') {
        &val[1..val.len() - 1]
    } else {
        val
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BASE_TOML: &str = r#"
[board]
name = "nucleo_f401re"
mcu = "STM32F401RE"
arch = "armv7em"
flash_kb = 512
ram_kb = 96

[kernel]
tick_hz = 1000
max_tasks = 8

[gpio.user_led]
pin = "PA5"
mode = "output_push_pull"

[uart.console]
peripheral = "USART2"
tx = "PA2"
rx = "PA3"
baudrate = 115200
"#;

    #[test]
    fn updi_shell_is_opt_in_after_overlay_merge() {
        let base = builtin_board_toml("atmega4809_curiosity_nano").unwrap();
        let mut cfg = RawConfig::parse_toml(base).unwrap();
        let (board, flags) = cfg.validate_with_shell().unwrap();
        assert!(!flags.updi_compat && !flags.diagnostics);
        for (settings, expected) in [
            ("enabled = false", false),
            ("transport = \"updi\"", false),
            ("enabled = true", true),
            ("enabled = false", false),
        ] {
            cfg.apply_overlay(&RawConfig::parse_toml(&format!("[shell]\n{settings}")).unwrap());
            let (merged, flags) = cfg.validate_with_shell().unwrap();
            assert_eq!(flags.updi_compat, expected);
            assert!(!flags.diagnostics);
            assert_eq!(
                merged.shell_transport,
                expected.then_some(ShellTransport::ProbeMailbox)
            );
            let mut expected_board = board.clone();
            expected_board.shell_transport = expected.then_some(ShellTransport::ProbeMailbox);
            assert_eq!(merged, expected_board);
        }
    }

    #[test]
    fn probe_mailbox_shell_works_across_architectures() {
        for board_name in [
            "nucleo_f401re",
            "nucleo_u5a5zj_q",
            "atmega4809_curiosity_nano",
        ] {
            let base = builtin_board_toml(board_name).unwrap();
            let mut cfg = RawConfig::parse_toml(base).unwrap();
            cfg.apply_overlay(
                &RawConfig::parse_toml("[shell]\nenabled = true\ntransport = \"probe-mailbox\"")
                    .unwrap(),
            );
            let (validated, flags) = cfg.validate_with_shell().unwrap();
            assert_eq!(
                validated.shell_transport,
                Some(ShellTransport::ProbeMailbox),
                "{board_name}"
            );
            assert_eq!(
                flags.updi_compat,
                board_name == "atmega4809_curiosity_nano",
                "{board_name}"
            );
            let code = validated.generate_rust_code();
            assert!(code.contains("pub const PROBE_MAILBOX_ENABLED: bool = true;"));
        }
    }

    #[test]
    fn shell_diagnostics_require_an_enabled_shell() {
        let base = builtin_board_toml("atmega4809_curiosity_nano").unwrap();
        let mut cfg = RawConfig::parse_toml(base).unwrap();
        for transport in ["updi", "probe-mailbox"] {
            for enabled in [false, true] {
                cfg.apply_overlay(&RawConfig::parse_toml(&format!(
                    "[shell]\nenabled = {enabled}\ntransport = \"{transport}\"\ndiagnostics = true"
                )).unwrap());
                assert_eq!(cfg.validate_with_shell().unwrap().1.diagnostics, enabled);
            }
        }
    }

    #[test]
    fn updi_shell_rejects_missing_transport_and_invalid_settings() {
        let base = builtin_board_toml("atmega4809_curiosity_nano").unwrap();
        let mut cfg = RawConfig::parse_toml(base).unwrap();
        cfg.apply_overlay(&RawConfig::parse_toml("[shell]\nenabled = true").unwrap());
        assert!(matches!(
            cfg.validate(),
            Err(ConfigError::MissingField { section, key })
                if section == "shell" && key == "transport"
        ));
        cfg.apply_overlay(&RawConfig::parse_toml("[shell]\ntransport = \"updi\"").unwrap());
        for (overlay, field) in [
            ("[shell]\nenabled = yes", "enabled"),
            ("[shell]\ndiagnostics = yes", "diagnostics"),
            ("[shell]\nenabeld = false", "enabeld"),
            ("[shell]\nenabled = false\ntransport = \"udpi\"", "transport"),
            ("[board]\narch = \"avr\"", "transport"),
        ] {
            let mut invalid = cfg.clone();
            invalid.apply_overlay(&RawConfig::parse_toml(overlay).unwrap());
            assert!(matches!(
                invalid.validate(),
                Err(ConfigError::InvalidValue { section, key, .. })
                    if section == "shell" && key == field
            ), "{overlay}");
        }
    }

    #[test]
    fn overlay_merge_and_pin_conflict_detection() {
        let mut cfg = RawConfig::parse_toml(BASE_TOML).unwrap();
        let summary = cfg.validate().unwrap();
        assert_eq!(summary.board_name, "nucleo_f401re");
        assert_eq!(summary.assigned_pins.len(), 3);

        let bad_overlay = RawConfig::parse_toml(
            r#"
[gpio.aux_pin]
pin = "PA2"
"#,
        )
        .unwrap();
        cfg.apply_overlay(&bad_overlay);
        assert_eq!(
            cfg.validate(),
            Err(ConfigError::PinConflict {
                pin: "PA2".into(),
                first_owner: "gpio.aux_pin".into(),
                second_owner: "uart.console.tx".into(),
            })
        );
    }

    #[test]
    fn rust_code_and_memory_x_generation() {
        let mut cfg = RawConfig::parse_toml(BASE_TOML).unwrap();
        let valid_overlay = RawConfig::parse_toml(
            r#"
[kernel]
max_tasks = 6

[gpio.status_out]
pin = "PC6"
mode = "output_push_pull"
"#,
        )
        .unwrap();
        cfg.apply_overlay(&valid_overlay);

        let validated = cfg.validate().unwrap();
        assert_eq!(validated.kernel.max_tasks, 6);
        assert_eq!(validated.gpios.len(), 2);

        let code = validated.generate_rust_code();
        assert!(code.contains("pub const BOARD_NAME: &str = \"nucleo_f401re\";"));
        assert!(code.contains("pub const MAX_TASKS: usize = 6;"));
        assert!(code.contains("pub status_out: ::sunshow_hal::Pin<'C', 6, ::sunshow_hal::OutputPushPull>,"));
        assert!(code.contains("pub console: UartConsoleResources,"));

        let mem_x = validated.generate_memory_x();
        assert!(mem_x.contains("ORIGIN = 0x08000000, LENGTH = 512K"));
        assert!(mem_x.contains("ORIGIN = 0x20000000, LENGTH = 96K"));

        // QEMU MPS2-AN505 等のカスタムオリジン指定も正しく生成されることを検証
        let custom_origin_toml = r#"
[board]
name = "qemu_mps2_an505"
mcu = "IOTKIT_CM33"
arch = "armv8m.main"
flash_origin = "0x10000000"
flash_kb = 512
ram_origin = "0x38000000"
ram_kb = 256
"#;
        let an505 = RawConfig::parse_toml(custom_origin_toml)
            .unwrap()
            .validate()
            .unwrap();
        let an505_mem_x = an505.generate_memory_x();
        assert!(an505_mem_x.contains("FLASH : ORIGIN = 0x10000000, LENGTH = 512K"));
        assert!(an505_mem_x.contains("RAM   : ORIGIN = 0x38000000, LENGTH = 256K"));
    }

    #[test]
    fn all_builtin_boards_parse_and_validate() {
        for name in [
            "atmega4809_curiosity_nano",
            "nucleo_f401re",
            "nucleo_f446re",
            "nucleo_u5a5zj_q",
            "qemu_mps2_an505",
        ] {
            let toml_str = builtin_board_toml(name).expect("built-in board exists");
            let summary = RawConfig::parse_toml(toml_str).unwrap().validate().unwrap();
            assert_eq!(summary.board_name, name);
        }
        assert!(builtin_board_toml("nonexistent_board").is_none());
    }

    #[test]
    fn spi_i2c_open_drain_watchdog_tickless_and_disabled_overlay_codegen() {
        let mut cfg = RawConfig::parse_toml(BASE_TOML).unwrap();
        let full_overlay = RawConfig::parse_toml(
            r#"
[kernel]
max_timers = 12
tickless_idle = true

[watchdog]
enabled = true
hw_timeout_ms = 1500
task_default_timeout_ticks = 300

# 既存の PA5 (user_led) を disabled にして SPI1 SCK へ再割り当て可能であることを検証
[gpio.user_led]
status = "disabled"

[gpio.alarm_od]
pin = "PC8"
mode = "output_open_drain"
irq_edge = "falling"
irqn = 23

[spi.ext_flash]
peripheral = "SPI1"
sck = "PA5"
miso = "PA6"
mosi = "PA7"
cs = "PA4"
af = 5
freq_hz = 4000000
mode = 3

[i2c.env_sensors]
peripheral = "I2C1"
scl = "PB8"
sda = "PB9"
af = 4
freq_hz = 400000
"#,
        )
        .unwrap();
        cfg.apply_overlay(&full_overlay);

        let summary = cfg.validate().unwrap();
        assert_eq!(summary.kernel.max_timers, 12);
        assert!(summary.kernel.tickless_idle);
        assert!(summary.watchdog.enabled);
        assert_eq!(summary.watchdog.hw_timeout_ms, 1500);
        assert_eq!(summary.spis.len(), 1);
        assert_eq!(summary.i2cs.len(), 1);
        assert_eq!(summary.gpios.len(), 1);
        assert_eq!(summary.gpios[0].mode, GpioModeSpec::OutputOpenDrain);
        assert_eq!(summary.gpios[0].irq_edge, GpioIrqEdgeSpec::Falling);
        assert_eq!(summary.gpios[0].irqn, Some(23));

        let code = summary.generate_rust_code();
        assert!(code.contains("pub const MAX_TIMERS: usize = 12;"));
        assert!(code.contains("pub const TICKLESS_IDLE: bool = true;"));
        assert!(code.contains("pub const HW_TIMEOUT_MS: u32 = 1500;"));
        assert!(code.contains("pub ext_flash: SpiExtFlashResources,"));
        assert!(code.contains("mode: ::sunshow_hal::SpiMode::Mode3,"));
        assert!(code.contains("pub cs: ::sunshow_hal::Pin<'A', 4, ::sunshow_hal::OutputPushPull>,"));
        assert!(code.contains(
            "pub scl: ::sunshow_hal::Pin<'B', 8, ::sunshow_hal::AlternateOpenDrain<4>>,"
        ));
        assert!(code.contains(".into_alternate_open_drain::<4>()"));
        assert!(code.contains(".into_open_drain_output()"));

        // SPI と I2C 間のピン競合も正確に検出されること
        let conflict_ov = RawConfig::parse_toml(
            r#"
[i2c.bad_bus]
peripheral = "I2C2"
scl = "PA7"
sda = "PB3"
"#,
        )
        .unwrap();
        cfg.apply_overlay(&conflict_ov);
        assert!(matches!(
            cfg.validate(),
            Err(ConfigError::PinConflict { ref pin, .. }) if pin == "PA7"
        ));
    }

    #[test]
    fn flash_partition_codegen_overlap_and_bounds_detection() {
        let mut cfg = RawConfig::parse_toml(BASE_TOML).unwrap();
        let part_overlay = RawConfig::parse_toml(
            r#"
[partition.bootloader]
offset = "0x00000000"
size_kb = 32
read_only = true

[partition.slot_a]
offset = "0x00008000"
size_kb = 192

[partition.slot_b]
offset = "0x00038000"
size_kb = 192

[partition.nvs_storage]
offset = "0x00068000"
size_kb = 64

# 外部 SPI Flash 上のパーティションは別 storage 空間なので offset 0x0 でも競合しない
[partition.ext_ring_log]
storage = "ext_spi_flash"
offset = "0x00000000"
size_kb = 256
"#,
        )
        .unwrap();
        cfg.apply_overlay(&part_overlay);
        let summary = cfg.validate().unwrap();
        assert_eq!(summary.partitions.len(), 5);

        let code = summary.generate_rust_code();
        assert!(code.contains("pub mod partitions {"));
        assert!(code.contains("pub mod slot_a {"));
        assert!(code.contains("pub const OFFSET: u32 = 0x00008000;"));
        assert!(code.contains("pub const SIZE_BYTES: u32 = 196608;"));
        assert!(code.contains("pub const READ_ONLY: bool = true;"));

        // 同一 storage 空間内のアドレス重複はビルド時エラーで遮断されること
        let mut overlap_cfg = cfg.clone();
        overlap_cfg.apply_overlay(
            &RawConfig::parse_toml(
                r#"
[partition.bad_overlap]
offset = "0x00030000"
size_kb = 64
"#,
            )
            .unwrap(),
        );
        assert!(matches!(
            overlap_cfg.validate(),
            Err(ConfigError::PartitionOverlap {
                ref storage,
                ref first_partition,
                ref second_partition,
            }) if storage == "internal_flash"
                && first_partition == "partition.bad_overlap"
                && second_partition == "partition.slot_a"
        ));

        // 内蔵 Flash 容量 (512 KB = 0x00080000) を超えるパーティションもビルド時に遮断されること
        let mut oob_cfg = cfg;
        oob_cfg.apply_overlay(
            &RawConfig::parse_toml(
                r#"
[partition.too_large]
offset = "0x00078000"
size_kb = 64
"#,
            )
            .unwrap(),
        );
        assert!(matches!(
            oob_cfg.validate(),
            Err(ConfigError::InvalidValue { ref section, .. }) if section == "partition.too_large"
        ));
    }

    #[test]
    fn gpio_pull_polarity_exti_codegen_msp_assert_and_ota_slot_memory_relocation() {
        let mut cfg = RawConfig::parse_toml(BASE_TOML).unwrap();
        let overlay = RawConfig::parse_toml(
            r#"
[board]
boot_partition = "slot_b"
boot_header_bytes = 128

[kernel]
min_msp_stack_bytes = 2048

[gpio.user_btn]
pin = "PC13"
mode = "input_pull_up"
active = "low"
irq_edge = "falling"
irqn = 40

[gpio.ext_wake]
pin = "PB0"
mode = "input_pull_down"
active = "high"
irq_edge = "both"
irqn = 6

[gpio.open_drain_int]
pin = "PB5"
mode = "output_open_drain"
pull = "up"
active = "low"

[partition.bootloader]
offset = "0x00000000"
size_kb = 32
read_only = true

[partition.slot_a]
offset = "0x00008000"
size_kb = 192

[partition.slot_b]
offset = "0x00038000"
size_kb = 192
"#,
        )
        .unwrap();
        cfg.apply_overlay(&overlay);

        let validated = cfg.validate().unwrap();
        assert_eq!(validated.kernel.min_msp_stack_bytes, 2048);

        let btn = validated
            .gpios
            .iter()
            .find(|g| g.name == "user_btn")
            .unwrap();
        assert_eq!(btn.pull, GpioPullSpec::PullUp);
        assert!(!btn.active_high);
        assert_eq!(btn.irq_edge, GpioIrqEdgeSpec::Falling);
        assert_eq!(btn.irqn, Some(40));

        let wake = validated
            .gpios
            .iter()
            .find(|g| g.name == "ext_wake")
            .unwrap();
        assert_eq!(wake.pull, GpioPullSpec::PullDown);
        assert!(wake.active_high);
        assert_eq!(wake.irq_edge, GpioIrqEdgeSpec::Both);

        let od = validated
            .gpios
            .iter()
            .find(|g| g.name == "open_drain_int")
            .unwrap();
        assert_eq!(od.mode, GpioModeSpec::OutputOpenDrain);
        assert_eq!(od.pull, GpioPullSpec::PullUp);

        let code = validated.generate_rust_code();
        assert!(code.contains("pub const MIN_MSP_STACK_BYTES: usize = 2048;"));
        // 0x0800_0000 + 0x0003_8000 + 128 = 0x0803_8080, 192*1024 - 128 = 196480
        assert!(code.contains("pub const FLASH_IMAGE_ORIGIN: u32 = 0x08038080;"));
        assert!(code.contains("pub const FLASH_IMAGE_BYTES: u32 = 196480;"));
        assert!(code.contains("pub mod gpio_config {"));
        assert!(code.contains("pub const PULL: ::sunshow_hal::GpioPull = ::sunshow_hal::GpioPull::PullUp;"));
        assert!(code.contains("pub const PULL: ::sunshow_hal::GpioPull = ::sunshow_hal::GpioPull::PullDown;"));
        assert!(code.contains("pub const ACTIVE_HIGH: bool = false;"));
        assert!(code.contains(
            "pub const IRQ_EDGE: Option<::sunshow_hal::ExtiEdge> = Some(::sunshow_hal::ExtiEdge::Falling);"
        ));
        assert!(code.contains("pub const IRQN: Option<u8> = Some(40);"));

        // リンカスクリプトの MSP 例外スタック余白 ASSERT 出力確認
        let link_x = validated.generate_cortex_m_linker_script();
        assert!(link_x.contains(
            "ASSERT(_euninit + 2048 <= _stack_start, \"sunshow-rtos: RAM overflow - insufficient MSP exception stack headroom\");"
        ));

        // OTA スロット再配置 memory.x 出力確認
        let mem_b = validated.generate_memory_x();
        assert!(mem_b.contains("FLASH : ORIGIN = 0x08038080, LENGTH = 196480"));
        let mem_a = validated
            .generate_memory_x_for_partition("slot_a", 0)
            .unwrap();
        assert!(mem_a.contains("FLASH : ORIGIN = 0x08008000, LENGTH = 192K"));

        // VTOR 128 バイト境界違反 (例: boot_header_bytes = 64) はビルド時検証エラーとなること
        let mut unaligned = cfg.clone();
        unaligned.apply_overlay(
            &RawConfig::parse_toml(
                r#"
[board]
boot_header_bytes = 64
"#,
            )
            .unwrap(),
        );
        assert!(matches!(
            unaligned.validate(),
            Err(ConfigError::InvalidValue { ref key, .. }) if key == "boot_header_bytes"
        ));

        // RAM 総量以上の min_msp_stack_bytes は拒否されること
        let mut bad_msp = cfg;
        bad_msp.apply_overlay(
            &RawConfig::parse_toml(
                r#"
[kernel]
min_msp_stack_bytes = 98304
"#,
            )
            .unwrap(),
        );
        assert!(matches!(
            bad_msp.validate(),
            Err(ConfigError::InvalidValue { ref key, .. }) if key == "min_msp_stack_bytes"
        ));
    }

    #[test]
    fn multi_arch_board_validation_and_portable_codegen_for_avr_and_riscv() {
        assert_eq!(
            TargetArchFamily::from_arch_str("armv6m"),
            TargetArchFamily::CortexM
        );
        assert_eq!(
            TargetArchFamily::from_arch_str("armv8m.main"),
            TargetArchFamily::CortexM
        );
        assert_eq!(
            TargetArchFamily::from_arch_str("riscv32imc"),
            TargetArchFamily::RiscV32
        );
        assert_eq!(
            TargetArchFamily::from_arch_str("avr-mega0"),
            TargetArchFamily::Avr
        );

        // ATmega4809 相当（48KB Flash / 6KB SRAM）のボード定義がバリデーション・ポータブルコード生成を通過すること
        let avr_cfg = RawConfig::parse_toml(
            r#"
[board]
name = "avr_eval_4809"
mcu = "ATmega4809"
arch = "avr-mega0"
flash_origin = "0x00000000"
flash_kb = 48
ram_origin = "0x00002800"
ram_kb = 6

[kernel]
tick_hz = 1000
max_tasks = 4
max_timers = 4
mpu_enabled = false
min_msp_stack_bytes = 96

[gpio.status_led]
pin = "PF5"
mode = "output_push_pull"

[uart.console]
peripheral = "USART3"
tx = "PB0"
rx = "PB1"
af = 0
baudrate = 115200
tx_buf_bytes = 32
rx_buf_bytes = 32
"#,
        )
        .unwrap();

        let avr_validated = avr_cfg.validate().unwrap();
        assert_eq!(avr_validated.arch_family(), TargetArchFamily::Avr);
        assert_eq!(avr_validated.kernel.min_msp_stack_bytes, 96);
        // AVR では Cortex-M 専用リンカスクリプトを生成せずツールチェーン側へ委譲する
        assert!(avr_validated.generate_linker_script().is_none());

        // 生成 Rust コードは 8-bit AVR でもコンパイル可能な PortableAtomicBool を使用する
        let avr_code = avr_validated.generate_rust_code();
        assert!(avr_code.contains("::sunshow_arch::PortableAtomicBool::new(false)"));
        assert!(avr_code.contains("BOARD_TAKEN.swap(true, ::core::sync::atomic::Ordering::AcqRel)"));
        assert!(!avr_code.contains("::core::sync::atomic::AtomicBool"));

        // AVR で 64B 未満のスタック余白は拒否されること
        let mut avr_too_small = avr_cfg;
        avr_too_small.apply_overlay(
            &RawConfig::parse_toml(
                r#"
[kernel]
min_msp_stack_bytes = 32
"#,
            )
            .unwrap(),
        );
        assert!(matches!(
            avr_too_small.validate(),
            Err(ConfigError::InvalidValue { ref key, .. }) if key == "min_msp_stack_bytes"
        ));
    }
}
