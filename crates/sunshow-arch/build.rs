use std::env;

fn main() {
    println!("cargo:rerun-if-env-changed=TARGET");
    println!("cargo::rustc-check-cfg=cfg(sunshow_has_basepri)");
    println!("cargo::rustc-check-cfg=cfg(sunshow_has_configurable_faults)");

    let target = env::var("TARGET").unwrap_or_default();
    // ARMv7-M (Cortex-M3), ARMv7E-M (Cortex-M4/M7), ARMv8-M Mainline (Cortex-M33/M55/M85) は
    // BASEPRI / BASEPRI_MAX および個別フォルトハンドラ (MemManage / BusFault / UsageFault) を備える。
    // ARMv6-M (Cortex-M0+) および ARMv8-M Baseline (Cortex-M23) は PRIMASK フォールバックとする。
    let is_mainline_cortex_m = target.starts_with("thumbv7m")
        || target.starts_with("thumbv7em")
        || target.starts_with("thumbv8m.main");

    if is_mainline_cortex_m {
        println!("cargo::rustc-cfg=sunshow_has_basepri");
        println!("cargo::rustc-cfg=sunshow_has_configurable_faults");
    }
}
