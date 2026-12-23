fn main() {
    // 通常のドライバー、ホストの手動試験、診断の自動復帰は従来の照会を使う。
    println!("cargo:rustc-check-cfg=cfg(bg95_pdp_query)");
    if !cfg!(feature = "bg95-session-only")
        || cfg!(feature = "bg95-mqtt-check")
        || std::env::var("CARGO_CFG_TARGET_ARCH").as_deref() != Ok("avr")
    {
        println!("cargo:rustc-cfg=bg95_pdp_query");
    }
}
