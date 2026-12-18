fn main() {
    // Built-in boards: "qemu_mps2_an505", "nucleo_f401re", "nucleo_f446re", "nucleo_u5a5zj_q"
    // Or pass your own custom PCB definition file path, e.g. "custom_board.toml"
    sunshow_config::build_firmware_config("qemu_mps2_an505", Some("app.overlay.toml"));
}
