FROM docker.io/library/rust:1-bookworm

# ARM クロスツール・OpenOCD・ST-Link 書き込みツール・QEMU の導入（すべてバイナリパッケージで高速導入）
RUN apt-get update && export DEBIAN_FRONTEND=noninteractive \
    && apt-get -y install --no-install-recommends \
        binutils-arm-none-eabi \
        gdb-multiarch \
        openocd \
        stlink-tools \
        qemu-system-arm \
        pkg-config \
        libudev-dev \
        usbutils \
    && apt-get clean -y && rm -rf /var/lib/apt/lists/*

# Cortex-M (M0+ / M3 / M4 / M4F / M33F) および RISC-V クロスターゲットと LLVM ツールの追加
RUN rustup component add rustfmt clippy llvm-tools \
    && rustup target add \
        thumbv6m-none-eabi \
        thumbv7m-none-eabi \
        thumbv7em-none-eabi \
        thumbv7em-none-eabihf \
        thumbv8m.main-none-eabihf \
        riscv32imc-unknown-none-elf
