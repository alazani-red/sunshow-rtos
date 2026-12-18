# `sunshow-rtos` Standalone App Starter Template

This directory is a self-contained **out-of-tree application template** that lets you build your own firmware in a separate Git repository **without forking `sunshow-rtos`**.

*(このディレクトリは `sunshow-rtos` 本体を Fork せず、独立した自分のリポジトリでアプリ開発を始めるためのスターターテンプレートです。)*

---

## 1. Create Your Own Project / 新規プロジェクトの作成

Copy this directory anywhere outside `sunshow-rtos` and initialize your own Git repository:

```bash
cp -r templates/app-starter ~/my-sunshow-app
cd ~/my-sunshow-app
git init
```

## 2. Run Host Unit Tests / ホスト単体テスト

```bash
cargo test
```

## 3. Build & Run on QEMU Cortex-M33 / QEMU での動作確認

```bash
cargo build --release --target thumbv8m.main-none-eabihf --features bare-metal

qemu-system-arm \
  -machine mps2-an505 \
  -cpu cortex-m33 \
  -nographic \
  -semihosting-config enable=on,target=native \
  -kernel target/thumbv8m.main-none-eabihf/release/firmware
```

Type `help`, `ping`, `status`, or `quit` at the `sunshow> ` prompt.

## 4. Targeting Real Hardware / 実機ボード・独自基板への切り替え

1. Edit [`build.rs`](build.rs) and change `"qemu_mps2_an505"` to:
   - A built-in evaluation board: `"nucleo_f401re"`, `"nucleo_f446re"`, or `"nucleo_u5a5zj_q"`
   - Or your own custom PCB file in your repository: `"custom_board.toml"`
2. In [`Cargo.toml`](Cargo.toml), replace `sunshow-mps2` with `sunshow-stm32f4` or `sunshow-stm32u5`.
3. Customize pins and kernel budgets declaratively in [`app.overlay.toml`](app.overlay.toml).
