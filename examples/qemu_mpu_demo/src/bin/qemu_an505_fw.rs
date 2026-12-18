#![no_std]
#![no_main]
//! QEMU Arm MPS2+ AN505（Cortex-M33 + PMSAv8 MPU）向け実行バイナリターゲット。
//! `VECTOR_TABLE` および `Reset` エントリは `bootstrap` 層でリンクされる。

use sunshow_qemu_mpu_demo as _;
