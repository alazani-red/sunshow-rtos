#![no_std]
#![no_main]
//! ARM Cortex-M4 実機書き込み用バイナリターゲット（`NUCLEO-F401RE` / `NUCLEO-F446RE` 共用）。
//! 実際のベクタテーブル（`VECTOR_TABLE`）および `Reset` エントリは `bootstrap` 層でリンクされる。

use sunshow_nucleo_f401re_app as _;
