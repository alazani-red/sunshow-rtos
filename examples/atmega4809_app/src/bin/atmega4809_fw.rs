#![no_std]
#![no_main]
//! Microchip ATmega4809（megaAVR 0-series）実機書き込み用バイナリターゲット。
//! 実体の `main`・コンテキストスイッチ・パニックハンドラは `bootstrap` 層でリンクされる。

use sunshow_atmega4809_app as _;
