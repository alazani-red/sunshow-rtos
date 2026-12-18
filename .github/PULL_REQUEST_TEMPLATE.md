<!-- Feel free to write in English or Japanese / 英語・日本語どちらでも記述いただけます -->

## Summary / 概要

<!-- Briefly describe what this PR changes and why / 何を・なぜ変更したのか簡潔に記述してください -->

Related Issue: #<!-- Issue number if applicable -->

## Type of Change / 変更の種類

- [ ] New feature / 新機能 (`feat`)
- [ ] Bug fix / バグ修正 (`fix`)
- [ ] New board or MCU driver / 新規ボード定義・MCUドライバ (`feat(board)` / `feat(hal)`)
- [ ] Refactoring or footprint optimization / リファクタ・サイズ改善 (`refactor` / `perf`)
- [ ] Documentation or examples / ドキュメント・サンプル (`docs`)
- [ ] Tests, CI, or tooling / テスト・CI・開発ツール (`test` / `ci`)

## Architecture & Quality Checklist / チェックリスト

- [ ] `cargo xtask verify` passes (board validation, all unit/integration tests, ROM/RAM budget)
- [ ] `cargo xtask check-embedded` passes (if `#![no_std]` / embedded crates were modified)
- [ ] Generic OS / board crates remain strictly product-agnostic (汎用OS層に特定製品仕様を含めていない)
- [ ] No `panic!` (`unwrap()` / `expect()`) or implicit heap allocation introduced in kernel/drivers
- [ ] Every added/modified `unsafe` block documents its invariant with `// SAFETY:`
- [ ] `VERSION` file is untouched (version bumps are handled by maintainers during release)

## Verification & Footprint Notes / 動作確認・サイズ変化（Optional）

<!-- Hardware test results (e.g., NUCLEO-F446RE / U5A5ZJ-Q) or `cargo xtask size` delta -->
