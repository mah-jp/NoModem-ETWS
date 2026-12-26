# NoModem コア保全方針と上流差分（`docs/upstream_diff.md`）

本リポジトリ（`NoModem-ETWS`）は、本家 [jonathanmuller/NoModem](https://github.com/jonathanmuller/NoModem) および TDD / 分散 SI 拡張を含む [KuriGohan-Kamehameha/NoModem](https://github.com/KuriGohan-Kamehameha/NoModem) の受信専用パスを土台とし、日本の緊急災害速報（ETWS / CMAS）受信・UI・外部連携機能に特化させた独立リポジトリです。

## 1. 基本方針（コア凍結・アプリ層分離）

- **`components/` および `third_party/` は原則ノータッチの凍結領域**として扱います。
- ETWS / CMAS デコード、日本語文字処理、SH1107 OLED / U132 ブザー UI、日本バンド自動スキャン、UART NDJSON ブリッジ、ATOM Lite / Core 2 連携、およびホスト自動テストはすべて **`apps/` 配下** に集約しています。
- 本家 `jonathanmuller/NoModem`（`upstream`）の今後の開発中心は SoftSIM 接続や LTE 送信側であるため、常時追従（rebase / submodule 化）は行いません。受信専用パス（セル検出・SIB 復号・対応バンド・省メモリ等）に有益な改善が入った場合のみ、選択的に取り込みます。

## 2. コア層のベースライン系統

| 系統 | 参照元 | 主な内容 |
|---|---|---|
| 原典 | [jonathanmuller/NoModem](https://github.com/jonathanmuller/NoModem) (`upstream/main`) | ESP32-S3 SDR、10/15/20 MHz 受信・LTE プロトコル基本実装、非送信検証 (`no_tx.cmake`) |
| TDD / 分散 SI 拡張ベース | [KuriGohan-Kamehameha/NoModem](https://github.com/KuriGohan-Kamehameha/NoModem) (`codex/tdd-sib16` `c5a12a7` ＋ 分散 SI 復号 `82bc311`) | normal-CP TDD MIB / SIB1 / SI-RNTI 復号、全 FDD 帯域幅 SIB1、奇数 PRB グリッド整合、分散リソース割り当て (`components/lte20/lte20_dist.h`) |

## 3. ETWS 対応のために `components/` へ追加した最小フック

公開済みベースライン（`oled-meter` `195f48f`）に対する `components/` の差分は **7 ファイル（`+89 / -18` 行）のみ** です。既存 API の後方互換性はすべて維持しています。

| ファイル | 変更内容 |
|---|---|
| `components/lte_phy/include/esp_sdr/dl_decode.h`<br>`components/lte_phy/dl_rar.c` | `common_dl_rnti()` で `P-RNTI (0xFFFE)` を許可し、`esp_sdr_common_dl_from_capture()` を追加。既存の `esp_sdr_si_from_capture()` は `0xFFFF` を渡すラッパーとして互換維持。 |
| `components/lte20/include/lte20.h`<br>`components/lte20/lte20_pdcch.c`<br>`components/lte20/lte20_rx.c` | 15 / 20 MHz 受信パス向けに `P-RNTI (0xFFFE)`（RV=0、共通探索空間 DCI 1A / 1C）対応の `lte20_rx_common_block()` を追加。既存の `lte20_rx_si_block()` は `0xFFFF` を渡すラッパーとして互換維持。 |
| `components/esp_sdr/include/esp_sdr/esp_sdr.h`<br>`components/esp_sdr/src/esp_sdr.c` | 単体 Wi-Fi 時分割モード（案A、任意構成）向けに `esp_sdr_suspend()` / `esp_sdr_resume_radio()` を追加。既定の 2 台分離構成では未使用。 |

## 4. 差分確認コマンド

```sh
# 本家 upstream との components/ 差分を確認する
git fetch upstream
git diff upstream/main..HEAD -- components/

# components/ に加えられたコミット履歴を確認する
git log --oneline -- components/
```
