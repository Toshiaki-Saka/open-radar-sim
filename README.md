# open-radar-sim — 車載 FMCW レーダー教育シミュレータ

C++20 で書かれた、車載ミリ波レーダーの信号処理を端から端まで学べる教材的ライブラリです。
単一の正弦波からマルチターゲット追跡まで、5 つのデモで段階的に理解できる構成になっています。

## デモ一覧

| デモ | バイナリ | 内容 |
|------|----------|------|
| A | `radar_signal_cli` | 周波数ミキシング: 150 Hz 受信 × 200 Hz LO → 差周波数 50 Hz + 和周波数 350 Hz |
| B | `radar_2dfft_cli`  | 2D FFT Range-Doppler マップ: 3 ターゲット (15m/+8m/s, 15m/−5m/s, 35m/+3m/s) |
| C | `radar_angle_cli`  | 角度推定: 1TX/2RX ULA 位相差法、ターゲット 45° と 60° |
| D | `radar_raytrace_cli` | 2D レイトレーシング (円形ターゲット + 壁) |
| E | `radar_pipeline_cli` | FMCW フルパイプライン: IQ 合成 → FFT → CFAR → クラスタリング → 形状追跡 |

理論の解説は [`source/docs/intro/`](source/docs/intro/) から。

## ディレクトリ構成

```
open-radar-sim/
├── source/                 ソースツリー (ここをビルドする)
│   ├── apps/               CLI デモ (cli_signal, cli_2dfft, cli_angle,
│   │                                 cli_raytrace, cli_pipeline)
│   ├── include/radarcore/  公開ヘッダ (API)
│   ├── src/                実装
│   ├── docs/               理論・リファレンスドキュメント
│   ├── examples/           シーンファイル等
│   ├── tools/viz/          Python 可視化ツール
│   └── tests/              GoogleTest ユニットテスト
├── build_and_run.ps1       ビルド + 全デモ実行 + 可視化 (Windows 一括)
├── RELEASE_HISTORY.md      開発経緯メモ
└── 車載レーダーシステム_Tracker加筆版.pptx  参照スライド
```

## クイックスタート (Windows)

```powershell
# ビルドから全デモ実行・PNG 生成まで一括
.\build_and_run.ps1

# よく使うオプション
.\build_and_run.ps1 -SkipBuild               # cmake をスキップして再実行
.\build_and_run.ps1 -Demo 2                  # デモ B だけ実行
.\build_and_run.ps1 -Demo 4,5               # デモ D と E だけ実行
.\build_and_run.ps1 -ShowPlots               # 生成した PNG を自動で開く
.\build_and_run.ps1 -Movie                   # デモ E を MP4/GIF にまとめる
.\build_and_run.ps1 -CleanBuild              # build/ を削除してクリーンビルド
```

## クイックスタート (Linux / macOS)

```bash
cd source
cmake -B build -DCMAKE_BUILD_TYPE=Release \
    -DRADARCORE_BUILD_APPS=ON
cmake --build build -j

# 各デモを手動で実行
./build/bin/Release/radar_signal_cli --sig 150 --base 200 --period 0.0005 --window 4096
./build/bin/Release/radar_2dfft_cli
./build/bin/Release/radar_angle_cli
./build/bin/Release/radar_raytrace_cli --fov 90 --rays 121
./build/bin/Release/radar_pipeline_cli --frames 20 --out build/demo_outputs
```

## ビルド要件

- CMake >= 3.20
- C++20 コンパイラ (GCC 11+, Clang 14+, MSVC 19.30+ / Visual Studio 2022)
- Python 3 + matplotlib + numpy (可視化のみ)
- インターネット接続 (初回ビルド時に Eigen・GoogleTest を自動取得)

## ライセンス

Apache License 2.0 — [`source/LICENSE`](source/LICENSE) および [`source/NOTICE`](source/NOTICE) 参照。
