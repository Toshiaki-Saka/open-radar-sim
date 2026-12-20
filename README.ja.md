# open-radar-sim

> 1本のサイン波から多目標トラッカーまでを段階的に学べる、教育用FMCWレーダーシミュレータ
> ─ Modern C++20 実装(Python バインディングは予約)。

[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-blue.svg)]()
[![Status: alpha](https://img.shields.io/badge/status-alpha-orange.svg)]()

---

## なぜこのプロジェクトが存在するか

既存のオープンソースレーダープロジェクトは **信号処理側のみ**(実機ADCサンプルを前提)
か **シナリオ側のみ**(検出結果を前提)に偏っており、学習者が **end-to-end でパイプライン
全体を追えるOSS** が不足しています。本プロジェクトはこのギャップを埋めることを目指します。

```
       物理シーン
          │
          ▼
  ┌────────────────────┐
  │  レイトレーシング    │  ← apps/cli_raytrace(Demo D)
  │  シーン生成器       │
  └────────────────────┘
          │  ターゲットごとの (range, angle, RCS, doppler)
          ▼
  ┌────────────────────┐
  │  FMCW IQ           │
  │  信号合成          │  ← libradarcore_signal
  └────────────────────┘
          │  4ch IQ サンプル [Nrx][Nchirp][Nsample]
          ▼
  ┌────────────────────┐
  │  Range/Doppler/    │  ← libradarcore_dsp + libradarcore_processing
  │  Angle FFT, CFAR   │
  └────────────────────┘
          │  検出リスト
          ▼
  ┌────────────────────┐
  │  クラスタリング・    │  ← libradarcore_shape(Demo E)
  │  L字フィット・追跡   │
  └────────────────────┘
          │
          ▼
       追跡オブジェクト
```

ロードマップは、レーダー工学の教科書が扱う **「サイン波の周波数解析 → FMCW距離計測 →
ドップラー → 角度推定 → トラッキング」という伝統的な順序** に沿っており、各段階が
次の段階の動機を提供する構成になっています。

## 現在の状態

**v0.4 (alpha)**。現時点で含まれているもの:

- 整理・テスト済みの信号生成器(サイン波 / ステップ / パルス)
- バイクワッドIIRフィルタ
- Cooley-Tukey 基数2 FFT(正規化方式を選択可能)
- 1Dピーク検出
- 2Dレイトレーシングシーン生成(円ターゲット+壁)
- FMCWチャープモデル(R/V分解能・最大値の理論式)
- 均等線形アレイでの4ch IQ信号合成
- Range-Doppler-Angle FFTパイプライン
- 2D CA-CFAR + 隣接ピーク統合
- 等速モデル Kalman フィルタ
- Hungarian/Jonker-Volgenant データ関連付け
- M-of-N 確定 + Coast 機構付き GNN 多目標トラッカー
- JSONシーン記述フォーマット(壁オプション対応)
- **レイトレース駆動 シーン→IQ クローズドループ**
  (壁による遮蔽が end-to-end で観察可能)
- C ABI共有ライブラリ + CLIツール
  (`radar_signal_cli` / `radar_2dfft_cli` / `radar_angle_cli` /
   `radar_raytrace_cli` / `radar_pipeline_cli` / `radar_imaging_cli`)
- **4D イメージングレーダー**(MIMO 仮想アレイ、方位角・仰角の同時推定、3D ボックス追跡)
- GoogleTest によるユニットテスト(169件)
- Linux / Windows / macOS 対応の CMake ビルド

## ロードマップ

| バージョン | テーマ                                                | 状態 |
|------------|-----------------------------------------------------|------|
| v0.1       | リポジトリ整備、既存コードリファクタ、テスト導入       | 完了 |
| v0.2       | FMCWチャープ、4ch信号モデル、Range-Doppler-FFT、Angle-FFT | 完了 |
| v0.3       | フレーム単位の移動シーン、Kalmanトラッカー、GNN関連付け | 完了 |
| v0.4       | レイトレースシーン → FMCW IQ クローズドループ          | 完了 |
| v0.5       | Capon / MUSIC、GOSPA等の評価メトリクス                | 次   |
| v1.0       | ドキュメント、チュートリアル、安定API                  |     |

## クイックスタート

### 必要環境

- CMake >= 3.20
- C++20コンパイラ(GCC 13以降 / Clang 17以降 / MSVC 19.30以降)
- 初回ビルド時にインターネット接続(Eigen、GoogleTestを自動取得)

### ビルド

```bash
git clone https://github.com/Toshiaki-Saka/open-radar-sim.git
cd open-radar-sim
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

### サンプル実行

本リポジトリには 6 つのデモ **A–F** があります(下の実行結果プレビュー参照)。中核は
Demo E の **本流フルパイプライン** `radar_pipeline_cli`(信号波合成 → FFT → CFAR →
点群 → クラスタリング → L字フィット → 形状追跡)で、フレームごとの CSV を書き出します。
6 デモをまとめてビルド・実行するには `build_and_run.ps1` を使います。

```bash
# 本流パイプライン(Demo E): 信号合成 → 形状追跡(CSV をフレームごとに出力)
./build/bin/radar_pipeline_cli --frames 20 --out build/demo_outputs

# 4D イメージングレーダー(Demo F): 方位角 + 仰角 → 3D 点群 → 3D 追跡
./build/bin/radar_imaging_cli --out build/demo_outputs/imaging
python tools/viz/render_3d.py --in build/demo_outputs/imaging --movie

# 2次元レイトレーシング(Demo D)
./build/bin/radar_raytrace_cli --fov 90 --rays 121 --bounce 1 --json > scan.json
```

### Python で可視化(静止画 + 動画)

```bash
pip install -r tools/viz/requirements.txt
python tools/viz/render.py --in build/demo_outputs --movie
# build/demo_outputs/plots/ に PNG 連番、pipeline.gif、pipeline.mp4 が出力される
```

#### 実行結果プレビュー

| デモ A: 周波数ミキシング(生FFTスペクトル)    | デモ B: 2次元FFT(Range-Doppler マップ) |
|------------------------------------------------|------------------------------------------|
| ![spectrum](docs_ja/images/demoA_spectrum_raw.png) | ![rdmap](docs_ja/images/demoB_rdmap.png) |

| デモ C: 角度推定(ULA 位相差法)               | デモ D: 2D レイトレーシング              |
|------------------------------------------------|------------------------------------------|
| ![angle](docs_ja/images/demoC_angle.png)          | ![scan](docs_ja/images/demoD_scan.png) |

| デモ E: FMCW フルパイプライン(IQ合成 → FFT → CFAR → クラスタリング → 形状追跡、100フレーム) |
|--------------------------------------------------------------------------------------------|
| ![tracking](docs_ja/images/demoE_tracking.gif) |

| デモ F: 4D イメージングレーダー(停止車両=赤と、その頭上の標識=緑を仰角で区別) |
|--------------------------------------------------------------------------------------------|
| ![imaging](docs_ja/images/demoF_imaging.gif) |

## ディレクトリ構成

```
open-radar-sim/
├── include/radarcore/          公開ヘッダ (API サーフェス)
│   ├── core/                   共通型
│   ├── dsp/                    FFT、フィルタ、窓関数
│   ├── signal/                 信号生成、FMCWチャープ、多チャネル IQ
│   ├── scene/                  幾何、レイトレーサ、動的シーン
│   ├── processing/             Range/Doppler/Angle FFT、CFAR、クラスタリング
│   ├── tracking/               Kalman、Hungarian、GNNトラッカー
│   └── shape/                  点群クラスタリング、L字フィット、形状追跡
├── src/                        実装
├── apps/
│   ├── cli_signal/             Demo A: 生 FFT スペクトル
│   ├── cli_2dfft/              Demo B: 2次元FFT(Range-Doppler)
│   ├── cli_angle/              Demo C: 角度推定(ULA 位相差法)
│   ├── cli_raytrace/           Demo D: 2次元レイトレーシング
│   ├── cli_pipeline/           Demo E: ★本流フルパイプライン
│   └── cli_imaging/            Demo F: 4D イメージングレーダー
├── bindings/c/                 安定した C ABI
├── bindings/python/            pybind11 バインディング (予約)
├── tests/                      GoogleTest
├── tools/viz/                  Python 可視化(matplotlib + imageio)
├── examples/                   サンプルシーン
├── docs_en/                    設計書・理論ノート (英語)
└── docs_ja/                    設計書・理論ノート (日本語)
```

## ドキュメント

`docs_ja/` は **入門編** と **リファレンス編** の2層構成。一覧は
[`docs_ja/README.md`](docs_ja/README.md) を参照。

**入門編**(`docs_ja/intro/`) — 数式の導出から段階的に解説:
- [`01-fourier-series.md`](docs_ja/intro/01-fourier-series.md) フーリエ級数の導出
- [`02-complex-fourier.md`](docs_ja/intro/02-complex-fourier.md) 複素フーリエ級数
- [`03-fourier-transform.md`](docs_ja/intro/03-fourier-transform.md) フーリエ変換
- [`04-dft-and-fft.md`](docs_ja/intro/04-dft-and-fft.md) DFT と FFT(窓関数・サイドローブ・ビン幅)
- [`05-fft-in-radar.md`](docs_ja/intro/05-fft-in-radar.md) レーダーでの FFT の使い方
- [`06-fmcw-basics.md`](docs_ja/intro/06-fmcw-basics.md) FMCW レーダーの基礎
- [`07-pipeline-overview.md`](docs_ja/intro/07-pipeline-overview.md) パイプライン全体図

**リファレンス編**(`docs_ja/reference/`) — 実装の詳細:
- [`architecture.md`](docs_ja/reference/architecture.md) ライブラリ構成と設計判断、**3次元化の設計と実装状況**
- [`signal-synthesis.md`](docs_ja/reference/signal-synthesis.md) `signal` モジュール
- [`detection-pipeline.md`](docs_ja/reference/detection-pipeline.md) `processing` モジュール
- [`object-shape.md`](docs_ja/reference/object-shape.md) `shape` モジュール
- [`imaging-radar.md`](docs_ja/reference/imaging-radar.md) 4D イメージングレーダー(仰角、MIMO、3D 追跡)
- [`raytracing.md`](docs_ja/reference/raytracing.md) `scene` モジュール(別解析手法)
- [`tools-visualization.md`](docs_ja/reference/tools-visualization.md) Python 可視化ツール
- [`glossary.md`](docs_ja/reference/glossary.md) 用語集

各ソースファイルの先頭には、その役割・処理パイプライン上の位置づけ・参考資料を
記した日本語のファイルヘッダを付けている。

## ライセンス

Apache License 2.0。詳細は [LICENSE](LICENSE) と [NOTICE](NOTICE) を参照。

## 謝辞

信号処理モジュールおよびレイトレーシングモジュールは、公刊されている文献・規格・
リファレンスデザインをもとに独自に実装し、教育目的のために再構成・テスト・
ドキュメント化したものです。

## 開発について

本リポジトリの開発には [Claude Code](https://claude.com/claude-code) を併用しています。設計・実装・検証の最終的な判断は著者によるものです。
