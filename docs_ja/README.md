# open-radar-sim ドキュメント

> **English version: [../docs_en/README.md](../docs_en/README.md)**

本ドキュメントは2層構成です。読み手の目的に応じて選んでください。

## 入門 — まず読むもの (`intro/`)

レーダーが何をやっているのか、その理論はどこから来ているのかを、数式の導出から
段階的に解説します。フーリエ級数 → フーリエ変換 → 離散フーリエ変換と FFT →
レーダーへの応用、という順で積み上げる構成です。

| ドキュメント | 内容 |
|--------------|------|
| [`intro/01-fourier-series.md`](intro/01-fourier-series.md) | フーリエ級数の導出 — なぜ三角関数で関数を表せるのか |
| [`intro/02-complex-fourier.md`](intro/02-complex-fourier.md) | 複素フーリエ級数 — オイラーの公式で計算がぐっと簡単になる |
| [`intro/03-fourier-transform.md`](intro/03-fourier-transform.md) | フーリエ変換 — 周期を無限大に飛ばす |
| [`intro/04-dft-and-fft.md`](intro/04-dft-and-fft.md) | 離散フーリエ変換と FFT |
| [`intro/05-fft-in-radar.md`](intro/05-fft-in-radar.md) | レーダー信号処理での FFT の使い方 |
| [`intro/06-fmcw-basics.md`](intro/06-fmcw-basics.md) | FMCW レーダーの基礎 — 距離・速度・角度をどう測るか |
| [`intro/07-pipeline-overview.md`](intro/07-pipeline-overview.md) | 本リポジトリのパイプライン全体図とコードの対応 |
| [`intro/08-tracking.md`](intro/08-tracking.md) | マルチターゲット追跡 — カルマンフィルタ・GNN・トラックライフサイクル |

## リファレンス — 実装の詳細 (`reference/`)

各モジュールの設計判断・API・パラメータの意味を説明します。実装を読む/拡張する
ときに参照してください。

| ドキュメント | 内容 |
|--------------|------|
| [`reference/architecture.md`](reference/architecture.md) | ライブラリ全体のアーキテクチャと依存関係 |
| [`reference/signal-synthesis.md`](reference/signal-synthesis.md) | `signal` モジュール — IQ 信号波の合成 |
| [`reference/detection-pipeline.md`](reference/detection-pipeline.md) | `processing` モジュール — Range-Doppler FFT・CFAR・角度推定 |
| [`reference/object-shape.md`](reference/object-shape.md) | `shape` モジュール — クラスタリング・L字フィット・形状追跡 |
| [`reference/tracking.md`](reference/tracking.md) | `tracking` モジュール — KalmanCV・Jonker-Volgenant 割り当て・Tracker 全属性 |
| [`reference/imaging-radar.md`](reference/imaging-radar.md) | 4D イメージングレーダー — MIMO 仮想アレイ・仰角・3D ボックスと追跡 |
| [`reference/raytracing.md`](reference/raytracing.md) | `scene` モジュール — 別解析手法としての2次元レイトレーシング |
| [`reference/tools-visualization.md`](reference/tools-visualization.md) | Python 可視化ツール (`tools/viz/render.py`) |
| [`reference/glossary.md`](reference/glossary.md) | 用語集 |

## 機能安全 (`safety/`)

機能安全に関する検討・要件・設計判断をまとめます。

| ドキュメント | 内容 |
|--------------|------|
| [`safety/functional-safety.md`](safety/functional-safety.md) | HARA・安全目標・ASIL 分類・安全メカニズム (WIP) |

## 参考資料

入門と一部のリファレンスは、次の資料に基づいています。

- TI TIDEP-01034「ミリ波レーダーを使用したエントリレベルのブラインドスポット検出機能のリファレンスデザイン」(資料 JAJU937, 2024)
- 自作資料「フーリエ級数・変換」(2020)(公刊文献に基づく)
- 自作資料「車載レーダーシステム」(公刊文献に基づく)

---

## クイックスタート

ライブラリをビルドして本流デモを動かす最短手順:

```bash
# 1. ビルド
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j

# 2. パイプラインを実行(CSVが出る)
./build/bin/radar_pipeline_cli --frames 20 --out build/demo_outputs

# 3. 可視化(PNG連番とMP4/GIF)
pip install -r tools/viz/requirements.txt
python tools/viz/render.py --in build/demo_outputs --movie
```

詳細は [`intro/07-pipeline-overview.md`](intro/07-pipeline-overview.md) を参照。
