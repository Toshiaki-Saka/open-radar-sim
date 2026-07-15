# 7. パイプライン全体図とコード対応

> 第1〜6章で学んだ理論が、本リポジトリのどのコードに対応しているかを 1 枚にまとめます。
> `radar_pipeline_cli` を実行したときに起きていることを、入力から出力まで追えます。

---

## 7.1 パイプライン図

```
入力:シーンの真値
   ┌─────────────────────────────────────────────────────────────────┐
   │  物体の真値(距離 R・速度 v・方位角 θ・RCS)+ クラッタ            │
   │  TargetSpec のリスト                                              │
   └─────────────────────────────┬───────────────────────────────────┘
                                 │
                                 ▼
   ┌─────────────────────────────────────────────────────────────────┐
   │  ① 信号波(IQ)の合成                                              │
   │  各反射を「距離→ビート周波数」「速度→チャープ間位相」              │
   │  「角度→アンテナ間位相」の正弦波として重ね合わせ + 雑音           │
   │  FmcwSynthesizer → IqCube [Nrx][Nchirp][Nsample]                  │
   └─────────────────────────────┬───────────────────────────────────┘
                                 │
                                 ▼
   ┌─────────────────────────────────────────────────────────────────┐
   │  ② Range-Doppler FFT                                             │
   │  距離方向 FFT + ドップラー方向 FFT → 距離×速度の強度マップ        │
   │  compute_range_doppler — 反射はマップ上のピークになる              │
   └─────────────────────────────┬───────────────────────────────────┘
                                 │
                                 ▼
   ┌─────────────────────────────────────────────────────────────────┐
   │  ③ CFAR 検出 + 角度 FFT                                          │
   │  ca_cfar_2d で雑音床より十分強いセルだけ残す → angle_fft_at_cell │
   │  で各検出に方位角を付ける → 距離・速度・角度・SNR を持つ検出      │
   └─────────────────────────────┬───────────────────────────────────┘
                                 │
                                 ▼
出力:散発的な点群
   ┌─────────────────────────────────────────────────────────────────┐
   │  PointCloud2D — 約 640 点(物体反射 + ランダムクラッタ)           │
   │  デカルト座標 (x, y) に変換した検出点の集まり                     │
   └─────────────────────────────┬───────────────────────────────────┘
                                 │
                                 ▼
   ┌─────────────────────────────────────────────────────────────────┐
   │  ④ ユークリッドクラスタリング                                   │
   │  euclidean_cluster — 密集した十数点のまとまりだけを集める         │
   │  散発的なクラッタは min_points 未満で捨てられる                   │
   └─────────────────────────────┬───────────────────────────────────┘
                                 │
                                 ▼
   ┌─────────────────────────────────────────────────────────────────┐
   │  ⑤ L字フィッティング → 形状追跡                                  │
   │  追跡対象(十数点のクラスタ)を矩形として推定・追跡                │
   │  extract_objects → ShapeTracker → TrackedObject (ID/W/L/Head/...)│
   └─────────────────────────────┬───────────────────────────────────┘
                                 │
                                 ▼
   フレームごとに CSV を書き出し → Python(matplotlib + imageio)で
   PNG 連番と MP4 / GIF を生成
```

---

## 7.2 各段とコードの対応

| 段 | 役割 | 主な C++ シンボル | ソースファイル |
|----|------|------------------|--------------|
| ① | 信号波(IQ)の合成 | `signal::FmcwSynthesizer::synthesise` | `src/signal/multichannel.cpp` |
| ② | Range-Doppler FFT | `processing::compute_range_doppler` | `src/processing/range_doppler.cpp` |
| ③ | CFAR 検出 + 角度推定 | `processing::ca_cfar_2d`, `processing::angle_fft_at_cell` | `src/processing/cfar.cpp`, `src/processing/angle_fft.cpp` |
| ④ | クラスタリング | `shape::euclidean_cluster` | `src/shape/euclidean_cluster.cpp` |
| ⑤ | L字フィット + 追跡 | `shape::extract_objects`, `shape::ShapeTracker` | `src/shape/object_extractor.cpp`, `src/shape/shape_tracker.cpp` |
| (基盤) | FFT・窓・フィルタ | `dsp::FFT`, `dsp::*` | `src/dsp/` |
| (基盤) | 共通型・定数 | `core::Detection`, `kSpeedOfLight` | `include/radarcore/core/types.hpp` |

詳細は各リファレンスを参照してください:

- [`reference/signal-synthesis.md`](../reference/signal-synthesis.md) — ①
- [`reference/detection-pipeline.md`](../reference/detection-pipeline.md) — ②③
- [`reference/object-shape.md`](../reference/object-shape.md) — ④⑤

---

## 7.3 別解析手法 — レイトレーシング

本流のパイプラインとは別に、**2次元レイトレーシング** による解析手法も
用意しています。実物の信号波合成を経由せず、シーンの幾何形状から **検出を
直接生成** する経路で、教育・デバッグ・解析のクロスチェックに向きます。

- CLI: `radar_raytrace_cli`
- リファレンス: [`reference/raytracing.md`](../reference/raytracing.md)

本流とレイトレ、どちらも同じ後段(`shape` モジュール)に接続できます。

---

## 7.4 実行手順

### C++ パイプライン

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/bin/radar_pipeline_cli --frames 20 --out build/demo_outputs
```

主なフラグ:

| フラグ | 意味 | 既定 |
|--------|------|------|
| `--frames N` | シミュレートするフレーム数 | 20 |
| `--dt SECONDS` | フレーム間の時間 | 0.1 |
| `--nchirp N` | 1 フレームのチャープ数(2のべき) | 128 |
| `--nsample N` | 1 チャープのサンプル数(2のべき) | 512 |
| `--nrx N` | 受信チャネル数 | 4 |
| `--noise SIGMA` | IQ 白色雑音の標準偏差(クラッタ量) | 1.5 |
| `--cfar-thr X` | CFAR しきい係数 | 1.7 |
| `--out DIR` | 出力ディレクトリ | `build/demo_outputs` |
| `--save-rdmap` | Range-Doppler マップ CSV も出す | off |

> 表の既定値は **CLI 本体(`radar_pipeline_cli`)の既定**です。§7.5 で説明する「散発的な
> 点群」を見せるため、雑音 σ・CFAR しきいは**わざとクラッタが出やすい** 1.5 / 1.7 に
> してあります。一方、リポジトリ同梱の見せ方スクリプト **`build_and_run.ps1`** は、確定
> トラックだけがきれいに残るよう **σ=1.0 / CFAR=2.2 / 100 フレーム**を明示的に渡します
> (README のデモ GIF はこちらの設定で生成)。用途に応じた**意図的な差**です。

### Python 可視化

```bash
pip install -r tools/viz/requirements.txt
python tools/viz/render.py --in build/demo_outputs --movie
```

出力(`<出力>/plots/`):

- `frame_XXX.png` … 各フレームの図(点群 + 矩形 + ID/サイズ等)
- `pipeline.gif`, `pipeline.mp4` … 連番を動画化
- `rdmap_XXX.png` … `--save-rdmap` した場合の Range-Doppler マップ

---

## 7.5 「散発的な ~640 点群」の正体

`radar_pipeline_cli` のフレームあたり点群は、既定で **約 600〜650 点** に
なります。その内訳は:

- **物体反射** … 200〜300 点 / フレーム(2 台の車両のレフレクター × チャープ × アンテナの
  ピーク群)
- **クラッタ** … 300〜450 点 / フレーム(雑音床のゆらぎが CFAR を誤発火)

「640 点 = ランダムに散発的」という見え方は、雑音 SIGMA を `1.5` 程度に取り、
CFAR しきい係数を `1.7` 程度に下げることで実現しています。
点群そのもののサイズ感は **Range-Doppler マップのセル総数(`nchirp × nsample`)**
が支配します。マップが大きいほど雑音が誤発火を起こせるセルが増え、点群が散発的に
広がります。

詳しい議論は [`intro/06-fmcw-basics.md`](06-fmcw-basics.md) の §6.5 を参照。

---

## 7.6 まとめ

- 本リポジトリは **シーン真値 → IQ → FFT → CFAR → 点群 → クラスタ → 形状追跡** の
  一気通貫パイプラインを提供する
- メイン CLI は `radar_pipeline_cli` 1 本。レイトレ解析は別に `radar_raytrace_cli`
- 出力は CSV、可視化は Python(matplotlib + imageio)で PNG と動画化
- 第1〜6章で見た理論が、すべてどこかのモジュールで使われている

これで入門編は終わりです。各段の細かい設計判断・API は **リファレンス編** で
扱います。

---

[← 前: 06. FMCW の基礎](06-fmcw-basics.md) ・ [↑ 目次](../README.md) ・ [次: 08. マルチターゲット追跡 →](08-tracking.md)
