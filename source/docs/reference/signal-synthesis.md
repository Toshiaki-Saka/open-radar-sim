# signal モジュール — IQ 信号波の合成

`radarcore::signal` は **「シーンの真値 → 受信 IQ 信号波」** の合成を担う
モジュールです。本流パイプラインの **入口** にあたります。

理論的な背景は入門編の [06. FMCW レーダーの基礎](../intro/06-fmcw-basics.md) を、
パイプラインでの位置づけは [07. パイプライン全体図](../intro/07-pipeline-overview.md) を
参照してください。

---

## 1. 役割

`signal` モジュールは「物理シミュレーションを行わずに」、解析的な式から
受信 IQ 信号波を組み立てます。具体的には次を提供します。

| 型・関数 | 役割 |
|----------|------|
| `FmcwChirp` | チャープのパラメータ(中心周波数、帯域幅、サンプルレート、チャープ数、サンプル数)とヘルパ(波長、距離分解能、最大距離、速度分解能、最大速度) |
| `UlaConfig` | 受信アレイの構成(チャネル数、素子間隔 $d/\lambda$) |
| `TargetSpec` | 1 つの点反射体の真値(距離・速度・方位角・RCS) |
| `IqCube` | `[Nrx][Nchirp][Nsample]` の複素 IQ バッファ |
| `FmcwSynthesizer::synthesise(targets)` | `TargetSpec` のリストを `IqCube` に展開 |
| `FmcwSynthesizer::add_white_noise(cube, σ, seed)` | IQ に複素ガウス雑音を加える |

---

## 2. 合成の数式

1 つの反射体 $(R, v, \theta, A)$ に対する受信 IQ サンプルは、3 つの位相の積です。

$$
\text{IQ}[rx][c][s] \;=\; A \cdot \exp\!\Big\{\,j\, 2\pi\,\big[\,
  \underbrace{\tfrac{2\mu R}{c} \cdot s\,T_s}_{\text{Range}}
\;+\;
  \underbrace{\tfrac{2 v}{\lambda} \cdot c\, T_c}_{\text{Doppler}}
\;+\;
  \underbrace{\tfrac{d}{\lambda}\sin\theta \cdot rx}_{\text{Angle}}
\,\big]\,\Big\}
$$

複数反射体の場合はこれを足し合わせ、最後に複素ガウス雑音を加えるだけです。
詳細な導出は [06. FMCW の基礎](../intro/06-fmcw-basics.md) §6.4-6.5。

---

## 3. 主な API

### `FmcwChirp`

```cpp
#include "radarcore/signal/fmcw_chirp.hpp"

radarcore::signal::FmcwChirp chirp;
chirp.f0_hz          = 77.0e9;
chirp.bandwidth_hz   = 1.0e9;
chirp.chirp_time_s   = 50e-6;
chirp.chirp_period_s = 60e-6;     // チャープ周期 = アクティブ + アイドル
chirp.sample_rate_hz = 10e6;
chirp.num_chirps     = 128;
chirp.num_samples    = 512;

// ヘルパ
chirp.slope_hz_per_s();          // µ = B / T_c^act
chirp.wavelength_m();            // λ = c / f_center
chirp.range_resolution_m();      // c / 2B
chirp.max_range_m();             // f_s * c / (4 * µ)
chirp.velocity_resolution_mps(); // λ / (2 * Nc * Tc)
chirp.max_velocity_mps();        // λ / (4 * Tc)
```

### `UlaConfig`

```cpp
radarcore::signal::UlaConfig ula;
ula.num_rx                 = 4;
ula.element_spacing_lambda = 0.5;   // 0.5λ で ±90° をエイリアスなしカバー
```

### `TargetSpec` + `synthesise`

```cpp
std::vector<radarcore::signal::TargetSpec> targets;
targets.push_back({.range_m = 25.0,
                   .velocity_mps = -8.0,
                   .azimuth_rad = 0.15,
                   .rcs_m2 = 1.0});

radarcore::signal::FmcwSynthesizer synth;
synth.set_chirp(chirp);
synth.set_array(ula);
radarcore::signal::IqCube cube = synth.synthesise(targets);
radarcore::signal::FmcwSynthesizer::add_white_noise(cube, /*σ=*/1.5, /*seed=*/42);
```

---

## 4. パラメータの設計指針

| 目標 | やること |
|------|---------|
| 距離分解能を上げたい | 帯域幅 $B$ を増やす(`bandwidth_hz`) |
| 最大距離を伸ばしたい | サンプルレートを上げる(`sample_rate_hz`)またはスロープを下げる |
| 速度分解能を上げたい | フレーム長を伸ばす(`num_chirps × chirp_period_s`) |
| 最大速度を上げたい | チャープ周期を縮める(`chirp_period_s` を小さく) |
| 角度分解能を上げたい | 仮想アレイを大きくする(`num_rx` 増、MIMO 化) |
| クラッタを増やしたい | `add_white_noise` の σ を上げる |

これらは独立ではなくトレードオフがあります。
本リポジトリの既定設定の数値表は [07. パイプライン全体図](../intro/07-pipeline-overview.md) §7.4 と
[06. FMCW の基礎](../intro/06-fmcw-basics.md) §6.6 を参照。

---

## 5. 実装上の注意点

- **メモリ消費** … `IqCube` は `Nrx × Nchirp × Nsample` 個の複素 double。
  既定の `4 × 128 × 512 = 262 144` 要素で約 4 MB。`Nsample = 2048` に上げると
  16 MB を超えるので注意。
- **再現性** … `add_white_noise` の `seed` を固定すれば、同じ IQ が再現できます。
  本流 CLI ではフレームごとに `seed + frame_index` を渡しています。
- **数値精度** … `complexd`(`std::complex<double>`)で計算しています。実機の
  FPGA/HWA 実装はもっと荒い量子化を行うので、本ライブラリは「上限の理想値」を
  与える教育用と考えてください。
- **チャープ間アイドル** … `chirp_period_s` には active + idle を含めます。
  Doppler 軸のサンプリングは `chirp_period_s` で行われるので、`chirp_time_s`
  ではないことに注意。

---

## 6. 関連

- 入門: [06. FMCW の基礎](../intro/06-fmcw-basics.md)
- 次段: [detection-pipeline.md](detection-pipeline.md)(FFT・CFAR・角度)
- 別解析: [raytracing.md](raytracing.md)(レイトレ経由で検出を得る)
