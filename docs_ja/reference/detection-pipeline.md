# processing モジュール — Range-Doppler FFT・CFAR・角度推定

`radarcore::processing` は **「IQ キューブ → 検出リスト」** を担うモジュールです。
信号波合成の次の段で、本流パイプラインの ② Range-Doppler FFT、③ CFAR 検出 +
角度推定 を実装します。

理論は入門編の [05. レーダーでの FFT](../intro/05-fft-in-radar.md) を参照。

---

## 1. 役割

```
IqCube → ② Range-Doppler FFT → ③ CFAR + Angle FFT → 検出リスト → デカルト点群
```

| 型・関数 | 役割 |
|----------|------|
| `RangeDopplerMap` | `[Nrx][Ndoppler][Nrange]` の振幅と複素マップ |
| `compute_range_doppler(cube, fft_shift)` | IQ キューブから Range-Doppler マップを作る |
| `RangeDopplerMap::integrate_rx()` | チャネル間の非コヒーレント積分 |
| `axes_from_chirp`, `range_bin_to_meters`, `doppler_bin_to_velocity_mps` | ビン↔物理量変換 |
| `CfarConfig`, `CfarDetection`, `ca_cfar_2d(...)` | 2D CA-CFAR 検出 |
| `AngleSpectrum`, `angle_fft_at_cell(...)`, `peak_azimuth_rad(...)` | 検出ごとの方位角推定 |
| `cluster_*` | Range-Doppler 上の隣接セルを 1 検出に統合(任意) |

---

## 2. Range-Doppler マップの生成

距離方向 FFT(サンプル軸)とドップラー方向 FFT(チャープ軸)を順に適用します。

```cpp
#include "radarcore/processing/range_doppler.hpp"
using namespace radarcore;

const auto rdm = processing::compute_range_doppler(cube, /*fft_shift=*/true);
//   rdm.num_rx()      = Nrx
//   rdm.num_doppler() = Nchirp
//   rdm.num_range()   = Nsample
//   rdm.cplx_at(rx, d, r) で複素マップ、
//   rdm.at(rx, d, r) で振幅マップにアクセス可能。
```

**`fft_shift = true`** にすると、ドップラー軸の中心が **速度 0** に来ます
(`-Vmax` ... `0` ... `+Vmax`)。可視化時に便利なのでパイプライン CLI でも有効化
しています。

### チャネル間積分

複数の受信チャネルがあるとき、絶対値をチャネル平均すると **雑音が下がり SNR が
上がります**(非コヒーレント積分)。

```cpp
std::vector<double> map2d = rdm.integrate_rx();
// map2d は [Ndoppler][Nrange] の行優先フラット配列
```

これが CFAR にかける 2D マップになります。

### ビン↔物理量変換

```cpp
const auto axes = processing::axes_from_chirp(chirp, /*fft_shift=*/true);
double R_m   = processing::range_bin_to_meters(range_bin, axes);
double v_mps = processing::doppler_bin_to_velocity_mps(doppler_bin, axes);
```

---

## 3. CFAR 検出

```cpp
#include "radarcore/processing/cfar.hpp"

processing::CfarConfig cfar;
cfar.threshold_factor = 1.7;     // 雑音床の何倍を超えたら検出か（構造体既定は 4.0）
cfar.train_doppler    = 4;       // トレーニングセル数(両側)
cfar.train_range      = 8;
cfar.guard_doppler    = 2;       // ガードセル数(両側)
cfar.guard_range      = 4;

std::vector<processing::CfarDetection> dets =
    processing::ca_cfar_2d(map2d, rdm.num_doppler(), rdm.num_range(), cfar);
```

`CfarDetection` の中身:

| フィールド | 意味 |
|------------|------|
| `doppler_bin` | 検出セルのドップラー軸インデックス |
| `range_bin`   | 検出セルの距離軸インデックス |
| `magnitude`   | そのセルの振幅 |
| `noise_estimate` | トレーニングセルから推定した雑音床 |
| `snr_linear` | `magnitude / noise_estimate` |

### しきい係数のチューニング

| 状況 | 設定 |
|------|------|
| 検出を増やしたい(感度↑、誤検出↑) | `threshold_factor` を下げる(例: 1.5) |
| 誤検出を減らしたい | `threshold_factor` を上げる(例: 3.0) |
| 強い目標の脇のサイドローブを拾わない | `guard_*` を増やす |
| 雑音床の推定を安定化 | `train_*` を増やす |

`CfarConfig` の構造体既定は `threshold_factor = 4.0` ですが、`radar_pipeline_cli` は
`--cfar-thr`(CLI 既定 1.7)でこれを上書きして渡します。この 1.7 は **散発クラッタが
多めに出る** 教材向けの設定で、後段のクラスタリングがクラッタを取り除く構成を見せる
ためのものです。よりクラッタを抑えたい場合は `--cfar-thr` を上げます(見せ方重視の
`build_and_run.ps1` は既定で 2.2 を渡し、確定トラックだけがきれいに残るようにしています)。

---

## 4. 角度推定(Angle FFT)

CFAR 検出の各セルについて、受信チャネル方向に FFT を打って **方位角** を推定
します。

```cpp
#include "radarcore/processing/angle_fft.hpp"

for (const auto& d : dets) {
    auto spec = processing::angle_fft_at_cell(rdm, ula,
                                              d.range_bin, d.doppler_bin,
                                              /*n_angle_fft=*/64);
    double az_rad = processing::peak_azimuth_rad(spec);
}
```

**`n_angle_fft`** はゼロ詰めしたあとの FFT 長です。物理的な分解能は仮想アレイ
開口で決まるので、これを増やしても **メインローブは細くなりません**(ピーク位置の
補間が滑らかになるだけ)。詳細は [04. DFT と FFT](../intro/04-dft-and-fft.md) §4.7。

### デカルト座標への変換

検出ごとに $`(R, v, \theta)`$ が揃ったら、平面上の点にします。

```cpp
double x = R_m * std::cos(az_rad);
double y = R_m * std::sin(az_rad);
```

`apps/cli_pipeline/main.cpp` の `detections_to_cloud()` が、これを **1 フレーム分
の点群** にまとめる例です。

---

## 5. 雑音床と SNR の見積もり

CFAR が正しく動くかを確認するには、Range-Doppler マップの **雑音床(平均振幅)** と
**ピーク振幅** の比を見ます。

```cpp
double sum = 0.0, peak = 0.0;
for (double m : map2d) { sum += m; peak = std::max(peak, m); }
double mean = sum / map2d.size();
double contrast = peak / mean;     // 数百以上なら検出は十分余裕
```

本リポジトリのデフォルト設定では `peak / mean ≈ 260` 程度になります。

---

## 6. 主な注意点

- `compute_range_doppler` の FFT は **基数 2** が前提です。`Nchirp` と `Nsample`
  は 2 のべき乗にしてください。
- CFAR は **マップ端でガード+トレーニングが取れない** ので、端の数セルは検出
  対象から外れます。`Nrange = 512` で `train_range = 8, guard_range = 4` だと、
  両端 12 セル分(=約 1.8 m)が「検出されない領域」になります。
- `angle_fft_at_cell` は **検出 1 個ごとに呼び出す** ので、検出が多いと無視できない
  コストになります。点群が極端に大きい場合は **しきい係数を上げる** か、点を
  間引いてから角度推定する設計に変えてください。

---

## 7. 関連

- 前段: [signal-synthesis.md](signal-synthesis.md)(IQ 信号波の合成)
- 次段: [object-shape.md](object-shape.md)(クラスタリング → L字フィット → 追跡)
- 入門: [05. レーダーでの FFT](../intro/05-fft-in-radar.md)、
       [04. DFT と FFT](../intro/04-dft-and-fft.md)
