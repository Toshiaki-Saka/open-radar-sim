# 6. FMCW レーダーの基礎

> チャープの 1 行の式から、距離・速度・角度の測り方を全部導きます。
> ここで「信号波(IQ)を合成する」とはどういう操作なのかが、計算式で明確になります。

---

## 6.1 なぜ FMCW か

レーダーの方式は大きく:

- **CW (Continuous Wave)** … 連続波を出すだけ。**速度は測れるが距離は測れない**
- **Pulse** … 短いパルスを送り、戻りの時間から距離を測る。
  **距離は測れるが速度は別途必要**。短時間の高出力が必要
- **FMCW (Frequency Modulated Continuous Wave)** … 周波数を変調した連続波を
  送る。**距離と速度を同時に、低出力で測れる**

車載ミリ波レーダー(本リポジトリが対象とするクラス)はほぼ全て **FMCW** です。

---

## 6.2 チャープの定義

1 本のチャープは、開始周波数 $f_0$ から $f_0 + B$ まで、チャープ時間 $T_c^\text{act}$
の間に **直線的に周波数を上げる連続波** です。スロープ(変化率)は

$$
\mu = \frac{B}{T_c^\text{act}}\ \ [\text{Hz/s}]
$$

```
周波数
  ↑          /          /          /
  │       /          /          /
f₀+B ─/────────  /────────  /─────────
  │  / 1本目  /  2本目  /  3本目
f₀ /        /          /
  └──────────────────────────────→ 時間
       T_c^period   T_c^period
```

時間 $t$ における瞬時周波数は

$$
f(t) = f_0 + \mu\, t \quad (0 \le t \le T_c^\text{act})
$$

これを位相に積分すると、送信チャープは

$$
s_\text{tx}(t) = A\,\cos\!\left(2\pi f_0\, t + \pi \mu\, t^2\right)
$$

になります。$\pi\mu t^2$ の項が「直線的に周波数が増えていく」ことの数学的な
実体です。

### 用語

- **チャープ時間 $T_c^\text{act}$** (active chirp time) … 周波数を実際に
  上げている時間
- **チャープ周期 $T_c^\text{period}$** … 次のチャープが始まるまでの間隔
  (= アイドル時間 + リセット時間 + $T_c^\text{act}$)
- **スロープ $\mu = B / T_c^\text{act}$** … 周波数変化率
- **帯域幅 $B$** … チャープで掃引する周波数の幅
- **波長 $\lambda = c / f_\text{center}$** … 中心周波数の波長

本リポジトリでは `signal::FmcwChirp` がこのパラメータ群を保持します
(`include/radarcore/signal/fmcw_chirp.hpp`)。

---

## 6.3 受信エコーとビート信号

距離 $R$ にある目標から戻ってくるエコーは、**往復遅延 $\tau = 2R/c$** だけ遅れた
送信チャープのコピーです。

$$
s_\text{rx}(t) = A'\,\cos\!\left(2\pi f_0 (t - \tau) + \pi \mu (t - \tau)^2\right)
$$

送信信号と受信信号を **ミキシング**(乗算)し、ローパスフィルタで高周波成分を
落とすと、

$$
s_\text{beat}(t) = A''\,\cos\!\left(2\pi\, f_\text{beat}\, t + \phi_0\right)
$$

ここで **ビート周波数** は

$$
\boxed{\;
f_\text{beat} \;=\; \mu\, \tau \;=\; \frac{2\,\mu\, R}{c} \;+\;
\underbrace{\frac{2 v}{\lambda}}_{\text{ドップラー}}
\;}
$$

つまり「ビート周波数は **距離項** と **ドップラー項** の和」になります。1 本の
チャープから取り出せるのはこの和まで。**距離と速度を分離する**ためには、複数本の
チャープを並べて 2 段階の FFT を取る必要があります。これが第5章で出てきた
「Range FFT → Doppler FFT」の根拠です。

---

## 6.4 1 つの反射体に対する 3 軸の位相

複数アンテナ・複数チャープを揃えると、1 つの点反射体(距離 $R$、速度 $v$、
方位角 $\theta$、振幅 $A$)に対する受信 IQ サンプル $\text{IQ}[rx][c][s]$ は
次の **3 つの位相の積** になります。

$$
\boxed{\;
\text{IQ}[rx][c][s] \;=\;
A \cdot \exp\!\Big\{\,j\, 2\pi\,\big[\,
  f_\text{beat} \cdot s\, T_s
\;+\;
  f_\text{Doppler} \cdot c\, T_c^\text{period}
\;+\;
  \tfrac{d}{\lambda}\sin\theta \cdot rx
\,\big]\,\Big\}
\;}
$$

- $f_\text{beat} = 2\mu R / c$ … サンプル方向の周波数(**距離 → ビート周波数**)
- $f_\text{Doppler} = 2 v / \lambda$ … チャープ方向の周波数(**速度 → ドップラー周波数**)
- $\frac{d}{\lambda}\sin\theta$ … アンテナ方向の位相増(**角度 → アンテナ間位相差**)
- $T_s$ … ADC サンプル周期
- $T_c^\text{period}$ … チャープ周期
- $d$ … アンテナ素子間隔(通常 $\lambda/2$)

つまり **IQ サンプルは 3 つの軸それぞれに沿った正弦波の積**。だからこそ各軸に
FFT を打つと、距離・速度・角度を **別々のピークとして分離** できるのです
(第5章で見たとおり)。

---

## 6.5 「信号波を合成する」ということ

複数の反射体が同時に存在するときは、上の式を **全反射体について足し合わせる**
だけです。

$$
\text{IQ}[rx][c][s] \;=\; \sum_{i=1}^{N_\text{tgt}} A_i \cdot \exp\!\Big\{\,j\, 2\pi\,\big[
  f_\text{beat}^{(i)} s T_s + f_\text{Doppler}^{(i)} c T_c + \tfrac{d}{\lambda}\sin\theta_i \cdot rx
\big]\,\Big\}
\;+\; n[rx][c][s]
$$

最後に $n[\cdot]$ として **複素ガウス雑音** を加えれば、現実の受信信号波の
近似ができあがります。

これがまさに本リポジトリの `signal::FmcwSynthesizer::synthesise()` が行って
いる計算です。疑似コードで書けば:

```cpp
// signal/multichannel.cpp
IqCube synth.synthesise(std::span<const TargetSpec> targets) const {
    IqCube cube(ula_.num_rx, chirp_.num_chirps, chirp_.num_samples);
    for (const auto& t : targets) {
        const double f_beat    = 2.0 * chirp_.slope_hz_per_s() * t.range_m
                                / kSpeedOfLight;
        const double f_doppler = 2.0 * t.velocity_mps / chirp_.wavelength_m();
        const double amp       = std::sqrt(t.rcs_m2);
        for (int rx = 0; rx < ula_.num_rx; ++rx)
          for (int c = 0; c < chirp_.num_chirps; ++c)
            for (int s = 0; s < chirp_.num_samples; ++s) {
              const double phase = 2.0 * kPi * (
                f_beat * s * Ts
              + f_doppler * c * chirp_.chirp_period_s
              + ula_.element_spacing_lambda * std::sin(t.azimuth_rad) * rx);
              cube.at(rx, c, s) += amp * std::polar(1.0, phase);
            }
    }
    return cube;
}
// 雑音は別関数で加える:
// FmcwSynthesizer::add_white_noise(cube, sigma, seed);
```

この実装は `include/radarcore/signal/multichannel.hpp` の `FmcwSynthesizer` で
公開しています。

### 雑音を信号レベルで効かせる意味

`add_white_noise(cube, sigma, seed)` は、IQ サンプルに **複素ガウス雑音** を
直接加えます。SIGMA を大きくすると:

- Range-Doppler マップの雑音床が上がる
- CFAR が雑音床のゆらぎを **誤検出として拾いやすくなる**
- 結果として、点群に **散発的なクラッタ** が混じる(これが「~640 点の散発的な
  点群」の正体)

「点を直接置く」のではなく「信号レベルで雑音を効かせる」のはこのため。
レーダーとしての正しさを保ったままクラッタを再現できます。

---

## 6.6 主な性能パラメータの早見表

`signal::FmcwChirp` のヘルパ関数が返す各種パラメータの意味です。
本リポジトリ既定の(`apps/cli_pipeline` の)設定では:

| 項目 | 値 | 意味 |
|------|----|----|
| 中心周波数 | 77.5 GHz | 車載ミリ波の標準帯 |
| 帯域幅 $B$ | 1.0 GHz | 距離分解能を決める |
| チャープ時間 | 50 μs | アクティブな掃引時間 |
| チャープ周期 | 60 μs | アイドル込み |
| サンプル数 | 512 | 1 チャープ内 |
| チャープ数 | 128 | 1 フレーム内 |
| **距離分解能** | $c/2B$ = 0.15 m | |
| **最大距離** | $f_s c / (4\mu)$ = 37.5 m | |
| **速度分解能** | $\lambda/(2 N_c T_c)$ = 0.252 m/s | |
| **最大速度** | $\lambda/(4 T_c)$ ≈ ±16.1 m/s | |

これらは `radar_pipeline_cli` 起動時の `[setup]` 行にも出ます。

---

## 6.7 まとめ

- FMCW は周波数を直線変調したチャープを連続送信する方式
- 送受信ミキシングで得るビート信号の周波数 = **距離項 + ドップラー項**
- 1 反射体の IQ サンプルは **3 軸の位相の積**:サンプル方向 = 距離、
  チャープ方向 = 速度、アンテナ方向 = 角度
- 信号波を合成するとは、**全反射体の IQ を足し、雑音を加える** こと
- 雑音を信号レベルで効かせると、CFAR 後の点群に散発的なクラッタが混じる

次は、本リポジトリのパイプライン全体図とコードの対応を **1 枚にまとめます**。

---

[← 前: 05. レーダーでの FFT](05-fft-in-radar.md) ・ [次: 07. パイプライン全体図 →](07-pipeline-overview.md)
