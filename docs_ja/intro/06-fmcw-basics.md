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

### 送信波(Waveform)パターンと長所・短所

代表的な送信波パターンを、周波数 ↔ 時間の形と合わせて整理すると次のようになります
(CW = Continuous Wave、FM = Frequency Modulation の略)。

![CW/FMCW/2CW/パルス/Fast FM(Up・Down Chirp)の周波数-時間パターン](assets/waveform-patterns.png)

> 図 6-1: 主な送信波パターン。横軸=時間、縦軸=周波数。**CW** は一定周波数、
> **FMCW** は三角(上り下り)変調、**2CW** は 2 つの CW、**パルス** は間欠送信、
> **Fast FM(Up/Down Chirp)** は鋸歯状の高速チャープ。

| レーダー方式 | 長所 | 短所 |
|------|------|------|
| **CW** | 装置構成が簡易、占有帯域幅が狭い | 距離測定が不可能(速度のみ) |
| **FMCW** | 距離・速度が同時測定可能、装置構成が簡易 | 近距離測定が困難 |
| **2CW** | 近距離測定が可能、占有帯域幅が狭い | 静止物は測定不可能 |
| **パルス** | 近距離測定が可能 | 回路が複雑 |
| **UWB-IR** | 距離分解能が高い、回路が簡単 | パルスが短いと高速なサンプリング回路が必要 |

> **本リポジトリの位置づけ**: 上表の **FMCW**、特に鋸歯状の **Fast FM(Up Chirp)**
> を採用しています(複数チャープを並べて 2 段 FFT する「ファストチャープ FMCW」)。
> 距離・速度・角度を同時に、低出力・簡素な構成で測れることが車載で主流である理由です。
> §6.2 以降のチャープ定義・ビート信号は、この Fast FM(Up Chirp)を前提にしています。

---

## 6.2 チャープの定義

1 本のチャープは、開始周波数 $`f_0`$ から $`f_0 + B`$ まで、チャープ時間 $`T_c^\text{act}`$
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

![FMCW チャープ列のタイミング(掃引時間・PRI・サイクル時間・掃引帯域)](assets/fmcw-chirp-train-timing.png)

> 図 6-2: チャープ列のタイミング関係。**Sweep time** が 1 本のアクティブ掃引時間
> $`T_c^\text{act}`$、**PRI**(Pulse Repetition Interval)が次のチャープまでの間隔
> = チャープ周期 $`T_c^\text{period}`$、**Sweep bandwidth** が帯域幅 $`B`$ に対応します。
> **Cycle time** は 1 フレーム(全チャープ)の周期です。

時間 $`t`$ における瞬時周波数は

$$
f(t) = f_0 + \mu\thinspace  t \quad (0 \le t \le T_c^\text{act})
$$

これを位相に積分すると、送信チャープは

$$
s_\text{tx}(t) = A\thinspace \cos\negthinspace \left(2\pi f_0\thinspace  t + \pi \mu\thinspace  t^2\right)
$$

になります。$`\pi\mu t^2`$ の項が「直線的に周波数が増えていく」ことの数学的な
実体です。

### 用語

- **チャープ時間 $`T_c^\text{act}`$** (active chirp time) … 周波数を実際に
  上げている時間
- **チャープ周期 $`T_c^\text{period}`$** … 次のチャープが始まるまでの間隔
  (= アイドル時間 + リセット時間 + $`T_c^\text{act}`$)
- **スロープ $`\mu = B / T_c^\text{act}`$** … 周波数変化率
- **帯域幅 $`B`$** … チャープで掃引する周波数の幅
- **波長 $`\lambda = c / f_\text{center}`$** … 中心周波数の波長

本リポジトリでは `signal::FmcwChirp` がこのパラメータ群を保持します
(`include/radarcore/signal/fmcw_chirp.hpp`)。

---

## 6.3 受信エコーとビート信号

距離 $`R`$ にある目標から戻ってくるエコーは、**往復遅延 $`\tau = 2R/c`$** だけ遅れた
送信チャープのコピーです。

![チャープのスロープ・ビート信号・往復遅延・ビート信号の位相差の関係](assets/fmcw-beat-signal-derivation.png)

> 図 6-3: ビート信号導出の基礎。左から、(1) スロープ $`S=B/T_\text{sweep}`$ をもつ
> 送信チャープ、(2) 送受信波のずれから生じるビート周波数 $`S\tau = S\cdot 2d/c`$、
> (3) 電波の往復伝搬と遅延 $`\tau = 2d/c`$、(4) 遅延 $`\tau`$ が生む位相差 $`2\pi f\tau`$。
> 以下の式展開はこの 4 つの図に対応しています。

$$
s_\text{rx}(t) = A'\thinspace \cos\negthinspace \left(2\pi f_0 (t - \tau) + \pi \mu (t - \tau)^2\right)
$$

送信信号と受信信号を **ミキシング**(乗算)し、ローパスフィルタで高周波成分を
落とすと、

$$
s_\text{beat}(t) = A''\thinspace \cos\negthinspace \left(2\pi\thinspace  f_\text{beat}\thinspace  t + \phi_0\right)
$$

ここで **ビート周波数** は

$$
\boxed{\thickspace f_\text{beat} \thickspace =\thickspace  \underbrace{\frac{2\thinspace \mu\thinspace  R}{c}}_{\text{距離項}\ (=\mu\tau)} \thickspace +\thickspace \underbrace{\frac{2 v}{\lambda}}_{\text{ドップラー項}} \thickspace }
$$

つまり「1 本のチャープのビート周波数は **距離項**($`\mu\tau = 2\mu R/c`$)と
**ドップラー項** の和」になります。1 本の
チャープから取り出せるのはこの和まで。**距離と速度を分離する**ためには、複数本の
チャープを並べて 2 段階の FFT を取る必要があります。これが第5章で出てきた
「Range FFT → Doppler FFT」の根拠です(§6.4 以降では、この **距離項** を $`f_\text{beat}`$、
**ドップラー項** を $`f_\text{Doppler}`$ と呼び分けます)。

---

## 6.4 1 つの反射体に対する 3 軸の位相

複数アンテナ・複数チャープを揃えると、1 つの点反射体(距離 $`R`$、速度 $`v`$、
方位角 $`\theta`$、振幅 $`A`$)に対する受信 IQ サンプル $`\text{IQ}[rx][c][s]`$ は
次の **3 つの位相の積** になります。

$$
\boxed{\thickspace \text{IQ}[rx][c][s] \thickspace =\thickspace A \cdot \exp\negthinspace \Big\lbrace \thinspace j\thinspace  2\pi\thinspace \big[\thinspace f_\text{beat} \cdot s\thinspace  T_s \thickspace +\thickspace f_\text{Doppler} \cdot c\thinspace  T_c^\text{period} \thickspace +\thickspace \tfrac{d}{\lambda}\sin\theta \cdot rx \thinspace \big]\thinspace \Big\rbrace  \thickspace }
$$

- $`f_\text{beat} = 2\mu R / c`$ … サンプル方向の周波数(**距離 → ビート周波数**)
- $`f_\text{Doppler} = 2 v / \lambda`$ … チャープ方向の周波数(**速度 → ドップラー周波数**)
- $`\frac{d}{\lambda}\sin\theta`$ … アンテナ方向の位相増(**角度 → アンテナ間位相差**)
- $`T_s`$ … ADC サンプル周期
- $`T_c^\text{period}`$ … チャープ周期
- $`d`$ … アンテナ素子間隔(通常 $`\lambda/2`$)

つまり **IQ サンプルは 3 つの軸それぞれに沿った正弦波の積**。だからこそ各軸に
FFT を打つと、距離・速度・角度を **別々のピークとして分離** できるのです
(第5章で見たとおり)。

### 6.4.1 なぜチャープ方向の FFT で速度が分かるのか

上の式ではチャープ方向の位相 $`f_\text{Doppler}\cdot c\thinspace T_c^\text{period}`$ を天下り的に
置きましたが、これが **「チャープ方向に FFT を打つと単一周波数として現れる」**
ことを、ビート信号から直接たどると次のようになります。

1 本のチャープのビート信号を、距離由来の周波数 $`S\thinspace \tfrac{2d}{c}`$
($`S`$: スロープ、$`2d/c=\tau`$)と位相 $`\phi`$ で書きます:

$$
A\thinspace \sin\negthinspace \left(2\pi S\thinspace \tfrac{2d}{c}\thinspace t + \phi\right)
$$

目標が動くと、$`\phi`$ は **チャープごとに(チャープインデックス方向に)変化** します。
加法定理で展開すると:

$$
A\thinspace \sin\negthinspace \left(2\pi S\thinspace \tfrac{2d}{c}\thinspace t + \phi\right) = A\left[\thinspace \sin\negthinspace \left(2\pi S\thinspace \tfrac{2d}{c}\thinspace t\right)\cos\phi \thickspace +\thickspace  \cos\negthinspace \left(2\pi S\thinspace \tfrac{2d}{c}\thinspace t\right)\sin\phi\thinspace \right]
$$

ここで **Range FFT(サンプル=高速時間方向)** を打つと、$`\sin/\cos(2\pi S\tfrac{2d}{c}t)`$
の部分が距離ビン(パワースペクトルのピーク)になり、**全チャープで一定** とみなせます。
一方、係数 $`\cos\phi`$ と $`\sin\phi`$ は **チャープごとの Range FFT 係数** です。
目標が動くと $`\phi`$ がチャープごとに変わるので、**チャープインデックス方向に見ると
これは周波数成分をもつ** ことになります。

![速度の異なる目標ごとに、チャープごとの位相が π/3 ずつ進みビート波形がずれる様子](assets/doppler-fft-phase-per-chirp.png)

> 図 6-4: 速度の異なる目標($`v_1, v_2, \dots`$)はチャープごとの位相進み量が異なり、
> ビート波形がチャープごとにずれていく($`\pi/3`$, $`2\pi/3`$, … と進む例)。

たとえば位相がチャープあたり 60°($`\pi/3`$)ずつ進む場合、Range FFT 係数の
実数和 $`\cos\phi+\sin\phi`$ は:

$$
\begin{aligned} \phi=0:\quad & AB\thinspace (\cos 0 + \sin 0) = AB  \cr \phi=\tfrac{\pi}{3}:\quad & AB\left(\cos\tfrac{\pi}{3} + \sin\tfrac{\pi}{3}\right) = 1.366\thinspace AB  \cr \phi=\tfrac{2\pi}{3}:\quad & AB\left(\cos\tfrac{2\pi}{3} + \sin\tfrac{2\pi}{3}\right) = 0.366\thinspace AB \end{aligned}
$$

これらは $`\cos\phi+\sin\phi=\sqrt{2}\thinspace \sin\negthinspace \left(\phi+\tfrac{\pi}{4}\right)`$ という
**チャープインデックスに対する単一の正弦波** の上に乗っています。つまり
**Doppler FFT を打てば 1 本の周波数ピーク(= 速度)として現れる** わけです。

1 チャープの時間(サイクルタイムから見れば微小区間)では位相変化はほぼ一定とみなせ、
**チャープ方向では単一周波数成分** として観測されます。これが §6.4 の
$`f_\text{Doppler}\cdot c\thinspace T_c^\text{period}`$ 項の正体であり、第5章の Doppler FFT が
速度を取り出せる理由です。

> **補足(複素 IQ との対応):** 上は実信号での説明で、係数が
> $`\sqrt{2}\sin(\phi+\pi/4)`$ という実正弦波になります。実際のパイプラインは
> **複素 IQ** を扱うため、チャープごとの係数は $`e^{j\phi}`$、すなわち
> 単一の複素指数 $`e^{\thinspace j\thinspace 2\pi f_\text{Doppler}\thinspace c\thinspace T_c^\text{period}}`$ になり、
> ±周波数の対が出ない分だけよりクリーンです(§6.4 の式と一致)。

---

## 6.5 「信号波を合成する」ということ

複数の反射体が同時に存在するときは、上の式を **全反射体について足し合わせる**
だけです。

$$
\text{IQ}[rx][c][s] \thickspace =\thickspace  \sum_{i=1}^{N_\text{tgt}} A_i \cdot \exp\negthinspace \Big\lbrace \thinspace j\thinspace  2\pi\thinspace \big[ f_\text{beat}^{(i)} s T_s + f_\text{Doppler}^{(i)} c T_c + \tfrac{d}{\lambda}\sin\theta_i \cdot rx \big]\thinspace \Big\rbrace  \thickspace +\thickspace  n[rx][c][s]
$$

最後に $`n[\cdot]`$ として **複素ガウス雑音** を加えれば、現実の受信信号波の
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
| 帯域幅 $`B`$ | 1.0 GHz | 距離分解能を決める |
| チャープ時間 | 50 μs | アクティブな掃引時間 |
| チャープ周期 | 60 μs | アイドル込み |
| サンプル数 | 512 | 1 チャープ内 |
| チャープ数 | 128 | 1 フレーム内 |
| **距離分解能** | $`c/2B`$ = 0.15 m | |
| **最大距離** | $`f_s c / (4\mu)`$ = 37.5 m | |
| **速度分解能** | $`\lambda/(2 N_c T_c)`$ = 0.252 m/s | |
| **最大速度** | $`\lambda/(4 T_c)`$ ≈ ±16.1 m/s | |

これらは `radar_pipeline_cli` 起動時の `[setup]` 行にも出ます。

### 6.6.1 FFT ピーク位置 ↔ 距離・速度の対応(数値例)

「Range FFT / Doppler FFT のどのビンにピークが立てば、距離・速度がいくつになるか」
を、上の既定設定(サンプル数 $`N_s=512`$、チャープ数 $`N_c=128`$)で具体化します。

**ビン番号から物理量へ(読み取り)**

$$
R \thickspace =\thickspace  k_\text{range}\thinspace \cdot\thinspace \Delta R, \qquad \Delta R \thickspace =\thickspace  \frac{f_s}{N_s}\cdot\frac{c}{2\mu} \thickspace =\thickspace  \frac{R_\text{max}}{N_s/2} \thickspace \approx\thickspace  0.146\ \text{m/bin}
$$

$$
v \thickspace =\thickspace  m_\text{doppler}\thinspace \cdot\thinspace \Delta v, \qquad \Delta v \thickspace =\thickspace  \frac{\lambda}{2\thinspace N_c\thinspace T_c^\text{period}} \thickspace \approx\thickspace  0.252\ \text{m/s/bin}
$$

- $`k_\text{range}`$ … Range FFT のビン番号($`0 \le k_\text{range} < N_s/2 = 256`$、正の周波数側)
- $`m_\text{doppler}`$ … Doppler FFT のビン番号。`fftshift` 後は **中央が速度 0** で、
  $`-N_c/2 \le m_\text{doppler} < N_c/2`$(= $`-64 \dots +63`$)。**正 = 接近、負 = 離反**
- $`\Delta R \approx 0.146`$ m はビン間隔で、理論分解能 $`c/2B = 0.15`$ m とほぼ一致
  ($`N_s=512`$ が $`f_s T_c^\text{act}=500`$ をわずかに上回るぶんだけ小さい)

**物理量からビン番号へ(逆算)**

$$
k_\text{range} = \mathrm{round}\negthinspace \Big(\frac{R}{R_\text{max}}\cdot\frac{N_s}{2}\Big), \qquad m_\text{doppler} = \mathrm{round}\negthinspace \Big(\frac{v}{\Delta v}\Big)
$$

**例**: いくつかの反射体に対するビート周波数・ドップラー周波数とピーク位置:

| 反射体 | $`f_\text{beat}=2\mu R/c`$ | $`k_\text{range}`$ | $`f_\text{Doppler}=2v/\lambda`$ | $`m_\text{doppler}`$(shift 後) | 読み戻し |
|--------|--------------------------|------------------|-------------------------------|------------------------------|----------|
| $`R=10`$ m, $`v=+5`$ m/s(接近) | 1.33 MHz | 68 | +2.58 kHz | +20 | 9.95 m / +5.04 m/s |
| $`R=20`$ m, $`v=-3`$ m/s(離反) | 2.67 MHz | 137 | −1.55 kHz | −12 | 20.05 m / −3.02 m/s |
| $`R=30`$ m, $`v=0`$(静止) | 4.00 MHz | 205 | 0 Hz | 0(中央) | 30.01 m / 0 m/s |

> ビート周波数は Range FFT のビン間隔 $`f_s/N_s \approx 19.5`$ kHz/bin、ドップラー周波数は
> Doppler FFT のビン間隔 $`1/(N_c T_c^\text{period}) \approx 130`$ Hz/bin で量子化されます。
> 読み戻し値が入力とわずかにずれるのは、この **ビン量子化** によるものです。
> 実際に `radar_pipeline_cli` で上記のターゲットを置くと、Range-Doppler マップの
> 対応するビン $`(k_\text{range},\thinspace m_\text{doppler})`$ にピークが立ちます。

---

## 6.7 アンテナの時分割取得とコヒーレント積分

ここまでは「1 本のチャープから何が得られるか」を見てきました。実機では、
複数アンテナ・複数チャープを **どう取得して FFT にかけるか** というハードウェア
側の制約があります(本節は元プレゼン資料スライド24の取得モデルに基づきます)。

### サンプル数は 2 のべき乗

周波数ピークを取り出すために **FFT** を使うので、1 チャープあたりのサンプル数は
**2 のべき乗**に取ります(以下の数値例では 1024 サンプル = 1024 ビン)。

### 複数アンテナは送受信チャネルごとに時分割

複数アンテナを実装する場合、受信は **送信チャネル × 受信チャネルの組ごとに
時分割** されます(例:Tx 2ch × Rx 2ch なら 4 通り)。

```
Tx/Rx 組:  (Tx1,Rx1) → (Tx1,Rx2) → (Tx2,Rx1) → (Tx2,Rx2)
各組内:    bin 1, bin 2, …, bin 1024,  [Dead Time]
```

ビンごとに周波数を変えていくため、**PLL の整定時間(settling time)** が
ハードウェア制約として必要になります(各ビンの切り替えに待ち時間が入る)。

### コヒーレント積分

1 回の送受信では複数のパルスを送り、パルスごとに **受信ゲート** を開きます。
1 回の受信電力は微弱なため、これを **キャパシタに蓄積** し、すべてのパルスを
送受信し終えてから AD 変換します。

$$
\Rightarrow \textbf{コヒーレント積分}
$$

複数チャープ(パルス)を位相を保ったまま足し合わせることで SNR を稼ぐのが
コヒーレント積分です。本リポジトリのパイプラインでは、この積分は **Doppler FFT**
が暗黙に担っています(チャープ方向の coherent な総和)。なお受信チャネル間の
**非**コヒーレント積分は別途 `RangeDopplerMap::integrate_rx()` で行います
(第5章・detection パイプライン参照)。

---

## 6.8 数値演習:77 GHz レーダーの距離・速度諸元

スライド24の演習をそのまま再掲します。**§6.6 の早見表とは別パラメータ**
(本リポジトリ既定値ではなく、資料の演習設定)である点に注意してください。

**前提条件(77 GHz レーダー)**

| 記号 | 値 |
|------|----|
| 開始周波数 $`f_0`$ | 76 GHz($`76\times10^9`$) |
| 掃引帯域 $`BW`$ | 1 GHz(76 GHz から、$`10^9`$) |
| 掃引時間 $`T_\text{sweep}`$ | 40 μs($`40\times10^{-6}`$) |
| サンプル数 $`N`$ | 1024 |
| PRI | 50 μs($`50\times10^{-6}`$) |
| サイクルタイム $`T_\text{cycle}`$ | 20 ms($`20\times10^{-3}`$) |
| 光速 $`c`$ | $`3\times10^8`$ m/s |

**1. 距離分解能**

$$
\frac{c}{2\thinspace BW} = 0.15\ [\text{m}]
$$

**2. レンジエイリアシングが起きる距離**(= ADC/IF Nyquist 由来の最大検知距離)

$$
\text{距離分解能} \times N = 0.15 \times 1024 = 153.6\ [\text{m}]
$$

**3. ドップラーサンプリング周波数**

$$
\frac{1}{\text{PRI}} = 20000\ [\text{Hz}]
$$

**4. 測定可能なドップラー周波数**

$$
\Delta f = \frac{\text{ドップラーサンプリング周波数}}{2} = 10000\ [\text{Hz}]
$$

**5. 測定可能なドップラー速度**

$$
\Delta f = -\frac{2\thinspace \Delta v}{c}\thinspace f_0 \thickspace \thickspace \Rightarrow\thickspace \thickspace \Delta v = -\frac{c\thinspace \Delta f}{2 f_0} = -19.7\ [\text{m/s}] = -70.9\ [\text{km/h}]
$$

**6. ドップラーサンプル数**

$$
\frac{\text{サイクルタイム}}{\text{PRI}} = \frac{20\times10^{-3}}{50\times10^{-6}} = 400
$$

**7. ドップラー速度分解能**

$$
\frac{\text{ドップラーレンジ}}{\text{ドップラーサンプル数}} = \frac{19.7 \times 2}{400} = 0.10\ [\text{m/s}] = 0.35\ [\text{km/h}]
$$

> 演習2の「距離分解能 × N」が最大検知距離になるのは、ADC のサンプルレートで
> 決まる IF Nyquist 限界が PRI 由来の限界より先に効くためです(§5.2.1 の注記、
> およびスライド23末尾の「ADC limit ≠ PRF limit」と同じ話)。
>
> なお §6.6.1 の既定表は **正の周波数側 $`N_s/2`$ ビン**で数えて
> $`R_\text{max} = \Delta R \times (N_s/2)`$ としており、本演習の「$`\times N`$」は
> **全 $`N`$ ビン**を数える流儀です。どちらを採るかで $`R_\text{max}`$ は係数 2 だけ変わる
> ので、両者を比べるときは数え方を揃えてください。

---

## 6.9 まとめ

- FMCW は周波数を直線変調したチャープを連続送信する方式
- 送受信ミキシングで得るビート信号の周波数 = **距離項 + ドップラー項**
- 1 反射体の IQ サンプルは **3 軸の位相の積**:サンプル方向 = 距離、
  チャープ方向 = 速度、アンテナ方向 = 角度
- 信号波を合成するとは、**全反射体の IQ を足し、雑音を加える** こと
- 雑音を信号レベルで効かせると、CFAR 後の点群に散発的なクラッタが混じる

次は、本リポジトリのパイプライン全体図とコードの対応を **1 枚にまとめます**。

---

[← 前: 05. レーダーでの FFT](05-fft-in-radar.md) ・ [次: 07. パイプライン全体図 →](07-pipeline-overview.md)
