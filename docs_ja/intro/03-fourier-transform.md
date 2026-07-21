# 3. フーリエ変換

> 周期 $`2L`$ を無限大に飛ばすと、フーリエ級数はフーリエ変換になる。
> ここで「離散的な係数」が「連続的なスペクトル」に変わります。

---

## 3.1 動機 — 非周期な信号も扱いたい

第2章までのフーリエ級数は、関数が周期 $`2L`$ で繰り返すことを前提にしていました。
しかし現実の信号(レーダーの受信エコー、音声、画像のスキャンライン……)は
必ずしも周期的ではありません。

そこで、**周期 $`2L`$ を無限大に飛ばし、非周期な信号にも適用できるよう拡張する**。
これがフーリエ変換のアイデアです。

---

## 3.2 周期を無限大に飛ばす

第2章の複素フーリエ級数を再掲します。

$$
f(x) = \sum_{n=-\infty}^{\infty} c_n\thinspace  e^{j n \omega_0 x}, \qquad c_n = \frac{1}{2L}\int_{-L}^{L} f(x)\thinspace  e^{-j n \omega_0 x}\thinspace  dx
$$

ここで $`\omega_0 = \pi/L`$ は **隣り合う周波数成分の間隔** です。$`L`$ を大きく
すると $`\omega_0`$ は小さくなり、周波数成分がだんだん **密** になります。

$`L \to \infty`$ の極限を取ると、$`\omega_0 \to 0`$ となり、離散的だった
$`n\omega_0`$ は **連続的な変数 $`\omega`$** に変わります。和は積分に置き換わります。

### 形式的な書き換え

$`\omega_0 = \pi/L`$ なので $`\Delta\omega := \omega_0`$ と置けば、

$$
f(x) = \sum_{n=-\infty}^{\infty} \underbrace{\frac{1}{2L}\int_{-L}^{L} f(\xi)\thinspace  e^{-j n \omega_0 \xi}\thinspace  d\xi}_{c_n}\thinspace  e^{j n \omega_0 x} = \sum_{n=-\infty}^{\infty} \frac{\Delta\omega}{2\pi}\left[\int_{-L}^{L} f(\xi)\thinspace  e^{-j n \omega_0 \xi}\thinspace  d\xi\right] e^{j n \omega_0 x}
$$

$`L \to \infty`$ で $`\Delta\omega \to 0`$、$`n\omega_0 \to \omega`$ となり、和は
$`\omega`$ についての積分になります:

$$
f(x) \thickspace \to\thickspace  \frac{1}{2\pi}\int_{-\infty}^{\infty} \underbrace{\left[\int_{-\infty}^{\infty} f(\xi)\thinspace  e^{-j \omega \xi}\thinspace  d\xi\right]}_{=: F(\omega)} e^{j\omega x}\thinspace  d\omega
$$

中の角括弧で囲んだものを **フーリエ変換 $`F(\omega)`$** と呼びます。

### 補足: $`L \to \infty`$ が同時に行う「3 つのこと」

上の書き換えはサラッと進みましたが、$`L \to \infty`$(周期 $`T \to \infty`$)の極限では
**3 つの飛躍** が同時に起きています。ここを分けて見ておくと、級数 → 変換の
つながりが腑に落ちます。

**① 離散的な角周波数 $`\omega_n`$ が連続変数 $`\omega`$ に化ける**

フーリエ級数の周波数は $`\omega_n = 2\pi n / T`$ という **飛び飛びの値** しか取れず、
隣り合う間隔は $`\Delta\omega = \omega_{n+1} - \omega_n = 2\pi/T`$ です。$`T`$ を
大きくすると $`\Delta\omega \to 0`$ となり、離散点が詰まって連続変数 $`\omega`$ に
なります。

![T を大きくすると周波数スペクトルの線間隔 Δω=2π/T が詰まっていく](assets/ft-limit-spectral-lines.png)

> 図 3-1: $`T`$ を大きくするほどスペクトル線の間隔 $`\Delta\omega=2\pi/T`$ が縮み、
> 離散スペクトルが連続スペクトルに近づく。

**② $`\sum`$(離散和)が $`\int`$(連続積分)に化ける — 正体はリーマン和**

$`\dfrac{1}{T} = \dfrac{\Delta\omega}{2\pi}`$ と書けるので、級数の和は
$`\sum_n g(\omega_n)\thinspace \Delta\omega`$ の形をしています。これは **幅 $`\Delta\omega`$ の
短冊を足す リーマン和** そのもので、$`\Delta\omega \to 0`$ の極限で積分になります。

$$
\sum_{n=-\infty}^{\infty} g(\omega_n)\thinspace \Delta\omega \thickspace \xrightarrow{\thickspace \Delta\omega \to 0\thickspace }\thickspace \int_{-\infty}^{\infty} g(\omega)\thinspace d\omega
$$

![離散和(短冊の和)が極限で連続積分になる](assets/ft-limit-riemann-sum.png)

> 図 3-2: 左=有限 $`T`$ での離散和(幅 $`\Delta\omega`$ の短冊)、右=極限での積分。
> $`\sum(\Delta\omega/2\pi) \to (1/2\pi)\int d\omega`$ はリーマン和の極限(=積分の定義)。

**③ 積分区間 $`[-T/2,\ T/2]`$ が $`(-\infty,\ \infty)`$ に広がる**

フーリエ級数は「周期 $`T`$ の関数」を 1 周期 $`[-T/2, T/2]`$ で積分します。$`T`$ を
伸ばすと「次の周期のコピー」が遠ざかり、極限では孤立した **一発の信号
(非周期関数)** になります。このとき積分区間も自動的に全実数 $`(-\infty,\infty)`$ に
広がります。

![T→∞ で周期コピーが分離し、孤立した単発パルスになる](assets/ft-limit-period-extends.png)

> 図 3-3: $`T`$ を伸ばすとコピーが分離し($`T=6 \to 14 \to \infty`$)、最後は
> 非周期な単発パルスになる。積分窓 $`[-T/2,T/2]`$ も $`(-\infty,\infty)`$ に拡張される。

$$
\int_{-T/2}^{T/2} f(\tau)\thinspace e^{-j\omega\tau}\thinspace d\tau \thickspace \xrightarrow{\thickspace T \to \infty\thickspace }\thickspace \int_{-\infty}^{\infty} f(\tau)\thinspace e^{-j\omega\tau}\thinspace d\tau \thickspace =\thickspace  F(\omega)
$$

> **まとめ**:「$`T \to \infty`$」とは、①周波数の離散点が連続化し、②和がリーマン和
> 経由で積分に化け、③時間方向の積分区間が全実数に広がる——この **3 つを同時に
> 行う極限操作** のことです。

---

## 3.3 フーリエ変換の定義

$$
\boxed{\thickspace F(\omega) \thickspace =\thickspace  \int_{-\infty}^{\infty} f(t)\thinspace  e^{-j\omega t}\thinspace  dt \thickspace } \quad\text{(フーリエ変換)}
$$

$$
\boxed{\thickspace f(t) \thickspace =\thickspace  \frac{1}{2\pi}\int_{-\infty}^{\infty} F(\omega)\thinspace  e^{j\omega t}\thinspace  d\omega \thickspace } \quad\text{(逆フーリエ変換)}
$$

(変数は時間を意識して $`x`$ から $`t`$ に変えています。レーダーでは時間信号を扱うのが
普通なので。)

ここで $`\omega`$ は **角周波数** [rad/s] です。普通の周波数 $`f`$ [Hz] とは
$`\omega = 2\pi f`$ の関係があり、$`f`$ を変数に取った定義(対称形)もよく使われます。

$$
F(f) = \int_{-\infty}^{\infty} g(t)\thinspace  e^{-j 2\pi f t}\thinspace  dt, \qquad g(t) = \int_{-\infty}^{\infty} F(f)\thinspace  e^{+j 2\pi f t}\thinspace  df
$$

本ドキュメントでは角周波数版を主に使い、必要に応じて $`2\pi`$ を補います。

---

## 3.4 フーリエ変換の物理的な意味

$`F(\omega)`$ は **「信号 $`f(t)`$ にどれだけ角周波数 $`\omega`$ の成分が含まれているか」**
を表す複素数です。

- **絶対値** $`|F(\omega)|`$ … その周波数の成分の「強さ」
- **偏角** $`\arg F(\omega)`$ … その周波数の成分の「位相」

「信号を、いろいろな周波数の正弦波(複素指数)に分解する」という見方ができます。
レーダーが距離を測るとき、受信信号を FFT してビート周波数のピーク位置を見ますが、
それはまさにこの $`|F(\omega)|`$ のピークを見ていることに対応します(第5章)。

---

## 3.5 重要なフーリエ変換の例

### 例1: 単一の正弦波

$`f(t) = \cos(\omega_0 t)`$ のフーリエ変換は、$`\omega = \pm\omega_0`$ に立つ
**2 本のデルタ関数**になります。

$$
\mathcal{F}\lbrace \cos(\omega_0 t)\rbrace  = \pi\big[\delta(\omega - \omega_0) + \delta(\omega + \omega_0)\big]
$$

```
時間領域                  周波数領域
 f(t)                      |F(ω)|
  ∧∧∧∧∧                       |     |
  V V V V       FT →    ────┼─────┼────
                            -ω₀    +ω₀
```

これが「**正弦波のフーリエ変換はその周波数にピークが立つ**」という直感の根拠です。
レーダーが「ビート周波数のピーク位置 = 距離」と言うとき、暗黙にこの事実を使って
います。

### 例2: 矩形パルス

$`f(t)`$ が幅 $`T`$ の矩形パルス($`-T/2 \le t \le T/2`$ で $`1`$、それ以外で $`0`$)なら

$$
F(\omega) \thickspace =\thickspace  T \cdot \mathrm{sinc}\negthinspace \left(\frac{\omega T}{2\pi}\right), \qquad \mathrm{sinc}(x) := \frac{\sin(\pi x)}{\pi x}
$$

```
時間領域           周波数領域
  ┌─────┐               ╱╲
  │     │     FT →     ╱  ╲╱╲   ╱╲╱╲
──┘     └──         ──╱────╲╱──╲╱──── 
   T                       sinc
```

**有限な観測時間で信号を切り出すと、その周波数スペクトルには sinc 状の
広がりが出る**。これが第4章の「窓関数」と第5章の「サイドローブ」につながる
最も重要な事実です。レーダー実装で **チャープ長を伸ばすほど距離分解能が良くなる**
のは、この sinc の幅が縮むからです。

### 例3: ガウス関数

ガウス関数 $`f(t) = e^{-t^2/2\sigma^2}`$ のフーリエ変換は **再びガウス関数** に
なります。広がりの幅は $`\sigma`$ と $`1/\sigma`$ で逆数関係。
**時間で狭い信号は周波数で広く、時間で広い信号は周波数で狭い**——この
"不確定性原理" は、レーダーが「短いパルスで分解能を上げる ↔ 帯域を広く取る」
という設計判断と直結します。

---

## 3.6 フーリエ変換の主要な性質

レーダー信号処理で頻繁に出てくる 4 つの性質を押さえておきます。

### 線形性

$$
\mathcal{F}\lbrace a f(t) + b g(t)\rbrace  = a F(\omega) + b G(\omega)
$$

複数の反射が混じった信号は、各反射のスペクトルの和になります。
これは第6章の FMCW IQ 合成 ——「全反射を足し合わせる」——を正当化する原理です。

### 時間シフト

$$
\mathcal{F}\lbrace f(t - t_0)\rbrace  = e^{-j\omega t_0}\thinspace  F(\omega)
$$

時間遅延は **周波数領域で位相だけが変わる** ことに対応します。FMCW で目標までの
往復遅延 $`\tau = 2R/c`$ が、デチャープ後にビート周波数 $`f_\text{beat}`$ として
現れる仕組みは、結局これです(第6章)。

### 周波数シフト

$$
\mathcal{F}\lbrace e^{j\omega_0 t}\thinspace  f(t)\rbrace  = F(\omega - \omega_0)
$$

時間信号に複素指数を掛けると、スペクトル全体が平行移動する。これが
**ミキシング(乗算)で周波数を移す** ことの数学的な実体です。

### 微分

$$
\mathcal{F}\negthinspace \left\lbrace \frac{df}{dt}\right\rbrace  = j\omega\thinspace  F(\omega)
$$

時間微分は周波数領域で **$`j\omega`$ 倍** になります。微分方程式が
周波数領域で「ただの代数方程式」に変わるのは、この性質のおかげです。

---

## 3.7 まとめ

- フーリエ級数の周期を無限大に飛ばすと、離散的な係数が連続的な
  $`F(\omega)`$ に変わる:これが **フーリエ変換**
- $`F(\omega)`$ は「信号 $`f(t)`$ に含まれる角周波数 $`\omega`$ の成分の強さと位相」
- 正弦波 → デルタ関数、矩形 → sinc、ガウス → ガウス、というのが代表的な対応
- 線形性・時間シフト・周波数シフト・微分は、レーダー実装で繰り返し顔を出す
  4 つの性質
- 有限時間の観測 = 矩形による切り出し → sinc 状の広がり → サイドローブ
  という流れは、レーダー設計の **分解能 vs ダイナミックレンジ** の根本

次は、実装に向けて積分を **離散和** に置き換え、FFT に至ります。

---

[← 前: 02. 複素フーリエ級数](02-complex-fourier.md) ・ [次: 04. DFTとFFT →](04-dft-and-fft.md)
