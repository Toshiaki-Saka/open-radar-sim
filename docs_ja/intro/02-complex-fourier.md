# 2. 複素フーリエ級数

> なぜわざわざ複素数を持ち出すのか。
> 答え: 計算が劇的に簡単になり、フーリエ変換への道が一気に開けるから。

---

## 2.1 動機 — 第1章の式は「重い」

第1章で得たフーリエ級数は、

$$
f(x) \thickspace =\thickspace  \frac{a_0}{2} + \sum_{n=1}^{\infty}\Big[\thinspace a_n\cos(nx) + b_n\sin(nx)\thinspace \Big]
$$

でした。「$`\cos`$ と $`\sin`$ が別々に出てきて、係数も $`a_n`$ と $`b_n`$ の2系統ある」
というのが地味に面倒です。次節以降、これを **複素指数関数 1 本** にまとめます。
すると:

- 係数も 1 系統だけ
- 微分・積分が「定数倍」になる
- フーリエ変換への拡張が自然にできる(第3章)

レーダー信号処理が IQ サンプル(複素サンプル)を扱う理由も、ここに源流があります。

---

## 2.2 複素数と複素平面 — 座標・回転・極座標形式

オイラーの公式に入る前に、「**なぜ複素数で表すと回転や周波数が扱いやすいのか**」
を、座標の話から押さえておきます。ここが第6章「位相がチャープごとに進む」
「アンテナごとに進む」を直感的に理解する土台になります。

### 直交座標と極座標

平面上の点 $`A`$ を表すには 2 つの流儀があります。

- **直交座標(デカルト座標)** $`(x, y)`$ … 横と縦の長さで位置を指定
- **極座標** $`(r, \theta)`$ … 原点からの距離 $`r`$(**動径**)と角度 $`\theta`$(**偏角**)で指定

両者は次式で行き来できます。

$$
x = r\cos\theta, \quad y = r\sin\theta, \qquad r = \sqrt{x^2 + y^2}, \quad \tan\theta = \frac{y}{x}
$$

![点 A=(1,1) の直交座標と極座標(r=√2, θ=π/4)](assets/complex-plane-coordinates.png)

> 図 2-1: 点 $`A=(1,1)`$ は、直交座標では $`(1,1)`$、極座標では
> $`(r,\theta)=(\sqrt{2},\thinspace \pi/4)`$ と表せる。

### 座標の回転 — 回転行列

直交座標で点 $`(x,y)`$ を原点まわりに角度 $`\phi`$ だけ回すと、新しい点は

$$
\begin{pmatrix} x'  \cr  y' \end{pmatrix} = \underbrace{\begin{pmatrix} \cos\phi & -\sin\phi  \cr  \sin\phi & \cos\phi \end{pmatrix}}_{\text{回転行列}} \begin{pmatrix} x  \cr  y \end{pmatrix}
$$

と **行列の掛け算** で書けます。一方、極座標なら回転は偏角に足すだけ:

$$
(r,\ \theta) \thickspace \longrightarrow\thickspace  (r,\ \theta + \phi)
$$

- **直交座標形式のメリット**: 点と座標 $`(x,y)`$ が 1 対 1 に対応する
- **極座標形式のメリット**: 回転が「偏角の足し算」で済み、計算が圧倒的に楽

「回転を足し算で扱いたい」——この動機が、複素数と指数関数($`e^{j\theta}`$)に
つながります。

### 複素数とその複素平面への写像

**複素数** $`z = x + jy`$ は、実数 $`x`$ と虚数単位 $`j`$($`j^2=-1`$)を使った数です。
これを **複素平面**(横軸=実軸、縦軸=虚軸)上の点 $`(x,y)`$ に対応させると、
平面ベクトルがそのまま 1 個の数として扱えます。極座標を当てはめれば

$$
z = x + jy = r\cos\theta + j\thinspace r\sin\theta = r\thinspace (\cos\theta + j\sin\theta)
$$

と書けます。なお **共役複素数** $`\bar z = x - jy`$(虚部の符号を反転)は、
$`z\bar z = x^2 + y^2 = r^2`$ となり、**ベクトルの長さ**を実数だけで取り出すのに使います。

### なぜ複素数だと「掛け算 = 回転」なのか

複素数を 2 つ掛けると、**長さは掛け算・角度は足し算** になります。
$`z_1 = r_1(\cos\theta_1 + j\sin\theta_1)`$、$`z_2 = r_2(\cos\theta_2 + j\sin\theta_2)`$ なら、
加法定理から

$$
z_1 z_2 = r_1 r_2\big(\cos(\theta_1+\theta_2) + j\sin(\theta_1+\theta_2)\big)
$$

つまり「複素数を掛ける = 回転(偏角の足し算)+ 伸縮」。これはまさに上で見た
極座標の回転そのものです。この「掛け算で回転」を最も簡潔に表したのが、
次節の **オイラーの公式** $`e^{j\theta} = \cos\theta + j\sin\theta`$ です。
**指数関数による複素数表現は、複素平面での極座標形式** と言えます。

---

## 2.3 オイラーの公式

すべての出発点はこれです。

$$
\boxed{\thickspace  e^{j\theta} \thickspace =\thickspace  \cos\theta + j\sin\theta \thickspace }
$$

ここで $`j`$ は虚数単位($`j^2 = -1`$)。電気工学では電流 $`i`$ と区別するため
$`i`$ ではなく $`j`$ を使う慣習で、本ドキュメントもそれに倣います。

オイラーの公式から、$`\cos`$ と $`\sin`$ を逆に表すこともできます:

$$
\cos\theta = \frac{e^{j\theta} + e^{-j\theta}}{2}, \qquad \sin\theta = \frac{e^{j\theta} - e^{-j\theta}}{2j}
$$

これを第1章のフーリエ級数に代入すれば、すべて $`e^{j n x}`$ の形にまとまるはず、
というのが次節のアイデアです。

### 複素平面のイメージ

$`e^{j\theta}`$ は **複素平面上の単位円** を表します。$`\theta`$ が大きくなると点が
反時計回りに回転し、角度 $`\theta`$ の位置に来ます。

```
        Im (虚軸)
         ↑
         │   ● e^{jθ}
         │  /
         │ / θ
         │/
   ──────┼──────→ Re (実軸)
         │
```

$`e^{j\theta}`$ は **長さ 1、角度 $`\theta`$ のベクトル**。
これを掛けることは、**そのベクトルを $`\theta`$ だけ回転させる** ことに対応します。
FMCW レーダーで「位相がチャープごとに進む」「アンテナごとに進む」と表現する
のは、まさにこの回転のことを言っています(第6章で詳しく扱います)。

---

## 2.4 複素フーリエ級数への書き換え

第1章の式にオイラーの公式を代入します。

$$
\begin{aligned} a_n\cos(nx) + b_n\sin(nx) &= a_n \cdot \frac{e^{jnx}+e^{-jnx}}{2} + b_n \cdot \frac{e^{jnx}-e^{-jnx}}{2j}  \cr &= \underbrace{\frac{a_n - j b_n}{2}}_{=:\thinspace c_n}\thinspace  e^{jnx} + \underbrace{\frac{a_n + j b_n}{2}}_{=:\thinspace c_{-n}}\thinspace  e^{-jnx} \end{aligned}
$$

つまり係数 $`a_n, b_n`$ をひとつの複素係数 $`c_n`$ にまとめ、$`n`$ を **負の整数まで
拡張** すれば、級数全体は次のように書き直せます。

$$
\boxed{\thickspace f(x) \thickspace =\thickspace  \sum_{n=-\infty}^{\infty} c_n\thinspace  e^{jnx} \thickspace }
$$

**$`\cos`$ と $`\sin`$ の 2 系統が、$`e^{jnx}`$ という 1 系統に統一されました**。

### 複素フーリエ係数の公式

直交性も複素数版になります。$`e^{jnx}`$ と $`e^{jmx}`$ の内積は

$$
\int_{-\pi}^{\pi} e^{jnx}\thinspace  \overline{e^{jmx}}\thinspace  dx = \int_{-\pi}^{\pi} e^{j(n-m)x}\thinspace  dx = \begin{cases} 2\pi & n = m  \cr 0   & n \neq m \end{cases}
$$

($`\overline{\thinspace \cdot\thinspace }`$ は複素共役。$`\overline{e^{jmx}} = e^{-jmx}`$。)
両辺に $`e^{-jmx}`$ を掛けて積分すれば、係数 $`c_m`$ がそのまま取り出せます。

$$
\boxed{\thickspace c_n \thickspace =\thickspace  \frac{1}{2\pi}\int_{-\pi}^{\pi} f(x)\thinspace  e^{-jnx}\thinspace  dx \thickspace }
$$

これが **複素フーリエ係数の公式**。第1章で 2 本あった式が 1 本にまとまりました。

### 周期 $`2L`$ への一般化

周期を $`2L`$ とし、基本角周波数 $`\omega_0 = \pi/L`$ とすると

$$
f(x) = \sum_{n=-\infty}^{\infty} c_n\thinspace  e^{j n \omega_0 x}, \qquad c_n = \frac{1}{2L}\int_{-L}^{L} f(x)\thinspace  e^{-j n \omega_0 x}\thinspace  dx
$$

これが **複素フーリエ級数** の最終形です。

### 計算例 — のこぎり波・矩形波の複素フーリエ係数

第1章 §1.7 で実数型($`a_n, b_n`$)で展開した 2 つの波形を、今度は複素係数 $`c_n`$
で計算してみます。**結果は §1.7 と同じ正弦級数に戻り**、複素表現が実数型と矛盾
しないことが確かめられます(周期 $`T`$、基本角周波数 $`\omega_0 = 2\pi/T`$)。

**のこぎり波** $`f(t) = \dfrac{2}{T}t`$($`-\tfrac{T}{2}\le t\le \tfrac{T}{2}`$)。
部分積分で $`c_n`$ を計算すると(第2項は $`\sin\pi n = 0`$ で消える):

$$
c_n = \frac{1}{T}\int_{-T/2}^{T/2}\frac{2}{T}t\thinspace e^{-j n \omega_0 t}\thinspace dt = -\frac{1}{j\pi n}\cos\pi n = \frac{(-1)^{n+1}}{j\pi n}
$$

$`n`$ と $`-n`$ の項を足し合わせ、$`e^{j\alpha}-e^{-j\alpha} = 2j\sin\alpha`$ を使うと、
複素指数がきれいに正弦に戻ります:

$$
f(t) = \sum_{n=-\infty}^{\infty}\frac{(-1)^{n+1}}{j\pi n}e^{j n\omega_0 t} = \sum_{n=1}^{\infty}\frac{2}{\pi n}(-1)^{n+1}\sin\negthinspace \left(\frac{2\pi n t}{T}\right)
$$

これは §1.7.1 の結果と一致します。

**矩形波** $`f(t) = +1\thinspace (0\le t\le \tfrac{T}{2}),\ -1\thinspace (-\tfrac{T}{2}\le t\le 0)`$。

$$
c_n = \frac{1}{T}\left(\int_{-T/2}^{0}(-1)e^{-j n\omega_0 t}dt + \int_{0}^{T/2}e^{-j n\omega_0 t}dt\right) = -\frac{1}{j\pi n}\big(\cos\pi n - 1\big) = \begin{cases} \dfrac{2}{j\pi n} & n\ \text{が奇数}  \cr 0 & n\ \text{が偶数} \end{cases}
$$

同じく $`\pm n`$ をまとめると、奇数次だけが残る正弦級数になります:

$$
f(t) = \sum_{n=-\infty}^{\infty}\frac{2}{j\pi n}e^{j n\omega_0 t} = \frac{4}{\pi}\sum_{n=1}^{\infty}\frac{1}{2n-1}\sin\negthinspace \left(\frac{2\pi (2n-1) t}{T}\right)
$$

これは §1.7.2(および §1.6)の結果と一致します。**実数型でも複素型でも、
得られる級数は同じ**——複素フーリエは「計算が簡潔になる別表現」であって、
新しい近似ではない、ということです。収束の様子(N を増やすと元波形に近づく)も
§1.7 のプロットがそのまま当てはまります。

---

## 2.5 実関数の場合の対称性

$`f(x)`$ が **実数値関数** のときは、$`c_n`$ に重要な対称性があります。

$$
c_{-n} = \overline{c_n}
$$

(複素共役の関係)これは元の $`a_n, b_n`$ から $`c_n`$ を作った式

$$
c_n = \frac{a_n - j b_n}{2}, \qquad c_{-n} = \frac{a_n + j b_n}{2}
$$

を見比べれば一目です。

つまり、実信号のスペクトル(複素フーリエ係数の集まり)は **正の周波数と負の
周波数で対称的に複素共役**になります。後の章で出てくる「実信号の DFT は
$`N/2`$ 点まで見れば十分」という性質も、この対称性のおかげです。

---

## 2.6 プログラム上の表現

複素数は C++ では `std::complex<double>` で扱います。本リポジトリでは

```cpp
// core/types.hpp
using complexd = std::complex<double>;
using complexf = std::complex<float>;
```

と定義し、DSP モジュール全体が `complexd` を標準サンプル型としています。
オイラーの公式は `std::polar` あるいは `std::exp` で書けます。

```cpp
#include <complex>
constexpr double kPi = 3.14159265358979323846;

// e^{j theta}
std::complex<double> e_jt = std::polar(1.0, theta);

// 等価な書き方
std::complex<double> e_jt2 = std::exp(std::complex<double>(0.0, theta));
```

FFT の内部では、回転因子 $`W_N^k = e^{-j 2\pi k / N}`$ をこの形で大量に計算します
(第4章)。

---

## 2.7 まとめ

- 複素数は **複素平面上のベクトル**で、掛け算は「長さの積 + 偏角の和(回転)」。
  指数表現はその極座標形式(§2.2)
- オイラーの公式 $`e^{j\theta} = \cos\theta + j\sin\theta`$ を使うと、
  $`\cos`$ と $`\sin`$ を $`e^{\pm j\theta}`$ の和差で表せる
- フーリエ級数は **複素係数 $`c_n`$ ひとつ** で書ける:
  $`f(x) = \sum_{n=-\infty}^{\infty} c_n e^{jn\omega_0 x}`$
- 係数は内積で取り出せる:
  $`c_n = \frac{1}{2L}\int f(x) e^{-jn\omega_0 x} dx`$
- 実関数なら $`c_{-n} = \overline{c_n}`$ という対称性がある
- 複素表現の利点は **計算の簡潔さ** と **回転として直感化できること**。
  レーダーの位相進行・IQ サンプルがこの形に乗る

次は、フーリエ級数の周期を **無限大** に飛ばすことで **フーリエ変換** を導きます。

---

[← 前: 01. フーリエ級数](01-fourier-series.md) ・ [次: 03. フーリエ変換 →](03-fourier-transform.md)
