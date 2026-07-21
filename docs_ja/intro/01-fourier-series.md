# 1. フーリエ級数の導出

> なぜ「あらゆる関数は三角関数の和で書ける」と言えるのか。
> その出発点から、フーリエ係数を実際に計算できるところまで進みます。

---

## 1.1 出発点 — フーリエが見つけた級数

19世紀初め、ジョセフ・フーリエは熱方程式の解を求める研究のなかで、次のような
**三角級数**を発見しました。

$$
\sum_{n=0}^{\infty} \frac{(-1)^n}{2n+1}\cos\negthinspace \big((2n+1)x\big) \thickspace =\thickspace \begin{cases} \dfrac{\pi}{4} & |x| < \dfrac{\pi}{2}  \cr 0                & x = \pm\dfrac{\pi}{2}  \cr -\dfrac{\pi}{4}  & \dfrac{\pi}{2} < |x| < \pi \end{cases}
$$

左辺は項ごとに見れば波打つ三角関数の和ですが、合計すると **x に依らない一定値**
(矩形波)になっています。フーリエはこの事実に強い興味を抱き、1822 年の著書
『熱の解析的理論』で「あらゆる関数は三角級数で書ける」と主張しました。

矩形波のような **不連続な関数** ですら三角級数で表せる。この発見が、現在の
フーリエ解析・離散フーリエ変換・FFT・レーダー信号処理に至る道筋の最初の一歩
です。

---

## 1.2 なぜフーリエ級数を学ぶのか

レーダーが距離や速度を測るときに使う FFT は、根っこをたどると **フーリエ級数**
にたどり着きます。

```
   フーリエ級数 ──→ 複素フーリエ級数 ──→ フーリエ変換 ──→ 離散フーリエ変換 ──→ FFT
        (本章)         (第2章)            (第3章)            (第4章)         (第4章)
```

ここを飛ばして FFT だけを覚えると、「窓関数とは何か」「ビン幅はなぜそうなるか」
「ゼロ詰めはなぜ角度分解能を上げないのか」といったレーダー実装の **判断軸** が
持てません。

---

## 1.3 級数展開で微分方程式を解く

フーリエ級数の前に、もっと素朴な **べき級数で微分方程式を解く例** を見ます。
これがそのままフーリエ級数の解法のひな型になります。

### バネと質点の単振動

質量 $`m`$ の物体がバネ定数 $`k`$ のバネにつながれているとき、位置 $`x(t)`$ は

$$
m\thinspace \frac{d^2 x}{dt^2} = -k x \quad\Longleftrightarrow\quad \frac{d^2 x}{dt^2} = -\omega^2 x, \qquad \omega^2 = \frac{k}{m}
$$

を満たします。これを「解く」とは、$`x(t)`$ の具体形を見つけることです。

### 解をべき級数と仮定する

解は時間 $`t`$ のべき級数で書けると仮定します。

$$
x(t) \thickspace =\thickspace  \sum_{n=0}^{\infty} a_n t^n \thickspace =\thickspace  a_0 + a_1 t + a_2 t^2 + a_3 t^3 + \cdots
$$

これを2回微分すると

$$
\frac{d^2 x}{dt^2} \thickspace =\thickspace  \sum_{n=2}^{\infty} n(n-1)\thinspace a_n\thinspace t^{n-2} \thickspace =\thickspace  \sum_{n=0}^{\infty} (n+2)(n+1)\thinspace a_{n+2}\thinspace t^{n}
$$

運動方程式 $`\ddot x = -\omega^2 x`$ に代入し、$`t^n`$ の係数を両辺で比較すると

$$
(n+2)(n+1)\thinspace a_{n+2} \thickspace =\thickspace  -\omega^2\thinspace a_n \quad\Longrightarrow\quad a_{n+2} \thickspace =\thickspace  -\frac{\omega^2}{(n+2)(n+1)}\thinspace a_n
$$

この **漸化式** から、初期条件 $`a_0 = x(0)`$, $`a_1 = \dot x(0)/1`$ を与えれば
すべての $`a_n`$ が決まります。例えば $`a_0 = 1, a_1 = 0`$ なら

$$
a_2 = -\frac{\omega^2}{2!}, \quad a_4 = +\frac{\omega^4}{4!}, \quad a_6 = -\frac{\omega^6}{6!}, \quad\cdots
$$

並べてみるとこれは **$`\cos(\omega t)`$ のテイラー展開そのもの** です:

$$
x(t) \thickspace =\thickspace  1 - \frac{(\omega t)^2}{2!} + \frac{(\omega t)^4}{4!} - \cdots \thickspace =\thickspace  \cos(\omega t)
$$

> **要点**: 解の形を「適当な関数列の重ね合わせ」と仮定し、係数の漸化式を出して
> 解く——これが級数展開を使った微分方程式の標準的な解法です。フーリエ級数も
> 原理は同じで、「適当な関数列」として **正弦・余弦** を使うだけです。

---

## 1.4 フーリエ級数の定義

周期 $`2\pi`$ の関数 $`f(x)`$ は、次の **フーリエ級数** で表されると仮定します。

$$
\boxed{\thickspace f(x) \thickspace =\thickspace  \frac{a_0}{2} + \sum_{n=1}^{\infty}\Big[\thinspace a_n\cos(n x) + b_n\sin(n x)\thinspace \Big] \thickspace }
$$

$`a_n`$, $`b_n`$ を **フーリエ係数** と呼びます。決め方は次節。

### より一般の周期 $`2L`$ の場合

周期が $`2L`$(角周波数の基本単位 $`\omega_0 = \pi/L`$)なら

$$
f(x) \thickspace =\thickspace  \frac{a_0}{2} + \sum_{n=1}^{\infty}\Big[\thinspace a_n\cos(n\omega_0 x) + b_n\sin(n\omega_0 x)\thinspace \Big]
$$

「$`n`$ 倍の周波数の正弦・余弦を重ね合わせる」という発想は変わりません。

---

## 1.5 直交性 — フーリエ係数を取り出す鍵

フーリエ係数を求めるには、三角関数の **直交性** という重要な性質を使います。

$$
\int_{-\pi}^{\pi} \cos(mx)\cos(nx)\thinspace dx \thickspace =\thickspace \begin{cases} \pi & m = n \neq 0  \cr 2\pi & m = n = 0  \cr 0   & m \neq n \end{cases}
$$

$$
\int_{-\pi}^{\pi} \sin(mx)\sin(nx)\thinspace dx \thickspace =\thickspace \begin{cases} \pi & m = n \neq 0  \cr 0   & \text{それ以外} \end{cases}
$$

$$
\int_{-\pi}^{\pi} \cos(mx)\sin(nx)\thinspace dx \thickspace =\thickspace  0 \quad (\forall m, n)
$$

要するに、**異なる周波数の正弦・余弦どうしを掛けて 1 周期積分するとゼロになる**。
同じ周波数の自分自身どうしを掛けて積分したときだけ非ゼロが残る、ということです。

これは「ベクトル空間で異なる軸どうしの内積がゼロ」というのと同じ構造で、実際
$`\cos(nx), \sin(nx)`$ を **無限次元のベクトル空間の基底** と見るのがフーリエ
解析の現代的な見方です。

### 係数 $`a_n`$ を取り出す

$`f(x)`$ のフーリエ級数の両辺に $`\cos(mx)`$ を掛けて、$`-\pi`$ から $`\pi`$ まで
積分します。

$$
\int_{-\pi}^{\pi} f(x)\cos(mx)\thinspace dx = \frac{a_0}{2}\int_{-\pi}^{\pi}\cos(mx)\thinspace dx + \sum_{n=1}^{\infty}\left[ a_n \int_{-\pi}^{\pi}\cos(nx)\cos(mx)\thinspace dx + b_n \int_{-\pi}^{\pi}\sin(nx)\cos(mx)\thinspace dx \right]
$$

直交性により、右辺の項は **$`n = m`$ の項を除いてすべてゼロ** になります。
$`m \geq 1`$ なら

$$
\int_{-\pi}^{\pi} f(x)\cos(mx)\thinspace dx \thickspace =\thickspace  a_m \cdot \pi \quad\Longrightarrow\quad a_m \thickspace =\thickspace  \frac{1}{\pi}\int_{-\pi}^{\pi} f(x)\cos(mx)\thinspace dx
$$

同じ手順で(両辺に $`\sin(mx)`$ を掛けて積分すれば)$`b_m`$ も求まります。

$$
\boxed{\thickspace \begin{aligned} a_n &= \frac{1}{\pi}\int_{-\pi}^{\pi} f(x)\cos(nx)\thinspace dx \quad (n \geq 0) \cr b_n &= \frac{1}{\pi}\int_{-\pi}^{\pi} f(x)\sin(nx)\thinspace dx \quad (n \geq 1) \end{aligned} \thickspace }
$$

これがフーリエ級数の **核心の公式** です。

---

## 1.6 例 — 矩形波

冒頭で挙げた矩形波を実際に展開してみます。区間 $`(-\pi, \pi]`$ で

$$
f(x) \thickspace =\thickspace \begin{cases} +1 & 0 < x < \pi  \cr -1 & -\pi < x < 0 \end{cases}
$$

これは **奇関数** なので、$`\cos`$ 成分の係数 $`a_n`$ はすべて 0 になります。$`b_n`$ は

$$
b_n = \frac{1}{\pi}\int_{-\pi}^{\pi} f(x)\sin(nx)\thinspace dx = \frac{2}{\pi}\int_{0}^{\pi}\sin(nx)\thinspace dx = \frac{2}{\pi}\left[-\frac{\cos(nx)}{n}\right]_0^\pi = \frac{2}{n\pi}\big(1 - \cos(n\pi)\big)
$$

$`\cos(n\pi)`$ は $`n`$ が奇数なら $`-1`$、偶数なら $`+1`$。したがって

$$
b_n \thickspace =\thickspace \begin{cases} \dfrac{4}{n\pi} & n \text{ が奇数}  \cr 0               & n \text{ が偶数} \end{cases}
$$

最終的に矩形波は

$$
f(x) \thickspace =\thickspace  \frac{4}{\pi}\left[ \sin x + \frac{\sin 3x}{3} + \frac{\sin 5x}{5} + \frac{\sin 7x}{7} + \cdots \right]
$$

と書けます。

### 部分和で近似する様子

第 1 項目だけ取ると正弦波 1 本、3 項目まで取るとだいぶ矩形に近づき、20 項目では
かなりシャープな矩形になります。

```
 N=1                   N=5                    N=20
   _                  _-_-_                  ___________
  / \                /     \                /           \
 /   \              /       \              /             \
─────────────  → ───────────────────  → ──────────────────────
 \   /              \       /              \             /
  \_/                \_-_-_/                \___________/
```

このとき、不連続点(矩形の立ち上がり/立ち下がり)の付近にはどう増やしても
消えない **ゴーストのような盛り上がり** が残ります。これを **ギブス現象** と呼び、
レーダーの世界では「強い反射の脇に出るサイドローブ」と同じ起源を持つ現象です。
**窓関数**でサイドローブを抑えるという話(第4章)の前史と思ってください。

---

## 1.7 どんな波形も三角関数の和で表せる — のこぎり波と矩形波

矩形波だけが特別なわけではありません。**周期波形であれば、どんな形でも
$`\cos(n\omega_0 t),\ \sin(n\omega_0 t)`$ の重ね合わせ(フーリエ級数)で表せます**。
ここでは時間 $`t`$・周期 $`T`$(基本角周波数 $`\omega_0 = 2\pi/T`$)で、**のこぎり波** と
**矩形波** の 2 つを実際に展開し、項数 $`N`$ を増やすと元の波形に収束していく
様子を見ます。

### 1.7.1 のこぎり波

区間 $`-\tfrac{T}{2} \le t \le \tfrac{T}{2}`$ で直線的に増える、のこぎり波を考えます。

$$
f(t) \thickspace =\thickspace  \frac{2}{T}\thinspace t \qquad \left(-\frac{T}{2} \le t \le \frac{T}{2}\right)
$$

これは **奇関数** なので余弦成分は消え($`a_n = 0`$)、正弦成分だけが残ります。
$`b_n`$ を部分積分で計算すると(導出は §1.5 と同じ手順):

$$
b_n \thickspace =\thickspace  \frac{2}{T}\int_{-T/2}^{T/2} \frac{2}{T}\thinspace t\thinspace \sin\frac{2\pi n t}{T}\thinspace dt \thickspace =\thickspace  -\frac{2}{\pi n}(-1)^{n} \thickspace =\thickspace  \frac{2}{\pi n}(-1)^{n+1}
$$

したがってフーリエ級数は

$$
\boxed{\thickspace f(t) \thickspace =\thickspace  \sum_{n=1}^{N} \frac{2}{\pi n}(-1)^{n+1}\thinspace \sin\negthinspace \left(\frac{2\pi n t}{T}\right) \thickspace }
$$

実際に Excel で $`N`$ を変えてプロットすると、項を足すほど **直線的な傾き + 鋭い
立ち下がり** が再現されていきます。

![のこぎり波のフーリエ級数:N=5 と N=20 の部分和](assets/fourier-sawtooth-convergence.png)

> 図 1-1: のこぎり波のフーリエ級数による近似。左 $`N=5`$、右 $`N=20`$。重なっている
> 細い曲線が各次数の正弦波、太く見える合成波が部分和。$`N`$ を増やすほど
> のこぎり波に近づく。

### 1.7.2 矩形波

§1.6 で求めた矩形波も、時間 $`t`$・周期 $`T`$ で書き直すと同じ結論になります。

$$
f(t) \thickspace =\thickspace \begin{cases} +1 & 0 \le t \le \tfrac{T}{2}  \cr -1 & -\tfrac{T}{2} \le t \le 0 \end{cases}
$$

奇関数なので $`a_n = 0`$、$`b_n = \dfrac{2}{\pi n}\big(1-(-1)^n\big)`$ となり、偶数次は
消えて **奇数次だけ** が残ります。$`2n-1`$ を奇数次として:

$$
\boxed{\thickspace f(t) \thickspace =\thickspace  \frac{4}{\pi}\sum_{n=1}^{N} \frac{1}{2n-1}\thinspace \sin\negthinspace \left(\frac{2\pi (2n-1) t}{T}\right) \thickspace }
$$

これは §1.6 の $`\frac{4}{\pi}\big[\sin x + \tfrac{\sin 3x}{3} + \tfrac{\sin 5x}{5}+\cdots\big]`$
を周期 $`T`$ で表したものと同じです。同じく $`N`$ を増やすと矩形に近づきますが、
立ち上がり/立ち下がりの角には **ギブス現象** の盛り上がりが残ります(§1.6)。

![矩形波のフーリエ級数:N=5 と N=20 の部分和](assets/fourier-square-convergence.png)

> 図 1-2: 矩形波のフーリエ級数による近似。左 $`N=5`$、右 $`N=20`$。$`N`$ を増やすほど
> 平坦部はシャープな矩形に近づくが、不連続点の角に残る小さな突起がギブス現象。

### 1.7.3 ここからの一般化

のこぎり波も矩形波も、やったことは **「直交性で $`a_n, b_n`$ を取り出し、正弦・余弦を
重ね合わせる」** だけで、波形の種類に依りません。つまり:

- **どんな周期波形も**(不連続を含んでいても)三角関数の和で表せる
- 必要な **周波数成分の重み** が $`a_n, b_n`$ であり、これを取り出すのがフーリエ係数の積分
- 「波形 → 周波数成分の集合」というこの見方こそ、第3章のフーリエ変換、第4章の
  DFT/FFT、そしてレーダーの Range/Doppler FFT で「信号を周波数で分解する」発想の
  原型です

---

## 1.8 まとめ

- 周期関数は $`\cos(nx), \sin(nx)`$ の **無限和** で表せる:
  $`f(x) = a_0/2 + \sum (a_n\cos nx + b_n\sin nx)`$
- 係数は **三角関数の直交性** を使って積分で取り出せる
- 係数を得る積分の式が「あとから関数の周波数成分を分解する」という発想の核
- **のこぎり波・矩形波** など波形の種類に依らず展開でき、項数 $`N`$ を増やすほど
  元波形に収束する(§1.7)
- これが第3章以降の **フーリエ変換**、第4章の **DFT/FFT** につながる

次は、複素数を使って同じ話を表現し直すことで、計算がぐっと簡潔になることを
見ていきます。

---

[← 戻る: docs/README.md](../README.md) ・ [次: 02. 複素フーリエ級数 →](02-complex-fourier.md)
