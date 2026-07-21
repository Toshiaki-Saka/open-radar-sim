# 1. Deriving the Fourier Series

> Why can we say that "any function can be written as a sum of trigonometric functions"?
> Starting from that origin, we work our way up to actually computing Fourier coefficients.

---

## 1.1 Starting Point — the Series Fourier Discovered

In the early 19th century, while studying solutions to the heat equation, Joseph Fourier
discovered the following **trigonometric series**.

$$
\sum_{n=0}^{\infty} \frac{(-1)^n}{2n+1}\cos\negthinspace \big((2n+1)x\big) \thickspace =\thickspace \begin{cases} \dfrac{\pi}{4} & |x| < \dfrac{\pi}{2}  \cr 0                & x = \pm\dfrac{\pi}{2}  \cr -\dfrac{\pi}{4}  & \dfrac{\pi}{2} < |x| < \pi \end{cases}
$$

Term by term, the left-hand side is a sum of oscillating trigonometric functions, yet when
summed it becomes a **constant value that does not depend on x** (a square wave). Fourier
was strongly intrigued by this fact, and in his 1822 book *The Analytical Theory of Heat* he
claimed that "any function can be written as a trigonometric series."

Even a **discontinuous function** such as a square wave can be represented by a trigonometric
series. This discovery was the very first step on the path that leads to today's Fourier
analysis, discrete Fourier transform, FFT, and radar signal processing.

---

## 1.2 Why Study the Fourier Series

The FFT that a radar uses to measure range and velocity, traced back to its roots, leads all
the way to the **Fourier series**.

```
   Fourier series ──→ complex Fourier series ──→ Fourier transform ──→ discrete Fourier transform ──→ FFT
      (this chapter)        (Chapter 2)             (Chapter 3)            (Chapter 4)              (Chapter 4)
```

If you skip this and only memorize the FFT, you will lack the **criteria for judgment** that
radar implementation demands—questions like "what is a window function," "why is the bin width
what it is," and "why does zero-padding not improve angular resolution."

---

## 1.3 Solving Differential Equations by Series Expansion

Before the Fourier series, let us look at a more elementary example: **solving a differential
equation with a power series**. This serves directly as a template for the method used to solve
Fourier series.

### Simple Harmonic Motion of a Mass on a Spring

When an object of mass $`m`$ is attached to a spring of spring constant $`k`$, its position $`x(t)`$
satisfies

$$
m\thinspace \frac{d^2 x}{dt^2} = -k x \quad\Longleftrightarrow\quad \frac{d^2 x}{dt^2} = -\omega^2 x, \qquad \omega^2 = \frac{k}{m}
$$

To "solve" this means to find the explicit form of $`x(t)`$.

### Assume the Solution Is a Power Series

We assume that the solution can be written as a power series in time $`t`$.

$$
x(t) \thickspace =\thickspace  \sum_{n=0}^{\infty} a_n t^n \thickspace =\thickspace  a_0 + a_1 t + a_2 t^2 + a_3 t^3 + \cdots
$$

Differentiating this twice gives

$$
\frac{d^2 x}{dt^2} \thickspace =\thickspace  \sum_{n=2}^{\infty} n(n-1)\thinspace a_n\thinspace t^{n-2} \thickspace =\thickspace  \sum_{n=0}^{\infty} (n+2)(n+1)\thinspace a_{n+2}\thinspace t^{n}
$$

Substituting into the equation of motion $`\ddot x = -\omega^2 x`$ and comparing the coefficients
of $`t^n`$ on both sides yields

$$
(n+2)(n+1)\thinspace a_{n+2} \thickspace =\thickspace  -\omega^2\thinspace a_n \quad\Longrightarrow\quad a_{n+2} \thickspace =\thickspace  -\frac{\omega^2}{(n+2)(n+1)}\thinspace a_n
$$

From this **recurrence relation**, once we specify the initial conditions $`a_0 = x(0)`$ and
$`a_1 = \dot x(0)/1`$, all of the $`a_n`$ are determined. For example, if $`a_0 = 1, a_1 = 0`$ then

$$
a_2 = -\frac{\omega^2}{2!}, \quad a_4 = +\frac{\omega^4}{4!}, \quad a_6 = -\frac{\omega^6}{6!}, \quad\cdots
$$

Lining these up, this is exactly the **Taylor expansion of $`\cos(\omega t)`$**:

$$
x(t) \thickspace =\thickspace  1 - \frac{(\omega t)^2}{2!} + \frac{(\omega t)^4}{4!} - \cdots \thickspace =\thickspace  \cos(\omega t)
$$

> **Key point**: Assume the form of the solution to be a "superposition of some suitable family
> of functions," derive a recurrence relation for the coefficients, and solve—this is the
> standard method for solving a differential equation by series expansion. The Fourier series
> works on the same principle; it simply uses **sines and cosines** as that "suitable family of
> functions."

---

## 1.4 Definition of the Fourier Series

We assume that a function $`f(x)`$ of period $`2\pi`$ can be represented by the following
**Fourier series**.

$$
\boxed{\thickspace f(x) \thickspace =\thickspace  \frac{a_0}{2} + \sum_{n=1}^{\infty}\Big[\thinspace a_n\cos(n x) + b_n\sin(n x)\thinspace \Big] \thickspace }
$$

$`a_n`$ and $`b_n`$ are called the **Fourier coefficients**. How to determine them is covered in the
next section.

### The More General Case of Period $`2L`$

If the period is $`2L`$ (with fundamental angular unit $`\omega_0 = \pi/L`$), then

$$
f(x) \thickspace =\thickspace  \frac{a_0}{2} + \sum_{n=1}^{\infty}\Big[\thinspace a_n\cos(n\omega_0 x) + b_n\sin(n\omega_0 x)\thinspace \Big]
$$

The idea of "superposing sines and cosines at $`n`$ times the frequency" remains unchanged.

---

## 1.5 Orthogonality — the Key to Extracting Fourier Coefficients

To find the Fourier coefficients, we use an important property of trigonometric functions:
**orthogonality**.

$$
\int_{-\pi}^{\pi} \cos(mx)\cos(nx)\thinspace dx \thickspace =\thickspace \begin{cases} \pi & m = n \neq 0  \cr 2\pi & m = n = 0  \cr 0   & m \neq n \end{cases}
$$

$$
\int_{-\pi}^{\pi} \sin(mx)\sin(nx)\thinspace dx \thickspace =\thickspace \begin{cases} \pi & m = n \neq 0  \cr 0   & \text{otherwise} \end{cases}
$$

$$
\int_{-\pi}^{\pi} \cos(mx)\sin(nx)\thinspace dx \thickspace =\thickspace  0 \quad (\forall m, n)
$$

In short, **multiplying sines and cosines of different frequencies together and integrating over
one period gives zero**. A nonzero result remains only when you multiply a function of a given
frequency by itself and integrate.

This has the same structure as "the inner product of different axes in a vector space is zero,"
and indeed the modern view of Fourier analysis is to regard $`\cos(nx)`$ and $`\sin(nx)`$ as the
**basis of an infinite-dimensional vector space**.

### Extracting the Coefficient $`a_n`$

Multiply both sides of the Fourier series for $`f(x)`$ by $`\cos(mx)`$ and integrate from $`-\pi`$ to
$`\pi`$.

$$
\int_{-\pi}^{\pi} f(x)\cos(mx)\thinspace dx = \frac{a_0}{2}\int_{-\pi}^{\pi}\cos(mx)\thinspace dx + \sum_{n=1}^{\infty}\left[ a_n \int_{-\pi}^{\pi}\cos(nx)\cos(mx)\thinspace dx + b_n \int_{-\pi}^{\pi}\sin(nx)\cos(mx)\thinspace dx \right]
$$

By orthogonality, every term on the right-hand side vanishes **except the $`n = m`$ term**.
For $`m \geq 1`$,

$$
\int_{-\pi}^{\pi} f(x)\cos(mx)\thinspace dx \thickspace =\thickspace  a_m \cdot \pi \quad\Longrightarrow\quad a_m \thickspace =\thickspace  \frac{1}{\pi}\int_{-\pi}^{\pi} f(x)\cos(mx)\thinspace dx
$$

By the same procedure (multiplying both sides by $`\sin(mx)`$ and integrating), $`b_m`$ is obtained
as well.

$$
\boxed{\thickspace \begin{aligned} a_n &= \frac{1}{\pi}\int_{-\pi}^{\pi} f(x)\cos(nx)\thinspace dx \quad (n \geq 0) \cr b_n &= \frac{1}{\pi}\int_{-\pi}^{\pi} f(x)\sin(nx)\thinspace dx \quad (n \geq 1) \end{aligned} \thickspace }
$$

These are the **core formulas** of the Fourier series.

---

## 1.6 Example — the Square Wave

Let us actually expand the square wave introduced at the beginning. On the interval
$`(-\pi, \pi]`$,

$$
f(x) \thickspace =\thickspace \begin{cases} +1 & 0 < x < \pi  \cr -1 & -\pi < x < 0 \end{cases}
$$

Since this is an **odd function**, the coefficients $`a_n`$ of the $`\cos`$ components are all 0. The
$`b_n`$ are

$$
b_n = \frac{1}{\pi}\int_{-\pi}^{\pi} f(x)\sin(nx)\thinspace dx = \frac{2}{\pi}\int_{0}^{\pi}\sin(nx)\thinspace dx = \frac{2}{\pi}\left[-\frac{\cos(nx)}{n}\right]_0^\pi = \frac{2}{n\pi}\big(1 - \cos(n\pi)\big)
$$

$`\cos(n\pi)`$ equals $`-1`$ when $`n`$ is odd and $`+1`$ when $`n`$ is even. Therefore

$$
b_n \thickspace =\thickspace \begin{cases} \dfrac{4}{n\pi} & n \text{ odd}  \cr 0               & n \text{ even} \end{cases}
$$

In the end the square wave can be written as

$$
f(x) \thickspace =\thickspace  \frac{4}{\pi}\left[ \sin x + \frac{\sin 3x}{3} + \frac{\sin 5x}{5} + \frac{\sin 7x}{7} + \cdots \right]
$$

### How the Partial Sums Approximate It

Taking only the first term gives a single sine wave; taking up to the third term already brings
it fairly close to a square shape; and at the 20th term it becomes a quite sharp square wave.

```
 N=1                   N=5                    N=20
   _                  _-_-_                  ___________
  / \                /     \                /           \
 /   \              /       \              /             \
─────────────  → ───────────────────  → ──────────────────────
 \   /              \       /              \             /
  \_/                \_-_-_/                \___________/
```

At this point, near the discontinuities (the rising/falling edges of the square wave), there
remains a **ghost-like bump** that never disappears no matter how many terms you add. This is
called the **Gibbs phenomenon**, and in the radar world it shares the same origin as the
"sidelobes that appear beside a strong reflection." Think of it as the prehistory of the story
(in Chapter 4) of suppressing sidelobes with a **window function**.

---

## 1.7 Any Waveform Can Be Expressed as a Sum of Trigonometric Functions — Sawtooth and Square Waves

The square wave is not special in any way. **Any periodic waveform, whatever its shape, can be
represented as a superposition of $`\cos(n\omega_0 t)`$ and $`\sin(n\omega_0 t)`$ (a Fourier
series)**. Here, working in time $`t`$ with period $`T`$ (fundamental angular frequency
$`\omega_0 = 2\pi/T`$), we actually expand two waveforms—the **sawtooth wave** and the **square
wave**—and watch them converge to the original waveform as we increase the number of terms $`N`$.

### 1.7.1 The Sawtooth Wave

Consider a sawtooth wave that increases linearly on the interval
$`-\tfrac{T}{2} \le t \le \tfrac{T}{2}`$.

$$
f(t) \thickspace =\thickspace  \frac{2}{T}\thinspace t \qquad \left(-\frac{T}{2} \le t \le \frac{T}{2}\right)
$$

Since this is an **odd function**, the cosine components vanish ($`a_n = 0`$) and only the sine
components remain. Computing $`b_n`$ by integration by parts (the derivation follows the same
procedure as §1.5):

$$
b_n \thickspace =\thickspace  \frac{2}{T}\int_{-T/2}^{T/2} \frac{2}{T}\thinspace t\thinspace \sin\frac{2\pi n t}{T}\thinspace dt \thickspace =\thickspace  -\frac{2}{\pi n}(-1)^{n} \thickspace =\thickspace  \frac{2}{\pi n}(-1)^{n+1}
$$

The Fourier series is therefore

$$
\boxed{\thickspace f(t) \thickspace =\thickspace  \sum_{n=1}^{N} \frac{2}{\pi n}(-1)^{n+1}\thinspace \sin\negthinspace \left(\frac{2\pi n t}{T}\right) \thickspace }
$$

If you actually plot this in Excel while varying $`N`$, then the more terms you add, the more the
**linear slope + sharp falling edge** is reproduced.

![Fourier series of a sawtooth wave: partial sums for N=5 and N=20](assets/fourier-sawtooth-convergence.png)

> Figure 1-1: Approximation of a sawtooth wave by its Fourier series. Left: $`N=5`$; right:
> $`N=20`$. The thin overlaid curves are the sine waves of each order, and the thick composite
> wave is the partial sum. The larger $`N`$ is, the closer it approaches the sawtooth wave.

### 1.7.2 The Square Wave

The square wave obtained in §1.6 leads to the same conclusion when rewritten in terms of time
$`t`$ and period $`T`$.

$$
f(t) \thickspace =\thickspace \begin{cases} +1 & 0 \le t \le \tfrac{T}{2}  \cr -1 & -\tfrac{T}{2} \le t \le 0 \end{cases}
$$

Since it is an odd function, $`a_n = 0`$ and $`b_n = \dfrac{2}{\pi n}\big(1-(-1)^n\big)`$, so the
even orders vanish and only the **odd orders** remain. Writing $`2n-1`$ for the odd order:

$$
\boxed{\thickspace f(t) \thickspace =\thickspace  \frac{4}{\pi}\sum_{n=1}^{N} \frac{1}{2n-1}\thinspace \sin\negthinspace \left(\frac{2\pi (2n-1) t}{T}\right) \thickspace }
$$

This is the same as the §1.6 expression
$`\frac{4}{\pi}\big[\sin x + \tfrac{\sin 3x}{3} + \tfrac{\sin 5x}{5}+\cdots\big]`$ rewritten in
terms of period $`T`$. Likewise, increasing $`N`$ brings it closer to a square wave, but the Gibbs
phenomenon's bumps remain at the corners of the rising/falling edges (§1.6).

![Fourier series of a square wave: partial sums for N=5 and N=20](assets/fourier-square-convergence.png)

> Figure 1-2: Approximation of a square wave by its Fourier series. Left: $`N=5`$; right: $`N=20`$.
> The larger $`N`$ is, the closer the flat parts approach a sharp square wave, but the small
> protrusions remaining at the corners of the discontinuities are the Gibbs phenomenon.

### 1.7.3 Generalizing from Here

For both the sawtooth wave and the square wave, all we did was **"use orthogonality to extract
$`a_n, b_n`$ and superpose sines and cosines"**, and this does not depend on the type of waveform.
In other words:

- **Any periodic waveform** (even one containing discontinuities) can be expressed as a sum of
  trigonometric functions
- The **weights of the required frequency components** are $`a_n, b_n`$, and the Fourier
  coefficient integrals are what extract them
- This very view of "waveform → set of frequency components" is the prototype of the idea of
  "decomposing a signal by frequency" that appears in the Fourier transform of Chapter 3, the
  DFT/FFT of Chapter 4, and the Range/Doppler FFT of radar.

---

## 1.8 Summary

- A periodic function can be represented as an **infinite sum** of $`\cos(nx)`$ and $`\sin(nx)`$:
  $`f(x) = a_0/2 + \sum (a_n\cos nx + b_n\sin nx)`$
- The coefficients can be extracted by integration using the **orthogonality of trigonometric
  functions**
- The integral formula for obtaining the coefficients is the heart of the idea of "later
  decomposing a function into its frequency components"
- The expansion works regardless of the type of waveform—**sawtooth, square, etc.**—and the
  more terms $`N`$ you add, the more it converges to the original waveform (§1.7)
- This connects to the **Fourier transform** of Chapter 3 onward and the **DFT/FFT** of
  Chapter 4

Next, by re-expressing the same story using complex numbers, we will see that the calculations
become dramatically more concise.

---

[← Back: docs_en/README.md](../README.md) | [Next: 02. Complex Fourier Series →](02-complex-fourier.md)
