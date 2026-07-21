# 4. The Discrete Fourier Transform and the FFT

> From the world of continuous integrals to the discrete world that computers can handle.
> Here the important radar-implementation terms **window function, sidelobes, and bin width** make
> their appearance.

---

## 4.1 Motivation — Computers Cannot Integrate

The Fourier transform of Chapter 3 was a **continuous integral**,

$$
F(\omega) = \int_{-\infty}^{\infty} f(t)\thinspace  e^{-j\omega t}\thinspace  dt
$$

But what a computer can handle is:

1. **Discrete samples** $`f[0], f[1], \ldots, f[N-1]`$ (the ADC output)
2. **A finite number of frequencies** $`F[0], F[1], \ldots, F[N-1]`$

We need to replace the integral with a **sum** and the infinite interval with a **finite
interval**.

---

## 4.2 The Discrete Fourier Transform (DFT)

For a complex sample sequence $`x[n]`$ of length $`N`$ (in time, $`n = 0,\ldots,N-1`$),

$$
\boxed{\thickspace X[k] \thickspace =\thickspace  \sum_{n=0}^{N-1} x[n]\thinspace  e^{-j 2\pi k n / N} \quad (k = 0, 1, \ldots, N-1) \thickspace }
$$

This is the **Discrete Fourier Transform (DFT)**. $`X[k]`$ is also a complex sequence of length
$`N`$, expressing the amplitude and phase of the $`k`$-th **frequency bin**.

The inverse transform is

$$
x[n] \thickspace =\thickspace  \frac{1}{N}\sum_{k=0}^{N-1} X[k]\thinspace  e^{+j 2\pi k n / N}
$$

### The Twiddle Factor

Setting $`W_N := e^{-j 2\pi / N}`$, the DFT can be written as

$$
X[k] = \sum_{n=0}^{N-1} x[n]\thinspace  W_N^{kn}
$$

$`W_N`$ is a **complex number that returns to $`1`$ when raised to the $`N`$-th power (an $`N`$-th root of
unity)**, and is called the **twiddle factor**.

---

## 4.3 The Physical Meaning of the Frequency Bins

Letting the sample interval be $`T_s`$ [s] and the number of samples be $`N`$,

- **Total observation time** … $`T = N T_s`$
- **Bin width (frequency resolution)** … $`\Delta f = 1/T = 1/(N T_s)`$
- **Maximum frequency (Nyquist)** … $`f_s / 2 = 1/(2 T_s)`$
- **The frequency corresponding to bin $`k`$** … $`f_k = k / (N T_s) = k \cdot \Delta f`$
  ($`0 \le k \le N/2`$ are the positive frequencies, and $`N/2 \le k \le N-1`$ are the aliased
  negative frequencies)

This is the basis for the **design knobs** of a radar implementation:

- **Lengthen the observation time** (increase $`N`$ / increase $`T_s`$) → **the bin width narrows** =
  resolution improves
- **Raise the sample rate** (shrink $`T_s`$) → **the upper limit of visible frequencies rises**
- Trying to do both **increases the computational load** …… such is the trade-off.

---

## 4.4 Periodicity and Boundaries — Leakage and Windows

The DFT assumes that **the input repeats with period $`N`$**. However, an actual signal (a portion
of a continuous sine wave cut out over a finite time) usually does not connect at its two ends.

```
the true signal:      when repeated with period N:
   ╱╲╱╲╱╲╱╲             ╱╲╱╲╱╲╱╲╲╱╲╱╲╱╲╱╲
                                       ↑ a gap here
```

This **gap** causes a sinc-shaped **spectral leakage** in the spectrum. It is the discrete version
of what we saw in Chapter 3: "the spectrum of a signal cut out with a rectangle spreads into a
sinc shape."

### Window Functions

To suppress the leakage, we multiply the input by a **window function** $`w[n]`$ that **falls
smoothly to 0 at both ends**.

$$
y[n] = x[n]\thinspace  w[n]
$$

Representative windows:

| Window | Peak sidelobe [dB] | Main-lobe width (bins) |
|----|-------------------------|----------------------|
| Rectangular (none) | -13 | 1.0 |
| Hann | -32 | 1.5 |
| Hamming | -43 | 1.5 |
| Blackman | -58 | 1.7 |
| Blackman-Harris | -92 | 2.0 |

**The more you lower the sidelobes, the wider the main lobe becomes**—this is the fundamental
trade-off. When you want to find a weak target near a strong reflection, you lower the sidelobes;
when you want to separate two closely spaced targets, you keep the main lobe narrow. That is the
judgment call.

In this repository, these four types are implemented in `dsp/window.hpp`.

---

## 4.5 The Fast Fourier Transform (FFT)

Computing the DFT directly requires $`N`$ multiply-accumulates for each of the $`N`$ outputs—that is,
a computational load of **$`O(N^2)`$**. For $`N = 4096`$, that is 16 million multiply-accumulates. For
radar processing, which wants to finish in under 10 ms per frame, this is an unrealistic amount.

The **Fast Fourier Transform (FFT)** is a collective name for algorithms that reduce this to
**$`O(N \log N)`$**. For $`N = 4096`$, this is $`4096 \times 12 \approx 50{,}000`$ operations—a
computation 300 times faster.

### 4.5.1 The Idea of the Cooley-Tukey Method (Radix 2)

The most commonly used FFT is the **Cooley-Tukey radix-2 algorithm**, which can be used when $`N`$
is a power of 2. The idea is:

1. Decompose a length-$`N`$ DFT into two length-$`N/2`$ DFTs: one over just the even-indexed samples
   and one over just the odd-indexed samples
2. Recombine those results using twiddle factors
3. Decompose each length-$`N/2`$ into length-$`N/4`$ × 2 in the same way …… repeating this recursively

In the end this results in a lineup of length-2 DFTs (which are just 2 add/subtract operations),
and the computation is done in $`\log_2 N`$ stages.

```
input (8 pts)  stage 1      stage 2      stage 3     output
 x[0] ─┐    ┌─────┐      ┌─────┐    ┌─────┐    X[0]
 x[4] ─┤    │     │      │     │    │     │    X[1]
 x[2] ─┤    │ N=2 │ ──→  │ N=4 │──→ │ N=8 │    X[2]
 x[6] ─┤    │ DFT │      │ DFT │    │ DFT │    X[3]
 x[1] ─┤    │ ×4  │      │ ×2  │    │ ×1  │    X[4]
 x[5] ─┤    │     │      │     │    │     │    X[5]
 x[3] ─┤    └─────┘      └─────┘    └─────┘    X[6]
 x[7] ─┘                                       X[7]
        ↑
   bit-reversed order
```

The trick is to first rearrange the input into **bit-reversed order**, after which the butterfly
operation (2-point DFT + twiddle factor) is repeated for $`\log_2 N`$ stages. Below, we follow this
decomposition step by step with diagrams.

### 4.5.2 Following the Decimation-in-Time (DIT) Derivation with Diagrams

First we rewrite the DFT using the twiddle factor $`W = e^{-j 2\pi / N}`$ (the same as $`W_N`$ in
§4.2). $`W`$ is a point on the unit circle, and for $`N = 8`$ it becomes $`W^0, W^1, \ldots, W^7`$,
which divide the circumference into 8 equal parts. The key to the decomposition that follows is
that diagonally opposite points are in a sign-reversal relationship $`W^{k + N/2} = -W^{k}`$ (e.g.,
$`W^4 = -W^0`$).

![The N=8 twiddle factors placed on the unit circle. W^{k+N/2} = -W^k](assets/fft-dit-twiddle-unit-circle.png)

> Figure 4-1: The twiddle factor $`W = e^{-j 2\pi / N}`$ and the unit circle ($`N = 8`$). The 8
> points $`W^0 \ldots W^7`$ are arranged at equal intervals, and diagonal points have their sign
> reversed ($`W^4 = -W^0`$, etc.). This symmetry produces the $`\times(-1)`$ of the butterfly.

Next we split $`X(k) = \sum_{n} x(n)\thinspace W^{nk}`$ into the **even indices $`n = 2r`$** and the **odd
indices $`n = 2r+1`$**:

$$
X(k) = \underbrace{\sum_{r=0}^{N/2-1} x_{2r}\thinspace  W^{2rk}}_{N/2\text{-point DFT of the even points}} \thickspace +\thickspace  W^{k} \underbrace{\sum_{r=0}^{N/2-1} x_{2r+1}\thinspace  W^{2rk}}_{N/2\text{-point DFT of the odd points}}
$$

In other words, **$`N`$-point DFT = ($`N/2`$-point DFT of the even points) $`+\ W^k \times`$ ($`N/2`$-point
DFT of the odd points)**. Using the sign reversal above, the front-half output $`X(k)`$ and the
back-half output $`X(k + N/2)`$ are obtained simultaneously with one pair of add/subtract operations
(a **butterfly**).

![Splitting an 8-point DFT into two 4-point DFTs of the even and odd points, combined by W^k and ×(-1) in a butterfly structure](assets/fft-dit-split-even-odd.png)

> Figure 4-2: The even/odd split (first stage). The 4-point DFT of $`x_0, x_2, x_4, x_6`$ and the
> 4-point DFT of $`x_1, x_3, x_5, x_7`$ are combined by butterflies of $`\times W^0 \ldots W^3`$ and
> $`\times(-1)`$ to obtain the 8-point DFT.

Applying the same split recursively to the $`N/2`$-point DFTs, and decomposing all the way down to
the **2-point DFT (addition and subtraction only)**, gives the overall structure in the figure
below. This is the **decimation-in-time (DIT) method**.

![An 8-point FFT fully decomposed into a 3-stage butterfly signal flow. The input is in bit-reversed order](assets/fft-dit-full-butterfly.png)

> Figure 4-3: The overall picture of an 8-point DIT-FFT. It consists of
> $`\log_2 8 = 3`$ stages of butterfly operations. One butterfly (red box) is a 2-point DFT
> (addition and subtraction) + a twiddle factor. The input $`x`$ is arranged in bit-reversed order
> $`(x_0, x_4, x_2, x_6, x_1, x_5, x_3, x_7)`$ (→ Figure 4-4).

### 4.5.3 Reordering by Bit Reversal and the Computational Load

In DIT, the input is rearranged into **bit-reversed order** before being fed in. You simply
express the index in binary and move it to the position with the bit order reversed.

![A table of input reordering by bit reversal, along with the reduction in computational load relative to the DFT and the software processing flow](assets/fft-bit-reversal-and-cost.png)

> Figure 4-4: (Top) Reordering by bit reversal (e.g., $`1 = 001_2 \to 100_2 = 4`$,
> $`3 = 011_2 \to 110_2 = 6`$). (Bottom) Computational load: against the DFT's $`N^2`$
> multiply-accumulates, the FFT is reduced to about **1/200** for $`N = 1024`$ and about
> **1/2300** for $`N = 16384`$. Software implementation flow: ① reorder the data sequence → ②
> build the twiddle-factor ($`\sin/\cos`$) table → ③ repeat the butterflies.

The reduction in computational load is a consequence of $`O(N^2) \to O(N \log N)`$, and it takes
greater effect the larger $`N`$ is (the same $`O(N\log N)`$ scaling as in the estimate at the start of
§4.5; the specific reduction ratio varies by a factor of roughly 2 depending on how you count the
multiply-accumulates—whether $`N\log_2 N`$ or $`\tfrac{N}{2}\log_2 N`$). The reason the implementation
comes in three stages—"① reorder → ② $`\sin/\cos`$ table → ③ butterflies"—is exactly the structure
in which this repository's `FFT` class caches the twiddle-factor table and the bit-reversal
permutation (§4.5.5).

### 4.5.4 The Decimation-in-Frequency (DIF) Method

Performing the same split **not on the input side but on the output (frequency) $`X_k`$ side** gives
the **decimation-in-frequency (DIF) method**. Whereas DIT is "bit-reverse the input → the output
is in natural order," DIF is "**the input is in natural order → the output is in bit-reversed
order**"—exactly the mirror image of each other.

![The DIF butterfly structure. The input is in natural order x0..x7, and the output is in bit-reversed order X0,X4,X2,X6,...](assets/fft-dif-butterfly.png)

> Figure 4-5: The decimation-in-frequency (DIF) method. The input $`x_0 \ldots x_7`$ is in natural
> order, and the output $`X_k`$ is arranged in bit-reversed order $`(X_0, X_4, X_2, X_6, \ldots)`$.
> The computational load is the same as DIT (Figure 4-3); the only difference is whether the
> reordering is done on the input side or the output side.

This repository's `dsp/fft.hpp` adopts **DIT**.

### 4.5.5 This Repository's Implementation

This repository's implementation is the `FFT` class in `dsp/fft.hpp`. Because it **caches the
twiddle-factor table and the bit-reversal permutation across calls of the same length $`N`$**, it is
especially fast for uses that "repeat the same-$`N`$ FFT many times," as in radar processing.

```cpp
// how to use dsp/fft.hpp
radarcore::dsp::FFT fft(/*N=*/512);
std::vector<radarcore::complexd> data = /* ... */;
fft.transform(data, radarcore::FftNorm::Backward);
// data[k] is the k-th bin after the DFT
```

---

## 4.6 The Sampling Theorem (Nyquist)

When discretizing a continuous signal $`f(t)`$ at a sample rate $`f_s`$ [Hz],

> **If the highest frequency contained in the signal is below $`f_s/2`$, the original signal can be
> perfectly reconstructed from the samples.**

This is **Shannon's sampling theorem** (the Nyquist theorem). Conversely, frequency components
exceeding $`f_s/2`$ cause **aliasing** (fold-over) and are erroneously observed as lower
frequencies.

In the radar world:

- For a range-direction FFT … the sample rate $`f_s`$ directly determines the **maximum range**
- For a Doppler-direction FFT … the reciprocal of the chirp period $`T_c`$ determines the **maximum
  velocity**

The details are covered in Chapter 6.

---

## 4.7 What Zero-Padding Is (and Is Not)

Appending $`N`$ zeros to the end of a length-$`N`$ sample sequence and taking a $`2N`$-point FFT is
called **zero-padding**.

Zero-padding does:

- **Make the spectral bin spacing finer** (you obtain $`2N`$ values)
- **Make the resulting graph easier to read** (it looks smoother)

Zero-padding does not:

- **Improve resolution.** Since the observation time $`T`$ is not lengthened, the true main-lobe
  width stays the same. Whether two adjacent targets can or cannot be separated is unchanged
  whether or not you zero-pad

A radar's range resolution is determined by the **bandwidth $`B`$**, and its angular resolution is
determined by the **array aperture**. Remember zero-padding as "just making things easier to
read." The reason we **zero-pad to 64 or 128 points in the angle estimation (Angle FFT)** (this
repository's `processing/angle_fft.cpp`) is for readability and fine angular interpolation, not
because it improves resolution.

---

## 4.8 Summary

- Replacing the integral of the continuous Fourier transform with a finite sum gives the **DFT**
- Computing the DFT in $`O(N\log N)`$ is the **FFT** (Cooley-Tukey radix-2 being the representative
  example)
- The **bin width** $`\Delta f = 1/(N T_s)`$ determines the **resolution**
- When the ends of the observation interval do not connect, **leakage** appears, so we multiply by
  a **window function** (Hann / Hamming / Blackman / Blackman-Harris) that falls to 0 at both ends
- **Half** the sample rate is the upper limit of the observable frequency (Nyquist)
- **Zero-padding** makes things easier to read but does not improve resolution

With this, the bridge between the theory of the Fourier transform and numerical computation is
complete. Next we apply this directly to **radar signal processing**.

---

[← Previous: 03. Fourier Transform](03-fourier-transform.md) | [Next: 05. Using the FFT in Radar →](05-fft-in-radar.md)
