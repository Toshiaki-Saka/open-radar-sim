# 3. The Fourier Transform

> When you push the period $`2L`$ to infinity, the Fourier series becomes the Fourier transform.
> Here, "discrete coefficients" turn into a "continuous spectrum."

---

## 3.1 Motivation — We Also Want to Handle Non-Periodic Signals

The Fourier series up through Chapter 2 presupposed that a function repeats with period $`2L`$.
Real-world signals, however (radar echoes, speech, an image's scan lines, and so on), are not
necessarily periodic.

So we **push the period $`2L`$ to infinity and extend the theory so that it applies to non-periodic
signals as well**. This is the idea of the Fourier transform.

---

## 3.2 Pushing the Period to Infinity

Let us restate the complex Fourier series from Chapter 2.

$$
f(x) = \sum_{n=-\infty}^{\infty} c_n\thinspace  e^{j n \omega_0 x}, \qquad c_n = \frac{1}{2L}\int_{-L}^{L} f(x)\thinspace  e^{-j n \omega_0 x}\thinspace  dx
$$

Here $`\omega_0 = \pi/L`$ is the **spacing between adjacent frequency components**. As $`L`$ grows,
$`\omega_0`$ becomes smaller, and the frequency components become gradually **denser**.

Taking the limit $`L \to \infty`$, we get $`\omega_0 \to 0`$, and the discrete quantity $`n\omega_0`$
turns into a **continuous variable $`\omega`$**. The sum is replaced by an integral.

### The Formal Rewrite

Since $`\omega_0 = \pi/L`$, if we set $`\Delta\omega := \omega_0`$, then

$$
f(x) = \sum_{n=-\infty}^{\infty} \underbrace{\frac{1}{2L}\int_{-L}^{L} f(\xi)\thinspace  e^{-j n \omega_0 \xi}\thinspace  d\xi}_{c_n}\thinspace  e^{j n \omega_0 x} = \sum_{n=-\infty}^{\infty} \frac{\Delta\omega}{2\pi}\left[\int_{-L}^{L} f(\xi)\thinspace  e^{-j n \omega_0 \xi}\thinspace  d\xi\right] e^{j n \omega_0 x}
$$

As $`L \to \infty`$, we have $`\Delta\omega \to 0`$ and $`n\omega_0 \to \omega`$, and the sum becomes an
integral over $`\omega`$:

$$
f(x) \thickspace \to\thickspace  \frac{1}{2\pi}\int_{-\infty}^{\infty} \underbrace{\left[\int_{-\infty}^{\infty} f(\xi)\thinspace  e^{-j \omega \xi}\thinspace  d\xi\right]}_{=: F(\omega)} e^{j\omega x}\thinspace  d\omega
$$

The quantity enclosed in the inner square brackets is called the **Fourier transform
$`F(\omega)`$**.

### Aside: the "Three Things" That $`L \to \infty`$ Does Simultaneously

The rewrite above proceeded smoothly, but in the limit $`L \to \infty`$ (period $`T \to \infty`$),
**three leaps** are happening at once. Looking at them separately here makes the connection from
series to transform click into place.

**① The discrete angular frequency $`\omega_n`$ transforms into the continuous variable $`\omega`$**

The frequencies of a Fourier series can only take the **discrete values** $`\omega_n = 2\pi n / T`$,
and the spacing between adjacent ones is
$`\Delta\omega = \omega_{n+1} - \omega_n = 2\pi/T`$. Making $`T`$ large gives $`\Delta\omega \to 0`$, so
the discrete points pack together into a continuous variable $`\omega`$.

![As T grows, the spectral-line spacing Δω=2π/T of the frequency spectrum packs together](assets/ft-limit-spectral-lines.png)

> Figure 3-1: The larger $`T`$ becomes, the more the spectral-line spacing $`\Delta\omega=2\pi/T`$
> shrinks, so the discrete spectrum approaches a continuous spectrum.

**② The $`\sum`$ (discrete sum) transforms into a $`\int`$ (continuous integral) — it is really a Riemann sum**

Since we can write $`\dfrac{1}{T} = \dfrac{\Delta\omega}{2\pi}`$, the series sum has the form
$`\sum_n g(\omega_n)\thinspace \Delta\omega`$. This is exactly a **Riemann sum that adds up strips of width
$`\Delta\omega`$**, and in the limit $`\Delta\omega \to 0`$ it becomes an integral.

$$
\sum_{n=-\infty}^{\infty} g(\omega_n)\thinspace \Delta\omega \thickspace \xrightarrow{\thickspace \Delta\omega \to 0\thickspace }\thickspace \int_{-\infty}^{\infty} g(\omega)\thinspace d\omega
$$

![The discrete sum (sum of strips) becomes a continuous integral in the limit](assets/ft-limit-riemann-sum.png)

> Figure 3-2: Left = the discrete sum for finite $`T`$ (strips of width $`\Delta\omega`$); right =
> the integral in the limit. $`\sum(\Delta\omega/2\pi) \to (1/2\pi)\int d\omega`$ is the limit of a
> Riemann sum (= the definition of the integral).

**③ The interval of integration $`[-T/2,\ T/2]`$ widens to $`(-\infty,\ \infty)`$**

The Fourier series integrates "a function of period $`T`$" over one period $`[-T/2, T/2]`$. As $`T`$ is
stretched, the "copy of the next period" moves farther away, and in the limit it becomes an
isolated **one-shot signal (a non-periodic function)**. At this point the interval of integration
also automatically widens to the whole real line $`(-\infty,\infty)`$.

![As T→∞, the periodic copies separate and it becomes an isolated single pulse](assets/ft-limit-period-extends.png)

> Figure 3-3: Stretching $`T`$ separates the copies ($`T=6 \to 14 \to \infty`$), and finally it
> becomes a non-periodic single pulse. The integration window $`[-T/2,T/2]`$ is also extended to
> $`(-\infty,\infty)`$.

$$
\int_{-T/2}^{T/2} f(\tau)\thinspace e^{-j\omega\tau}\thinspace d\tau \thickspace \xrightarrow{\thickspace T \to \infty\thickspace }\thickspace \int_{-\infty}^{\infty} f(\tau)\thinspace e^{-j\omega\tau}\thinspace d\tau \thickspace =\thickspace  F(\omega)
$$

> **Summary**: "$`T \to \infty`$" is the **limiting operation that does these three things at
> once**: ① the discrete frequency points become continuous, ② the sum transforms into an
> integral by way of a Riemann sum, and ③ the interval of integration in time widens to the whole
> real line.

---

## 3.3 Definition of the Fourier Transform

$$
\boxed{\thickspace F(\omega) \thickspace =\thickspace  \int_{-\infty}^{\infty} f(t)\thinspace  e^{-j\omega t}\thinspace  dt \thickspace } \quad\text{(Fourier transform)}
$$

$$
\boxed{\thickspace f(t) \thickspace =\thickspace  \frac{1}{2\pi}\int_{-\infty}^{\infty} F(\omega)\thinspace  e^{j\omega t}\thinspace  d\omega \thickspace } \quad\text{(inverse Fourier transform)}
$$

(We have changed the variable from $`x`$ to $`t`$ with time in mind, since radar usually deals with
time signals.)

Here $`\omega`$ is the **angular frequency** [rad/s]. It is related to ordinary frequency $`f`$ [Hz]
by $`\omega = 2\pi f`$, and the definition taking $`f`$ as the variable (the symmetric form) is also
often used.

$$
F(f) = \int_{-\infty}^{\infty} g(t)\thinspace  e^{-j 2\pi f t}\thinspace  dt, \qquad g(t) = \int_{-\infty}^{\infty} F(f)\thinspace  e^{+j 2\pi f t}\thinspace  df
$$

This document mainly uses the angular-frequency version, supplying factors of $`2\pi`$ as needed.

---

## 3.4 The Physical Meaning of the Fourier Transform

$`F(\omega)`$ is a complex number expressing **"how much of the angular-frequency-$`\omega`$ component
is contained in the signal $`f(t)`$."**

- **Magnitude** $`|F(\omega)|`$ … the "strength" of that frequency's component
- **Argument** $`\arg F(\omega)`$ … the "phase" of that frequency's component

We can take the view that "a signal is decomposed into sine waves (complex exponentials) of
various frequencies." When a radar measures range, it takes the FFT of the received signal and
looks at the peak position of the beat frequency, and this corresponds exactly to looking at the
peak of this $`|F(\omega)|`$ (Chapter 5).

---

## 3.5 Important Examples of the Fourier Transform

### Example 1: A Single Sine Wave

The Fourier transform of $`f(t) = \cos(\omega_0 t)`$ becomes **two delta functions** standing at
$`\omega = \pm\omega_0`$.

$$
\mathcal{F}\lbrace \cos(\omega_0 t)\rbrace  = \pi\big[\delta(\omega - \omega_0) + \delta(\omega + \omega_0)\big]
$$

```
time domain               frequency domain
 f(t)                      |F(ω)|
  ∧∧∧∧∧                       |     |
  V V V V       FT →    ────┼─────┼────
                            -ω₀    +ω₀
```

This is the basis for the intuition that "**the Fourier transform of a sine wave stands as a peak
at its frequency**." When radar says "the peak position of the beat frequency = range," it is
implicitly using this fact.

### Example 2: A Rectangular Pulse

If $`f(t)`$ is a rectangular pulse of width $`T`$ ($`1`$ for $`-T/2 \le t \le T/2`$, and $`0`$ otherwise),
then

$$
F(\omega) \thickspace =\thickspace  T \cdot \mathrm{sinc}\negthinspace \left(\frac{\omega T}{2\pi}\right), \qquad \mathrm{sinc}(x) := \frac{\sin(\pi x)}{\pi x}
$$

```
time domain        frequency domain
  ┌─────┐               ╱╲
  │     │     FT →     ╱  ╲╱╲   ╱╲╱╲
──┘     └──         ──╱────╲╱──╲╱──── 
   T                       sinc
```

**When you cut out a signal over a finite observation time, its frequency spectrum acquires a
sinc-shaped spread.** This is the single most important fact that connects to the "window
function" of Chapter 4 and the "sidelobes" of Chapter 5. The reason that, in a radar
implementation, **lengthening the chirp improves range resolution** is that the width of this
sinc shrinks.

### Example 3: A Gaussian Function

The Fourier transform of a Gaussian function $`f(t) = e^{-t^2/2\sigma^2}`$ is **again a Gaussian
function**. The widths of the spreads are in a reciprocal relationship: $`\sigma`$ and $`1/\sigma`$.
**A signal that is narrow in time is wide in frequency, and a signal that is wide in time is
narrow in frequency**—this "uncertainty principle" is directly tied to the radar design decision
of "raising resolution with a short pulse ↔ taking a wide bandwidth."

---

## 3.6 Key Properties of the Fourier Transform

Let us establish four properties that come up frequently in radar signal processing.

### Linearity

$$
\mathcal{F}\lbrace a f(t) + b g(t)\rbrace  = a F(\omega) + b G(\omega)
$$

A signal in which multiple reflections are mixed becomes the sum of the spectra of the individual
reflections. This is the principle that justifies the FMCW IQ synthesis of Chapter 6—"summing all
the reflections together."

### Time Shift

$$
\mathcal{F}\lbrace f(t - t_0)\rbrace  = e^{-j\omega t_0}\thinspace  F(\omega)
$$

A time delay corresponds to **only the phase changing in the frequency domain**. In FMCW, the
mechanism by which the round-trip delay to the target $`\tau = 2R/c`$ appears as a beat frequency
$`f_\text{beat}`$ after dechirping ultimately comes down to this (Chapter 6).

### Frequency Shift

$$
\mathcal{F}\lbrace e^{j\omega_0 t}\thinspace  f(t)\rbrace  = F(\omega - \omega_0)
$$

Multiplying a time signal by a complex exponential translates the entire spectrum. This is the
mathematical substance of **shifting frequency by mixing (multiplication)**.

### Differentiation

$$
\mathcal{F}\negthinspace \left\lbrace \frac{df}{dt}\right\rbrace  = j\omega\thinspace  F(\omega)
$$

Time differentiation becomes **multiplication by $`j\omega`$** in the frequency domain. It is thanks
to this property that a differential equation turns into "just an algebraic equation" in the
frequency domain.

---

## 3.7 Summary

- Pushing the period of the Fourier series to infinity turns the discrete coefficients into a
  continuous $`F(\omega)`$: this is the **Fourier transform**
- $`F(\omega)`$ is "the strength and phase of the angular-frequency-$`\omega`$ component contained in
  the signal $`f(t)`$"
- Sine wave → delta function, rectangle → sinc, Gaussian → Gaussian—these are the representative
  correspondences
- Linearity, time shift, frequency shift, and differentiation are the four properties that show
  up again and again in radar implementation
- The flow of "finite-time observation = cutting out with a rectangle → sinc-shaped spread →
  sidelobes" is the root of radar design's **resolution vs. dynamic range**

Next, toward implementation, we replace the integral with a **discrete sum** and arrive at the
FFT.

---

[← Previous: 02. Complex Fourier Series](02-complex-fourier.md) | [Next: 04. DFT and FFT →](04-dft-and-fft.md)
