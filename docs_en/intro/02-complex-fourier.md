# 2. The Complex Fourier Series

> Why go to the trouble of bringing in complex numbers?
> The answer: because the calculations become dramatically simpler, and it opens the road to the
> Fourier transform all at once.

---

## 2.1 Motivation — the Formula from Chapter 1 Is "Heavy"

The Fourier series obtained in Chapter 1 was

$$
f(x) \thickspace =\thickspace  \frac{a_0}{2} + \sum_{n=1}^{\infty}\Big[\thinspace a_n\cos(nx) + b_n\sin(nx)\thinspace \Big]
$$

The fact that "$`\cos`$ and $`\sin`$ appear separately, and there are two families of coefficients,
$`a_n`$ and $`b_n`$" is quietly cumbersome. From the next section on, we consolidate this into a
**single complex exponential**. As a result:

- Only one family of coefficients
- Differentiation and integration become "multiplication by a constant"
- The extension to the Fourier transform follows naturally (Chapter 3)

The reason radar signal processing deals with IQ samples (complex samples) also has its source
here.

---

## 2.2 Complex Numbers and the Complex Plane — Coordinates, Rotation, and Polar Form

Before getting into Euler's formula, let us establish, starting from the topic of coordinates,
**why representing things with complex numbers makes rotation and frequency easy to handle**.
This forms the foundation for intuitively understanding Chapter 6's "the phase advances with each
chirp" and "the phase advances with each antenna."

### Cartesian and Polar Coordinates

There are two conventions for representing a point $`A`$ on a plane.

- **Cartesian coordinates** $`(x, y)`$ … specify the position by horizontal and vertical lengths
- **Polar coordinates** $`(r, \theta)`$ … specify it by the distance $`r`$ from the origin (the
  **radius**) and the angle $`\theta`$ (the **argument**)

The two convert into each other by the following formulas.

$$
x = r\cos\theta, \quad y = r\sin\theta, \qquad r = \sqrt{x^2 + y^2}, \quad \tan\theta = \frac{y}{x}
$$

![Cartesian and polar coordinates of the point A=(1,1) (r=√2, θ=π/4)](assets/complex-plane-coordinates.png)

> Figure 2-1: The point $`A=(1,1)`$ can be expressed as $`(1,1)`$ in Cartesian coordinates and as
> $`(r,\theta)=(\sqrt{2},\thinspace \pi/4)`$ in polar coordinates.

### Rotating Coordinates — the Rotation Matrix

In Cartesian coordinates, rotating a point $`(x,y)`$ about the origin by an angle $`\phi`$ gives the
new point

$$
\begin{pmatrix} x'  \cr  y' \end{pmatrix} = \underbrace{\begin{pmatrix} \cos\phi & -\sin\phi  \cr  \sin\phi & \cos\phi \end{pmatrix}}_{\text{rotation matrix}} \begin{pmatrix} x  \cr  y \end{pmatrix}
$$

which is written as a **matrix multiplication**. In polar coordinates, on the other hand,
rotation is just adding to the argument:

$$
(r,\ \theta) \thickspace \longrightarrow\thickspace  (r,\ \theta + \phi)
$$

- **Advantage of Cartesian form**: the point and its coordinates $`(x,y)`$ are in one-to-one
  correspondence
- **Advantage of polar form**: rotation reduces to "adding to the argument," making the
  computation overwhelmingly easier

"We want to handle rotation as addition"—this motivation leads to complex numbers and the
exponential function ($`e^{j\theta}`$).

### Complex Numbers and Their Mapping onto the Complex Plane

A **complex number** $`z = x + jy`$ is a number built from a real number $`x`$ and the imaginary unit
$`j`$ ($`j^2=-1`$). If we associate it with the point $`(x,y)`$ on the **complex plane** (horizontal
axis = real axis, vertical axis = imaginary axis), then a planar vector can be treated directly
as a single number. Applying polar coordinates, we can write

$$
z = x + jy = r\cos\theta + j\thinspace r\sin\theta = r\thinspace (\cos\theta + j\sin\theta)
$$

Note that the **complex conjugate** $`\bar z = x - jy`$ (flipping the sign of the imaginary part)
satisfies $`z\bar z = x^2 + y^2 = r^2`$, which is used to extract the **length of the vector**
using only real numbers.

### Why Does "Multiplication = Rotation" Hold for Complex Numbers?

When you multiply two complex numbers, the **lengths multiply and the angles add**. If
$`z_1 = r_1(\cos\theta_1 + j\sin\theta_1)`$ and $`z_2 = r_2(\cos\theta_2 + j\sin\theta_2)`$, then from
the addition theorems,

$$
z_1 z_2 = r_1 r_2\big(\cos(\theta_1+\theta_2) + j\sin(\theta_1+\theta_2)\big)
$$

In other words, "multiplying complex numbers = rotation (adding the arguments) + scaling." This
is precisely the polar-coordinate rotation we saw above. The most concise expression of this
"multiply to rotate" is **Euler's formula** $`e^{j\theta} = \cos\theta + j\sin\theta`$ of the next
section. **Representing complex numbers with the exponential function is the polar form on the
complex plane.**

---

## 2.3 Euler's Formula

Everything starts here.

$$
\boxed{\thickspace  e^{j\theta} \thickspace =\thickspace  \cos\theta + j\sin\theta \thickspace }
$$

Here $`j`$ is the imaginary unit ($`j^2 = -1`$). In electrical engineering, to distinguish it from
current $`i`$, it is conventional to use $`j`$ rather than $`i`$, and this document follows that
convention.

From Euler's formula, we can also express $`\cos`$ and $`\sin`$ the other way around:

$$
\cos\theta = \frac{e^{j\theta} + e^{-j\theta}}{2}, \qquad \sin\theta = \frac{e^{j\theta} - e^{-j\theta}}{2j}
$$

The idea of the next section is that substituting these into the Chapter 1 Fourier series should
consolidate everything into the form $`e^{j n x}`$.

### Picturing the Complex Plane

$`e^{j\theta}`$ represents the **unit circle on the complex plane**. As $`\theta`$ increases, the
point rotates counterclockwise and arrives at the position of angle $`\theta`$.

```
        Im (imaginary axis)
         ↑
         │   ● e^{jθ}
         │  /
         │ / θ
         │/
   ──────┼──────→ Re (real axis)
         │
```

$`e^{j\theta}`$ is a **vector of length 1 and angle $`\theta`$**. Multiplying by it corresponds to
**rotating that vector by $`\theta`$**. When FMCW radar is described as "the phase advances with
each chirp" or "advances with each antenna," this is precisely the rotation being referred to
(treated in detail in Chapter 6).

---

## 2.4 Rewriting as the Complex Fourier Series

We substitute Euler's formula into the Chapter 1 formula.

$$
\begin{aligned} a_n\cos(nx) + b_n\sin(nx) &= a_n \cdot \frac{e^{jnx}+e^{-jnx}}{2} + b_n \cdot \frac{e^{jnx}-e^{-jnx}}{2j}  \cr &= \underbrace{\frac{a_n - j b_n}{2}}_{=:\thinspace c_n}\thinspace  e^{jnx} + \underbrace{\frac{a_n + j b_n}{2}}_{=:\thinspace c_{-n}}\thinspace  e^{-jnx} \end{aligned}
$$

In other words, if we combine the coefficients $`a_n, b_n`$ into a single complex coefficient $`c_n`$
and **extend $`n`$ to the negative integers**, the whole series can be rewritten as follows.

$$
\boxed{\thickspace f(x) \thickspace =\thickspace  \sum_{n=-\infty}^{\infty} c_n\thinspace  e^{jnx} \thickspace }
$$

**The two families of $`\cos`$ and $`\sin`$ have been unified into the single family $`e^{jnx}`$.**

### Formula for the Complex Fourier Coefficients

Orthogonality also has a complex version. The inner product of $`e^{jnx}`$ and $`e^{jmx}`$ is

$$
\int_{-\pi}^{\pi} e^{jnx}\thinspace  \overline{e^{jmx}}\thinspace  dx = \int_{-\pi}^{\pi} e^{j(n-m)x}\thinspace  dx = \begin{cases} 2\pi & n = m  \cr 0   & n \neq m \end{cases}
$$

($`\overline{\thinspace \cdot\thinspace }`$ denotes the complex conjugate; $`\overline{e^{jmx}} = e^{-jmx}`$.)
Multiplying both sides by $`e^{-jmx}`$ and integrating extracts the coefficient $`c_m`$ directly.

$$
\boxed{\thickspace c_n \thickspace =\thickspace  \frac{1}{2\pi}\int_{-\pi}^{\pi} f(x)\thinspace  e^{-jnx}\thinspace  dx \thickspace }
$$

This is the **formula for the complex Fourier coefficients**. The two formulas we had in
Chapter 1 have been consolidated into one.

### Generalization to Period $`2L`$

Taking the period to be $`2L`$ and the fundamental angular frequency to be $`\omega_0 = \pi/L`$,

$$
f(x) = \sum_{n=-\infty}^{\infty} c_n\thinspace  e^{j n \omega_0 x}, \qquad c_n = \frac{1}{2L}\int_{-L}^{L} f(x)\thinspace  e^{-j n \omega_0 x}\thinspace  dx
$$

This is the final form of the **complex Fourier series**.

### Worked Example — Complex Fourier Coefficients of the Sawtooth and Square Waves

Let us now compute, using complex coefficients $`c_n`$, the two waveforms we expanded in the real
form ($`a_n, b_n`$) in §1.7 of Chapter 1. **The result returns to the same sine series as in
§1.7**, confirming that the complex representation is consistent with the real form (period $`T`$,
fundamental angular frequency $`\omega_0 = 2\pi/T`$).

**Sawtooth wave** $`f(t) = \dfrac{2}{T}t`$ ($`-\tfrac{T}{2}\le t\le \tfrac{T}{2}`$).
Computing $`c_n`$ by integration by parts (the second term vanishes since $`\sin\pi n = 0`$):

$$
c_n = \frac{1}{T}\int_{-T/2}^{T/2}\frac{2}{T}t\thinspace e^{-j n \omega_0 t}\thinspace dt = -\frac{1}{j\pi n}\cos\pi n = \frac{(-1)^{n+1}}{j\pi n}
$$

Adding together the $`n`$ and $`-n`$ terms and using $`e^{j\alpha}-e^{-j\alpha} = 2j\sin\alpha`$, the
complex exponentials return cleanly to a sine:

$$
f(t) = \sum_{n=-\infty}^{\infty}\frac{(-1)^{n+1}}{j\pi n}e^{j n\omega_0 t} = \sum_{n=1}^{\infty}\frac{2}{\pi n}(-1)^{n+1}\sin\negthinspace \left(\frac{2\pi n t}{T}\right)
$$

This matches the result of §1.7.1.

**Square wave** $`f(t) = +1\thinspace (0\le t\le \tfrac{T}{2}),\ -1\thinspace (-\tfrac{T}{2}\le t\le 0)`$.

$$
c_n = \frac{1}{T}\left(\int_{-T/2}^{0}(-1)e^{-j n\omega_0 t}dt + \int_{0}^{T/2}e^{-j n\omega_0 t}dt\right) = -\frac{1}{j\pi n}\big(\cos\pi n - 1\big) = \begin{cases} \dfrac{2}{j\pi n} & n\ \text{odd}  \cr 0 & n\ \text{even} \end{cases}
$$

Combining $`\pm n`$ in the same way gives a sine series in which only the odd orders remain:

$$
f(t) = \sum_{n=-\infty}^{\infty}\frac{2}{j\pi n}e^{j n\omega_0 t} = \frac{4}{\pi}\sum_{n=1}^{\infty}\frac{1}{2n-1}\sin\negthinspace \left(\frac{2\pi (2n-1) t}{T}\right)
$$

This matches the result of §1.7.2 (and §1.6). **Whether in the real form or the complex form, the
resulting series is the same**—the complex Fourier series is "an alternative representation that
makes the computation more concise," not a new approximation. The way it converges (approaching
the original waveform as $`N`$ increases) is exactly as shown in the plots of §1.7.

---

## 2.5 The Symmetry in the Case of a Real Function

When $`f(x)`$ is a **real-valued function**, the $`c_n`$ possess an important symmetry.

$$
c_{-n} = \overline{c_n}
$$

(a complex-conjugate relationship). This is immediately apparent from comparing the formulas that
built $`c_n`$ from the original $`a_n, b_n`$:

$$
c_n = \frac{a_n - j b_n}{2}, \qquad c_{-n} = \frac{a_n + j b_n}{2}
$$

In other words, the spectrum of a real signal (the collection of complex Fourier coefficients) is
**symmetrically complex-conjugate between the positive and negative frequencies**. The property
that appears in later chapters—"for the DFT of a real signal, it is enough to look up to $`N/2`$
points"—is also thanks to this symmetry.

---

## 2.6 Representation in a Program

Complex numbers are handled in C++ with `std::complex<double>`. In this repository we define

```cpp
// core/types.hpp
using complexd = std::complex<double>;
using complexf = std::complex<float>;
```

and the entire DSP module uses `complexd` as its standard sample type. Euler's formula can be
written with `std::polar` or `std::exp`.

```cpp
#include <complex>
constexpr double kPi = 3.14159265358979323846;

// e^{j theta}
std::complex<double> e_jt = std::polar(1.0, theta);

// Equivalent way to write it
std::complex<double> e_jt2 = std::exp(std::complex<double>(0.0, theta));
```

Inside the FFT, the twiddle factor $`W_N^k = e^{-j 2\pi k / N}`$ is computed in this form in large
quantities (Chapter 4).

---

## 2.7 Summary

- A complex number is a **vector on the complex plane**, and multiplication is "the product of
  lengths + the sum of arguments (rotation)." The exponential representation is its polar form
  (§2.2)
- Using Euler's formula $`e^{j\theta} = \cos\theta + j\sin\theta`$, $`\cos`$ and $`\sin`$ can be
  expressed as sums and differences of $`e^{\pm j\theta}`$
- The Fourier series can be written with a **single complex coefficient $`c_n`$**:
  $`f(x) = \sum_{n=-\infty}^{\infty} c_n e^{jn\omega_0 x}`$
- The coefficients can be extracted by an inner product:
  $`c_n = \frac{1}{2L}\int f(x) e^{-jn\omega_0 x} dx`$
- For a real function there is the symmetry $`c_{-n} = \overline{c_n}`$
- The advantages of the complex representation are its **computational conciseness** and the fact
  that it can be **intuited as rotation**. The phase advance and IQ samples of radar ride on this
  form

Next, by pushing the period of the Fourier series to **infinity**, we derive the **Fourier
transform**.

---

[← Previous: 01. Fourier Series](01-fourier-series.md) | [Next: 03. Fourier Transform →](03-fourier-transform.md)
