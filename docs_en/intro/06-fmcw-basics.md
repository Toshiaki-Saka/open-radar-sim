# 6. Basics of FMCW Radar

> Starting from a one-line equation for the chirp, we derive how to measure range, velocity, and angle.
> Here, what it actually means to "synthesize a signal wave (IQ)" becomes clear in equations.

---

## 6.1 Why FMCW

Radar schemes fall broadly into:

- **CW (Continuous Wave)** … simply emits a continuous wave. **Can measure velocity but not range**
- **Pulse** … transmits a short pulse and measures range from the round-trip time.
  **Can measure range, but velocity must be obtained separately**. Requires high power for a short time
- **FMCW (Frequency Modulated Continuous Wave)** … transmits a continuous wave with modulated
  frequency. **Can measure range and velocity simultaneously, at low power**

Automotive millimeter-wave radars (the class this repository targets) are almost all **FMCW**.

### Waveform patterns and their pros and cons

Organizing the representative transmit-waveform patterns together with their frequency ↔ time shapes
gives the following (CW = Continuous Wave, FM = Frequency Modulation).

![Frequency-time patterns of CW/FMCW/2CW/pulse/Fast FM (Up/Down Chirp)](assets/waveform-patterns.png)

> Figure 6-1: The main transmit-waveform patterns. Horizontal axis = time, vertical axis = frequency.
> **CW** is a constant frequency, **FMCW** is triangular (up/down) modulation, **2CW** is two CWs,
> **Pulse** is intermittent transmission, and **Fast FM (Up/Down Chirp)** is a sawtooth fast chirp.

| Radar scheme | Pros | Cons |
|------|------|------|
| **CW** | Simple device configuration, narrow occupied bandwidth | Range measurement impossible (velocity only) |
| **FMCW** | Range and velocity can be measured simultaneously, simple device configuration | Near-range measurement is difficult |
| **2CW** | Near-range measurement possible, narrow occupied bandwidth | Stationary objects cannot be measured |
| **Pulse** | Near-range measurement possible | Complex circuitry |
| **UWB-IR** | High range resolution, simple circuitry | A short pulse requires a fast sampling circuit |

> **Where this repository stands**: It adopts the **FMCW** in the table above, specifically the
> sawtooth **Fast FM (Up Chirp)** ("fast-chirp FMCW," which lines up multiple chirps and applies a
> two-stage FFT). Being able to measure range, velocity, and angle simultaneously at low power with a
> simple configuration is why it is mainstream in automotive. The chirp definition and beat signal from
> §6.2 onward assume this Fast FM (Up Chirp).

---

## 6.2 Definition of the Chirp

A single chirp is a **continuous wave whose frequency rises linearly** from a start frequency $`f_0`$ to
$`f_0 + B`$ over the chirp time $`T_c^\text{act}`$. The slope (rate of change) is

$$
\mu = \frac{B}{T_c^\text{act}}\ \ [\text{Hz/s}]
$$

```
frequency
  ↑          /          /          /
  │       /          /          /
f₀+B ─/────────  /────────  /─────────
  │  / 1st     /  2nd     /  3rd
f₀ /        /          /
  └──────────────────────────────→ time
       T_c^period   T_c^period
```

![Timing of the FMCW chirp train (sweep time, PRI, cycle time, sweep bandwidth)](assets/fmcw-chirp-train-timing.png)

> Figure 6-2: The timing relationships of the chirp train. **Sweep time** is the active sweep time of
> one chirp $`T_c^\text{act}`$, **PRI** (Pulse Repetition Interval) is the interval to the next chirp =
> the chirp period $`T_c^\text{period}`$, and **Sweep bandwidth** corresponds to the bandwidth $`B`$.
> **Cycle time** is the period of one frame (all chirps).

The instantaneous frequency at time $`t`$ is

$$
f(t) = f_0 + \mu\thinspace  t \quad (0 \le t \le T_c^\text{act})
$$

Integrating this into a phase, the transmitted chirp becomes

$$
s_\text{tx}(t) = A\thinspace \cos\negthinspace \left(2\pi f_0\thinspace  t + \pi \mu\thinspace  t^2\right)
$$

The $`\pi\mu t^2`$ term is the mathematical embodiment of "the frequency increasing linearly."

### Terminology

- **Chirp time $`T_c^\text{act}`$** (active chirp time) … the time during which the frequency is actually
  being ramped up
- **Chirp period $`T_c^\text{period}`$** … the interval until the next chirp begins
  (= idle time + reset time + $`T_c^\text{act}`$)
- **Slope $`\mu = B / T_c^\text{act}`$** … the rate of frequency change
- **Bandwidth $`B`$** … the span of frequency swept by the chirp
- **Wavelength $`\lambda = c / f_\text{center}`$** … the wavelength of the center frequency

In this repository, `signal::FmcwChirp` holds this parameter set
(`include/radarcore/signal/fmcw_chirp.hpp`).

---

## 6.3 The Received Echo and the Beat Signal

The echo returning from a target at range $`R`$ is a copy of the transmitted chirp delayed by the
**round-trip delay $`\tau = 2R/c`$**.

![The relationship between the chirp slope, beat signal, round-trip delay, and the beat signal's phase difference](assets/fmcw-beat-signal-derivation.png)

> Figure 6-3: The fundamentals of the beat-signal derivation. From left: (1) the transmitted chirp with
> slope $`S=B/T_\text{sweep}`$, (2) the beat frequency $`S\tau = S\cdot 2d/c`$ arising from the offset
> between the transmitted and received waves, (3) the round-trip propagation of the radio wave and its
> delay $`\tau = 2d/c`$, and (4) the phase difference $`2\pi f\tau`$ produced by the delay $`\tau`$. The
> equation derivation below corresponds to these four figures.

$$
s_\text{rx}(t) = A'\thinspace \cos\negthinspace \left(2\pi f_0 (t - \tau) + \pi \mu (t - \tau)^2\right)
$$

**Mixing** (multiplying) the transmitted and received signals and using a low-pass filter to remove the
high-frequency components gives

$$
s_\text{beat}(t) = A''\thinspace \cos\negthinspace \left(2\pi\thinspace  f_\text{beat}\thinspace  t + \phi_0\right)
$$

where the **beat frequency** is

$$
\boxed{\thickspace f_\text{beat} \thickspace =\thickspace  \underbrace{\frac{2\thinspace \mu\thinspace  R}{c}}_{\text{range term}\ (=\mu\tau)} \thickspace +\thickspace \underbrace{\frac{2 v}{\lambda}}_{\text{Doppler term}} \thickspace }
$$

In other words, "the beat frequency of a single chirp is the sum of a **range term** ($`\mu\tau = 2\mu R/c`$)
and a **Doppler term**." A single chirp can only give you this sum. To **separate range and velocity**,
you must line up multiple chirps and take a two-stage FFT. This is the basis for the "Range FFT →
Doppler FFT" that appeared in Chapter 5 (from §6.4 onward we distinguish this **range term** as
$`f_\text{beat}`$ and the **Doppler term** as $`f_\text{Doppler}`$).

---

## 6.4 The Three-Axis Phase for a Single Reflector

Once multiple antennas and multiple chirps are aligned, the received IQ sample
$`\text{IQ}[rx][c][s]`$ for a single point reflector (range $`R`$, velocity $`v`$, azimuth $`\theta`$,
amplitude $`A`$) becomes the **product of the following three phases**.

$$
\boxed{\thickspace \text{IQ}[rx][c][s] \thickspace =\thickspace A \cdot \exp\negthinspace \Big\lbrace \thinspace j\thinspace  2\pi\thinspace \big[\thinspace f_\text{beat} \cdot s\thinspace  T_s \thickspace +\thickspace f_\text{Doppler} \cdot c\thinspace  T_c^\text{period} \thickspace +\thickspace \tfrac{d}{\lambda}\sin\theta \cdot rx \thinspace \big]\thinspace \Big\rbrace  \thickspace }
$$

- $`f_\text{beat} = 2\mu R / c`$ … the frequency along the sample axis (**range → beat frequency**)
- $`f_\text{Doppler} = 2 v / \lambda`$ … the frequency along the chirp axis (**velocity → Doppler frequency**)
- $`\frac{d}{\lambda}\sin\theta`$ … the phase increment along the antenna axis (**angle → inter-antenna phase difference**)
- $`T_s`$ … the ADC sample period
- $`T_c^\text{period}`$ … the chirp period
- $`d`$ … the antenna element spacing (usually $`\lambda/2`$)

In short, **the IQ sample is the product of sinusoids along each of the three axes**. That is exactly
why taking an FFT along each axis lets you **separate range, velocity, and angle as distinct peaks**
(as we saw in Chapter 5).

### 6.4.1 Why the FFT along the chirp axis reveals velocity

In the equation above we put down the chirp-axis phase $`f_\text{Doppler}\cdot c\thinspace T_c^\text{period}`$ as
if handed from above, but here is how, tracing directly from the beat signal, this **"appears as a
single frequency when you take an FFT along the chirp axis."**

Write the beat signal of a single chirp with the range-derived frequency $`S\thinspace \tfrac{2d}{c}`$
($`S`$: slope, $`2d/c=\tau`$) and phase $`\phi`$:

$$
A\thinspace \sin\negthinspace \left(2\pi S\thinspace \tfrac{2d}{c}\thinspace t + \phi\right)
$$

When the target moves, $`\phi`$ **changes from chirp to chirp (along the chirp-index axis)**.
Expanding with the angle-addition formula:

$$
A\thinspace \sin\negthinspace \left(2\pi S\thinspace \tfrac{2d}{c}\thinspace t + \phi\right) = A\left[\thinspace \sin\negthinspace \left(2\pi S\thinspace \tfrac{2d}{c}\thinspace t\right)\cos\phi \thickspace +\thickspace  \cos\negthinspace \left(2\pi S\thinspace \tfrac{2d}{c}\thinspace t\right)\sin\phi\thinspace \right]
$$

Here, taking the **Range FFT (the sample = fast-time axis)** makes the $`\sin/\cos(2\pi S\tfrac{2d}{c}t)`$
part the range bin (the peak of the power spectrum), which can be regarded as **constant across all
chirps**. Meanwhile, the coefficients $`\cos\phi`$ and $`\sin\phi`$ are the **per-chirp Range-FFT
coefficients**. Because $`\phi`$ changes from chirp to chirp when the target moves, **viewed along the
chirp-index axis this carries a frequency component**.

![How targets with different velocities have their per-chirp phase advance by π/3 each, shifting the beat waveform](assets/doppler-fft-phase-per-chirp.png)

> Figure 6-4: Targets with different velocities ($`v_1, v_2, \dots`$) have different per-chirp phase
> advances, so the beat waveform shifts from chirp to chirp (an example advancing by $`\pi/3`$,
> $`2\pi/3`$, …).

For example, if the phase advances by 60° ($`\pi/3`$) per chirp, the real sum $`\cos\phi+\sin\phi`$ of the
Range-FFT coefficients is:

$$
\begin{aligned} \phi=0:\quad & AB\thinspace (\cos 0 + \sin 0) = AB  \cr \phi=\tfrac{\pi}{3}:\quad & AB\left(\cos\tfrac{\pi}{3} + \sin\tfrac{\pi}{3}\right) = 1.366\thinspace AB  \cr \phi=\tfrac{2\pi}{3}:\quad & AB\left(\cos\tfrac{2\pi}{3} + \sin\tfrac{2\pi}{3}\right) = 0.366\thinspace AB \end{aligned}
$$

These lie on a **single sinusoid over the chirp index**, $`\cos\phi+\sin\phi=\sqrt{2}\thinspace \sin\negthinspace \left(\phi+\tfrac{\pi}{4}\right)`$.
In other words, **taking a Doppler FFT makes it appear as a single frequency peak (= velocity)**.

Over the time of a single chirp (a tiny interval seen from the cycle time), the phase change can be
regarded as nearly constant, and it is **observed as a single frequency component along the chirp
axis**. This is the true nature of the $`f_\text{Doppler}\cdot c\thinspace T_c^\text{period}`$ term in §6.4, and the
reason the Doppler FFT of Chapter 5 can extract velocity.

> **Supplement (correspondence with complex IQ):** The above is an explanation with a real signal,
> where the coefficient becomes a real sinusoid $`\sqrt{2}\sin(\phi+\pi/4)`$. Because the actual pipeline
> handles **complex IQ**, the per-chirp coefficient becomes $`e^{j\phi}`$, i.e., a single complex
> exponential $`e^{\thinspace j\thinspace 2\pi f_\text{Doppler}\thinspace c\thinspace T_c^\text{period}}`$, and it is cleaner precisely because
> no ± frequency pair appears (consistent with the equation in §6.4).

---

## 6.5 What It Means to "Synthesize a Signal Wave"

When multiple reflectors are present at once, you simply **sum the equation above over all reflectors**.

$$
\text{IQ}[rx][c][s] \thickspace =\thickspace  \sum_{i=1}^{N_\text{tgt}} A_i \cdot \exp\negthinspace \Big\lbrace \thinspace j\thinspace  2\pi\thinspace \big[ f_\text{beat}^{(i)} s T_s + f_\text{Doppler}^{(i)} c T_c + \tfrac{d}{\lambda}\sin\theta_i \cdot rx \big]\thinspace \Big\rbrace  \thickspace +\thickspace  n[rx][c][s]
$$

Finally, adding **complex Gaussian noise** as $`n[\cdot]`$ produces an approximation of a real received
signal wave.

This is exactly the calculation that this repository's `signal::FmcwSynthesizer::synthesise()`
performs. In pseudocode:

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
// noise is added by a separate function:
// FmcwSynthesizer::add_white_noise(cube, sigma, seed);
```

This implementation is exposed as `FmcwSynthesizer` in
`include/radarcore/signal/multichannel.hpp`.

### The meaning of applying noise at the signal level

`add_white_noise(cube, sigma, seed)` adds **complex Gaussian noise** directly to the IQ samples.
Increasing SIGMA:

- raises the noise floor of the Range-Doppler map
- makes CFAR **more likely to pick up fluctuations of the noise floor as false detections**
- as a result, mixes **sporadic clutter** into the point cloud (this is the true nature of the
  "~640 sporadic points")

This is why we "apply noise at the signal level" rather than "placing points directly." It reproduces
clutter while preserving radar correctness.

---

## 6.6 Quick-Reference Table of the Main Performance Parameters

These are the meanings of the various parameters returned by the helper functions of
`signal::FmcwChirp`. In this repository's default configuration (that of `apps/cli_pipeline`):

| Item | Value | Meaning |
|------|----|----|
| Center frequency | 77.5 GHz | Standard automotive millimeter-wave band |
| Bandwidth $`B`$ | 1.0 GHz | Determines range resolution |
| Chirp time | 50 μs | Active sweep time |
| Chirp period | 60 μs | Includes idle |
| Number of samples | 512 | Within one chirp |
| Number of chirps | 128 | Within one frame |
| **Range resolution** | $`c/2B`$ = 0.15 m | |
| **Maximum range** | $`f_s c / (4\mu)`$ = 37.5 m | |
| **Velocity resolution** | $`\lambda/(2 N_c T_c)`$ = 0.252 m/s | |
| **Maximum velocity** | $`\lambda/(4 T_c)`$ ≈ ±16.1 m/s | |

These also appear on the `[setup]` line when `radar_pipeline_cli` starts up.

### 6.6.1 Correspondence between FFT peak location ↔ range/velocity (numerical example)

Let us make concrete "which Range-FFT / Doppler-FFT bin the peak must fall in for a given range and
velocity," using the default configuration above (number of samples $`N_s=512`$, number of chirps
$`N_c=128`$).

**From bin number to physical quantity (reading off)**

$$
R \thickspace =\thickspace  k_\text{range}\thinspace \cdot\thinspace \Delta R, \qquad \Delta R \thickspace =\thickspace  \frac{f_s}{N_s}\cdot\frac{c}{2\mu} \thickspace =\thickspace  \frac{R_\text{max}}{N_s/2} \thickspace \approx\thickspace  0.146\ \text{m/bin}
$$

$$
v \thickspace =\thickspace  m_\text{doppler}\thinspace \cdot\thinspace \Delta v, \qquad \Delta v \thickspace =\thickspace  \frac{\lambda}{2\thinspace N_c\thinspace T_c^\text{period}} \thickspace \approx\thickspace  0.252\ \text{m/s/bin}
$$

- $`k_\text{range}`$ … the Range-FFT bin number ($`0 \le k_\text{range} < N_s/2 = 256`$, the positive-frequency side)
- $`m_\text{doppler}`$ … the Doppler-FFT bin number. After `fftshift`, **the center is velocity 0**, and
  $`-N_c/2 \le m_\text{doppler} < N_c/2`$ (= $`-64 \dots +63`$). **Positive = approaching, negative = receding**
- $`\Delta R \approx 0.146`$ m is the bin spacing, almost identical to the theoretical resolution
  $`c/2B = 0.15`$ m (slightly smaller by the amount that $`N_s=512`$ exceeds $`f_s T_c^\text{act}=500`$)

**From physical quantity to bin number (back-calculation)**

$$
k_\text{range} = \mathrm{round}\negthinspace \Big(\frac{R}{R_\text{max}}\cdot\frac{N_s}{2}\Big), \qquad m_\text{doppler} = \mathrm{round}\negthinspace \Big(\frac{v}{\Delta v}\Big)
$$

**Example**: The beat frequency, Doppler frequency, and peak location for several reflectors:

| Reflector | $`f_\text{beat}=2\mu R/c`$ | $`k_\text{range}`$ | $`f_\text{Doppler}=2v/\lambda`$ | $`m_\text{doppler}`$ (after shift) | Read-back |
|--------|--------------------------|------------------|-------------------------------|------------------------------|----------|
| $`R=10`$ m, $`v=+5`$ m/s (approaching) | 1.33 MHz | 68 | +2.58 kHz | +20 | 9.95 m / +5.04 m/s |
| $`R=20`$ m, $`v=-3`$ m/s (receding) | 2.67 MHz | 137 | −1.55 kHz | −12 | 20.05 m / −3.02 m/s |
| $`R=30`$ m, $`v=0`$ (stationary) | 4.00 MHz | 205 | 0 Hz | 0 (center) | 30.01 m / 0 m/s |

> The beat frequency is quantized in Range-FFT bin steps of $`f_s/N_s \approx 19.5`$ kHz/bin, and the
> Doppler frequency in Doppler-FFT bin steps of $`1/(N_c T_c^\text{period}) \approx 130`$ Hz/bin. The
> slight deviation of the read-back values from the inputs is due to this **bin quantization**. If you
> actually place the above targets in `radar_pipeline_cli`, a peak appears at the corresponding bin
> $`(k_\text{range},\thinspace m_\text{doppler})`$ of the Range-Doppler map.

---

## 6.7 Time-Division Antenna Acquisition and Coherent Integration

So far we have looked at "what can be obtained from a single chirp." On real hardware there are
hardware-side constraints on **how multiple antennas and multiple chirps are acquired and fed to the
FFT** (this section is based on the acquisition model of slide 24 of the original presentation material).

### The number of samples is a power of two

Because the **FFT** is used to extract the frequency peak, the number of samples per chirp is taken to
be a **power of two** (in the numerical example below, 1024 samples = 1024 bins).

### Multiple antennas are time-divided per transmit/receive channel

When multiple antennas are implemented, reception is **time-divided per transmit-channel × receive-channel
pair** (e.g., Tx 2ch × Rx 2ch gives 4 combinations).

```
Tx/Rx pair:   (Tx1,Rx1) → (Tx1,Rx2) → (Tx2,Rx1) → (Tx2,Rx2)
within pair:  bin 1, bin 2, …, bin 1024,  [Dead Time]
```

Because the frequency is changed bin by bin, the **PLL settling time** is required as a hardware
constraint (a wait is inserted at each bin change).

### Coherent integration

In one transmit/receive, multiple pulses are sent and a **receive gate** is opened for each pulse.
Because the received power of a single reception is weak, it is **accumulated in a capacitor**, and AD
conversion is performed only after all pulses have been transmitted and received.

$$
\Rightarrow \textbf{coherent integration}
$$

Coherent integration means gaining SNR by summing multiple chirps (pulses) while preserving phase. In
this repository's pipeline, this integration is implicitly handled by the **Doppler FFT** (a coherent
sum along the chirp axis). The **non**-coherent integration across receive channels is done separately
by `RangeDopplerMap::integrate_rx()` (see Chapter 5 and the detection pipeline).

---

## 6.8 Numerical Exercise: Range and Velocity Specs of a 77 GHz Radar

We reproduce the exercise from slide 24 as-is. Note that these are **different parameters from the
quick-reference table in §6.6** (the material's exercise settings, not this repository's default values).

**Assumptions (77 GHz radar)**

| Symbol | Value |
|------|----|
| Start frequency $`f_0`$ | 76 GHz ($`76\times10^9`$) |
| Sweep bandwidth $`BW`$ | 1 GHz (from 76 GHz, $`10^9`$) |
| Sweep time $`T_\text{sweep}`$ | 40 μs ($`40\times10^{-6}`$) |
| Number of samples $`N`$ | 1024 |
| PRI | 50 μs ($`50\times10^{-6}`$) |
| Cycle time $`T_\text{cycle}`$ | 20 ms ($`20\times10^{-3}`$) |
| Speed of light $`c`$ | $`3\times10^8`$ m/s |

**1. Range resolution**

$$
\frac{c}{2\thinspace BW} = 0.15\ [\text{m}]
$$

**2. Range at which range aliasing occurs** (= maximum detection range derived from ADC/IF Nyquist)

$$
\text{range resolution} \times N = 0.15 \times 1024 = 153.6\ [\text{m}]
$$

**3. Doppler sampling frequency**

$$
\frac{1}{\text{PRI}} = 20000\ [\text{Hz}]
$$

**4. Measurable Doppler frequency**

$$
\Delta f = \frac{\text{Doppler sampling frequency}}{2} = 10000\ [\text{Hz}]
$$

**5. Measurable Doppler velocity**

$$
\Delta f = -\frac{2\thinspace \Delta v}{c}\thinspace f_0 \thickspace \thickspace \Rightarrow\thickspace \thickspace \Delta v = -\frac{c\thinspace \Delta f}{2 f_0} = -19.7\ [\text{m/s}] = -70.9\ [\text{km/h}]
$$

**6. Number of Doppler samples**

$$
\frac{\text{cycle time}}{\text{PRI}} = \frac{20\times10^{-3}}{50\times10^{-6}} = 400
$$

**7. Doppler velocity resolution**

$$
\frac{\text{Doppler range}}{\text{number of Doppler samples}} = \frac{19.7 \times 2}{400} = 0.10\ [\text{m/s}] = 0.35\ [\text{km/h}]
$$

> The reason "range resolution × N" gives the maximum detection range in Exercise 2 is that the IF
> Nyquist limit set by the ADC sample rate takes effect before the PRI-derived limit (the same point as
> the note in §5.2.1 and the "ADC limit ≠ PRF limit" at the end of slide 23).
>
> Note that the default table in §6.6.1 counts the **positive-frequency $`N_s/2`$ bins** and takes
> $`R_\text{max} = \Delta R \times (N_s/2)`$, whereas this exercise's "$`\times N`$" is the convention of
> counting **all $`N`$ bins**. Depending on which you adopt, $`R_\text{max}`$ differs by a factor of 2, so
> when comparing the two, align the counting method.

---

## 6.9 Summary

- FMCW is a scheme that continuously transmits a chirp with linearly modulated frequency
- The frequency of the beat signal obtained by transmit/receive mixing = **range term + Doppler term**
- The IQ sample of a single reflector is the **product of three-axis phases**: sample axis = range,
  chirp axis = velocity, antenna axis = angle
- To synthesize a signal wave is to **sum the IQ of all reflectors and add noise**
- Applying noise at the signal level mixes sporadic clutter into the post-CFAR point cloud

Next, we **bring together on a single page** the overall diagram of this repository's pipeline and its
correspondence to the code.

---

[← Previous: 05. FFT in Radar](05-fft-in-radar.md) | [Next: 07. Pipeline Overview →](07-pipeline-overview.md)
