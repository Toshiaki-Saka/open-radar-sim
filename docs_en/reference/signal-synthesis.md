# signal module — synthesis of the IQ signal waveform

`radarcore::signal` is the module responsible for synthesizing **"scene ground truth → received IQ signal waveform."** It sits at the **entrance** of the main pipeline.

For the theoretical background see the introduction's [06. FMCW Radar Basics](../intro/06-fmcw-basics.md), and for where it sits in the pipeline see [07. Pipeline Overview](../intro/07-pipeline-overview.md).

---

## 1. Role

The `signal` module assembles the received IQ signal waveform from analytic equations, "without running a physical simulation." Specifically, it provides the following.

| Type / function | Role |
|----------|------|
| `FmcwChirp` | Chirp parameters (center frequency, bandwidth, sample rate, number of chirps, number of samples) and helpers (wavelength, range resolution, maximum range, velocity resolution, maximum velocity) |
| `UlaConfig` | Receive-array configuration (number of channels, element spacing $`d/\lambda`$) |
| `TargetSpec` | The ground truth of a single point reflector (range, velocity, azimuth, RCS) |
| `IqCube` | A `[Nrx][Nchirp][Nsample]` complex IQ buffer |
| `FmcwSynthesizer::synthesise(targets)` | Expands a list of `TargetSpec` into an `IqCube` |
| `FmcwSynthesizer::add_white_noise(cube, σ, seed)` | Adds complex Gaussian noise to the IQ |

---

## 2. The synthesis equation

For a single reflector $`(R, v, \theta, A)`$, the received IQ sample is the product of three phases.

$$
\text{IQ}[rx][c][s] \thickspace =\thickspace  A \cdot \exp\negthinspace \Big\lbrace \thinspace j\thinspace  2\pi\thinspace \big[\thinspace \underbrace{\tfrac{2\mu R}{c} \cdot s\thinspace T_s}_{\text{Range}} \thickspace +\thickspace \underbrace{\tfrac{2 v}{\lambda} \cdot c\thinspace  T_c}_{\text{Doppler}} \thickspace +\thickspace \underbrace{\tfrac{d}{\lambda}\sin\theta \cdot rx}_{\text{Angle}} \thinspace \big]\thinspace \Big\rbrace 
$$

For multiple reflectors you simply sum these, then add complex Gaussian noise at the end. The full derivation is in [06. FMCW Basics](../intro/06-fmcw-basics.md) §6.4-6.5.

### 2.1 Amplitude and the radar equation (physical background)

The amplitude $`A`$ in the equation above is, in the code, `amp = std::sqrt(t.rcs_m2)` — that is, **$`A = \sqrt{\sigma}`$** (σ = RCS). This is a minimal model in which "a stronger reflector produces a larger received amplitude." The physics that actually determines received power in real hardware is properly described by the **radar equation (link budget)**.

The maximum detection range $`R_\text{max}`$ is given by the following (in linear form):

$$
R_\text{max}^4 \thickspace =\thickspace \frac{P_t\thinspace G_t\thinspace G_r\thinspace \lambda^2\thinspace \sigma\thinspace E_i(n)} {k\thinspace T_0\thinspace B_n\thinspace F_n\thinspace (S/N)\thinspace (4\pi)^3\thinspace L_t\thinspace L_r}
$$

Adding and subtracting each term in dB gives the **link budget** (logarithmic form):

$$
40\log R_\text{max} = P_t + G_t + G_r + 20\log\lambda + \sigma + E_i(n) + 204 - 10\log(B_n) - F_n - (S/N) - L_t - L_r - 33
$$

| Symbol | Meaning |
|------|------|
| $`P_t`$ | Transmit power |
| $`G_t,\ G_r`$ | Transmit / receive antenna gain |
| $`\lambda`$ | Wavelength |
| $`\sigma`$ | RCS (radar cross section) |
| $`E_i(n)`$ | Integration efficiency (the gain from coherent integration) |
| $`k,\ T_0`$ | Boltzmann constant, reference temperature |
| $`B_n`$ | Noise bandwidth |
| $`F_n`$ | Noise figure |
| $`S/N`$ | Required SNR ($`S`$ = signal power, $`N`$ = noise power) |
| $`L_t,\ L_r`$ | Path loss on the transmit / receive side |
| $`R_\text{max}`$ | Maximum detection range [m] |

> The constant $`204`$ in the logarithmic form corresponds to $`-10\log_{10}(k T_0)\approx 204`$ dB, and $`-33`$ corresponds to a term that lumps together $`(4\pi)^3`$ and the unit conversion (the reference values differ slightly from one source to another).

![Correspondence between the radar hardware configuration and each term of the radar equation](assets/radar-equation.png)

> Figure: the radar hardware configuration (top = transmit chain, bottom = receive chain), with each term of the radar equation / link budget mapped onto it. Transmit power $`P_t`$ is at the PA, antenna gains $`G_t/G_r`$ at the transmit and receive antennas, path losses $`L_t/L_r`$ at the antenna front ends, wavelength $`\lambda`$ at the STALO, noise figure $`F_n`$ at the LNA, noise bandwidth $`B_n`$ at the IF filter, required SNR ($`S/N`$) at the stage after the ADC, and integration efficiency $`E_i(n)`$ at the radar processor. On the target side, RCS $`\sigma`$, maximum detection range $`R_\text{max}`$, and reference temperature $`T_0`$ correspond. Every symbol matches the equations and tables above (source: the radar-hardware-configuration diagram in the presentation slides).

**Simplifications in this simulator**: `signal` models the received amplitude with only $`A=\sqrt{\sigma}`$ and **deliberately does not include** the other terms of the radar equation. Specifically:

- **No $`1/R^4`$ range attenuation** … amplitude does not change with distance (range is expressed by the beat frequency)
- **No antenna gain, path loss, or noise figure** … the gain/loss terms are ignored
- **Noise is range-independent** … `add_white_noise(cube, σ, seed)` adds uniform Gaussian noise, so the effective SNR is set by the noise σ rather than by range

This follows the library's policy of "providing an educational model that gives the ideal upper bound" (§5). Absolute RCS values, $`1/R^4`$ attenuation, and the evaluation of detection probability based on a link budget are out of scope; if you need them, extend the amplitude computation and the noise model in `synthesise`.

---

## 3. Main API

### `FmcwChirp`

```cpp
#include "radarcore/signal/fmcw_chirp.hpp"

radarcore::signal::FmcwChirp chirp;
chirp.f0_hz          = 77.0e9;
chirp.bandwidth_hz   = 1.0e9;
chirp.chirp_time_s   = 50e-6;
chirp.chirp_period_s = 60e-6;     // chirp period = active + idle
chirp.sample_rate_hz = 10e6;
chirp.num_chirps     = 128;
chirp.num_samples    = 512;

// helpers
chirp.slope_hz_per_s();          // µ = B / T_c^act
chirp.wavelength_m();            // λ = c / f_center
chirp.range_resolution_m();      // c / 2B
chirp.max_range_m();             // f_s * c / (4 * µ)
chirp.velocity_resolution_mps(); // λ / (2 * Nc * Tc)
chirp.max_velocity_mps();        // λ / (4 * Tc)
```

### `UlaConfig`

```cpp
radarcore::signal::UlaConfig ula;
ula.num_rx                 = 4;
ula.element_spacing_lambda = 0.5;   // 0.5λ covers ±90° without aliasing
```

### `TargetSpec` + `synthesise`

```cpp
std::vector<radarcore::signal::TargetSpec> targets;
targets.push_back({.range_m = 25.0,
                   .velocity_mps = -8.0,
                   .azimuth_rad = 0.15,
                   .rcs_m2 = 1.0});

radarcore::signal::FmcwSynthesizer synth;
synth.set_chirp(chirp);
synth.set_array(ula);
radarcore::signal::IqCube cube = synth.synthesise(targets);
radarcore::signal::FmcwSynthesizer::add_white_noise(cube, /*σ=*/1.5, /*seed=*/42);
```

---

## 4. Parameter design guidance

| Goal | What to do |
|------|---------|
| Improve range resolution | Increase the bandwidth $`B`$ (`bandwidth_hz`) |
| Extend the maximum range | Raise the sample rate (`sample_rate_hz`) or lower the slope |
| Improve velocity resolution | Lengthen the frame (`num_chirps × chirp_period_s`) |
| Raise the maximum velocity | Shorten the chirp period (make `chirp_period_s` smaller) |
| Improve angle resolution | Enlarge the virtual array (increase `num_rx`, go MIMO) |
| Add more clutter | Raise the σ of `add_white_noise` |

These are not independent — there are trade-offs among them. For a numeric table of this repository's default settings, see [07. Pipeline Overview](../intro/07-pipeline-overview.md) §7.4 and [06. FMCW Basics](../intro/06-fmcw-basics.md) §6.6.

---

## 5. Implementation notes

- **Memory consumption** … `IqCube` holds `Nrx × Nchirp × Nsample` complex doubles. The default `4 × 128 × 512 = 262 144` elements is about 4 MB. Raising `Nsample` to `2048` pushes it past 16 MB, so take care.
- **Reproducibility** … fixing the `seed` of `add_white_noise` reproduces the same IQ. The main CLI passes `seed + frame_index` per frame.
- **Numerical precision** … the computation uses `complexd` (`std::complex<double>`). Real FPGA/HWA implementations quantize much more coarsely, so treat this library as an educational one that gives "the ideal upper bound."
- **Inter-chirp idle** … `chirp_period_s` includes both active and idle time. The Doppler axis is sampled at `chirp_period_s`, so note that it is not `chirp_time_s`.

---

## 6. Related

- Introduction: [06. FMCW Basics](../intro/06-fmcw-basics.md)
- Next stage: [detection-pipeline.md](detection-pipeline.md) (FFT, CFAR, angle)
- Alternative analysis: [raytracing.md](raytracing.md) (obtaining detections via ray tracing)
