# processing module — Range-Doppler FFT, CFAR, angle estimation

`radarcore::processing` is the module responsible for **"IQ cube → detection list."** It is the stage after signal-waveform synthesis, and it implements the main pipeline's ② Range-Doppler FFT and ③ CFAR detection + angle estimation.

For the theory, see the introduction's [05. FFT in Radar](../intro/05-fft-in-radar.md).

---

## 1. Role

```
IqCube → ② Range-Doppler FFT → ③ CFAR + Angle FFT → detection list → Cartesian point cloud
```

| Type / function | Role |
|----------|------|
| `RangeDopplerMap` | The `[Nrx][Ndoppler][Nrange]` magnitude and complex maps |
| `compute_range_doppler(cube, fft_shift)` | Builds a Range-Doppler map from an IQ cube |
| `RangeDopplerMap::integrate_rx()` | Non-coherent integration across channels |
| `axes_from_chirp`, `range_bin_to_meters`, `doppler_bin_to_velocity_mps` | Bin ↔ physical-quantity conversion |
| `CfarConfig`, `CfarDetection`, `ca_cfar_2d(...)` | 2D CA-CFAR detection |
| `AngleSpectrum`, `angle_fft_at_cell(...)`, `peak_azimuth_rad(...)` | Per-detection azimuth estimation |
| `cluster_*` | Merging adjacent cells on the Range-Doppler map into a single detection (optional) |

---

## 2. Building the Range-Doppler map

The range-direction FFT (along the sample axis) and the Doppler-direction FFT (along the chirp axis) are applied in sequence.

```cpp
#include "radarcore/processing/range_doppler.hpp"
using namespace radarcore;

const auto rdm = processing::compute_range_doppler(cube, /*fft_shift=*/true);
//   rdm.num_rx()      = Nrx
//   rdm.num_doppler() = Nchirp
//   rdm.num_range()   = Nsample
//   rdm.cplx_at(rx, d, r) accesses the complex map,
//   rdm.at(rx, d, r) accesses the magnitude map.
```

Setting **`fft_shift = true`** puts the center of the Doppler axis at **velocity 0** (`-Vmax` ... `0` ... `+Vmax`). It is convenient for visualization, so the pipeline CLI enables it too.

### Inter-channel integration

When there are multiple receive channels, averaging the magnitudes across channels **lowers the noise and raises the SNR** (non-coherent integration).

```cpp
std::vector<double> map2d = rdm.integrate_rx();
// map2d is a [Ndoppler][Nrange] row-major flat array
```

This is the 2D map that gets fed to CFAR.

### Bin ↔ physical-quantity conversion

```cpp
const auto axes = processing::axes_from_chirp(chirp, /*fft_shift=*/true);
double R_m   = processing::range_bin_to_meters(range_bin, axes);
double v_mps = processing::doppler_bin_to_velocity_mps(doppler_bin, axes);
```

---

## 3. CFAR detection

```cpp
#include "radarcore/processing/cfar.hpp"

processing::CfarConfig cfar;
cfar.threshold_factor = 1.7;     // how many times the noise floor counts as a detection (struct default is 4.0)
cfar.train_doppler    = 4;       // number of training cells (each side)
cfar.train_range      = 8;
cfar.guard_doppler    = 2;       // number of guard cells (each side)
cfar.guard_range      = 4;

std::vector<processing::CfarDetection> dets =
    processing::ca_cfar_2d(map2d, rdm.num_doppler(), rdm.num_range(), cfar);
```

Contents of `CfarDetection`:

| Field | Meaning |
|------------|------|
| `doppler_bin` | The Doppler-axis index of the detected cell |
| `range_bin`   | The range-axis index of the detected cell |
| `magnitude`   | The magnitude at that cell |
| `noise_estimate` | The noise floor estimated from the training cells |
| `snr_linear` | `magnitude / noise_estimate` |

### Tuning the threshold factor

| Situation | Setting |
|------|------|
| Detect more (higher sensitivity, more false alarms) | Lower `threshold_factor` (e.g. 1.5) |
| Reduce false alarms | Raise `threshold_factor` (e.g. 3.0) |
| Avoid picking up sidelobes next to a strong target | Increase `guard_*` |
| Stabilize the noise-floor estimate | Increase `train_*` |

The struct default of `CfarConfig` is `threshold_factor = 4.0`, but `radar_pipeline_cli` overrides it via `--cfar-thr` (CLI default 1.7). This 1.7 is an educational setting that **produces a fair amount of scattered clutter**, chosen to show how the downstream clustering removes clutter. If you want to suppress clutter more, raise `--cfar-thr` (the presentation-oriented `build_and_run.ps1` passes 2.2 by default so that only the confirmed tracks remain cleanly).

---

## 4. Angle estimation (Angle FFT)

For each CFAR-detected cell, an FFT is taken along the receive-channel direction to estimate the **azimuth**.

```cpp
#include "radarcore/processing/angle_fft.hpp"

for (const auto& d : dets) {
    auto spec = processing::angle_fft_at_cell(rdm, ula,
                                              d.range_bin, d.doppler_bin,
                                              /*n_angle_fft=*/64);
    double az_rad = processing::peak_azimuth_rad(spec);
}
```

**`n_angle_fft`** is the FFT length after zero-padding. The physical resolution is set by the virtual-array aperture, so increasing this **does not narrow the main lobe** (it only makes the interpolation of the peak position smoother). For details see [04. DFT and FFT](../intro/04-dft-and-fft.md) §4.7.

### Conversion to Cartesian coordinates

Once $`(R, v, \theta)`$ are all available for a detection, turn it into a point on the plane.

```cpp
double x = R_m * std::cos(az_rad);
double y = R_m * std::sin(az_rad);
```

The `detections_to_cloud()` function in `apps/cli_pipeline/main.cpp` is an example of gathering these into a **point cloud for a single frame**.

---

## 5. Estimating the noise floor and SNR

To check that CFAR is working correctly, look at the ratio of the Range-Doppler map's **noise floor (mean magnitude)** to its **peak magnitude**.

```cpp
double sum = 0.0, peak = 0.0;
for (double m : map2d) { sum += m; peak = std::max(peak, m); }
double mean = sum / map2d.size();
double contrast = peak / mean;     // a few hundred or more means plenty of detection margin
```

With this repository's default settings, `peak / mean ≈ 260` or so.

---

## 6. Key notes

- The FFT in `compute_range_doppler` assumes **radix 2**. Make `Nchirp` and `Nsample` powers of two.
- CFAR **cannot take guard + training cells at the map edges**, so the few cells at the edges fall outside the detection region. With `Nrange = 512` and `train_range = 8, guard_range = 4`, the 12 cells at each end (≈ 1.8 m) become a "region where nothing is detected."
- `angle_fft_at_cell` is **called once per detection**, so when there are many detections the cost is non-negligible. If the point cloud gets extremely large, either **raise the threshold factor** or change the design so that points are thinned before angle estimation.

---

## 7. Related

- Previous stage: [signal-synthesis.md](signal-synthesis.md) (synthesis of the IQ signal waveform)
- Next stage: [object-shape.md](object-shape.md) (clustering → L-shape fit → tracking)
- Introduction: [05. FFT in Radar](../intro/05-fft-in-radar.md),
       [04. DFT and FFT](../intro/04-dft-and-fft.md)
