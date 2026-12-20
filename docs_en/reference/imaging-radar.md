# 4D imaging radar (Demo F)

This page describes the path that adds **elevation** to range, velocity and azimuth, and
outputs a 3D point cloud and 3D object boxes. "4D" refers to those four axes. Versions whose
angular resolution is raised with large MIMO arrays are discussed as a replacement for LiDAR
(hence the nickname "LiDAR killer").

![Demo F](../images/demoF_imaging.gif)

Grey is the true object, red an obstacle, and green an overhead object judged safe to drive under.

---

## 1. Why elevation is needed

Consider a car stopped directly under a road sign. Both have almost the same range, azimuth and
velocity, so a 2D radar cannot tell them apart. Only elevation separates "a car to brake for"
from "a sign to pass under". The Demo F scene contains this arrangement.

---

## 2. Processing flow

| Stage | Implementation | Content |
|----|------|------|
| Virtual array | `signal/mimo.hpp` | 16 TX × 32 RX (48 antennas) form 32 × 16 = 512 elements |
| Signal synthesis | `signal/multichannel.hpp` | `UlaConfig::num_elevation` > 1 gives a rectangular array (URA) |
| Detection | `processing/range_doppler.hpp`, `cfar.hpp` | shared with the 2D path |
| Downselection | `apps/cli_imaging` | only the strongest cells (up to 320) go to angle estimation |
| Angle estimation | `processing/angle_2d.hpp` | azimuth and elevation of several scatterers per cell |
| Object extraction | `shape/object_extractor_3d.hpp` | clusters by horizontal position, height and velocity, then fits a 3D box |
| Tracking | `shape/shape_tracker.hpp` | the same tracker as in 2D, now also tracking `cz` and `vz` |

### 2.1 Array phase and direction cosines

The element in column `k` and row `l` observes this phase:

```
phase = 2π (d_az · k · cos(elevation) · sin(azimuth) + d_el · l · sin(elevation))
```

The horizontal phase is scaled by `cos(elevation)`, so azimuth is `asin(u / cos(elevation))`,
not `asin(u)`.

### 2.2 Three angle estimators

| `--method` | Approach | Characteristics |
|------------|------|------|
| `fft` | maximum of a 2-D angle FFT | fast, but one point per cell and rounded to the FFT grid |
| `nls` (default) | FFT peak → off-grid refinement → subtract, repeated (RELAX) | separates points at least one beamwidth apart |
| `esprit` | spatial smoothing + eigendecomposition | at high SNR also separates points closer than a beamwidth |

`nls` never accepts a pair closer than one Rayleigh beamwidth. Forcing a fit on two points that
cannot be resolved drives the estimates towards directions where nothing exists.

### 2.3 Confidence

`AngleConfidence` follows from the theoretical standard deviation of the estimate (the
Cramér-Rao bound): High below 0.25°, MidHigh below 0.5°, MidLow below 1°, otherwise Low. Cells
whose fit residual is clearly larger than the noise are lowered by one grade.

---

## 3. Results

The scene geometry is known, so each point is scored by its distance to the nearest true
surface. Results with the default settings (20 frames, random seed 1):

| Configuration | Points/frame | Median error | 90th percentile | Within 0.5 m |
|------|------|------|------|------|
| `compact` (8 × 2) + `nls`  | 124 | 0.16 m | 1.18 m | 78% |
| `imaging` (32 × 16) + `fft` | 123 | 0.10 m | 0.36 m | 98% |
| `imaging` (32 × 16) + `nls` | 155 | 0.03 m | 0.27 m | 98% |
| `imaging` (32 × 16) + `esprit` | 214 | 0.03 m | 0.25 m | 99% |

The stationary car really spans 0.2 to 1.5 m in height. Its tracked box has a median span of
0.65 to 1.28 m with `imaging`, and −1.4 to 3.6 m with `compact`, whose elevation beam is about
51° wide and cannot measure the height of a car.

```bash
./build/bin/radar_imaging_cli --array imaging --out build/demo_outputs/imaging
./build/bin/radar_imaging_cli --array compact --out build/demo_outputs/compact
python tools/viz/render_3d.py --in build/demo_outputs/imaging --movie
```

---

## 4. Can it replace LiDAR?

The results of this simulator do not support that claim.

| Aspect | This demo | Typical automotive LiDAR |
|------|------|------|
| Angular resolution (azimuth × elevation) | 3.2° × 6.3° | about 0.1–0.2° |
| Points per frame | about 150–210 | tens of thousands or more |
| Direct velocity measurement | yes | no, except FMCW types |
| Rain, fog, glare | largely unaffected (not tested here) | affected |

The 0.03 m median error is the accuracy of **the points that were detected**. It is not
resolution, and does not mean that fine shapes are visible. To enlarge the array, raise the
element counts in `MimoConfig`; computation and memory grow in proportion.

---

## 5. Model limitations

- **Ideal waveform orthogonality** — all TX are assumed perfectly orthogonal and simultaneous.
  With real TDM-MIMO the maximum velocity is divided by the number of TX, and Doppler phase must
  be compensated between them.
- **Simplified propagation** — there is no range attenuation, road multipath, occlusion or
  calibration error between elements.
- **Static objects keep gaps** — interference between scatterers weakens the same places in every
  frame, so the sign in Demo F is split into two boxes. Ego motion would change this, but it is
  not implemented.
- **ESPRIT is computed directly** — the LUT version named in the roadmap and phase unfolding for
  sparse arrays are not implemented. Element spacing is assumed to be 0.5λ.
- **Box pitch is fixed at 0** — objects are assumed to stand on the road.
- **The ray tracer is still 2D** — Demo F does not use it and generates scatterers directly from
  3D boxes.

---

## 6. Related

- [`architecture.md`](architecture.md) §6 — design policy and implementation status of the 3D extension
- [`object-shape.md`](object-shape.md) — 2D shape extraction and tracking
- [`detection-pipeline.md`](detection-pipeline.md) — Range-Doppler FFT and CFAR
