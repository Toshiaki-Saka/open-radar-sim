# Architecture

This document explains the overall structure of `open-radar-sim` and the responsibilities of each module. It is aimed at people who want to extend the library, or who want to understand "why a given file lives where it does."

The introductory material is kept separately under [`../intro/`](../intro/) (it walks through Fourier series → FFT → the application to radar, step by step). The mapping between code and processing stages is in the introduction's [07. Pipeline Overview](../intro/07-pipeline-overview.md), and terminology is collected in [`glossary.md`](glossary.md).

---

## 1. Design goals

`open-radar-sim` is an educational library that lets you learn automotive millimeter-wave radar signal processing end to end, "from a single sine wave all the way to multi-target tracking." As a concrete real-world example, it refers throughout to Texas Instruments' reference design **TIDEP-01034 (document JAJU937)** — a blind-spot detection (BSD) system built on the AWRL1432 single-chip 77GHz radar.

The design rests on three pillars.

1. **You can follow the radar pipeline from one end to the other.** A learner can start from a single sine wave and, without leaving the same library, reach a multi-target tracker.
2. **Readability comes first.** We choose textbook-clear implementations over heavily optimized code. Even where a fast path is needed (such as the inner loops of the FFT), we keep a naive reference implementation around for testing.
3. **Easy to embed.** Every component can be called from C, Python, or C++ without recompilation, so it can be dropped into existing simulators, GUIs, and CI.

---

## 2. Overall dependency graph

Higher layers are more abstract; lower layers form more general-purpose foundations. Each layer depends only on the layers below it.

```
                      ┌──────────────┐
                      │   apps/CLI   │   bindings/c   bindings/python
                      └──────┬───────┘        │              │
                             │                │              │
                             ▼                ▼              ▼
   ┌───────────────────────────────────────────────────────────────┐
   │                    radarcore::tracking                        │
   │  Track, KalmanCV, hungarian_assign, Tracker                   │
   └───────────────────────────────┬───────────────────────────────┘
                                   │
   ┌───────────────────────────────▼───────────────────────────────┐
   │                   radarcore::processing                       │
   │  compute_range_doppler, angle_fft_at_cell, ca_cfar_2d, cluster│
   └───────────────────┬─────────────────────────┬─────────────────┘
                       │                         │
                       ▼                         ▼
   ┌───────────────────────────────┐    ┌──────────────────┐
   │      radarcore::signal        │    │ radarcore::scene │
   │  RadarEngine, generators,     │    │  RadarRayTracer2D│
   │  FmcwChirp, FmcwSynthesizer,  │◄───│  geometry,       │
   │  IqCube                       │    │  DynamicScene    │
   └───────────────┬───────────────┘    └──────────────────┘
                   │
                   ▼
              ┌──────────────────┐
              │  radarcore::dsp  │
              │  FFT, windows,   │
              │  biquad, peaks   │
              └────────┬─────────┘
                       │
                       ▼
              ┌──────────────────┐
              │ radarcore::core  │
              │  types, constants│
              └──────────────────┘
```

---

## 3. Module responsibilities

### 3.1 `core` — the shared foundation

Holds physical constants (`kSpeedOfLight`, `kPi`) and small POD types (`Detection`, `FftNorm`, `complexd`). Only things that several higher-level modules genuinely need to share go here. It is deliberately kept small.

`Detection` is the common interface for the "detections" that the radar processing pipeline emits once per frame. It is the boundary type that connects the scene/signal-synthesis side to the tracking side, and it carries range, Doppler velocity, azimuth, and SNR.

### 3.2 `dsp` — pure DSP primitives

General-purpose DSP building blocks with no domain knowledge. They are deliberately written to be generic so they can be reused outside of radar.

- **`FFT`**: an in-place radix-2 Cooley-Tukey FFT with a selectable normalization convention. It caches the twiddle-factor table and the bit-reversal permutation between calls of the same length, which makes the "repeated transforms of the same N" that are so common in radar processing fast.
- **Window functions**: `hann`, `hamming`, `blackman`, `blackman_harris`. These suppress the FFT's sidelobes and keep weak targets from being buried in the skirts of a strong reflection.
- **`BiquadFilter`**: a Direct Form I biquad filter, with the coefficient design formulas from the Audio EQ Cookbook. It is used for the low-pass processing that removes the carrier component after FMCW dechirping.
- **`find_peaks`**: a 1-D local-maximum detector with a per-bin noise floor.

### 3.3 `signal` — signal generation in a radar context

A set of components that are only meaningful in a radar context. At its center is `RadarEngine`, which assembles the prototype pipeline "signal source → (optional IQ mixer + LPF) → FFT → peak detection."

Full FMCW processing is handled by the following types.

- **`FmcwChirp`**: a model of a linear FMCW chirp. It provides helpers that compute the slope, wavelength, range resolution, maximum range, and velocity resolution.
- **`TargetSpec` / `UlaConfig` / `IqCube`**: analytic synthesis of multi-channel IQ. Starting from a target's range, velocity, and angle, it produces IQ samples without any physical simulation. Using multiple receive antennas and combining their data improves the accuracy of the feature points (peak values) — but what improves is detection *accuracy*, not detection *range*.

### 3.4 `scene` — scene generation via ray tracing

A two-dimensional world made up of circular targets and wall segments. `RadarRayTracer2D` provides `find_nearest_hit` / `trace_single_ray` / `scan`. Its job is to convert a scene into either a "list of detections" or a "set of polylines for visualization," and it can handle occlusion by walls.

`DynamicScene` and the JSON parser (`parse_scene_json`) add a notion of time on top of that. A scene file enumerates targets moving in uniform straight-line motion, and `snapshot(t)` generates the `signal::TargetSpec` list for any given frame. This format is designed to drive the synthesis loop, and the closed-loop ray-tracing path uses the same format (a dedicated CLI that consumes JSON scenes is not currently provided).

### 3.5 `processing` — radar detection processing

The core of radar processing: it turns IQ data into a list of detections. It corresponds to the Range/Doppler/CFAR/AoA2D DPUs in TIDEP-01034 Figure 2-4, "BSD processing data path."

- **`compute_range_doppler`**: applies the range-direction FFT and the Doppler-direction FFT to produce a Range-Doppler map. It also performs non-coherent integration across receive channels.
- **`ca_cfar_2d`**: a two-dimensional cell-averaging CFAR. Using an adaptive threshold that follows the surrounding noise, it carves out true targets and keeps the false-alarm rate constant regardless of the environment.
- **`cluster_cfar_detections`**: groups adjacent CFAR cells by 8-connectivity, consolidating them into "one object = one detection."
- **`angle_fft_at_cell`**: FFTs the inter-antenna phase at a specified cell to estimate azimuth.

### 3.6 `tracking` — multi-target tracking

Taking the output of `processing` (detections in Cartesian coordinates) as input, it produces confirmed tracks (a persistent ID plus a 4-dimensional state `[x, y, vx, vy]`). It corresponds to the group tracker in TIDEP-01034 Figure 2-7 (Prediction / Association / Allocation / Updating / Maintenance). Internally it consists of three parts.

- **`KalmanCV`** — prediction/update for a constant-velocity model. The process noise is parameterized by a single value, "the per-axis acceleration standard deviation," from which the discrete-time Q matrix is derived.
- **`hungarian_assign`** — assignment via the Jonker-Volgenant method, used for global nearest-neighbor (GNN) data association. Forbidden edges outside the gate (where the Mahalanobis distance is exceeded) are represented not by `+∞` but by a finite big-M value, which keeps the dual updates numerically stable.
- **`Tracker`** — the coordinating layer. It confirms tentative tracks by an M-of-N rule, coasts (extrapolates) confirmed tracks up to a configured number of times, and suppresses new-track creation from detections that are too close to an existing track (absorbing the duplicate tracks caused by CFAR sidelobes).

Eigen 3.4 is required only by this module. Everything else can be compiled without Eigen.

### 3.7 `bindings/c` — a stable C ABI

`bindings/c/include/radarcore/radar_c_api.h` is the library's contract. It is built solely from opaque handles and versioned configuration structs, and no C++ types are exposed in the interface. The implementation files translate these calls into the C++ API and catch exceptions at the language boundary.

### 3.8 `bindings/python` — Python bindings (reserved)

Reserved for v0.2 and beyond. The plan is for a pybind11 module that wraps the same C++ API as the C ABI and exposes Python-native types (numpy arrays, dictionaries). Currently there is only a `.gitkeep` and no actual content.

---

## 4. Rationale for design decisions

### 4.1 Why `RadarEngine` uses PIMPL

`RadarEngine` exposes a stable header that does not pull in `dsp/fft.hpp` or the internal state vectors. As a result, extending the engine (adding buffers or parameters) does not force everything on the caller side to recompile. The cost is a single heap allocation per engine, which is negligible at radar-simulation speeds.

### 4.2 Why Eigen is pulled in via FetchContent

Many contributors do not have Eigen installed on their system. Forcing them to install it before their first build would be unfriendly, so `find_package(Eigen3 3.4 QUIET CONFIG)` uses a system copy if one exists, and otherwise the build fetches the official 3.4.0 release. Because Eigen is header-only, the only cost is download time, not link time.

The `radarcore_require_eigen` function in `cmake/Dependencies.cmake` is gated, so a project that builds only the v0.1 modules (which do not yet use Eigen) can build fully offline once the GoogleTest dependency is cached.

### 4.3 Coordinate-system and unit conventions

| Quantity | Unit | Notes |
|----|------|------|
| Range | meters | |
| Time | seconds | |
| Frequency | hertz | |
| Angle | radians internally | User-facing values (CLI flags, config files) are in degrees. Always stated explicitly at the boundary. |
| Azimuth | — | 0 = boresight (straight ahead); counterclockwise as seen from above is positive. |
| Doppler | — | Positive = approaching (a radial velocity > 0 shrinks the range). |

### 4.4 C ABI versioning

The C struct `radar_signal_config_t` has a `version` field as its first member. The library reads this and rejects unknown values. New fields are added at the end of the struct, and existing fields are never moved. This lets an older client keep working with a newer library as long as the major version matches.

In the (rare) case where the on-disk binary layout has to change, bump `RADAR_VERSION_MAJOR` and add a parallel `radar_signal_config_v2_t`.

---

## 5. Differences between open-radar-sim and real hardware

`open-radar-sim` is an educational implementation, and in several places its scope is intentionally narrowed relative to a production radar.

| Item | open-radar-sim | Production radar (e.g. TI TIDEP-01034 and various Tier-1 vendors) |
|------|----------------|----------------------------------------------------|
| MIMO | 1TX × 4RX (4 physical elements) | 3TX × 4RX for 12 virtual elements, etc. |
| Elevation | Demo F only ([`imaging-radar.md`](imaging-radar.md)); Demos A–E are azimuth-only | present (has a separate d_el axis) |
| Angle estimation | simple Angle FFT | multi-stage: LUT-based phase unfolding, ESPRIT-like methods, NLS super-resolution, etc. |
| Detection pipeline | CFAR + simple clustering | RDD 1st/2nd Pass, ZDB / HVC / SFW, radar-cube compression |
| Max-velocity extension | not implemented | ambiguity resolution via the Chinese Remainder Theorem, SFW, etc. |
| Tracker | Kalman CV + L-shape fit | Kalman + curvilinear coordinates, object classification, multi-sensor fusion |
| Confidence evaluation | none | High / Mid-High / Mid-Low / Low (tied to phase error and SNR) |
| Dynamic clutter removal | not a separate DPU (absorbed on the tracking side) | often a standalone DPU |
| Frame reconfiguration | none | some designs alternate between slow and fast frames |

The reductions are deliberate: the design is staged so that you first grasp the whole picture with a straightforward implementation, then make each stage more sophisticated as needed.

---

## 6. Extension to 3D radar

Demos A–E are **two-dimensional (range + azimuth)**. The **3D path (adding elevation)** planned here is implemented as Demo F and described in [`imaging-radar.md`](imaging-radar.md). Status against the roadmap in §6.2:

| Phase | Status |
|----|------|
| A — elevation | done (`num_elevation`, `elevation_spacing_lambda`, `angle_fft_2d`) |
| B — 3D shape tracking | done; pitch is fixed at 0, and height uses a separate filter equivalent to the 6-dimensional state |
| C — advanced angle estimation | ESPRIT, NLS, confidence and one-stage downselection are done; LUT-based estimation and phase unfolding for sparse arrays are not |

The rest of this section is the original design, kept for its rationale. "Current" in §6.1 means before the extension. The C ABI does not expose angles or boxes, so it needed no v2 struct.

### 6.1 Extension points needed for 3D

| Stage | Current | Change for 3D |
|----|------|----------------|
| `signal::UlaConfig` | 1-D ULA (4 elements) | a 2-axis antenna layout (URA: Uniform Rectangular Array) or 3TX × 4RX MIMO for 12 virtual elements |
| Signal synthesis | one azimuth phase | azimuth phase + elevation phase (two independent phase axes) |
| `IqCube` | `[Nrx][Nchirp][Nsample]` | `[Nrx_az × Nrx_el][Nchirp][Nsample]` or a 4-D form |
| `processing::angle_fft_at_cell` | 1-D azimuth FFT | 2-D angle FFT (azimuth × elevation) or ESPRIT-like LUT estimation |
| `core::Detection` | `azimuth_rad` only | `azimuth_rad` + `elevation_rad` + `azimuth_confidence` + `elevation_confidence` |
| `shape::OrientedBox` | 2D rectangle (cx, cy, w, l, heading) | 3D box (cx, cy, cz, w, l, h, yaw, pitch?) |
| `shape::ShapeTracker` | constant-velocity model in the xy plane | constant-velocity model in xyz space (6-dimensional state) |
| `tools/viz/render.py` | 2D plane plot | 3D scatter (matplotlib `Axes3D`) + top / side 2-view |

### 6.2 Phased roadmap

The move to 3D is expected to proceed not all at once but in three stages:

**Phase A — adding elevation on its own**
- Add `elevation_spacing_lambda` to `UlaConfig` so the elevation-direction element spacing is held as a separate parameter
- Extend `angle_fft_at_cell` to handle two axes (a 2D FFT over azimuth and elevation)
- Add `elevation_rad` to `Detection` (leaving the existing `azimuth_rad` field as is)
- At this point the state is "the point cloud has xyz coordinates"

**Phase B — making shape tracking 3D**
- Extend `OrientedBox` to a 3D box (add `height` and `pitch`, or for now keep only `height` and fix pitch at 0)
- Extend the `ShapeTracker` state to `[x, y, z, vx, vy, vz]`
- Evolve the L-shape fitting into either "a 2D fit in the top-down projection → elevation via separate logic (ground constraints, etc.)" or a full 3D L-shape fit
- Change the visualization to a two-pane top-view / side-view layout

**Phase C — advanced angle estimation**
- ESPRIT-like eigenvalue decomposition + LUT (a technique used in past Aptiv-family projects)
- Introduce confidence evaluation (High / Mid-High / Mid-Low / Low)
- Multi-stage downselection (managing processing load with steps like N points → 320 → 64 → 24)
- Super-resolution (NLS iteration, multi-target separation)

### 6.3 How compatibility is preserved

Even in going to 3D, we **do not break the existing 2D API**:

- New fields (`elevation_rad`, `height`, etc.) are **added at the end of the struct**
- Defaults are set to the "2D-equivalent" values (`elevation = 0`, `height = 0`)
- The C ABI follows the same policy as §4.4: bump the `version` field and create a parallel v2 struct
- Existing tests and existing CLIs that only have 2D scenes continue to work

### 6.4 Related production-radar reference designs

Elevation estimation and 3D in real hardware are known to use configurations such as the following:

- 3TX × 4RX MIMO for **12 virtual elements**, with one axis corresponding to azimuth and the other to elevation
- $`d_{mu} = 2.5\lambda`$ (azimuth spacing), $`d_{el} = -1.5\lambda`$ (elevation spacing)
- Angle estimation by LUT matching (phase-difference tables for 2 and 3 elements) to unfold the phase
- Multiple stages (coarse → fine → super-resolution) to manage the computational load

The future direction is to reduce these to an **educational** scale and incorporate them into this repository incrementally.
