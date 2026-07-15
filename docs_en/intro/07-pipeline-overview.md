# 7. Pipeline Overview and Code Map

> This chapter condenses onto a single page how the theory from Chapters 1-6 maps
> onto the actual code in this repository.
> You can follow, from input to output, exactly what happens when you run
> `radar_pipeline_cli`.

---

## 7.1 Pipeline Diagram

```
Input: scene ground truth
   ┌──────────────────────────────────────────────────────────────────────────────────┐
   │ Object ground truth (range R, velocity v, azimuth θ, RCS) + clutter              │
   │ A list of TargetSpec                                                             │
   └─────────────────────────────────────────┬────────────────────────────────────────┘
                                             │
                                             ▼
   ┌──────────────────────────────────────────────────────────────────────────────────┐
   │ (1) Signal (IQ) synthesis                                                        │
   │ Superpose each reflection as sinusoids: range->beat frequency,                   │
   │ velocity->phase across chirps, angle->phase across antennas, plus noise          │
   │ FmcwSynthesizer -> IqCube [Nrx][Nchirp][Nsample]                                 │
   └─────────────────────────────────────────┬────────────────────────────────────────┘
                                             │
                                             ▼
   ┌──────────────────────────────────────────────────────────────────────────────────┐
   │ (2) Range-Doppler FFT                                                            │
   │ FFT along range + FFT along Doppler -> a range x velocity magnitude map          │
   │ compute_range_doppler -- reflections become peaks on the map                     │
   └─────────────────────────────────────────┬────────────────────────────────────────┘
                                             │
                                             ▼
   ┌──────────────────────────────────────────────────────────────────────────────────┐
   │ (3) CFAR detection + angle FFT                                                   │
   │ ca_cfar_2d keeps only cells well above the noise floor -> angle_fft_at_cell      │
   │ assigns an azimuth to each detection -> detections with range/velocity/angle/SNR │
   └─────────────────────────────────────────┬────────────────────────────────────────┘
                                             │
                                             ▼
Output: a sparse point cloud
   ┌──────────────────────────────────────────────────────────────────────────────────┐
   │ PointCloud2D -- about 640 points (object reflections + random clutter)           │
   │ the set of detection points converted to Cartesian coordinates (x, y)            │
   └─────────────────────────────────────────┬────────────────────────────────────────┘
                                             │
                                             ▼
   ┌──────────────────────────────────────────────────────────────────────────────────┐
   │ (4) Euclidean clustering                                                         │
   │ euclidean_cluster -- gathers only dense groups of a dozen-plus points            │
   │ sparse clutter falls below min_points and is discarded                           │
   └─────────────────────────────────────────┬────────────────────────────────────────┘
                                             │
                                             ▼
   ┌──────────────────────────────────────────────────────────────────────────────────┐
   │ (5) L-shape fitting -> shape tracking                                            │
   │ estimate and track each target (a cluster of a dozen-plus points) as a box       │
   │ extract_objects -> ShapeTracker -> TrackedObject (ID/W/L/Head/...)               │
   └─────────────────────────────────────────┬────────────────────────────────────────┘
                                             │
                                             ▼
Write a CSV per frame -> Python (matplotlib + imageio) generates
numbered PNGs and an MP4 / GIF
```

---

## 7.2 Code Map for Each Stage

| Stage | Role | Main C++ symbols | Source file |
|----|------|------------------|--------------|
| (1) | Signal (IQ) synthesis | `signal::FmcwSynthesizer::synthesise` | `src/signal/multichannel.cpp` |
| (2) | Range-Doppler FFT | `processing::compute_range_doppler` | `src/processing/range_doppler.cpp` |
| (3) | CFAR detection + angle estimation | `processing::ca_cfar_2d`, `processing::angle_fft_at_cell` | `src/processing/cfar.cpp`, `src/processing/angle_fft.cpp` |
| (4) | Clustering | `shape::euclidean_cluster` | `src/shape/euclidean_cluster.cpp` |
| (5) | L-shape fitting + tracking | `shape::extract_objects`, `shape::ShapeTracker` | `src/shape/object_extractor.cpp`, `src/shape/shape_tracker.cpp` |
| (base) | FFT / windows / filters | `dsp::FFT`, `dsp::*` | `src/dsp/` |
| (base) | Common types / constants | `core::Detection`, `kSpeedOfLight` | `include/radarcore/core/types.hpp` |

See the individual reference pages for details:

- [`reference/signal-synthesis.md`](../reference/signal-synthesis.md) -- (1)
- [`reference/detection-pipeline.md`](../reference/detection-pipeline.md) -- (2)(3)
- [`reference/object-shape.md`](../reference/object-shape.md) -- (4)(5)

---

## 7.3 An Alternative Analysis Method -- Ray Tracing

Alongside the main pipeline, we also provide an analysis method based on
**2D ray tracing**. It bypasses the real signal synthesis and instead takes a path
that **generates detections directly** from the scene geometry, which makes it well
suited to teaching, debugging, and cross-checking analyses.

- CLI: `radar_raytrace_cli`
- Reference: [`reference/raytracing.md`](../reference/raytracing.md)

Both the main pipeline and the ray tracer can feed into the same downstream stages
(the `shape` module).

---

## 7.4 How to Run

### C++ pipeline

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/bin/radar_pipeline_cli --frames 20 --out build/demo_outputs
```

Main flags:

| Flag | Meaning | Default |
|--------|------|------|
| `--frames N` | Number of frames to simulate | 20 |
| `--dt SECONDS` | Time between frames | 0.1 |
| `--nchirp N` | Chirps per frame (power of 2) | 128 |
| `--nsample N` | Samples per chirp (power of 2) | 512 |
| `--nrx N` | Number of receive channels | 4 |
| `--noise SIGMA` | Standard deviation of IQ white noise (clutter level) | 1.5 |
| `--cfar-thr X` | CFAR threshold coefficient | 1.7 |
| `--out DIR` | Output directory | `build/demo_outputs` |
| `--save-rdmap` | Also dump the Range-Doppler map as CSV | off |

> The defaults in the table are **the defaults of the CLI itself (`radar_pipeline_cli`)**.
> To show off the "sparse point cloud" discussed in §7.5, the noise σ and the CFAR
> threshold are **deliberately set to values that make clutter appear easily**, 1.5 / 1.7.
> By contrast, the presentation script bundled with the repository, **`build_and_run.ps1`**,
> explicitly passes **σ=1.0 / CFAR=2.2 / 100 frames** so that only confirmed tracks
> remain cleanly (the demo GIF in the README is generated with these settings). The
> difference is **intentional** and depends on the intended use.

### Python visualization

```bash
pip install -r tools/viz/requirements.txt
python tools/viz/render.py --in build/demo_outputs --movie
```

Outputs (`<output>/plots/`):

- `frame_XXX.png` ... a figure for each frame (point cloud + boxes + ID/size, etc.)
- `pipeline.gif`, `pipeline.mp4` ... the numbered images turned into a movie
- `rdmap_XXX.png` ... the Range-Doppler map, if `--save-rdmap` was used

---

## 7.5 What the "Sparse ~640-Point Cloud" Really Is

The per-frame point cloud from `radar_pipeline_cli` contains, by default,
**about 600-650 points**. The breakdown is:

- **Object reflections** ... 200-300 points / frame (the peaks from the reflectors on
  the two vehicles, across chirps and antennas)
- **Clutter** ... 300-450 points / frame (noise-floor fluctuations that misfire the CFAR)

The appearance of "640 points scattered at random" is achieved by setting the noise
SIGMA to about `1.5` and lowering the CFAR threshold coefficient to about `1.7`.
The overall size of the point cloud is governed by the **total number of cells in the
Range-Doppler map (`nchirp × nsample`)**. The larger the map, the more cells there are
where noise can misfire, and the more sparsely the point cloud spreads out.

For a detailed discussion, see §6.5 of [`intro/06-fmcw-basics.md`](06-fmcw-basics.md).

---

## 7.6 Summary

- This repository provides an end-to-end pipeline:
  **scene ground truth -> IQ -> FFT -> CFAR -> point cloud -> clusters -> shape tracking**
- There is a single main CLI, `radar_pipeline_cli`. Ray-tracing analysis is separate,
  in `radar_raytrace_cli`
- The output is CSV; visualization is done in Python (matplotlib + imageio) to produce
  PNGs and movies
- Every piece of theory seen in Chapters 1-6 is used in one module or another

That concludes the introductory part. The finer design decisions and the APIs of each
stage are covered in the **reference** part.

---

[← Previous: 06. Basics of FMCW Radar](06-fmcw-basics.md) | [↑ Contents](../README.md) | [Next: 08. Multi-Target Tracking →](08-tracking.md)
