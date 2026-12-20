# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added (4D imaging radar)
- **Demo F, `radar_imaging_cli`** — range, velocity, azimuth and elevation on a
  512-element MIMO virtual array, with 3D boxes, tracking, and scoring against
  the true scene. Rendered by `tools/viz/render_3d.py`; documented in
  `docs_en/reference/imaging-radar.md` and its Japanese counterpart.
- `examples/radar_viewer.html` — self-contained browser viewer for Demos A–F.
- `signal/mimo.hpp` — TX/RX layouts and their virtual array. `UlaConfig` gained
  `num_elevation` / `elevation_spacing_lambda`, `TargetSpec` gained
  `elevation_rad`. Defaults reproduce the previous 2D behaviour.
- `processing/angle_2d.hpp` — 2-D angle FFT, iterative NLS (RELAX) and 2-D
  ESPRIT, with Cramer-Rao-based `AngleConfidence` grades.
- `shape/object_extractor_3d.hpp` — clustering in position, height and velocity,
  and 3D box fitting. `OrientedBox` gained `cz` / `height`; `ShapeTracker`
  tracks them and `vz`.
- `LShapeConfig::closeness_floor_m` — edge tolerance of the Closeness criterion.

### Changed
- `FmcwSynthesizer::synthesise` evaluates each range tone once per target and
  uses several threads for arrays of 32 or more channels.

### Changed (major restructure)
- **CLI consolidation.** The previously fragmented demo CLIs
  (`radar_signal_cli`, `radar_fmcw_cli`, `radar_track_cli`,
  `radar_compare_cli`, `radar_shape_cli`) have been removed and replaced
  by a single unified pipeline demo, `radar_pipeline_cli`, that runs
  `signal synthesis → Range-Doppler FFT → CFAR → angle-FFT → point cloud
  → Euclidean clustering → L-shape fit → shape tracking` in one pass.
  `radar_raytrace_cli` is retained as the alternative ray-tracing
  analysis path. Build inputs to `RADARCORE_BUILD_APPS` simplified
  accordingly.
- **Documentation reorganised** into a two-tier layout under `docs/`:
  - `docs/intro/` — seven-chapter tutorial that derives Fourier series,
    complex Fourier, Fourier transform, DFT/FFT, FFT in radar, FMCW
    basics, and the full pipeline overview.
  - `docs/reference/` — implementation references for each module
    (`architecture.md`, `signal-synthesis.md`, `detection-pipeline.md`,
    `object-shape.md`, `raytracing.md`, `tools-visualization.md`,
    `glossary.md`).
  The legacy flat files (`architecture.ja.md`, `pipeline.md`,
  `radar-signal-processing.md`) have been merged into this structure.
- `docs/reference/architecture.md` adds a **future-work section on 3D
  radar** (azimuth + elevation), covering the API impact, a 3-phase
  roadmap, and compatibility strategy.

### Added
- **`apps/cli_pipeline/`** — new unified demo. Writes per-frame CSVs
  (`frame_XXX_cloud.csv`, `frame_XXX_boxes.csv`, optional
  `frame_XXX_rdmap.csv`) plus `meta.json`, for downstream visualisation.
- **`tools/viz/render.py`** — Python visualiser based on matplotlib and
  `imageio`. Reads the CLI's CSV output and produces per-frame PNGs and
  a combined `pipeline.mp4` / `pipeline.gif`. Documented in
  [`docs/reference/tools-visualization.md`](docs/reference/tools-visualization.md).
- **`tools/viz/requirements.txt`** — pinned-minimum dependencies
  (`numpy`, `matplotlib`, `imageio[ffmpeg]`).
- `radarcore::shape` — new module for object-shape extraction and
  tracking from a Cartesian point cloud. Where `radarcore::tracking`
  follows individual detection points, this module groups points into
  objects and estimates each object's oriented bounding box (width,
  length, heading, reference corner).
  - `shape/point_cloud.hpp` — `Point2D`, `PointCloud2D`, `OrientedBox`
    (centre, length, width, heading; corner geometry; nearest-corner
    reference point) and the `BoxCorner` enum.
  - `shape/euclidean_cluster.hpp` — density-based Euclidean clustering of
    a point cloud into per-object clusters, using a uniform spatial grid
    for roughly O(N) neighbour queries.
  - `shape/l_shape_fit.hpp` — search-based L-shape fitting (Zhang et al.,
    2017) with selectable `Variance` / `Closeness` criteria and optional
    sub-degree heading refinement.
  - `shape/object_extractor.hpp` — `extract_objects()`, a one-call
    pipeline of clustering + L-shape fitting + size gating.
  - `shape/shape_tracker.hpp` — `ShapeTracker`, which tracks oriented
    boxes over time: centroid via a constant-velocity Kalman filter,
    size and heading via EMA smoothing, with M-of-N confirmation,
    coasting and spawn suppression.
- `radar_shape_cli` — CLI demo that synthesises a ~640-point radar point
  cloud (several moving vehicles seen as L-shaped returns, plus clutter)
  and runs extraction + tracking, printing GUI-style or JSON output.
- `tests/test_shape.cpp` — 16 unit tests covering clustering, L-shape
  fitting, oriented-box geometry, object extraction and shape tracking.
- `docs/object-shape.md` — design notes for the shape module.

## [0.4.0] - 2026-05-05

Closed-loop ray-tracing source. The same downstream FMCW pipeline can
now be driven by either an analytical synthesis path (each scene target
becomes one TargetSpec) or a 2D ray-tracing path (the scene is rendered
ray-by-ray and the resulting hit list is converted into TargetSpecs).
Walls and line-of-sight occlusion only influence the ray-tracing path,
so the same scene file lets the user observe both behaviours.

### Added
- `radarcore::scene::scene_to_targets` — adapter that builds a
  `RadarRayTracer2D` at a chosen time and converts its hit list into a
  vector of `signal::TargetSpec` ready for the analytical FMCW
  synthesiser. Doppler is taken from the source target's truth velocity
  projected onto the outgoing ray, so bounce paths get a consistent
  apparent radial velocity.
- `DynamicScene` schema gained `radius` per target (default 0.5 m,
  used by the ray-tracing path) and an optional top-level `walls`
  array (line segments with reflectivity).
- `radar_track_cli` gained `--source {analytical, raytracing}`.
- `radar_compare_cli` (new): runs both source paths over the same scene
  and emits a JSON document containing the truth, the detections from
  each path, and the confirmed tracks from each path's independent
  tracker.
- `examples/scenes/wall_occlusion.json` — demo scene where a wall hides
  one of two targets, exercising the analytical-vs-raytracing
  divergence.
- Python visualiser now plots the source-comparison output as two
  side-by-side panels (analytical / ray-tracing) with truth, detections,
  and track histories.
- 8 new unit tests covering ray-tracing-driven target generation
  (boresight recovery, Doppler sign convention, wall handling) and
  the extended JSON schema.

### Changed
- `examples/scenes/README.md` documents the new `radius` and `walls`
  fields and how they interact with each source path.
- `examples/cli_demo.sh` now also runs `radar_compare_cli`.

### Notes
- The educational simplification continues: the ray-tracing path uses
  the unchanged `power = product_of_reflectivities / range^4` model and
  does not implement the full radar equation. The closed loop here is
  about **scene-to-detection**, not about RF physics fidelity.

## [0.3.0] - 2026-05-05

Frame-by-frame motion + tracking. Adds the missing piece between "one
frame of detections" and "objects with persistent identities". Also
introduces a JSON-based scene description format that v0.4's ray-tracing
loop will reuse.

### Added
- `radarcore::tracking` library (new top-level module):
  - `Track` with lifecycle states (Tentative / Confirmed / Coasted /
    Deleted) and 4D state vector.
  - `KalmanCV` — constant-velocity Kalman filter with discrete white-noise
    process model. Provides predict / update / Mahalanobis distance.
  - `hungarian_assign` — rectangular Jonker-Volgenant assignment with
    finite "big M" sentinels for forbidden edges.
  - `Tracker` — global nearest-neighbour multi-target tracker driven by
    Kalman + Hungarian, with M-of-N confirmation, miss-budget coasting,
    and spawn suppression to absorb sidelobe-driven duplicates.
- `radarcore::scene::DynamicScene` and `parse_scene_json` — minimal JSON
  parser supporting line comments, mapping a scene description into
  per-frame target snapshots.
- `radar_track_cli` — end-to-end CLI: scene JSON -> per-frame FMCW
  pipeline -> Cartesian conversion -> tracker, emitting either text or
  JSON output of detections plus confirmed tracks per frame.
- `examples/scenes/two_targets.json` and `examples/scenes/README.md`.
- Python visualiser now plots track histories with one coloured polyline
  per track id, plus a detections / confirmed-tracks count vs time panel.
- 24 new unit tests covering Kalman state evolution, Hungarian on square
  / rectangular / forbidden-edge cases, full Tracker dynamics including
  coasting and spawn suppression, and JSON scene parsing.

### Changed
- `radarcore::scene` now depends on `radarcore::signal` (it produces
  `signal::TargetSpec` lists from a parsed dynamic scene).
- The `Tracker` config gained `spawn_min_distance_m` (default 1.5 m) so
  that a single strong physical target whose sidelobes show up on
  multiple CFAR cells produces one track, not several.

### Notes
- The current tracker uses CV (constant velocity) only. Constant-turn
  and constant-acceleration models are tracked for v0.5 along with IMM
  filtering. The interface is intentionally narrow so swapping in an
  EKF or UKF for those models will not change the public API surface.

## [0.2.0] - 2026-05-05

End-to-end FMCW pipeline. Adds the entire chain that was sketched but
empty in v0.1: chirp model, multi-channel synthesis, Range-Doppler
processing, angle estimation, CFAR detection, peak clustering, and a
combined CLI.

### Added
- `radarcore::signal::FmcwChirp` — typed FMCW chirp parameters with
  textbook-derived range/velocity resolution and ambiguity bounds.
- `radarcore::signal::FmcwSynthesizer` — analytical 4-channel IQ cube
  generator for arbitrary point-target lists, plus optional additive
  complex Gaussian noise.
- `radarcore::signal::IqCube` — densely-packed [Nrx][Nchirp][Nsample]
  buffer used as the canonical interface between synthesis and processing.
- `radarcore::processing::compute_range_doppler` — windowed 2D-FFT
  (Range x Doppler), with FFT-shift and per-rx complex output preserved.
- `radarcore::processing::angle_fft_at_cell` — Angle-FFT with arbitrary
  zero-padding, returning a sorted (azimuth, magnitude) spectrum.
- `radarcore::processing::ca_cfar_2d` — 2D Cell-Averaging CFAR detector
  with configurable training and guard widths.
- `radarcore::processing::cluster_cfar_detections` — Union-Find based
  adjacency clustering so that one strong target produces one peak.
- `radar_fmcw_cli` — end-to-end CLI: targets -> 4ch IQ -> R-D-A FFT ->
  CFAR -> clustering -> per-detection angle estimation, with `--json`,
  `--dump-rdm`, `--top-n`, and noise/threshold knobs.
- Python visualiser now plots Range-Doppler maps (positive-range half,
  in dB) with detection overlays.
- 28 new unit tests covering chirp formulas, synthesis linearity,
  per-axis phase ramps, R-D recovery, angle estimation, CFAR, and
  clustering.

### Changed
- `RangeDopplerAxes` now exposes both the *theoretical* range resolution
  (`range_resolution_m`, set by chirp bandwidth) and the per-FFT-bin
  spacing (`range_bin_spacing_m`). The two coincide only when the FFT
  length matches the IF Nyquist budget exactly; in general they differ.
- `FmcwChirp::max_range_m()` now correctly reports the **IF Nyquist**
  limit (`fs / 2 * c / (2 * slope)`) instead of the full sample-rate
  derived value, matching the usable Range-FFT half-spectrum.

### Notes
- Doppler ambiguity unwrapping and per-target Angle-FFT side-lobe
  suppression are scheduled for v0.3 (when frame-by-frame tracking
  enters the picture).

## [0.1.0] - 2026-05-05

Initial public release. Establishes the project skeleton, the build system,
and the unit-test harness. Functionality is limited to the components that
existed in the prototype codebases (signal generators, biquad filter,
1D FFT, 1D peak detection, 2D ray tracer); the tracker, FMCW chirp model,
multi-channel signal model, and angle estimation are scheduled for v0.2
and beyond.

### Added
- CMake build (`>=3.20`, C++20) for Linux, Windows, macOS.
- `radarcore::dsp` static library with:
  - Cooley-Tukey radix-2 FFT supporting Backward / Forward / Ortho
    normalisation conventions (matches NumPy / SciPy).
  - Hann, Hamming, Blackman, Blackman-Harris windows.
  - Direct-form-I biquad IIR filter (Audio EQ Cookbook).
  - 1D peak detector with per-bin noise floor and threshold.
- `radarcore::signal` static library with:
  - Sine, step and pulse generators.
  - `RadarEngine`: sources -> (optional IQ mixer + LPF) -> FFT -> peaks.
- `radarcore::scene` static library with 2D ray tracer for circular
  targets and wall segments, supporting up to N reflection bounces.
- `radar_c_api` shared library exposing a stable, versioned C ABI.
- CLI executables `radar_signal_cli` and `radar_raytrace_cli`.
- GoogleTest suite covering FFT, windows, filters, generators, geometry,
  intersection, ray tracer, and the radar engine.
- GitHub Actions CI matrix (Ubuntu / Windows / macOS, Debug / Release).
- Apache-2.0 license, NOTICE, README in English and Japanese.

### Fixed (relative to the prototype codebases this descends from)
- FFT normalisation is now standard and selectable; the prototype hard-coded
  a non-standard 1/N forward scaling.
- Peak detector boundary handling is well-defined and tested; the prototype
  used a hand-rolled boundary scan that depended on a magic 128-element
  buffer.
- Quadrature mixer phase convention now puts the difference component on
  the positive side of the spectrum (FMCW baseband convention), so the
  half-spectrum output is meaningful.
- Build-system bit-rot: prototype ZIPs included `build/` artifacts and
  required Eigen even when no module used it.

### Notes
- The simplified `power = product_of_reflectivities / range^4` model used
  by the ray tracer is intentionally not the full radar equation; it is a
  placeholder for educational use, to be replaced in v0.4 by the analytical
  signal-synthesis path driven from the same scene description.
