# open-radar-sim - Release History

This document captures the complete development arc from v0.1 to v0.4.
The `source/` directory contains the **final v0.4.0 snapshot** with all
features integrated. The notes below describe what was added at each
milestone, file-by-file, for review purposes.

---

## v0.1.0 — Repository scaffolding (foundation)

**Theme**: Take the three prototype ZIPs (signal generators 005, biquad
006, ray tracer 041) and turn them into a proper CMake project with
public headers, tests, a stable C ABI, and CI.

### Modules introduced

| Module | Files | Notes |
|---|---|---|
| `radarcore::core` | `include/radarcore/core/types.hpp` | Common typedefs, constants (kSpeedOfLight, kPi, kRadToDeg) |
| `radarcore::dsp` | `include/radarcore/dsp/{fft,filter,window}.hpp`<br>`src/dsp/*.cpp` | Cooley-Tukey radix-2 FFT (forward/inverse, 3 normalizations), biquad IIR, Hann/Hamming/Blackman windows |
| `radarcore::signal` | `include/radarcore/signal/{generator,radar_engine}.hpp`<br>`src/signal/*.cpp` | Sine/step/pulse generators + simple radar engine façade |
| `radarcore::scene` | `include/radarcore/scene/{geometry,intersection,objects,raytracer}.hpp`<br>`src/scene/*.cpp` | 2D ray tracer (point targets + walls), `RadarRayTracer2D::scan(fov, rays, bounce)` |
| `bindings/c` | `radar_c_api.h/.cpp` | Stable C ABI for FFI consumers |
| `apps/cli_signal` | | CLI: 1D signal generation + FFT |
| `apps/cli_raytrace` | | CLI: 2D ray-tracing scan |

**Tests**: 66 GoogleTest unit tests.
**CI**: GitHub Actions matrix Linux/Windows/macOS × Debug/Release.

---

## v0.2.0 — FMCW + Range-Doppler-Angle pipeline

**Theme**: Implement the textbook FMCW radar processing chain end-to-end.

### Modules introduced (added on top of v0.1)

| Module | Files | Notes |
|---|---|---|
| `signal::FmcwChirp` | `include/radarcore/signal/fmcw_chirp.hpp` | Chirp parameters with theoretical formulas: `range_resolution_m()`, `velocity_resolution_mps()`, `max_range_m()` (IF Nyquist limit, fixed in v0.2 from naive `fs * c / (2 * slope)` to `fs/2 * c / (2 * slope)`), `max_velocity_mps()` |
| `signal::FmcwSynthesizer` | `include/radarcore/signal/multichannel.hpp`<br>`src/signal/multichannel.cpp` | 4-channel ULA IQ synthesis from `TargetSpec[]`, optional complex Gaussian noise |
| `signal::IqCube` | (same header) | Densely packed `[Nrx][Nchirp][Nsample]` row-major buffer |
| `processing::compute_range_doppler` | `include/radarcore/processing/range_doppler.hpp`<br>`src/processing/range_doppler.cpp` | Windowed 2D-FFT (Range × Doppler) with FFT-shift |
| `processing::angle_fft_at_cell` | `include/radarcore/processing/angle_fft.hpp`<br>`src/processing/angle_fft.cpp` | Per-cell Angle-FFT with arbitrary zero-padding |
| `processing::ca_cfar_2d` | `include/radarcore/processing/cfar.hpp`<br>`src/processing/cfar.cpp` | 2D CA-CFAR detector |
| `processing::cluster_cfar_detections` | `include/radarcore/processing/cluster.hpp`<br>`src/processing/cluster.cpp` | Union-Find adjacency clustering |
| `apps/cli_fmcw` | | End-to-end FMCW pipeline CLI with `--top-n`, `--noise`, `--cfar-thr`, `--dump-rdm` |

**Tests**: 94 (66 v0.1 + 28 new in v0.2).

**Bug discovered and fixed**: Without clustering, one strong target produces 100+ adjacent CFAR cells. The v0.2 Union-Find clusterer reduces 192 raw cells → 7 clusters in the demo scene.

---

## v0.3.0 — Frame-by-frame tracking

**Theme**: Time-series scenes, Kalman filtering, and multi-target tracking.

### Modules introduced

| Module | Files | Notes |
|---|---|---|
| `tracking::Track` | `include/radarcore/tracking/track.hpp` | 4D state `[x, y, vx, vy]`, lifecycle states (Tentative/Confirmed/Coasted/Deleted) |
| `tracking::KalmanCV` | `include/radarcore/tracking/kalman.hpp`<br>`src/tracking/kalman.cpp` | Constant-velocity Kalman filter, Eigen-based, discrete white noise process model |
| `tracking::hungarian_assign` | `include/radarcore/tracking/hungarian.hpp`<br>`src/tracking/hungarian.cpp` | Jonker-Volgenant rectangular assignment with **finite "big M" sentinels** for forbidden edges (using `+inf` causes numerical instability in the dual updates) |
| `tracking::Tracker` | `include/radarcore/tracking/tracker.hpp`<br>`src/tracking/tracker.cpp` | GNN multi-target tracker with M-of-N confirmation, miss-budget coasting, and same-frame spawn suppression |
| `scene::DynamicScene` | `include/radarcore/scene/dynamic_scene.hpp`<br>`src/scene/dynamic_scene.cpp` | JSON scene description (self-written parser supporting `// comments`), CV motion model, `snapshot(t) -> TargetSpec[]` |
| `apps/cli_track` | | Frame loop CLI: scene JSON → FMCW pipeline → Cartesian conversion → tracker |
| `examples/scenes/two_targets.json` | | Sample scene |

**Dependency added**: Eigen 3.4 (only for `radarcore::tracking`).

**Tests**: 118 (94 v0.2 + 24 new in v0.3).

**Bugs discovered and fixed**:
1. Hungarian with `+inf` cells caused infinite loops in dual updates → switched to finite big-M.
2. CFAR sidelobes around strong targets created duplicate Tentative tracks → added `spawn_min_distance_m` (also checks same-frame just-spawned tentatives).
3. Track histories getting clipped because Kalman gates were too tight → tuned CLI defaults to `gate_chi2=16`, `process_noise_std=3.0`, `max_misses_before_delete=6`.

---

## v0.4.0 — Closed-loop ray-tracing source

**Theme**: Same downstream pipeline, two source paths (analytical vs ray-tracing).

### Modules introduced

| Module | Files | Notes |
|---|---|---|
| `scene::DynamicTarget::radius_m` | (extension to existing) | Physical radius for ray-tracing; analytical path treats targets as points |
| `scene::DynamicWall` | (new struct in dynamic_scene.hpp) | Static wall as line segment with reflectivity; only ray-tracing path honours walls |
| `scene::build_tracer_at(scene, t)` | `include/radarcore/scene/scene_to_targets.hpp`<br>`src/scene/scene_to_targets.cpp` | Constructs a `RadarRayTracer2D` matching the scene at time `t` |
| `scene::raytrace_to_targets()` | (same file) | **The closed-loop adapter**: runs the ray tracer, converts hit list to `TargetSpec[]`. Doppler is taken from the matching DynamicTarget's truth velocity, projected onto the **outgoing-ray direction** (so bounce paths get a consistent apparent radial velocity) |
| `apps/cli_track --source` | | Flag to switch between `analytical` (default) and `raytracing` |
| `apps/cli_compare` | | Runs both paths over the same scene with **independent trackers**, emits side-by-side JSON |
| `examples/scenes/wall_occlusion.json` | | Demo scene where a wall occludes one of two targets |

**Tests**: 126 (118 v0.3 + 8 new in v0.4).

**Demo verification**: On `wall_occlusion.json` at the final frame:
- Analytical synthesis (ignores wall): detects both targets → 2 confirmed tracks
- Ray-tracing (honours line-of-sight): detects only the visible target → 1 confirmed track

This is the v0.4 educational payoff: the same downstream pipeline produces visibly different tracking outputs depending on whether the source path models occlusion.

---

## File summary

```
source/
├── README.md, README.ja.md      Top-level documentation (English + 日本語)
├── CHANGELOG.md                 Per-version changelog (v0.1 .. v0.4)
├── CMakeLists.txt               Project root (version 0.4.0)
├── LICENSE, NOTICE              Apache-2.0 + attribution
├── .license_header.txt          File header template
├── include/radarcore/           Public headers
│   ├── core/                    Common types
│   ├── dsp/                     FFT, windows, biquad
│   ├── signal/                  Generators, FMCW chirp, 4ch IQ
│   ├── scene/                   Geometry, ray tracer, dynamic scenes,
│   │                            scene_to_targets adapter
│   ├── processing/              Range-Doppler, Angle-FFT, CFAR, clustering
│   └── tracking/                Track, KalmanCV, Hungarian, Tracker
├── src/                         Implementations (mirrors include/)
├── apps/                        CLI executables (signal, raytrace, fmcw,
│                                track, compare)
├── bindings/c/                  Stable C ABI
├── tests/                       126 GoogleTest unit tests
├── examples/
│   ├── cli_demo.sh              One-shot demo runner
│   ├── python_visualize.py      matplotlib-based visualiser
│   └── scenes/                  JSON scene descriptions
├── docs/
│   ├── architecture.md          Module dependency graph + per-module notes
│   └── images/                  Demo PNGs (used by READMEs)
└── .github/workflows/ci.yml     CI matrix
```

## Build verification (final)

```
$ cmake -B build -DCMAKE_BUILD_TYPE=Release \
    -DRADARCORE_BUILD_TESTS=ON \
    -DRADARCORE_BUILD_APPS=ON \
    -DRADARCORE_BUILD_C_API=ON \
    -DRADARCORE_WARNINGS_AS_ERRORS=ON
$ cmake --build build -j
  (no warnings)
$ ctest --test-dir build
  100% tests passed, 0 tests failed out of 126
  Total Test time (real) =   0.38 sec
```

All six binaries built: `radar_signal_cli`, `radar_raytrace_cli`,
`radar_fmcw_cli`, `radar_track_cli`, `radar_compare_cli`,
`radarcore_tests`.
