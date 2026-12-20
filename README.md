# open-radar-sim

> An educational C++20 library for learning automotive millimeter-wave radar
> signal processing end to end — from a single sine wave to multi-target tracking.

[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-blue.svg)]()
[![Status: alpha](https://img.shields.io/badge/status-alpha-orange.svg)]()

> **日本語版は [README.ja.md](README.ja.md) を参照してください。**

---

## Why this project exists

Most open radar projects are either **signal-processing only** (assume you
already have raw ADC samples from real hardware) or **scenario-only**
(assume the detection list is given to you). This project bridges that gap
by walking the learner through each stage of the radar pipeline in the same
order radar engineering courses teach it:

```
        physical scene
              │
              ▼
     ┌────────────────────┐
     │  Ray-tracing       │  ← apps/cli_raytrace  (Demo D)
     │  scene generator   │
     └────────────────────┘
              │  (range, angle, RCS, doppler) per target
              ▼
     ┌────────────────────┐
     │  FMCW IQ           │
     │  signal synthesis  │  ← libradarcore_signal
     └────────────────────┘
              │  4-ch IQ samples [Nrx][Nchirp][Nsample]
              ▼
     ┌────────────────────┐
     │  Range / Doppler / │  ← libradarcore_dsp + libradarcore_processing
     │  Angle FFT, CFAR   │
     └────────────────────┘
              │  detections
              ▼
     ┌────────────────────┐
     │  Clustering,       │  ← libradarcore_shape  (Demo E)
     │  L-shape fit,      │
     │  Shape tracking    │
     └────────────────────┘
              │
              ▼
       tracked objects
```

---

## Demos

| Demo | Binary | Content |
|------|--------|---------|
| A | `radar_signal_cli` | Frequency mixing: 150 Hz × 200 Hz LO → 50 Hz + 350 Hz |
| B | `radar_2dfft_cli`  | 2D FFT Range-Doppler map: 3 targets (15m/+8m/s, 15m/−5m/s, 35m/+3m/s) |
| C | `radar_angle_cli`  | Angle estimation: 1TX/2RX ULA, targets at 45° and 60° |
| D | `radar_raytrace_cli` | 2D ray-tracing scene (point targets + walls) |
| E | `radar_pipeline_cli` | Full FMCW pipeline: IQ synthesis → FFT → CFAR → clustering → shape tracking |
| F | `radar_imaging_cli` | 4D imaging radar: 512-element MIMO virtual array → azimuth + elevation → 3D point cloud → 3D tracking |

---

## Status

Current features:

- Signal generators + biquad IIR filter
- Cooley-Tukey radix-2 FFT (selectable normalisation)
- 1D peak detector
- FMCW chirp model with textbook range/velocity formulas
- Multi-channel IQ synthesis on a uniform linear array (`FmcwSynthesizer`)
- Range-Doppler-Angle FFT pipeline
- CA-CFAR 2D detector + adjacency clustering
- Euclidean point clustering + L-shape fitting + shape tracking (`ShapeTracker`)
- 2D ray-tracing scene generator (point targets + walls)
- JSON scene description format
- C ABI shared library (`radar_c_api`)
- CLI tools: `radar_signal_cli`, `radar_2dfft_cli`, `radar_angle_cli`,
  `radar_raytrace_cli`, `radar_pipeline_cli`, `radar_imaging_cli`
- 4D imaging radar: MIMO virtual arrays, joint azimuth/elevation estimation
  (2-D FFT, NLS, ESPRIT), 3D boxes and height tracking
- GoogleTest-based unit tests
- CMake build for Windows / Linux / macOS

---

## Quick start

### Prerequisites

- CMake >= 3.20
- A C++20 compiler (GCC 11+, Clang 14+, MSVC 19.30+ / Visual Studio 2022)
- Internet connection on first build (Eigen, GoogleTest fetched via CMake)
- Python 3 + `matplotlib` + `numpy` (visualisation only)

### Build & run — Windows (recommended)

```powershell
# From the repository root (open-radar-sim/)
.\build_and_run.ps1                     # build + run all demos A–F
.\build_and_run.ps1 -SkipBuild          # skip cmake, re-run demos
.\build_and_run.ps1 -Demo 2             # run Demo B only
.\build_and_run.ps1 -ShowPlots          # open PNGs after generation
.\build_and_run.ps1 -Movie              # also produce movies for Demos E and F
.\build_and_run.ps1 -CleanBuild         # wipe build/, then rebuild
```

### Build & run — Linux / macOS

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release \
    -DRADARCORE_BUILD_APPS=ON \
    -DRADARCORE_BUILD_TESTS=OFF
cmake --build build -j

# Full pipeline demo
./build/bin/radar_pipeline_cli --frames 20 --out build/demo_outputs

# Visualise with Python
pip install -r tools/viz/requirements.txt
python tools/viz/render.py --in build/demo_outputs --movie
```

### With tests

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release \
    -DRADARCORE_BUILD_APPS=ON \
    -DRADARCORE_BUILD_TESTS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

---

## Demo output preview

| Demo A: Frequency mixing (raw FFT spectrum) | Demo B: 2D FFT (Range-Doppler map) |
|---------------------------------------------|------------------------------------|
| ![spectrum](docs_en/images/demoA_spectrum_raw.png) | ![rdmap](docs_en/images/demoB_rdmap.png) |

| Demo C: Angle estimation (ULA phase difference) | Demo D: 2D Ray-tracing scan |
|-------------------------------------------------|-----------------------------|
| ![angle](docs_en/images/demoC_angle.png) | ![scan](docs_en/images/demoD_scan.png) |

| Demo E: FMCW full pipeline (IQ synth → FFT → CFAR → clustering → shape tracking) |
|---------------------------------------------------------------------------------|
| ![tracking](docs_en/images/demoE_tracking.gif) |

| Demo F: 4D imaging radar — a stopped car (red) told apart from the sign above it (green) |
|---------------------------------------------------------------------------------|
| ![imaging](docs_en/images/demoF_imaging.gif) |

Design, scores and limitations: [`imaging-radar.md`](docs_en/reference/imaging-radar.md)

---

## Project layout

```
open-radar-sim/
├── include/radarcore/          public headers (API surface)
│   ├── core/                   common types and constants
│   ├── dsp/                    FFT, filters, windows
│   ├── signal/                 RadarEngine, FmcwChirp, FmcwSynthesizer, IqCube
│   ├── scene/                  geometry, RadarRayTracer2D, DynamicScene
│   ├── processing/             range/doppler/angle FFT, CFAR
│   ├── tracking/               Kalman, Hungarian, GNN Tracker
│   └── shape/                  clustering, L-shape fitting, ShapeTracker
├── src/                        implementations
├── apps/                       CLI executables
│   ├── cli_signal/             Demo A — radar_signal_cli
│   ├── cli_2dfft/              Demo B — radar_2dfft_cli
│   ├── cli_angle/              Demo C — radar_angle_cli
│   ├── cli_raytrace/           Demo D — radar_raytrace_cli
│   ├── cli_pipeline/           Demo E — radar_pipeline_cli
│   └── cli_imaging/            Demo F — radar_imaging_cli
├── bindings/c/                 stable C ABI (radar_c_api)
├── bindings/python/            pybind11 bindings (reserved)
├── tests/                      GoogleTest unit tests
├── examples/scenes/            JSON scene files (DynamicScene format)
├── docs_en/                    theory notes and reference docs (English)
├── docs_ja/                    theory notes and reference docs (Japanese)
├── tools/viz/                  Python visualiser (render.py)
├── CMakeLists.txt              top-level CMake build
├── build.ps1 / run.ps1         configure/build and run helpers
└── build_and_run.ps1           build + run all demos + visualize (Windows, one shot)
```

---

## License

Apache License 2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE).

## Acknowledgments

The signal-processing and ray-tracing modules were written from published
literature, standards, and reference designs. They have been re-organised,
tested, and documented for educational use.

## Development note

Development of this repository was assisted by [Claude Code](https://claude.com/claude-code). Design, implementation, and verification decisions are the author's own.
