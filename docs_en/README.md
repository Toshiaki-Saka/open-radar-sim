# open-radar-sim Documentation

> **日本語版: [../docs_ja/README.md](../docs_ja/README.md)**

This documentation has a two-layer structure. Choose based on what you are trying to do.

## Getting Started — Read This First (`intro/`)

A step-by-step explanation of what the radar is doing and where its theory comes
from, starting from the derivation of the equations. The material builds up in
the order Fourier series → Fourier transform → DFT and FFT → application to
radar.

| Document | Content |
|--------------|------|
| [`intro/01-fourier-series.md`](intro/01-fourier-series.md) | Derivation of the Fourier series — why a function can be represented with trigonometric functions |
| [`intro/02-complex-fourier.md`](intro/02-complex-fourier.md) | Complex Fourier series — Euler's formula makes the computation much simpler |
| [`intro/03-fourier-transform.md`](intro/03-fourier-transform.md) | Fourier transform — letting the period go to infinity |
| [`intro/04-dft-and-fft.md`](intro/04-dft-and-fft.md) | Discrete Fourier transform and FFT |
| [`intro/05-fft-in-radar.md`](intro/05-fft-in-radar.md) | How the FFT is used in radar signal processing |
| [`intro/06-fmcw-basics.md`](intro/06-fmcw-basics.md) | Basics of FMCW radar — how range, velocity, and angle are measured |
| [`intro/07-pipeline-overview.md`](intro/07-pipeline-overview.md) | The overall pipeline diagram of this repository and its correspondence to the code |
| [`intro/08-tracking.md`](intro/08-tracking.md) | Multi-target tracking — Kalman filter, GNN, track lifecycle |

## Reference — Implementation Details (`reference/`)

Explains the design decisions, APIs, and meaning of the parameters of each
module. Refer to these when reading or extending the implementation.

| Document | Content |
|--------------|------|
| [`reference/architecture.md`](reference/architecture.md) | Overall library architecture and dependencies |
| [`reference/signal-synthesis.md`](reference/signal-synthesis.md) | `signal` module — synthesis of IQ signal waveforms |
| [`reference/detection-pipeline.md`](reference/detection-pipeline.md) | `processing` module — Range-Doppler FFT, CFAR, angle estimation |
| [`reference/object-shape.md`](reference/object-shape.md) | `shape` module — clustering, L-shape fitting, shape tracking |
| [`reference/tracking.md`](reference/tracking.md) | `tracking` module — KalmanCV, Jonker-Volgenant assignment, all Tracker attributes |
| [`reference/imaging-radar.md`](reference/imaging-radar.md) | 4D imaging radar — MIMO virtual array, elevation, 3D boxes and tracking |
| [`reference/raytracing.md`](reference/raytracing.md) | `scene` module — 2D ray tracing as an alternative analysis method |
| [`reference/tools-visualization.md`](reference/tools-visualization.md) | Python visualization tool (`tools/viz/render.py`) |
| [`reference/glossary.md`](reference/glossary.md) | Glossary |

## Functional Safety (`safety/`)

Collects the functional-safety analysis, requirements, and design decisions.

| Document | Content |
|--------------|------|
| [`safety/functional-safety.md`](safety/functional-safety.md) | HARA, safety goals, ASIL classification, safety mechanisms (WIP) |

## Reference Materials

The getting-started material and part of the reference are based on the following
sources.

- TI TIDEP-01034 "Entry-level blind-spot detection reference design using mmWave radar" (document JAJU937, 2024)
- Self-authored material "Fourier Series and Transforms" (2020), written from published literature
- Self-authored material "Automotive Radar Systems", written from published literature

---

## Quick Start

The shortest path to build the library and run the mainline demo:

```bash
# 1. Build
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j

# 2. Run the pipeline (produces CSV)
./build/bin/radar_pipeline_cli --frames 20 --out build/demo_outputs

# 3. Visualize (PNG sequence and MP4/GIF)
pip install -r tools/viz/requirements.txt
python tools/viz/render.py --in build/demo_outputs --movie
```

For details, see [`intro/07-pipeline-overview.md`](intro/07-pipeline-overview.md).
