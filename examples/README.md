# Examples

> **日本語版: [README.ja.md](README.ja.md)**

## Scene files (`scenes/`)

These scene files describe targets in constant-velocity linear motion and can
be loaded by the `DynamicScene` class (which includes a JSON parser). Use them
as examples of the library's JSON scene format.

| File | Content |
|------|---------|
| `scenes/two_targets.json` | 2 targets (different range and velocity) |
| `scenes/wall_occlusion.json` | 2 targets including occlusion by a wall |

```cpp
// Usage example (C++)
#include "radarcore/scene/dynamic_scene.hpp"
auto scene = radarcore::scene::parse_scene_json("scenes/two_targets.json");
auto targets = scene.snapshot(/*t=*/0.0);
```

## HTML viewer (`radar_viewer.html`)

Open it in a browser to explore the results of Demos A–F interactively; nothing
to install and no network access. Sample results are embedded. To view your own,
choose `build/demo_outputs` with the folder button (「結果フォルダを開く」). The
interface is in Japanese.

## Running the demos

On **Windows**, `build_and_run.ps1` in the repository root (`open-radar-sim/`)
runs all of the demos at once.

```powershell
# Run from the open-radar-sim/ directory
.\build_and_run.ps1                     # run all demos A–F
.\build_and_run.ps1 -SkipBuild -Demo 5  # re-run Demo E only
```

On **Linux / macOS**, build from the repository root and then call each binary directly.

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release -DRADARCORE_BUILD_APPS=ON
cmake --build build -j

./build/bin/radar_signal_cli --sig 150 --base 200 --period 0.0005 --window 4096 --json
./build/bin/radar_2dfft_cli --json
./build/bin/radar_angle_cli --json
./build/bin/radar_raytrace_cli --fov 90 --rays 121 --json
./build/bin/radar_pipeline_cli --frames 20 --out build/demo_outputs
./build/bin/radar_imaging_cli --out build/demo_outputs/imaging
```

Running any binary with `--help`, or with no arguments, prints its help text.

## Python visualization

The Python code that visualizes the JSON output of Demos A–D is embedded inline
in `build_and_run.ps1`. The CSV output of Demo E is visualized with
`tools/viz/render.py`.

```bash
pip install -r tools/viz/requirements.txt
python tools/viz/render.py --in build/demo_outputs --movie
```
