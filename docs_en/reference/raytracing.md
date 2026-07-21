# The scene module — 2D ray tracing (an alternative analysis method)

`radarcore::scene` provides **another analysis path that does not go through
signal-waveform synthesis**. In contrast to the main `signal → processing`
pipeline, here we work directly in the **world of geometric shapes** to find
"what is in which direction."

The CLI is `radar_raytrace_cli`, which can be run independently of the main
pipeline.

---

## 1. Where it fits

```
                    Main pipeline (signal level)
  Scene ground truth ──→ ① signal synthesis ──→ ② FFT ──→ ③ CFAR ──→ point cloud ──→ shape tracking

                       Alternative analysis method
  Scene geometry ──→ ray tracing ──→ detection ──→ (can connect to the same downstream stage)
```

The relationship between the two:

| Aspect | Main pipeline (`signal + processing`) | Ray tracing (`scene`) |
|------|-----------------------------|--------------------|
| Input | List of point reflectors (`TargetSpec`) | Geometric shapes: circles, line segments, walls, etc. |
| Path | IQ signal waveform + noise + FFT + CFAR | Intersection tests between rays and geometry |
| Output | Detections with range, velocity, angle, SNR | Detections with range and angle (velocity supplied separately) |
| Noise | Arises naturally at the signal level | None (deliberately not added by design) |
| Use | Reproducing behavior close to real hardware, validating signal-processing algorithms | Education, debugging, cross-checking the main pipeline's results |

**It is useful both for "checking the main pipeline's answers" and for
"intuitively understanding the algorithms."**

---

## 2. Main API

| Type / function | Role |
|----------|------|
| `Vec2` | 2D vector (`include/radarcore/scene/geometry.hpp`) |
| `Ray2D` | A ray (origin + direction) (`geometry.hpp`) |
| `Circle`, `LineSegment`, `WorldObject` | Geometric shapes (`objects.hpp`) |
| `intersect_circle`, `intersect_segment` | Intersection tests between a ray and a shape (`intersection.hpp`) |
| `RadarRayTracer2D` | Scene scanning by angular sweep (`raytracer.hpp`) |
| `DynamicScene` | A time-evolving scene (constant-velocity linear motion) (`dynamic_scene.hpp`) |
| `scene_to_targets` | Converts ray-tracing results into `signal::TargetSpec` form (`scene_to_targets.hpp`) |

---

## 3. Using the ray tracer

Minimal example:

```cpp
#include "radarcore/scene/raytracer.hpp"

radarcore::scene::RadarRayTracer2D tracer;
tracer.add_circle({{20.0, 5.0}, 0.5});      // point target of radius 0.5 m
tracer.add_segment({{10.0, -5.0}, {30.0, -5.0}});  // wall

// Sweep the scene over ±60° FOV with 241 beams
auto scan = tracer.scan(/*fov_deg=*/120.0,
                        /*ray_count=*/241,
                        /*max_bounce=*/1);

for (const auto& d : scan.detections) {
    // d.range_m, d.azimuth_rad, d.hit_point …
}
```

Increasing `max_bounce` allows multi-bounce reflections (up to second-order
reflections) to be considered. This is useful for simple simulations of glass or
corner cubes.

---

## 4. Dynamic scenes and connecting to the main pipeline

A time-evolving scene (`DynamicScene`) holds each object's **position, velocity,
and geometry**, and you can take a snapshot at any time $`t`$.

```cpp
radarcore::scene::DynamicScene world;
world.add_object(/* circle target in constant-velocity linear motion */);
auto snap = world.snapshot(/*t_s=*/0.5);
```

By converting this snapshot into a list of `signal::TargetSpec` with
`scene_to_targets`, it becomes **input that can be fed into the main pipeline**.
By connecting ray tracing → signal synthesis → FFT → CFAR, you can also build a
hybrid path that "turns geometry into signals based on physics."

---

## 5. Notes

- Ray tracing alone produces **no noise and no clutter**. To create the
  main pipeline's "sporadic ~640-point cloud," you need the main path that adds
  signal-level noise.
- It is 2D. Elevation is not handled (for future 3D extension, see
  [`architecture.md`](architecture.md) §"Future design").
- Velocity information must be supplied by the scene (it cannot be determined
  from the ray geometry alone).

---

## 6. Related

- Introduction: [07. Pipeline Overview](../intro/07-pipeline-overview.md) §7.3
- Alternative path: [signal-synthesis.md](signal-synthesis.md), [detection-pipeline.md](detection-pipeline.md)
- Shape tracking (shared downstream stage): [object-shape.md](object-shape.md)
