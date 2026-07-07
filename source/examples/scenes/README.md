# Scene description files

This document specifies a small JSON dialect for scene descriptions.

> **Note:** the `radar_track_cli` / `radar_compare_cli` tools referenced below
> are from an earlier (v0.3) design and are **not currently built**. No shipped
> CLI consumes this format yet; `scene::parse_scene_json` is the loader that
> `scene::DynamicScene` uses. The schema is retained as the intended format.

## Coordinate system

The radar is at the origin `(0, 0)`, with `+x` as boresight (looking
forward) and `+y` to the left. Distances are in metres, velocities in
metres per second, time in seconds.

## Schema

```jsonc
{
    "duration":   2.0,        // total simulation time, seconds (default 2.0)
    "frame_rate": 20,         // frames per second (default 20)

    "targets": [
        {
            "name":   "car_ahead",
            "x":      50.0,   // initial x position [m]
            "y":       5.0,   // initial y position [m]
            "vx":    -15.0,   // x velocity [m/s]
            "vy":      0.0,   // y velocity [m/s]
            "rcs":     1.0,   // radar cross section [m^2] (default 1.0)
            "radius":  0.5    // physical radius for ray tracing [m]
                              // (default 0.5; ignored by analytical path)
        }
    ],

    "walls": [                // optional, ray-tracing path only
        {
            "name":         "barrier",
            "x1":  10.0, "y1": 0.0,
            "x2":  10.0, "y2": 5.0,
            "reflectivity": 0.5
        }
    ]
}
```

`targets` is the only required field. Each target also accepts the
defaults `x=0`, `y=0`, `vx=0`, `vy=0`, `rcs=1.0`, `radius=0.5`,
`name="target"`. Walls are entirely optional; they only affect the
ray-tracing source path (`radar_track_cli --source raytracing` and
`radar_compare_cli`).

## Comments

Line comments starting with `//` are accepted. They are not standard
JSON, so do not feed scene files to a strict validator unless you strip
them first.

## Motion model

In v0.3 every target moves with constant velocity:

    $$x(t) = x_0 + v_x t$$
    $$y(t) = y_0 + v_y t$$

Higher-order motion (acceleration, turning) is on the v0.4+ roadmap.

## Examples

* `two_targets.json` — two open-air targets with crossing trajectories.
  Both source paths produce nearly identical detections.
* `wall_occlusion.json` — a wall blocks line-of-sight to one target.
  Use this with `radar_compare_cli` to see analytical-vs-raytracing
  diverge: the analytical path "sees" the target through the wall, the
  ray-tracing path does not.
