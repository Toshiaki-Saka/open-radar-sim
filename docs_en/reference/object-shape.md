# Object Shape Extraction and Tracking (the shape module)

`radarcore::shape` is a module that estimates an **object's shape (an oriented
rectangle)** from the radar point cloud and tracks it over time.

Whereas the conventional `tracking` module follows points on a "one detection =
one track" basis, the `shape` module treats "a group of points = one object,"
estimating a vehicle's width, length, heading angle, and reference point. It
produces output equivalent to the "VCAN Tracks (ID / Size W×L / Head / Ref.P /
Pos)" display shown by real automotive-radar GUIs.

For the theoretical background, see the introductory chapters
[06. FMCW Radar Basics](../intro/06-fmcw-basics.md) and
[05. FFT in Radar](../intro/05-fft-in-radar.md); for terminology, see
[`glossary.md`](glossary.md).

---

## 1. Why track "shape" instead of just the "point cloud"

When a vehicle is viewed by radar, only two faces of the body are visible—one
side and the front/rear face—so the point cloud is distributed in an **L
shape**. Following points one at a time cannot tell you "how large the object is
or which way it is facing."

The `shape` module fits an **oriented rectangle (OrientedBox)** to the L-shaped
point cloud, thereby representing the point cloud as a single vehicle. This
yields the "object outline and direction of travel" needed for alert decisions
and path prediction.

```
   Vehicle point cloud seen by radar     L-shape fit estimates a rectangle
                                    ┌────────────────────┐
       · · · · · · · ·              │ · · · · · · · · ·   │ ← side face
                     ·              │                  ·  │
                     ·       ───▶   │                  ·  │ ← front/rear face
                     ·              └────────────────────┘
                                       width W, length L, heading angle
```

---

## 2. Processing flow

```
  Point cloud (PointCloud2D, ~640 points/frame)
        │
        ▼
  ┌──────────────────────┐   shape/euclidean_cluster.cpp
  │ Euclidean clustering │   Group spatially close points into one object
  │                      │   candidate (density-based, DBSCAN-equivalent)
  └──────────┬───────────┘
             │  List of PointCluster
             ▼
  ┌──────────────────────┐   shape/l_shape_fit.cpp
  │ L-shape fit          │   Fit an oriented rectangle to each cluster and
  │                      │   estimate width, length, heading angle
  └──────────┬───────────┘
             │  List of OrientedBox
             ▼
  ┌──────────────────────┐   shape/shape_tracker.cpp
  │ Shape tracker        │   Track rectangles over time. Center uses a
  │                      │   constant-velocity Kalman; size/angle smoothed by EMA
  └──────────┬───────────┘
             │  List of TrackedObject (ID, position, velocity, size, reference point)
             ▼
       Alert decision / visualization

  ※ The two stages (clustering + L-shape fit) can be run in one call via
    extract_objects() in shape/object_extractor.cpp.
```

---

## 3. Individual components

### 3.1 PointCloud2D / OrientedBox (`point_cloud.hpp`)

- **`Point2D`** — a single detection point in Cartesian coordinates `(x, y)`. It
  can also hold intensity (SNR).
- **`PointCloud2D`** — a collection of `Point2D`. One frame's worth of points.
- **`OrientedBox`** — the output of shape estimation. An "oriented rectangle"
  with center `(cx, cy)`, `length`, `width`, and heading angle `heading_rad`.
  `length` is always the longer side and `width` the shorter one. `corners()`
  gives the coordinates of the four corners, and
  `nearest_corner_to_origin()` gives the corner closest to the radar (the
  reference point).
- **`BoxCorner`** — the four corners of the rectangle (FrontLeft / FrontRight /
  RearLeft / RearRight). Corresponds to "Ref.P" in the real GUI.

### 3.2 Euclidean clustering (`euclidean_cluster.hpp`)

A density-based method (the clustering part of DBSCAN) that partitions the point
cloud into groups of points that have a neighbor within distance `eps_m`. It
speeds up neighbor search with a uniform spatial grid and runs in roughly O(N)
for the ~640-point scale.

Difference from `processing/cluster.hpp`: that one collapses adjacent CFAR cells
in the Range-Doppler cell plane into "one object = one point." This one
regroups a Cartesian point cloud as "one object = a cluster of multiple points."
Because shape estimation requires multiple points, the points are kept as a
group rather than being collapsed into one.

### 3.3 L-shape fit (`l_shape_fit.hpp`)

Fits an oriented rectangle to a point cluster and estimates its width, length,
and heading angle. It uses a **search-based rectangle fit** (Zhang et al., 2017).

1. Rotate the rectangle orientation θ in steps from 0 to 90 degrees (a rectangle
   has 90-degree rotational symmetry).
2. At each θ, project all points onto the rectangle's two edge directions.
3. Score the goodness of fit. Two scoring criteria are available:
   - **Variance** — the smallness of the variance of projection residuals onto
     each edge. Simple and robust (default).
   - **Closeness** — the closeness of points to their nearest edge (Zhang et
     al.'s "closeness" criterion).
4. Select the best θ (refining the search if necessary) and reconstruct the
   rectangle from the projection ranges.

Unlike a minimum bounding rectangle, the L-shape fit is robust to outliers and
its orientation is stable. Because the L-shape vertex (the corner where the two
faces meet) naturally emerges as one corner of the rectangle, the reference
point is obtained directly as well.

> Reference: X. Zhang, W. Xu, C. Dong, J. M. Dolan, "Efficient L-Shape Fitting
> for Vehicle Detection Using Laser Scanners", IEEE IV, 2017.

### 3.4 Object extraction (`object_extractor.hpp`)

`extract_objects()` is a high-level entry point that runs clustering and the
L-shape fit in a single function. It also applies a size gate (rejecting boxes
that are too long or too short). The CLI and the shape tracker obtain "point
cloud → list of object shapes" simply by calling this.

### 3.5 Shape tracker (`shape_tracker.hpp`)

Tracks the per-frame `OrientedBox` over time and assigns each object a
persistent ID.

- **Center motion** — smoothed and extrapolated with a constant-velocity Kalman
  filter (`tracking::KalmanCV`). It directly reuses the Kalman computation
  proven in point-cloud tracking.
- **Association** — solves the nearest-neighbor match of object centers with the
  Jonker-Volgenant method (`hungarian_assign`, which is actually JV).
- **Size and heading angle** — because there is no motion model for these, each
  frame's L-shape fit result is smoothed with an exponential moving average
  (EMA). The radar L-shape fit varies from frame to frame, so if the raw values
  were used the rectangle would flicker; the EMA suppresses this. Since the
  heading angle crosses ±180 degrees, it is smoothed with angular interpolation.
- **Lifecycle** — M-of-N confirmation, Coast (extrapolation), deletion, and
  spawn suppression. Same approach as the `tracking` module.

Each field of `TrackedObject` corresponds to the real GUI display as follows.

| TrackedObject | Real GUI |
|---------------|----------|
| `id` | ID |
| `box.width` / `box.length` | Size W / L |
| `box.heading_rad` | Head |
| `reference_corner` | Ref.P (corner closest to the origin) |
| `box.cx` / `box.cy` | C.Pos (center position) |
| `reference_point()` | R.Pos (reference point coordinates) |
| `vx` / `vy` | Velocity vector |

---

## 4. CLI demo (Demo E: `radar_pipeline_cli`)

The end-to-end demo that includes this module (clustering → L-shape fit → shape
tracking) is **Demo E**, `apps/cli_pipeline` (`radar_pipeline_cli`). It
generates a synthetic point cloud (L-shape reflections from multiple vehicles +
clutter + noise) every frame, runs extraction → tracking, and writes out
`frame_XXX_cloud.csv` / `frame_XXX_boxes.csv` / `meta.json` per frame.

```sh
# Output per-frame CSV (under build/demo_outputs/)
radar_pipeline_cli --frames 20 --out build/demo_outputs

# Also output the Range-Doppler map CSV
radar_pipeline_cli --frames 20 --save-rdmap --out build/demo_outputs
```

Each confirmed object is written as one line of `frame_XXX_boxes.csv`
(`id, state, cx, cy, vx, vy, length, width, heading_rad, ref_corner, ref_x, ref_y, support`).
Below is an example of a single object laid out for readability:

```
  ID    1 (180)
  Sts   Confirmed
  Head  0.01 rad (+0.3 deg)
  Size  W:2.17m  L:4.81m
  Ref.P Rear Right Corner [3]
  Speed vx:-7.18  vy:+0.54 m/s
             LNG        LAT
  C.Pos    +33.57m     +4.12m
  R.Pos    +31.18m     +3.02m
```

---

## 5. Known limitations

- **L-shape fit assumption** — it assumes the object appears L-shaped (that two
  faces are observed). When only one face is visible or there are few points,
  the estimation of the rectangle's length and orientation becomes unstable.
- **Front/rear heading ambiguity** — geometry alone cannot distinguish the front
  from the rear of the rectangle. By default it normalizes so that "the +length
  axis points away from the origin," and the shape tracker stabilizes the
  front/rear using continuity across frames. A deterministic front/rear decision
  using Doppler velocity is not implemented.
- **3D / elevation** — the processing on this page covers only the azimuth plane
  (2D). For the 3D version see [`imaging-radar.md`](imaging-radar.md).
- **Cluster splitting/merging** — two vehicles running close together may merge
  into a single cluster, or a single vehicle with sparse points may split. This
  can be prevented to some degree with `eps_m` and the size gate, but not
  completely.

---

Related documents:
[`architecture.md`](architecture.md),
[`signal-synthesis.md`](signal-synthesis.md),
[`detection-pipeline.md`](detection-pipeline.md),
introductory [07. Pipeline Overview](../intro/07-pipeline-overview.md).
