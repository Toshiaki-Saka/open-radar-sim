# Python visualization tool — `tools/viz/render.py`

A Python script that reads the CSV output by `radar_pipeline_cli` and displays
the point cloud, rectangles, track trajectories, and Range-Doppler map as
**still images (numbered PNGs) and videos (MP4 / GIF)**.

Dependencies: `matplotlib`, `numpy`, and (for video) `imageio[ffmpeg]`.

---

## 1. Role

This is a two-language division of labor: the C++ side is responsible for
**numerical correctness**, and the flexibility of visualization is left to the
Python side. Design rationale:

- Visualization is **iterated on frequently** (adjusting colors, legends,
  scales). With Python's matplotlib, a few lines are enough to rewrite it.
- Video generation requires **dealing with ffmpeg**, and this too is simpler
  handled by Python's `imageio`.
- The C++ `radar_pipeline_cli` just emits CSV and does not need to know anything
  about visualization.

---

## 2. Input files

It reads the following group of files written by `radar_pipeline_cli --out DIR`.

| File | Contents |
|----------|------|
| `meta.json` | Chirp/array settings, number of frames, noise σ, CFAR threshold |
| `frame_XXX_cloud.csv` | Point cloud of frame XXX (`x, y, range_m, velocity_mps, azimuth_rad, snr`) |
| `frame_XXX_boxes.csv` | Confirmed objects of frame XXX (`id, state, cx, cy, vx, vy, length, width, heading_rad, ref_corner, ref_x, ref_y, support`) |
| `frame_XXX_rdmap.csv` | (Optional) Range-Doppler amplitude map |

The `rdmap` CSV is emitted only when `radar_pipeline_cli` is started with
`--save-rdmap`.

---

## 3. Usage

```bash
# Install dependencies (first time only)
pip install -r tools/viz/requirements.txt

# Basic: numbered PNGs only
python tools/viz/render.py --in build/demo_outputs

# Also generate video (MP4 + GIF)
python tools/viz/render.py --in build/demo_outputs --movie

# Narrow the axis range to zoom in
python tools/viz/render.py --in build/demo_outputs --xlim -5,35 --ylim -15,15

# Change the fps
python tools/viz/render.py --in build/demo_outputs --movie --fps 20
```

The output is collected in a `plots/` subdirectory inside the directory
specified by `--in`.

| Output file | Contents |
|--------------|------|
| `frame_XXX.png` | Figure of each frame (point cloud + rectangles + ID/size/velocity labels) |
| `rdmap_XXX.png` | Range-Doppler map ([dB] display) (only with `--save-rdmap`) |
| `pipeline.gif` | GIF assembled from the numbered images |
| `pipeline.mp4` | MP4 assembled from the numbered images (if ffmpeg is available) |

---

## 4. How to read the figures

### `frame_XXX.png`

```
       ┌──────────────────────────────┐
       │                          ◇   │ ← track ID and rectangle
       │      ▲ radar      ●ID 1    │
       │     ●●              ▼      │
       │     ●●●●           ●●●●     │ ← point cloud (colored by SNR)
       │   ●● ●●●     ●●●●● ●●●●   │
       │           ●●●●●●● ●●●●     │
       └──────────────────────────────┘
                                    SNR colorbar
```

- Red ▲ … the position of the ego-vehicle radar (the origin)
- Scattered small dots … the detection point cloud. Color is **brighter for
  higher SNR** (the `viridis` colormap)
- Outlined rectangle … a confirmed object (width, length, heading estimated by
  the L-shape fit)
- Small circle on the rectangle … the reference point (the corner closest to the
  origin)
- Arrow extending from the rectangle … the heading direction
- White label above the rectangle … `ID + size + (vx, vy)`
- Solid rectangle … `confirmed` state / dashed … `coasted` state (extrapolating)

### `rdmap_XXX.png` (optional)

A **Range-Doppler map** with range on the horizontal axis and velocity on the
vertical axis. Displayed in [dB] with the `magma` colormap. Objects appear as
bright peaks and the noise floor as a dark background.

---

## 5. Internal structure (overview)

```
render.py
├── load_cloud(path)      … read *_cloud.csv into a structured array
├── load_boxes(path)      … read *_boxes.csv into a list of dicts
├── box_corners(...)      … compute the 4 corners of an OrientedBox
├── render_frame(...)     … draw the PNG for one frame
├── render_rdmap(...)     … render the RD map as an image (optional)
└── main()                … process all frames + generate video
```

A single file of just under 300 lines. If you want to change the color scheme or
legend, edit the contents of `render_frame` directly.

---

## 6. Common extensions

- **Overlaying Range-Doppler**: overlay detection cells on the RD map with ★
- **Track trajectory trails**: add a polyline connecting frames (just accumulate
  `track_history` in `render.py`)
- **Arranging multiple scenes side by side**: lay out four subplots to display
  four scenarios in parallel

Because these are Python, you can try them without changing the production code.

---

## 7. Related

- Introduction: [07. Pipeline Overview](../intro/07-pipeline-overview.md) §7.4
- The producing side: `radar_pipeline_cli` (`apps/cli_pipeline/main.cpp`)
