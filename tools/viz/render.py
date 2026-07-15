# Copyright 2026 The open-radar-sim authors
# Licensed under the Apache License, Version 2.0 (see LICENSE).
#
# tools/viz/render.py
# ============================================================================
# Reads the CSVs written by radar_pipeline_cli and produces a per-frame
# visualization figure and a video (MP4 / GIF).
#
# Input layout (directory given with --in):
#   meta.json
#   frame_XXX_cloud.csv     ... point cloud produced by CFAR detection
#   frame_XXX_boxes.csv     ... object boxes confirmed by shape tracking
#   frame_XXX_rdmap.csv     ... (optional) Range-Doppler magnitude map
#
# Output (directory given with --out, default is <input>/plots):
#   frame_XXX.png           ... figure for each frame (point cloud + boxes + ID/size, etc.)
#   pipeline.mp4 / .gif     ... video concatenating all frames (when --movie is given)
#   rdmap_XXX.png           ... (optional) Range-Doppler map image
#
# Dependencies: numpy, matplotlib, imageio (for video creation)
# ============================================================================
from __future__ import annotations

import argparse
import json
import os
import re
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # so files can be written even in a headless environment
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np


# ----------------------------------------------------------------------------
# CSV loading helpers
# ----------------------------------------------------------------------------
def load_cloud(path: Path) -> np.ndarray:
    """Read frame_XXX_cloud.csv as a structured array."""
    return np.genfromtxt(
        path, delimiter=",", names=True, dtype=None, encoding="utf-8"
    )


def load_boxes(path: Path):
    """Read frame_XXX_boxes.csv as a list of dicts.

    Because state and ref_corner are strings, it is easier to handle this with
    plain Python rather than a numpy structured array.
    """
    rows = []
    with open(path, encoding="utf-8") as f:
        header = f.readline().rstrip("\n").split(",")
        for line in f:
            parts = line.rstrip("\n").split(",")
            if len(parts) != len(header):
                continue
            r = dict(zip(header, parts))
            for k in ("cx", "cy", "vx", "vy", "length", "width",
                      "heading_rad", "ref_x", "ref_y"):
                r[k] = float(r[k])
            r["id"] = int(r["id"])
            r["support"] = int(r["support"])
            rows.append(r)
    return rows


def box_corners(cx: float, cy: float, length: float, width: float,
                heading: float) -> np.ndarray:
    """Return the 4 corners of the OrientedBox [FL, FR, RR, RL] (closed-loop order for drawing)."""
    c, s = np.cos(heading), np.sin(heading)
    hl, hw = 0.5 * length, 0.5 * width
    fwd = np.array([c, s])
    left = np.array([-s, c])
    centre = np.array([cx, cy])
    return np.array([
        centre + hl * fwd + hw * left,    # FL
        centre + hl * fwd - hw * left,    # FR
        centre - hl * fwd - hw * left,    # RR
        centre - hl * fwd + hw * left,    # RL
        centre + hl * fwd + hw * left,    # close the loop
    ])


# ----------------------------------------------------------------------------
# Draw a single frame
# ----------------------------------------------------------------------------
def render_frame(frame_idx: int, t_s: float,
                 cloud: np.ndarray, boxes: list,
                 meta: dict, out_path: Path,
                 xlim: tuple, ylim: tuple) -> None:
    fig, ax = plt.subplots(figsize=(9, 7), dpi=120)

    # --- point cloud (colored by SNR) ------------------------------------
    if cloud.size:
        sc = ax.scatter(cloud["x"], cloud["y"],
                        c=cloud["snr"],
                        s=8, cmap="viridis", alpha=0.7,
                        edgecolors="none")
        cb = plt.colorbar(sc, ax=ax, shrink=0.7, label="SNR")
        cb.ax.tick_params(labelsize=8)

    # --- radar origin (ego-vehicle position) -----------------------------
    ax.plot(0, 0, marker="^", markersize=14, color="red",
            markeredgecolor="black", zorder=10)
    ax.text(0.5, -0.5, "radar", fontsize=8, color="red")

    # --- boxes of confirmed objects --------------------------------------
    palette = plt.get_cmap("tab10")
    for o in boxes:
        corners = box_corners(o["cx"], o["cy"], o["length"], o["width"],
                              o["heading_rad"])
        color = palette(o["id"] % 10)
        ls = "-" if o["state"] == "confirmed" else "--"
        ax.plot(corners[:, 0], corners[:, 1], color=color, lw=2.0,
                linestyle=ls)
        # reference point
        ax.plot(o["ref_x"], o["ref_y"], marker="o", markersize=7,
                color=color, markeredgecolor="black")
        # heading arrow (points forward)
        hl = 0.5 * o["length"]
        c, s = np.cos(o["heading_rad"]), np.sin(o["heading_rad"])
        ax.arrow(o["cx"], o["cy"], hl * c, hl * s,
                 head_width=0.4, head_length=0.6, fc=color, ec=color,
                 length_includes_head=True, alpha=0.7)
        # ID + size
        label = (f"ID {o['id']}  W:{o['width']:.1f} L:{o['length']:.1f}\n"
                 f"v=({o['vx']:+.1f},{o['vy']:+.1f}) m/s")
        ax.text(o["cx"], o["cy"] + 0.5 * o["width"] + 0.6,
                label, fontsize=7, color=color,
                ha="center", va="bottom",
                bbox=dict(boxstyle="round,pad=0.2", fc="white",
                          ec=color, alpha=0.8))

    # --- styling ------------------------------------------------------------
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x [m]   (boresight)")
    ax.set_ylabel("y [m]   (left)")
    ax.grid(True, alpha=0.3)
    ax.set_title(
        f"frame {frame_idx:03d}   t = {t_s:.2f} s   "
        f"cloud = {cloud.size} pts   tracks = {len(boxes)}"
    )

    # legend
    legend = [
        mpatches.Patch(color="gray", label="point cloud (coloured by SNR)"),
        mpatches.Patch(facecolor="none", edgecolor="black",
                       label="oriented box (track)"),
    ]
    ax.legend(handles=legend, loc="upper right", fontsize=8)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


# ----------------------------------------------------------------------------
# Render the Range-Doppler map as an image (optional)
# ----------------------------------------------------------------------------
def render_rdmap(frame_idx: int, csv_path: Path, out_path: Path) -> None:
    arr = np.genfromtxt(csv_path, delimiter=",", skip_header=1)
    # first column is the doppler axis (velocity), the rest is the magnitude along range
    velocity = arr[:, 0]
    mag = arr[:, 1:]
    with open(csv_path, encoding="utf-8") as f:
        header = f.readline().rstrip("\n").split(",")
    range_axis = np.array([float(s) for s in header[1:]])

    fig, ax = plt.subplots(figsize=(8, 5), dpi=120)
    # log scale so both the noise floor and object peaks are easy to see
    im = ax.imshow(20 * np.log10(mag + 1e-6),
                   origin="lower",
                   extent=[range_axis[0], range_axis[-1],
                           velocity[0], velocity[-1]],
                   aspect="auto", cmap="magma")
    plt.colorbar(im, ax=ax, label="magnitude [dB]")
    ax.set_xlabel("range [m]")
    ax.set_ylabel("velocity [m/s]")
    ax.set_title(f"Range-Doppler map — frame {frame_idx:03d}")
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


# ----------------------------------------------------------------------------
# main
# ----------------------------------------------------------------------------
def main() -> int:
    p = argparse.ArgumentParser(
        description="Render visuals from radar_pipeline_cli outputs"
    )
    p.add_argument("--in", dest="in_dir", required=True,
                   help="directory containing meta.json + frame CSVs")
    p.add_argument("--out", dest="out_dir", default=None,
                   help="output directory (default: <in>/plots)")
    p.add_argument("--movie", action="store_true",
                   help="also write pipeline.mp4 and pipeline.gif")
    p.add_argument("--fps", type=int, default=10,
                   help="movie frames per second (default 10)")
    p.add_argument("--xlim", default="-15,45",
                   help="x-axis range in metres, e.g. -15,45")
    p.add_argument("--ylim", default="-20,20",
                   help="y-axis range in metres")
    args = p.parse_args()

    in_dir = Path(args.in_dir)
    if not (in_dir / "meta.json").exists():
        print(f"error: {in_dir}/meta.json not found", file=sys.stderr)
        return 2
    out_dir = Path(args.out_dir) if args.out_dir else in_dir / "plots"
    out_dir.mkdir(parents=True, exist_ok=True)

    meta = json.loads((in_dir / "meta.json").read_text())
    xlim = tuple(float(v) for v in args.xlim.split(","))
    ylim = tuple(float(v) for v in args.ylim.split(","))

    # extract the frame number from the CSV file name
    pat = re.compile(r"frame_(\d+)_cloud\.csv$")
    frame_ids = sorted(int(m.group(1))
                       for f in os.listdir(in_dir)
                       if (m := pat.search(f)) is not None)
    if not frame_ids:
        print(f"error: no frame_*_cloud.csv files found in {in_dir}",
              file=sys.stderr)
        return 2

    frame_dt = float(meta.get("frame_dt_s", 0.1))
    png_paths = []
    for fi in frame_ids:
        cloud_csv = in_dir / f"frame_{fi:03d}_cloud.csv"
        boxes_csv = in_dir / f"frame_{fi:03d}_boxes.csv"
        rdmap_csv = in_dir / f"frame_{fi:03d}_rdmap.csv"

        cloud = load_cloud(cloud_csv)
        boxes = load_boxes(boxes_csv)
        png_path = out_dir / f"frame_{fi:03d}.png"
        render_frame(fi, fi * frame_dt, cloud, boxes,
                     meta, png_path, xlim, ylim)
        png_paths.append(png_path)

        if rdmap_csv.exists():
            render_rdmap(fi, rdmap_csv,
                         out_dir / f"rdmap_{fi:03d}.png")

        print(f"  rendered frame {fi:03d} -> {png_path.name}")

    # --- video creation ---------------------------------------------------
    if args.movie:
        try:
            import imageio.v3 as iio
        except ImportError:
            print("warning: imageio not installed; skipping movie. "
                  "Install with: pip install imageio[ffmpeg]",
                  file=sys.stderr)
            return 0

        images = [iio.imread(p) for p in png_paths]
        gif_path = out_dir / "pipeline.gif"
        iio.imwrite(gif_path, images, duration=int(1000 / args.fps),
                    loop=0)
        print(f"  wrote {gif_path}")

        # MP4 only when ffmpeg is available
        try:
            mp4_path = out_dir / "pipeline.mp4"
            iio.imwrite(mp4_path, images, fps=args.fps,
                        codec="libx264", quality=8)
            print(f"  wrote {mp4_path}")
        except Exception as exc:                       # noqa: BLE001
            print(f"  (mp4 skipped: {exc})", file=sys.stderr)

    print(f"\noutputs: {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
