#!/usr/bin/env python3
# Copyright 2026 The open-radar-sim authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# ============================================================================
# tools/viz/render_3d.py — visualiser for Demo F (radar_imaging_cli)
# ============================================================================
# Draws each frame as a 3D view plus a top view and a side view. Points are
# coloured by height; grey outlines are the true objects, coloured boxes are
# tracks (green = overhead, can be driven under; red = obstacle).
#
#   python tools/viz/render_3d.py --in build/demo_outputs/imaging --movie
#
# Output (default <input>/plots): frame_XXX.png, and imaging.gif with --movie.
# ============================================================================
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

XLIM, YLIM, ZLIM = (0, 36), (-8, 12), (0, 8)


def load(path: Path) -> list[dict]:
    """Read a CSV as dicts, converting every column except `name` to float."""
    with open(path, encoding="utf-8", newline="") as f:
        return [{k: v if k == "name" else float(v) for k, v in row.items()}
                for row in csv.DictReader(f)]


def box_edges(b: dict) -> list[np.ndarray]:
    """The 12 edges of an oriented 3D box, each as a 2x3 array."""
    h = b.get("heading_rad", 0.0)
    fwd = np.array([np.cos(h), np.sin(h), 0.0]) * b["length"] / 2
    left = np.array([-np.sin(h), np.cos(h), 0.0]) * b["width"] / 2
    up = np.array([0.0, 0.0, b["height"] / 2])
    c = np.array([b["cx"], b["cy"], b["cz"]])
    corner = {(i, j, k): c + i * fwd + j * left + k * up
              for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)}
    return [np.array([corner[p], corner[q]]) for p in corner for q in corner
            if p < q and sum(s != t for s, t in zip(p, q)) == 1]


def render(in_dir: Path, frame: int, meta: dict, out: Path) -> None:
    stem = f"frame_{frame:03d}"
    cloud = load(in_dir / f"{stem}_cloud.csv")
    boxes = load(in_dir / f"{stem}_boxes.csv")
    truth = load(in_dir / f"{stem}_truth.csv")
    xyz = np.array([[p["x"], p["y"], p["z"]] for p in cloud]).reshape(-1, 3)

    fig = plt.figure(figsize=(13, 7), dpi=100)
    grid = fig.add_gridspec(2, 2, width_ratios=(1.35, 1))
    ax3 = fig.add_subplot(grid[:, 0], projection="3d")
    top = fig.add_subplot(grid[0, 1])
    side = fig.add_subplot(grid[1, 1])

    style = dict(c=xyz[:, 2], cmap="viridis", vmin=0, vmax=6.5, s=9)
    ax3.scatter(xyz[:, 0], xyz[:, 1], xyz[:, 2], depthshade=False, **style)
    top.scatter(xyz[:, 0], xyz[:, 1], **style)
    sc = side.scatter(xyz[:, 0], xyz[:, 2], **style)

    def draw(b: dict, color: str, lw: float) -> None:
        for e in box_edges(b):
            ax3.plot(e[:, 0], e[:, 1], e[:, 2], color=color, lw=lw)
            top.plot(e[:, 0], e[:, 1], color=color, lw=lw)
            side.plot(e[:, 0], e[:, 2], color=color, lw=lw)

    for b in truth:
        draw(b, "0.6", 0.8)
    for b in boxes:
        color = "tab:green" if b["overhead"] else "tab:red"
        draw(b, color, 1.6)
        ax3.text(b["cx"], b["cy"], b["cz"] + b["height"] / 2 + 0.3,
                 f"ID {b['id']:.0f}", color=color, fontsize=9)

    ax3.set(xlim=XLIM, ylim=YLIM, zlim=ZLIM,
            xlabel="x [m] forward", ylabel="y [m] left", zlabel="z [m]")
    ax3.set_box_aspect((36, 20, 12))
    ax3.view_init(elev=22, azim=-125)
    top.set(xlim=XLIM, ylim=YLIM, ylabel="y [m]", title="top view (all a 2D radar sees)")
    side.set(xlim=XLIM, ylim=ZLIM, xlabel="x [m]", ylabel="z [m]", title="side view")
    for ax in (top, side):
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
    fig.colorbar(sc, ax=[top, side], label="height above road [m]", shrink=0.8)
    for color, label in (("0.6", "true object"), ("tab:red", "track: obstacle"),
                         ("tab:green", "track: overhead")):
        ax3.plot([], [], [], color=color, label=label)
    ax3.legend(loc="upper left", fontsize=9)
    fig.suptitle(f"Demo F: {meta['num_azimuth']} x {meta['num_elevation']} virtual array "
                 f"({meta['array']}, {meta['method']})   t = {frame * meta['frame_dt_s']:.1f} s   "
                 f"{len(cloud)} points")
    fig.savefig(out)
    plt.close(fig)


def main() -> int:
    p = argparse.ArgumentParser(description="Render radar_imaging_cli outputs")
    p.add_argument("--in", dest="in_dir", type=Path, required=True)
    p.add_argument("--out", dest="out_dir", type=Path)
    p.add_argument("--movie", action="store_true", help="also write imaging.gif")
    p.add_argument("--fps", type=int, default=5)
    args = p.parse_args()

    meta_path = args.in_dir / "meta.json"
    if not meta_path.exists():
        print(f"error: {meta_path} not found", file=sys.stderr)
        return 2
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    out_dir = args.out_dir or args.in_dir / "plots"
    out_dir.mkdir(parents=True, exist_ok=True)

    paths = []
    for frame in range(meta["frames"]):
        paths.append(out_dir / f"frame_{frame:03d}.png")
        render(args.in_dir, frame, meta, paths[-1])
    print(f"  rendered {len(paths)} frames -> {out_dir}")

    if args.movie:
        try:
            import imageio.v3 as iio
        except ImportError:
            print("warning: imageio not installed; skipping movie", file=sys.stderr)
            return 0
        iio.imwrite(out_dir / "imaging.gif", [iio.imread(q) for q in paths],
                    duration=int(1000 / args.fps), loop=0)
        print(f"  wrote {out_dir / 'imaging.gif'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
