#!/usr/bin/env python3
"""Interactive PyQt6 GUI for open-radar-sim simulation results.

Tabs
----
1. FFT Spectrum        – raw signal & IQ-mixed+LPF side-by-side
2. Ray-tracing Scan    – 2-D scene with ray paths and detections
3. FMCW Range-Doppler  – RD map (dB) with detected targets overlaid
4. Tracking            – XY track histories + counts over time
5. Source Comparison   – analytical vs ray-tracing side-by-side

Usage
-----
    python examples/radar_gui.py              # default: build/demo_outputs/
    python examples/radar_gui.py --out-dir <path>
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import (
    QApplication,
    QLabel,
    QMainWindow,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------

def _load(path: Path) -> dict | None:
    if not path.exists():
        return None
    return json.loads(path.read_text())


def _canvas(fig: Figure) -> FigureCanvas:
    canvas = FigureCanvas(fig)
    canvas.setMinimumSize(600, 400)
    return canvas


def _tab_missing(name: str) -> QWidget:
    w = QWidget()
    lbl = QLabel(f"<b>{name}</b> not found.<br>Run the CLI first to generate the JSON.")
    lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
    lay = QVBoxLayout(w)
    lay.addWidget(lbl)
    return w


# ---------------------------------------------------------------------------
# Tab 1 – Signal Pipeline (Waveform → Mixing → FFT)
# ---------------------------------------------------------------------------

def _count_panels(data: dict) -> int:
    """Return the number of subplot rows needed for one dataset column."""
    n = 1  # FFT is always shown
    if data.get("signal"):
        n += 1  # raw time-domain waveform
    if data.get("iq_mix") and data.get("i_data") and data.get("q_data"):
        n += 1  # I/Q mixing channels
    return n


def _fill_column(fig: object, data: dict, title: str,
                 col: int, ncols: int, nrows: int) -> None:
    """Fill one column of the figure with panels for a single dataset."""
    row = 0

    # --- Panel A: raw time-domain signal ---
    if data.get("signal"):
        row += 1
        ax = fig.add_subplot(nrows, ncols, (row - 1) * ncols + col)
        t = data["time"]
        s = data["signal"]
        # Show at most 512 samples so the trace is readable
        n = min(len(t), 512)
        t_us = [x * 1e6 for x in t[:n]]
        ax.plot(t_us, s[:n], linewidth=0.8, color="steelblue")
        ax.set_title(f"{title} — Received waveform")
        ax.set_xlabel("Time [µs]")
        ax.set_ylabel("Amplitude")
        ax.grid(alpha=0.3)

    # --- Panel B: I/Q channels after mixing ---
    if data.get("iq_mix") and data.get("i_data") and data.get("q_data"):
        row += 1
        ax = fig.add_subplot(nrows, ncols, (row - 1) * ncols + col)
        t   = data["time"]
        i_d = data["i_data"]
        q_d = data["q_data"]
        n   = min(len(t), 512)
        t_us = [x * 1e6 for x in t[:n]]
        ax.plot(t_us, i_d[:n], linewidth=0.8, color="steelblue", label="I")
        ax.plot(t_us, q_d[:n], linewidth=0.8, color="tomato",    label="Q")
        lo_khz = data.get("base_freq_hz", 0) / 1e3
        ax.set_title(f"{title} — After IQ mixing  (LO {lo_khz:.0f} kHz)")
        ax.set_xlabel("Time [µs]")
        ax.set_ylabel("Amplitude")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)

    # --- Panel C: FFT spectrum ---
    row += 1
    ax = fig.add_subplot(nrows, ncols, (row - 1) * ncols + col)
    freq  = data["freq"]
    amp   = data["amp"]
    peaks = data.get("peaks", [])
    freq_khz = [f / 1e3 for f in freq]
    ax.plot(freq_khz, amp, linewidth=1.0, color="steelblue", label="|FFT|")
    if peaks:
        ax.scatter([freq_khz[p] for p in peaks],
                   [amp[p]      for p in peaks],
                   color="red", s=40, zorder=5, label="peaks")
    ax.set_title(f"{title} — FFT spectrum")
    ax.set_xlabel("Frequency [kHz]")
    ax.set_ylabel("Amplitude")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)


def build_spectrum_tab(raw: dict | None, iq: dict | None) -> QWidget:
    if raw is None and iq is None:
        return _tab_missing("spectrum_raw.json / spectrum_iq_lpf.json")

    datasets = [(raw, "Raw (no IQ mix)", 1), (iq, "IQ mix + LPF", 2)]
    valid = [(d, t, col) for d, t, col in datasets if d is not None]
    ncols = len(valid)
    nrows = max(_count_panels(d) for d, _, _ in valid)

    fig = Figure(figsize=(9 * ncols, 3.5 * nrows), tight_layout=True)
    for data, title, orig_col in valid:
        # Remap original column index to 1-based index among valid datasets
        col = [c for _, _, c in valid].index(orig_col) + 1
        _fill_column(fig, data, title, col, ncols, nrows)

    w = QWidget()
    lay = QVBoxLayout(w)
    lay.addWidget(_canvas(fig))
    return w


# ---------------------------------------------------------------------------
# Tab 2 – Ray-tracing Scan
# ---------------------------------------------------------------------------

def build_scan_tab(data: dict | None) -> QWidget:
    if data is None:
        return _tab_missing("scan.json")

    fig = Figure(figsize=(8, 7), tight_layout=True)
    ax  = fig.add_subplot(111)

    for wall in data["scene"].get("walls", []):
        x = [wall["p1"][0], wall["p2"][0]]
        y = [wall["p1"][1], wall["p2"][1]]
        ax.plot(x, y, color="black", linewidth=2)

    import matplotlib.patches as mpatches
    for tgt in data["scene"]["targets"]:
        circ = mpatches.Circle(tgt["center"], tgt["radius"],
                               fill=True, alpha=0.35, color="tab:blue")
        ax.add_patch(circ)
        ax.text(tgt["center"][0], tgt["center"][1], tgt["name"],
                ha="center", va="center", fontsize=8, fontweight="bold")

    for pts in data.get("paths", []):
        if len(pts) < 2:
            continue
        xs, ys = zip(*pts)
        ax.plot(xs, ys, color="tab:orange", linewidth=0.4, alpha=0.4)

    for det in data.get("detections", []):
        last = det["path_points"][-1]
        ax.scatter([last[0]], [last[1]], color="red", s=14, zorder=5)

    rx, ry = data["scene"]["radar_pos"]
    ax.scatter([rx], [ry], color="black", marker="^", s=100, zorder=10,
               label="radar")
    ax.set_aspect("equal")
    ax.set_title(f"2-D Ray-tracing Scan  "
                 f"(detections={len(data.get('detections', []))})")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper left")

    w = QWidget()
    lay = QVBoxLayout(w)
    lay.addWidget(_canvas(fig))
    return w


# ---------------------------------------------------------------------------
# Tab 3 – FMCW Range-Doppler
# ---------------------------------------------------------------------------

def build_fmcw_tab(data: dict | None) -> QWidget:
    if data is None or "range_doppler_map" not in data:
        return _tab_missing("fmcw.json  (run with --dump-rdm)")

    axes = data["axes"]
    nr   = axes["num_range_bins"]
    nd   = axes["num_doppler_bins"]
    rdm  = np.asarray(data["range_doppler_map"])  # [nd][nr]

    half     = nr // 2
    rdm_pos  = rdm[:, :half]
    rng_axis = np.arange(half) * axes["range_bin_m"]
    vel_axis = (np.arange(nd) - nd / 2) * axes["velocity_bin_mps"]
    rdm_db   = 20.0 * np.log10(rdm_pos + 1e-9)

    fig = Figure(figsize=(9, 5.5), tight_layout=True)
    ax  = fig.add_subplot(111)
    im  = ax.pcolormesh(rng_axis, vel_axis, rdm_db,
                        shading="auto", cmap="viridis")
    fig.colorbar(im, ax=ax, label="magnitude [dB]")

    for det in data.get("detections", []):
        ax.plot([det["range_m"]], [det["velocity_mps"]], "rx",
                markersize=10, markeredgewidth=2)
        ax.annotate(
            f"R={det['range_m']:.1f} m\n"
            f"v={det['velocity_mps']:+.1f} m/s\n"
            f"az={det['azimuth_deg']:+.1f}°",
            (det["range_m"], det["velocity_mps"]),
            fontsize=7, color="white",
            xytext=(8, 8), textcoords="offset points")

    ax.set_title("FMCW Range-Doppler Map (rx-averaged, dB)")
    ax.set_xlabel("Range [m]")
    ax.set_ylabel("Velocity [m/s]")

    w = QWidget()
    lay = QVBoxLayout(w)
    lay.addWidget(_canvas(fig))
    return w


# ---------------------------------------------------------------------------
# Tab 4 – Tracking
# ---------------------------------------------------------------------------

def build_track_tab(data: dict | None) -> QWidget:
    if data is None:
        return _tab_missing("track.json")

    tracks: dict[int, list] = {}
    n_dets, n_tr, times = [], [], []
    for fr in data["frames"]:
        times.append(fr["time_s"])
        n_dets.append(len(fr["detections"]))
        n_tr.append(len(fr["tracks"]))
        for t in fr["tracks"]:
            tracks.setdefault(t["id"], []).append(
                (fr["time_s"], t["x"], t["y"]))

    fig = Figure(figsize=(9, 8), tight_layout=True)
    fig.subplots_adjust(hspace=0.35)
    ax_xy = fig.add_subplot(2, 1, 1)
    ax_n  = fig.add_subplot(2, 1, 2)

    cmap = fig.get_cmap("tab10") if hasattr(fig, "get_cmap") else __import__("matplotlib.pyplot", fromlist=["get_cmap"]).get_cmap("tab10")
    try:
        import matplotlib
        cmap = matplotlib.colormaps["tab10"]
    except Exception:
        import matplotlib.pyplot as _plt
        cmap = _plt.get_cmap("tab10")

    for i, (tid, pts) in enumerate(sorted(tracks.items())):
        xs = [p[1] for p in pts]
        ys = [p[2] for p in pts]
        col = cmap(i % 10)
        ax_xy.plot(xs, ys, color=col, linewidth=1.8, label=f"track #{tid}")
        ax_xy.scatter([xs[0]],  [ys[0]],  color=col, marker="o", s=40)
        ax_xy.scatter([xs[-1]], [ys[-1]], color=col, marker="*", s=120,
                      edgecolors="black")

    ax_xy.scatter([0], [0], color="black", marker="^", s=100, label="radar")
    ax_xy.set_aspect("equal")
    ax_xy.set_title("Confirmed track histories (XY)")
    ax_xy.set_xlabel("x [m]")
    ax_xy.set_ylabel("y [m]")
    ax_xy.grid(alpha=0.3)
    ax_xy.legend(loc="best", fontsize=8)

    ax_n.plot(times, n_dets, label="detections", linewidth=1.0)
    ax_n.plot(times, n_tr,   label="confirmed tracks", linewidth=1.8)
    ax_n.set_xlabel("time [s]")
    ax_n.set_ylabel("count")
    ax_n.set_title("Detection / track counts over time")
    ax_n.grid(alpha=0.3)
    ax_n.legend(loc="best", fontsize=8)

    w = QWidget()
    lay = QVBoxLayout(w)
    lay.addWidget(_canvas(fig))
    return w


# ---------------------------------------------------------------------------
# Tab 5 – Source Comparison
# ---------------------------------------------------------------------------

def build_compare_tab(data: dict | None) -> QWidget:
    if data is None:
        return _tab_missing("compare.json")

    def cart(d_: dict) -> tuple[float, float]:
        az = math.radians(d_["azimuth_deg"])
        return d_["range_m"] * math.cos(az), d_["range_m"] * math.sin(az)

    truth_paths: dict[str, list] = {}
    ana_dets, ray_dets = [], []
    ana_tracks: dict[int, list] = {}
    ray_tracks: dict[int, list] = {}

    for fr in data["frames"]:
        for tg in fr.get("truth", []):
            truth_paths.setdefault(tg["name"], []).append(cart(tg))
        for d_ in fr.get("analytical_detections", []):
            ana_dets.append(cart(d_))
        for d_ in fr.get("raytracing_detections", []):
            ray_dets.append(cart(d_))
        for t in fr.get("analytical_tracks", []):
            ana_tracks.setdefault(t["id"], []).append((t["x"], t["y"]))
        for t in fr.get("raytracing_tracks", []):
            ray_tracks.setdefault(t["id"], []).append((t["x"], t["y"]))

    fig = Figure(figsize=(13, 6), tight_layout=True)
    ax_a = fig.add_subplot(1, 2, 1)
    ax_r = fig.add_subplot(1, 2, 2, sharex=ax_a, sharey=ax_a)

    try:
        import matplotlib
        cmap = matplotlib.colormaps["tab10"]
    except Exception:
        import matplotlib.pyplot as _plt
        cmap = _plt.get_cmap("tab10")

    def draw(ax: object, label: str, dets: list, tracks: dict) -> None:
        for name, pts in truth_paths.items():
            xs, ys = zip(*pts)
            ax.plot(xs, ys, color="lightgray", linewidth=2.5,
                    label=f"truth: {name}")
        if dets:
            xs, ys = zip(*dets)
            ax.scatter(xs, ys, color="orange", s=10, alpha=0.5,
                       label="detections")
        for i, (tid, pts) in enumerate(sorted(tracks.items())):
            xs, ys = zip(*pts)
            ax.plot(xs, ys, color=cmap(i % 10), linewidth=1.8,
                    label=f"track #{tid}")
        ax.scatter([0], [0], color="black", marker="^", s=100, label="radar")
        ax.set_aspect("equal")
        ax.set_title(label)
        ax.set_xlabel("x [m]")
        ax.grid(alpha=0.3)
        ax.legend(loc="best", fontsize=7)

    draw(ax_a, "Analytical synthesis", ana_dets, ana_tracks)
    draw(ax_r, "Ray-tracing source",   ray_dets, ray_tracks)
    ax_a.set_ylabel("y [m]")
    fig.suptitle("Source Comparison: analytical vs ray-tracing", fontsize=12)

    w = QWidget()
    lay = QVBoxLayout(w)
    lay.addWidget(_canvas(fig))
    return w


# ---------------------------------------------------------------------------
# Main window
# ---------------------------------------------------------------------------

class RadarGui(QMainWindow):
    def __init__(self, out_dir: Path) -> None:
        super().__init__()
        self.setWindowTitle("open-radar-sim  Visualization GUI")
        self.resize(1100, 720)

        tabs = QTabWidget()
        self.setCentralWidget(tabs)

        raw = _load(out_dir / "spectrum_raw.json")
        iq  = _load(out_dir / "spectrum_iq_lpf.json")
        tabs.addTab(build_spectrum_tab(raw, iq),      "FFT Spectrum")
        tabs.addTab(build_scan_tab(_load(out_dir / "scan.json")),       "Ray-tracing")
        tabs.addTab(build_fmcw_tab(_load(out_dir / "fmcw.json")),       "FMCW R-D Map")
        tabs.addTab(build_track_tab(_load(out_dir / "track.json")),     "Tracking")
        tabs.addTab(build_compare_tab(_load(out_dir / "compare.json")), "Comparison")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(description="open-radar-sim GUI visualizer")
    default_out = Path(__file__).resolve().parent.parent / "build" / "demo_outputs"
    ap.add_argument("--out-dir", type=Path, default=default_out,
                    help=f"directory with JSON demo outputs (default: {default_out})")
    args = ap.parse_args()

    app = QApplication(sys.argv)
    win = RadarGui(args.out_dir)
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
