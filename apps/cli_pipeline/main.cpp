// Copyright 2026 The open-radar-sim authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
// ==========================================================================
// apps/cli_pipeline — open-radar-sim main pipeline demo
// ==========================================================================
// The project's single main CLI, corresponding one-to-one with the pipeline
// diagram in docs_en/intro/07-pipeline-overview.md. It runs the following
// flow end to end:
//
//   Input: scene ground truth (list of TargetSpec)
//     │
//     ▼
//   (1) Signal (IQ) synthesis   — signal::FmcwSynthesizer
//     │   IQ cube [Nrx][Nchirp][Nsample] + white noise
//     ▼
//   (2) Range-Doppler FFT       — processing::compute_range_doppler
//     │   2D magnitude map of range x velocity
//     ▼
//   (3) CFAR detection          — processing::ca_cfar_2d + processing::angle_fft
//     │   detections carrying range, velocity, angle, SNR
//     ▼
//   Output: sparse PointCloud2D (object reflections + random clutter)
//     │
//     ▼
//   (4) Euclidean clustering     — shape::euclidean_cluster
//     │   only dense groups of a dozen-odd points survive as track candidates
//     ▼
//   (5) L-shape fitting + shape tracking — shape::extract_objects / ShapeTracker
//         tracks boxes (width W, length L, heading angle, reference point)
//         over time
//
// The output is written to the directory given by `--out DIR`, producing
// three kinds of CSV per frame:
//   frame_XXX_cloud.csv    ... point cloud from step (3) (x, y, range, doppler, snr)
//   frame_XXX_boxes.csv    ... confirmed objects from step (5) (box + reference point)
//   frame_XXX_rdmap.csv    ... Range-Doppler magnitude map from step (2) (optional)
//   meta.json              ... chirp/array settings and frame list
//
// Passing these CSVs to `tools/viz/render.py` renders the point cloud, boxes,
// and track trajectories as still images and video (MP4/GIF).
// ==========================================================================

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <numbers>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "radarcore/processing/angle_fft.hpp"
#include "radarcore/processing/cfar.hpp"
#include "radarcore/processing/range_doppler.hpp"
#include "radarcore/shape/object_extractor.hpp"
#include "radarcore/shape/point_cloud.hpp"
#include "radarcore/shape/shape_tracker.hpp"
#include "radarcore/signal/fmcw_chirp.hpp"
#include "radarcore/signal/multichannel.hpp"

using namespace radarcore;
namespace fs = std::filesystem;

namespace {

constexpr double kPi       = std::numbers::pi_v<double>;
constexpr double kRadToDeg = 180.0 / kPi;

// --------------------------------------------------------------------------
// Command-line arguments
// --------------------------------------------------------------------------
struct Args {
    int    frames      = 20;       ///< number of frames to simulate
    double frame_dt    = 0.1;      ///< time between frames [s]
    int    nchirp      = 128;      ///< chirps per frame (power of 2)
    int    nsample     = 512;      ///< samples per chirp (power of 2)
    int    nrx         = 4;        ///< number of receive channels
    double noise_sigma = 1.5;      ///< IQ white-noise sigma (generates sparse clutter)
    double cfar_thr    = 1.7;      ///< CFAR threshold factor
    unsigned seed      = 1;
    std::string out_dir = "build/demo_outputs";
    bool   save_rdmap   = false;   ///< whether to emit the Range-Doppler map CSV
};

void print_help() {
    std::cout <<
"usage: radar_pipeline_cli [options]\n"
"\n"
"  Runs the full radar pipeline (signal synthesis -> FFT -> CFAR ->\n"
"  point cloud -> clustering -> L-shape fit + shape tracking) and writes\n"
"  per-frame CSV files for the Python visualiser.\n"
"\n"
"  --frames N      number of frames (default 20)\n"
"  --dt SECONDS    seconds between frames (default 0.1)\n"
"  --nchirp N      chirps per frame, power of 2 (default 128)\n"
"  --nsample N     samples per chirp, power of 2 (default 512)\n"
"  --nrx N         rx channels (default 4)\n"
"  --noise SIGMA   IQ white-noise stddev; higher = more clutter (default 1.5)\n"
"  --cfar-thr X    CFAR threshold factor (default 1.7)\n"
"  --seed N        RNG seed (default 1)\n"
"  --out DIR       output directory (default build/demo_outputs)\n"
"  --save-rdmap    also dump the Range-Doppler magnitude map per frame\n"
"  -h, --help      show this help and exit\n"
"\n"
"  After running, render visuals with:\n"
"    python tools/viz/render.py --in build/demo_outputs --movie\n";
}

Args parse(int argc, char* argv[]) {
    Args a;
    auto next = [&](int& i) -> std::string_view {
        if (i + 1 >= argc) {
            std::cerr << "missing value for " << argv[i] << "\n";
            std::exit(2);
        }
        return std::string_view{argv[++i]};
    };
    for (int i = 1; i < argc; ++i) {
        std::string_view k{argv[i]};
        if      (k == "-h" || k == "--help") { print_help(); std::exit(0); }
        else if (k == "--frames")  a.frames  = std::stoi(std::string(next(i)));
        else if (k == "--dt")      a.frame_dt = std::stod(std::string(next(i)));
        else if (k == "--nchirp")  a.nchirp  = std::stoi(std::string(next(i)));
        else if (k == "--nsample") a.nsample = std::stoi(std::string(next(i)));
        else if (k == "--nrx")     a.nrx     = std::stoi(std::string(next(i)));
        else if (k == "--noise")   a.noise_sigma = std::stod(std::string(next(i)));
        else if (k == "--cfar-thr")a.cfar_thr    = std::stod(std::string(next(i)));
        else if (k == "--seed")    a.seed = static_cast<unsigned>(
                                       std::stoul(std::string(next(i))));
        else if (k == "--out")     a.out_dir = std::string(next(i));
        else if (k == "--save-rdmap") a.save_rdmap = true;
        else { std::cerr << "unknown arg: " << k << "\n"; std::exit(2); }
    }
    return a;
}

constexpr double deg2rad(double d) noexcept { return d * kPi / 180.0; }

// --------------------------------------------------------------------------
// Scene: a few vehicles moving ahead of the radar.
// Each vehicle is represented by several point reflectors (corresponding to
// strong scattering centres such as corners and wheels). They are observed by
// the radar as reflection points arranged in an L shape.
//
// Two motion models:
//   Linear : constant-velocity straight-line motion (moves from cx0,cy0 at vx,vy)
//   Orbit  : circular (arc) motion (centre ox,oy / radius / angular rate omega)
// So that targets stay within the field of view (~38 m) even over a long run
// (e.g. 100 frames = 10 s), the default scene uses a gentle Orbit.
// --------------------------------------------------------------------------
enum class Motion { Linear, Orbit };

struct VehicleSpec {
    Motion motion = Motion::Linear;
    // For Linear
    double cx0 = 0.0, cy0 = 0.0;   ///< centre position at t=0 [m]
    double vx  = 0.0, vy  = 0.0;   ///< velocity [m/s]
    double heading = 0.0;          ///< heading [rad] (Linear only)
    // For Orbit (valid when motion==Orbit)
    double ox = 0.0, oy = 0.0;     ///< orbit centre [m]
    double radius = 0.0;           ///< orbit radius [m]
    double phase0 = 0.0;           ///< phase angle at t=0 [rad]
    double omega  = 0.0;           ///< angular rate [rad/s] (sign = rotation direction)
    // Shape
    double length = 4.5, width = 1.9;
    int    reflectors = 12;        ///< number of point reflectors to place
};

/// Vehicle centre position, velocity, and heading at time t.
struct VehicleState { double cx, cy, vx, vy, heading; };

/// Compute the state at time t according to the motion model. For Orbit the
/// velocity is tangent to the circle (= direction of travel), and because the
/// centre is offset from the radar origin the radial velocity (Doppler) is
/// non-zero.
VehicleState vehicle_state(const VehicleSpec& v, double t) {
    if (v.motion == Motion::Orbit) {
        const double a  = v.phase0 + v.omega * t;
        const double cx = v.ox + v.radius * std::cos(a);
        const double cy = v.oy + v.radius * std::sin(a);
        const double vx = -v.radius * v.omega * std::sin(a);
        const double vy =  v.radius * v.omega * std::cos(a);
        return { cx, cy, vx, vy, std::atan2(vy, vx) };  // heading = direction of travel
    }
    return { v.cx0 + v.vx * t, v.cy0 + v.vy * t, v.vx, v.vy, v.heading };
}

std::vector<VehicleSpec> default_scene() {
    // Two vehicles cross ahead along gentle arcs. Even over 100 frames (=10 s)
    // at dt=0.1, both stay within range ~5-28 m / azimuth +/-32 deg, and their
    // mutual spacing always stays above ~4 m so track IDs never mix. omega=+/-6 deg/s.
    return {
        // Sedan approaching and drifting left ahead (range ~28->8 m, approaching = negative Doppler)
        VehicleSpec{
            .motion = Motion::Orbit,
            .ox = 18.0, .oy = -20.0, .radius = 20.0,
            .phase0 = deg2rad(60.0), .omega = deg2rad(6.0),
            .length = 4.6, .width = 1.9, .reflectors = 12,
        },
        // Truck receding from front-left to right (range ~5->18 m, receding = positive Doppler)
        VehicleSpec{
            .motion = Motion::Orbit,
            .ox = 9.0, .oy = 15.0, .radius = 13.0,
            .phase0 = deg2rad(250.0), .omega = deg2rad(6.0),
            .length = 8.0, .width = 2.4, .reflectors = 14,
        },
    };
}

/// Expand one vehicle into a list of point reflectors (TargetSpec).
/// The reflection points are placed along the two edges facing the radar (one
/// long edge and one short edge) so they appear as an L shape.
void add_vehicle_reflectors(std::vector<signal::TargetSpec>& targets,
                            const VehicleSpec& v, double t) {
    const VehicleState st = vehicle_state(v, t);
    const double cx = st.cx;
    const double cy = st.cy;
    const double c  = std::cos(st.heading);
    const double s  = std::sin(st.heading);
    const double fx = c,  fy = s;     // unit vector along the length direction
    const double lx = -s, ly = c;     // unit vector along the width direction
    const double hl = 0.5 * v.length;
    const double hw = 0.5 * v.width;
    const double side_w = (cx * lx + cy * ly) > 0.0 ? +hw : -hw;
    const double side_l = (cx * fx + cy * fy) > 0.0 ? +hl : -hl;

    const int n_edge = std::max(1, v.reflectors / 2);
    auto place = [&](double along, double across) {
        const double x = cx + along * fx + across * lx;
        const double y = cy + along * fy + across * ly;
        signal::TargetSpec t_;
        t_.range_m      = std::sqrt(x * x + y * y);
        t_.azimuth_rad  = std::atan2(y, x);
        const double r  = std::max(t_.range_m, 1e-6);
        // radial velocity = velocity vector projected onto the line of sight.
        t_.velocity_mps = (st.vx * x + st.vy * y) / r;
        t_.rcs_m2       = 0.6;
        targets.push_back(t_);
    };
    for (int i = 0; i < n_edge; ++i) {
        const double u = -hl + (2.0 * hl) * i / std::max(1, n_edge - 1);
        place(u, side_w);
    }
    for (int i = 0; i < n_edge; ++i) {
        const double u = -hw + (2.0 * hw) * i / std::max(1, n_edge - 1);
        place(side_l, u);
    }
}

// --------------------------------------------------------------------------
// Detection -> Cartesian point cloud conversion
//   range bin -> range R [m]
//   run an Angle-FFT centred on the detection to estimate azimuth theta
//   (x, y) = (R cos theta, R sin theta)
// --------------------------------------------------------------------------
struct CloudPoint {
    double x, y;            ///< [m]
    double range_m;
    double velocity_mps;
    double azimuth_rad;
    double snr;
};

std::vector<CloudPoint>
detections_to_cloud(std::span<const processing::CfarDetection> dets,
                    const processing::RangeDopplerMap& rdm,
                    const processing::RangeDopplerAxes& axes,
                    const signal::UlaConfig& ula) {
    std::vector<CloudPoint> out;
    out.reserve(dets.size());
    for (const auto& d : dets) {
        const double R = processing::range_bin_to_meters(d.range_bin, axes);
        if (R < 0.5) continue;  // discard the near-DC region
        const auto spec = processing::angle_fft_at_cell(rdm, ula,
                                                       d.range_bin,
                                                       d.doppler_bin,
                                                       /*n_angle_fft=*/64);
        const double az = processing::peak_azimuth_rad(spec);
        out.push_back(CloudPoint{
            R * std::cos(az),
            R * std::sin(az),
            R,
            processing::doppler_bin_to_velocity_mps(d.doppler_bin, axes),
            az,
            d.snr_linear,
        });
    }
    return out;
}

// --------------------------------------------------------------------------
// CSV output helpers
// --------------------------------------------------------------------------
void write_cloud_csv(const fs::path& path,
                     std::span<const CloudPoint> cloud) {
    std::ofstream f(path);
    f << "x,y,range_m,velocity_mps,azimuth_rad,snr\n";
    for (const auto& p : cloud) {
        f << std::format("{:.4f},{:.4f},{:.4f},{:.4f},{:.6f},{:.4f}\n",
                         p.x, p.y, p.range_m, p.velocity_mps,
                         p.azimuth_rad, p.snr);
    }
}

void write_boxes_csv(const fs::path& path,
                     std::span<const shape::TrackedObject> objs) {
    std::ofstream f(path);
    f << "id,state,cx,cy,vx,vy,length,width,heading_rad,"
         "ref_corner,ref_x,ref_y,support\n";
    for (const auto& o : objs) {
        const auto rp = o.reference_point();
        const char* st = (o.state == shape::ObjectState::Coasted)
                       ? "coasted" : "confirmed";
        f << std::format(
            "{},{},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.6f},"
            "{},{:.4f},{:.4f},{}\n",
            o.id, st, o.box.cx, o.box.cy, o.vx, o.vy,
            o.box.length, o.box.width, o.box.heading_rad,
            shape::to_string(o.reference_corner), rp.x, rp.y,
            o.box.support_points);
    }
}

void write_rdmap_csv(const fs::path& path,
                     std::span<const double> map2d,
                     int ndop, int nrng,
                     const processing::RangeDopplerAxes& axes) {
    std::ofstream f(path);
    // First row: range axis (column header)
    f << "doppler_velocity_mps";
    for (int r = 0; r < nrng; ++r) {
        f << std::format(",{:.3f}",
                         processing::range_bin_to_meters(r, axes));
    }
    f << "\n";
    for (int d = 0; d < ndop; ++d) {
        f << std::format("{:.4f}",
                         processing::doppler_bin_to_velocity_mps(d, axes));
        for (int r = 0; r < nrng; ++r) {
            f << std::format(",{:.4f}",
                             map2d[static_cast<std::size_t>(d) *
                                   static_cast<std::size_t>(nrng) +
                                   static_cast<std::size_t>(r)]);
        }
        f << "\n";
    }
}

}  // namespace

int main(int argc, char* argv[]) {
    const Args args = parse(argc, argv);

    // ----- Output directory -----------------------------------------------
    fs::create_directories(args.out_dir);

    // ======================================================================
    // STEP 0. Waveform and receive-array setup.
    // ======================================================================
    signal::FmcwChirp chirp;
    chirp.f0_hz          = 77.0e9;
    chirp.bandwidth_hz   = 1.0e9;
    chirp.chirp_time_s   = 50e-6;
    chirp.chirp_period_s = 60e-6;
    chirp.sample_rate_hz = 10e6;
    chirp.num_chirps     = args.nchirp;
    chirp.num_samples    = args.nsample;

    signal::UlaConfig ula;
    ula.num_rx                 = args.nrx;
    ula.element_spacing_lambda = 0.5;

    signal::FmcwSynthesizer synth;
    synth.set_chirp(chirp);
    synth.set_array(ula);

    const auto axes = processing::axes_from_chirp(chirp, /*fft_shift=*/true);

    std::cout << std::format(
        "[setup] {:.1f}GHz / BW={:.0f}MHz / {}x{} chirps x samples / "
        "{} rx\n",
        chirp.f0_hz / 1e9, chirp.bandwidth_hz / 1e6,
        chirp.num_chirps, chirp.num_samples, ula.num_rx);
    std::cout << std::format(
        "[setup] range res={:.2f}m  max range={:.1f}m  "
        "vel res={:.3f}m/s  max vel=+/-{:.2f}m/s\n",
        chirp.range_resolution_m(), chirp.max_range_m(),
        chirp.velocity_resolution_mps(), chirp.max_velocity_mps());

    // ----- Shape extraction & tracking setup ------------------------------
    shape::ExtractorConfig ex;
    ex.cluster.eps_m      = 1.6;
    ex.cluster.min_points = 5;
    ex.lshape.criterion   = shape::FitCriterion::Variance;
    ex.lshape.refine      = true;
    ex.min_length_m       = 1.0;
    ex.max_length_m       = 16.0;

    shape::ShapeTrackerConfig tc;
    tc.motion.measurement_noise_std    = 0.4;
    tc.motion.process_noise_std        = 3.0;
    tc.motion.min_hits_to_confirm      = 3;
    tc.motion.n_window_for_confirm     = 5;
    tc.motion.max_misses_before_delete = 5;
    tc.motion.spawn_min_distance_m     = 3.0;
    tc.size_smoothing_alpha            = 0.4;
    tc.heading_smoothing_alpha         = 0.5;
    shape::ShapeTracker tracker(tc);

    processing::CfarConfig cfar;
    cfar.threshold_factor = args.cfar_thr;

    const auto scene = default_scene();

    // ----- meta.json -------------------------------------------------------
    {
        std::ofstream m(fs::path(args.out_dir) / "meta.json");
        m << std::format(
"{{\n"
"  \"frames\": {},\n"
"  \"frame_dt_s\": {},\n"
"  \"chirp\": {{\"f0_hz\": {}, \"bandwidth_hz\": {}, "
            "\"num_chirps\": {}, \"num_samples\": {}, "
            "\"range_resolution_m\": {:.4f}, \"max_range_m\": {:.2f}, "
            "\"max_velocity_mps\": {:.3f}}},\n"
"  \"ula\": {{\"num_rx\": {}, \"element_spacing_lambda\": {}}},\n"
"  \"noise_sigma\": {},\n"
"  \"cfar_threshold\": {},\n"
"  \"save_rdmap\": {}\n"
"}}\n",
            args.frames, args.frame_dt,
            chirp.f0_hz, chirp.bandwidth_hz,
            chirp.num_chirps, chirp.num_samples,
            chirp.range_resolution_m(), chirp.max_range_m(),
            chirp.max_velocity_mps(),
            ula.num_rx, ula.element_spacing_lambda,
            args.noise_sigma, args.cfar_thr,
            args.save_rdmap ? "true" : "false");
    }

    // ======================================================================
    // Frame loop
    // ======================================================================
    for (int f = 0; f < args.frames; ++f) {
        const double t = f * args.frame_dt;

        // --- STEP 1: synthesise the signal (IQ) --------------------------
        std::vector<signal::TargetSpec> targets;
        for (const auto& v : scene) add_vehicle_reflectors(targets, v, t);
        signal::IqCube cube = synth.synthesise(targets);
        signal::FmcwSynthesizer::add_white_noise(
            cube, args.noise_sigma,
            static_cast<std::uint64_t>(args.seed) +
                static_cast<std::uint64_t>(f));

        // --- STEP 2: Range-Doppler FFT ----------------------------------
        const auto rdm   = processing::compute_range_doppler(
                              cube, /*fft_shift=*/true);
        const auto map2d = rdm.integrate_rx();

        // --- STEP 3: CFAR -> detections -> point cloud (azimuth from Angle-FFT) -
        const auto dets  = processing::ca_cfar_2d(map2d, rdm.num_doppler(),
                                                  rdm.num_range(), cfar);
        const auto cloud = detections_to_cloud(dets, rdm, axes, ula);

        // --- STEP 4: clustering + L-shape fit ----------------------------
        shape::PointCloud2D pc;
        for (const auto& p : cloud) pc.add(p.x, p.y, p.snr);
        const auto objs = shape::extract_objects(pc, ex);
        std::vector<shape::OrientedBox> boxes;
        boxes.reserve(objs.size());
        for (const auto& o : objs) boxes.push_back(o.box);

        // --- STEP 5: shape tracking ---------------------------------------
        tracker.step(boxes, t);
        const auto confirmed = tracker.confirmed_objects();

        // --- Output -------------------------------------------------------
        const std::string fid = std::format("frame_{:03}", f);
        write_cloud_csv(fs::path(args.out_dir) / (fid + "_cloud.csv"), cloud);
        write_boxes_csv(fs::path(args.out_dir) / (fid + "_boxes.csv"),
                        confirmed);
        if (args.save_rdmap) {
            write_rdmap_csv(fs::path(args.out_dir) / (fid + "_rdmap.csv"),
                            map2d, rdm.num_doppler(), rdm.num_range(), axes);
        }

        std::cout << std::format(
            "[frame {:3}] t={:5.2f}s  cloud={:4} pts  "
            "boxes={:2}  confirmed={:2}\n",
            f, t, cloud.size(), boxes.size(), confirmed.size());
    }

    std::cout << "\noutputs written to " << args.out_dir << "\n";
    std::cout << "render visuals:\n"
                 "  python tools/viz/render.py --in "
              << args.out_dir << " --movie\n";
    return 0;
}
