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
// apps/cli_imaging — Demo F: 4D imaging radar (range, velocity, azimuth, elevation)
// ==========================================================================
// 3D counterpart of Demo E:
//
//   scene of 3D boxes -> IQ on a MIMO virtual array -> Range-Doppler FFT ->
//   CFAR -> azimuth + elevation per cell -> 3D point cloud -> 3D clustering ->
//   3D boxes -> tracking
//
// The scene contains the classic failure case of 2D radar: a stationary car
// under an overhead sign. Both have the same range, azimuth and velocity, and
// only elevation tells "brake" from "drive underneath".
//
// Because the true geometry is known, the point cloud is scored against it.
// Run with --array compact and --array imaging to compare the two.
// ==========================================================================

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "radarcore/processing/angle_2d.hpp"
#include "radarcore/processing/cfar.hpp"
#include "radarcore/processing/range_doppler.hpp"
#include "radarcore/shape/object_extractor_3d.hpp"
#include "radarcore/shape/shape_tracker.hpp"
#include "radarcore/signal/mimo.hpp"

using namespace radarcore;
namespace fs = std::filesystem;

namespace {

constexpr double kMountHeight = 0.6;       ///< radar height above the road [m]
constexpr int    kMaxPerCell = 8;          ///< scatterers per Range-Doppler cell
constexpr double kOverheadClearance = 3.5; ///< boxes starting above this are passable

struct Args {
    int         frames     = 20;
    double      frame_dt   = 0.1;
    std::string array      = "imaging";
    std::string method     = "nls";
    double      noise      = 6.0;
    double      cfar_thr   = 1.4;
    int         max_cells  = 320;
    unsigned    seed       = 1;
    std::string out_dir    = "build/demo_outputs/imaging";
};

void print_help() {
    std::cout <<
"usage: radar_imaging_cli [options]\n"
"\n"
"  4D imaging radar: MIMO IQ synthesis -> FFT -> CFAR -> azimuth/elevation ->\n"
"  3D point cloud -> 3D boxes -> tracking, scored against the true scene.\n"
"\n"
"  --frames N      number of frames (default 20)\n"
"  --dt SECONDS    seconds between frames (default 0.1)\n"
"  --array NAME    imaging = 16TX x 32RX -> 32 az x 16 el (default)\n"
"                  compact =  4TX x  4RX ->  8 az x  2 el\n"
"  --method NAME   angle estimator: nls (default), esprit, fft\n"
"  --noise SIGMA   IQ white-noise stddev (default 6)\n"
"  --cfar-thr X    CFAR threshold factor (default 1.4)\n"
"  --max-cells N   strongest CFAR cells passed to angle estimation (default 320)\n"
"  --seed N        RNG seed (default 1)\n"
"  --out DIR       output directory (default build/demo_outputs/imaging)\n"
"  -h, --help      show this help and exit\n"
"\n"
"  Render with:\n"
"    python tools/viz/render_3d.py --in build/demo_outputs/imaging --movie\n";
}

Args parse(int argc, char* argv[]) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        const std::string k{argv[i]};
        if (k == "-h" || k == "--help") { print_help(); std::exit(0); }
        if (i + 1 >= argc)
            throw std::invalid_argument("unknown arg or missing value: " + k);
        const std::string v{argv[++i]};
        if      (k == "--frames")    a.frames    = std::stoi(v);
        else if (k == "--dt")        a.frame_dt  = std::stod(v);
        else if (k == "--array")     a.array     = v;
        else if (k == "--method")    a.method    = v;
        else if (k == "--noise")     a.noise     = std::stod(v);
        else if (k == "--cfar-thr")  a.cfar_thr  = std::stod(v);
        else if (k == "--max-cells") a.max_cells = std::stoi(v);
        else if (k == "--seed")      a.seed      = static_cast<unsigned>(std::stoul(v));
        else if (k == "--out")       a.out_dir   = v;
        else throw std::invalid_argument("unknown arg: " + k);
    }
    if (a.array != "imaging" && a.array != "compact")
        throw std::invalid_argument("--array must be imaging or compact");
    if (a.method != "nls" && a.method != "esprit" && a.method != "fft")
        throw std::invalid_argument("--method must be nls, esprit or fft");
    if (a.frames < 1 || a.max_cells < 1 || a.noise <= 0.0)
        throw std::invalid_argument("--frames, --max-cells and --noise must be positive");
    return a;
}

// --------------------------------------------------------------------------
// Scene: axis-aligned 3D boxes. z is measured from the road surface.
// --------------------------------------------------------------------------
struct SceneBox {
    const char* name;
    double cx, cy, z_min;              ///< centre and underside at t = 0 [m]
    double length, width, height;      ///< extents along x, y, z [m]
    double vx, vy;                     ///< [m/s]

    [[nodiscard]] SceneBox at(double t) const {
        SceneBox b = *this;
        b.cx += vx * t;
        b.cy += vy * t;
        return b;
    }
};

const std::vector<SceneBox>& scene() {
    static const std::vector<SceneBox> s{
        {"overhead sign",   28.0, -1.0, 4.8, 0.3, 8.0, 1.4,  0.0, 0.0},
        {"stationary car",  30.3, -1.0, 0.2, 4.5, 1.8, 1.3,  0.0, 0.0},
        {"oncoming truck",  30.0,  7.0, 0.4, 8.0, 2.5, 2.8, -6.0, 0.0},
        {"pedestrian",      11.0, -4.5, 0.0, 0.4, 0.5, 1.75, 0.0, 1.4},
    };
    return s;
}

/// Scatter points over the box faces that the radar can see.
void add_reflectors(std::vector<signal::TargetSpec>& out, const SceneBox& b,
                    std::uint64_t seed) {
    constexpr double kSpacing = 0.5;
    std::mt19937_64 rng(seed);  // same seed every frame: scatterers stay on the body
    std::uniform_real_distribution<double> jitter(-0.2, 0.2);

    auto add = [&](double x, double y, double z_road) {
        const double z = z_road - kMountHeight;
        const double r = std::sqrt(x * x + y * y + z * z);
        signal::TargetSpec t;
        t.range_m       = r;
        t.azimuth_rad   = std::atan2(y, x);
        t.elevation_rad = std::asin(z / r);
        t.velocity_mps  = -(b.vx * x + b.vy * y) / r;  // positive = approaching
        t.rcs_m2        = 0.1;
        out.push_back(t);
    };
    auto count = [](double len) {
        return std::max(1, static_cast<int>(std::ceil(len / kSpacing)));
    };
    const int nl = count(b.length), nw = count(b.width), nh = count(b.height);
    auto coord = [&](int i, int n, double len) {
        return ((i + 0.5 + jitter(rng)) / n - 0.5) * len;
    };
    const double zc = b.z_min + 0.5 * b.height;

    // Nearest face along x.
    const double face_x = b.cx - 0.5 * b.length;
    for (int i = 0; i < nw; ++i) {
        for (int j = 0; j < nh; ++j) {
            const double y = b.cy + coord(i, nw, b.width);
            const double z = zc + coord(j, nh, b.height);
            add(face_x, y, z);
        }
    }
    // Side face, only if the radar is beyond it.
    if (std::abs(b.cy) > 0.5 * b.width) {
        const double face_y = b.cy - std::copysign(0.5 * b.width, b.cy);
        for (int i = 0; i < nl; ++i) {
            for (int j = 0; j < nh; ++j) {
                const double x = b.cx + coord(i, nl, b.length);
                const double z = zc + coord(j, nh, b.height);
                add(x, face_y, z);
            }
        }
    }
}

/// Distance from a point to the surface of a box.
double surface_distance(const SceneBox& b, double x, double y, double z) {
    const double qx = std::abs(x - b.cx) - 0.5 * b.length;
    const double qy = std::abs(y - b.cy) - 0.5 * b.width;
    const double qz = std::abs(z - b.z_min - 0.5 * b.height) - 0.5 * b.height;
    const double inside = std::max({qx, qy, qz});
    if (inside <= 0.0) return -inside;
    return std::hypot(std::max(qx, 0.0), std::max(qy, 0.0), std::max(qz, 0.0));
}

double percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    const auto k = static_cast<std::ptrdiff_t>(p * static_cast<double>(v.size() - 1));
    std::nth_element(v.begin(), v.begin() + k, v.end());
    return v[static_cast<std::size_t>(k)];
}

std::vector<processing::AngleEstimate>
estimate(const std::string& method, const std::vector<complexd>& x,
         const signal::UlaConfig& array, double noise_power) {
    if (method == "esprit") {
        // Full-size subarrays would need a >200-dimensional eigenproblem per cell.
        processing::EspritConfig cfg;
        cfg.max_targets = kMaxPerCell;
        cfg.subarray_az = std::min(10, (2 * array.num_rx + 2) / 3);
        cfg.subarray_el = std::min(6, (2 * array.num_elevation + 2) / 3);
        return processing::estimate_angles_esprit(x, array, noise_power, cfg);
    }
    processing::NlsConfig cfg;
    cfg.max_targets = kMaxPerCell;
    if (method == "nls")
        return processing::estimate_angles_nls(x, array, noise_power, cfg);

    // Plain beamforming: the strongest grid point only.
    const auto s = processing::angle_fft_2d(x, array);
    const auto it = std::max_element(s.magnitude.begin(), s.magnitude.end());
    const auto i = static_cast<std::size_t>(it - s.magnitude.begin());
    processing::AngleEstimate e;
    e.snr_db = 10.0 * std::log10(
        *it * *it / (static_cast<double>(x.size()) * noise_power));
    if (e.snr_db < cfg.detection_snr_db) return {};
    const double w = s.w[i / s.u.size()];
    e.elevation_rad = std::asin(w);
    e.azimuth_rad = std::asin(std::clamp(
        s.u[i % s.u.size()] / std::max(std::sqrt(1.0 - w * w), 1e-9), -1.0, 1.0));
    return {e};
}

int run(const Args& args) {
    fs::create_directories(args.out_dir);
    // Files left by an earlier, longer run would not match this one.
    for (const auto& entry : fs::directory_iterator(args.out_dir)) {
        const std::string name = entry.path().filename().string();
        if (name.starts_with("frame_") && name.ends_with(".csv"))
            fs::remove(entry.path());
    }

    // ----- Waveform and array ---------------------------------------------
    signal::FmcwChirp chirp;  // 77 GHz, 1 GHz sweep in 50 us, 10 MHz sampling
    chirp.num_chirps  = 64;
    chirp.num_samples = 256;

    signal::MimoConfig mimo;
    if (args.array == "imaging") {
        mimo.tx_az = 4; mimo.tx_el = 4; mimo.rx_az = 8; mimo.rx_el = 4;
    } else {
        mimo.tx_az = 2; mimo.tx_el = 2; mimo.rx_az = 4; mimo.rx_el = 1;
    }
    const signal::UlaConfig array = signal::virtual_array(mimo);

    signal::FmcwSynthesizer synth;
    synth.set_chirp(chirp);
    synth.set_array(array);
    const auto axes = processing::axes_from_chirp(chirp);

    // 3 dB beamwidth of a uniform aperture: 0.886 * lambda / (N * d).
    const double bw_az = 0.886 * kRadToDeg
                       / (array.num_rx * array.element_spacing_lambda);
    const double bw_el = 0.886 * kRadToDeg
                       / (array.num_elevation * array.elevation_spacing_lambda);
    std::cout << std::format(
        "[setup] {}TX x {}RX -> {} virtual ({} az x {} el)  beam {:.1f} x {:.1f} deg\n",
        mimo.num_tx(), mimo.num_rx(), array.num_channels(),
        array.num_rx, array.num_elevation, bw_az, bw_el);

    processing::CfarConfig cfar;
    cfar.threshold_factor = args.cfar_thr;
    shape::Extractor3DConfig extractor;
    extractor.cluster.eps_xy_m = 2.0;  // one azimuth beam is 1.6 m wide at 28 m
    shape::ShapeTrackerConfig tc;
    tc.motion.measurement_noise_std    = 0.4;
    tc.motion.process_noise_std        = 3.0;
    tc.motion.max_misses_before_delete = 5;
    tc.motion.min_hits_to_confirm      = 3;
    tc.motion.spawn_min_distance_m     = 1.5;
    shape::ShapeTracker tracker(tc);

    std::vector<double> errors;
    for (int f = 0; f < args.frames; ++f) {
        const double t = f * args.frame_dt;
        std::vector<SceneBox> truth;
        std::vector<signal::TargetSpec> targets;
        for (std::size_t i = 0; i < scene().size(); ++i) {
            truth.push_back(scene()[i].at(t));
            add_reflectors(targets, truth.back(), args.seed + 1000 * (i + 1));
        }

        // --- IQ -> Range-Doppler -> CFAR -----------------------------------
        auto cube = synth.synthesise(targets);
        signal::FmcwSynthesizer::add_white_noise(
            cube, args.noise, args.seed + static_cast<std::uint64_t>(f));
        const auto rdm = processing::compute_range_doppler(cube);
        const auto map = rdm.integrate_rx();
        auto dets = processing::ca_cfar_2d(map, rdm.num_doppler(), rdm.num_range(), cfar);

        // Most cells hold only noise, so the map median is a noise estimate
        // that, unlike the CFAR window, extended targets cannot inflate.
        const double noise_power =
            processing::noise_power_from_mean_magnitude(percentile(map, 0.5));

        // --- Downselection: angle estimation is the expensive stage ---------
        std::erase_if(dets, [&](const processing::CfarDetection& d) {
            const double r = processing::range_bin_to_meters(d.range_bin, axes);
            return r < 0.5 || r > axes.max_range_m;
        });
        const std::size_t cfar_cells = dets.size();
        std::sort(dets.begin(), dets.end(), [](const auto& a, const auto& b) {
            return a.magnitude > b.magnitude;
        });
        if (dets.size() > static_cast<std::size_t>(args.max_cells))
            dets.resize(static_cast<std::size_t>(args.max_cells));

        // --- Azimuth + elevation -> 3D point cloud --------------------------
        std::vector<Detection> found;
        shape::PointCloud3D cloud;
        for (const auto& d : dets) {
            const auto x = processing::snapshot_at_cell(rdm, d.range_bin, d.doppler_bin);
            for (const auto& e : estimate(args.method, x, array, noise_power)) {
                Detection p;
                p.range_m       = processing::range_bin_to_meters(d.range_bin, axes);
                p.doppler_mps   = processing::doppler_bin_to_velocity_mps(d.doppler_bin, axes);
                p.azimuth_rad   = e.azimuth_rad;
                p.elevation_rad = e.elevation_rad;
                p.snr_db        = e.snr_db;
                p.timestamp_s   = t;
                p.azimuth_confidence   = e.azimuth_confidence;
                p.elevation_confidence = e.elevation_confidence;
                found.push_back(p);
                const double ground = p.range_m * std::cos(p.elevation_rad);
                cloud.push_back({ground * std::cos(p.azimuth_rad),
                                 ground * std::sin(p.azimuth_rad),
                                 p.range_m * std::sin(p.elevation_rad) + kMountHeight,
                                 p.doppler_mps, p.snr_db});
            }
        }

        // --- 3D boxes and tracking -------------------------------------------
        std::vector<shape::OrientedBox> boxes;
        for (const auto& o : shape::extract_objects_3d(cloud, extractor))
            boxes.push_back(o.box);
        tracker.step(boxes, t);
        const auto tracks = tracker.confirmed_objects();

        // --- Output ------------------------------------------------------------
        const std::string base =
            (fs::path(args.out_dir) / std::format("frame_{:03}", f)).string();
        std::ofstream pts(base + "_cloud.csv");
        pts << "x,y,z,range_m,velocity_mps,azimuth_rad,elevation_rad,snr_db,"
               "azimuth_confidence,elevation_confidence,error_m\n";
        for (std::size_t i = 0; i < cloud.size(); ++i) {
            const auto& p = cloud[i];
            const auto& d = found[i];
            double err = 1e9;
            for (const auto& b : truth)
                err = std::min(err, surface_distance(b, p.x, p.y, p.z));
            errors.push_back(err);
            pts << std::format("{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.6f},{:.6f},"
                               "{:.2f},{},{},{:.4f}\n",
                               p.x, p.y, p.z, d.range_m, d.doppler_mps, d.azimuth_rad,
                               d.elevation_rad, d.snr_db,
                               static_cast<int>(d.azimuth_confidence),
                               static_cast<int>(d.elevation_confidence), err);
        }

        std::ofstream bx(base + "_boxes.csv");
        bx << "id,cx,cy,cz,length,width,height,heading_rad,vx,vy,vz,overhead\n";
        for (const auto& o : tracks)
            bx << std::format("{},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.6f},"
                              "{:.4f},{:.4f},{:.4f},{}\n",
                              o.id, o.box.cx, o.box.cy, o.box.cz, o.box.length,
                              o.box.width, o.box.height, o.box.heading_rad,
                              o.vx, o.vy, o.vz,
                              o.box.z_min() > kOverheadClearance ? 1 : 0);

        std::ofstream tr(base + "_truth.csv");
        tr << "name,cx,cy,cz,length,width,height\n";
        for (const auto& b : truth)
            tr << std::format("{},{:.4f},{:.4f},{:.4f},{},{},{}\n", b.name, b.cx, b.cy,
                              b.z_min + 0.5 * b.height, b.length, b.width, b.height);

        std::cout << std::format(
            "[frame {:3}] CFAR cells={:4} -> {:3}  points={:4}  boxes={:2}  tracks={:2}\n",
            f, cfar_cells, dets.size(), cloud.size(), boxes.size(), tracks.size());
    }

    // ----- Summary ----------------------------------------------------------
    const auto near_surface = std::count_if(errors.begin(), errors.end(),
                                            [](double e) { return e < 0.5; });
    const double within = errors.empty() ? 0.0
        : static_cast<double>(near_surface) / static_cast<double>(errors.size());
    const double per_frame = static_cast<double>(errors.size()) / args.frames;
    const double median = percentile(errors, 0.5), p90 = percentile(errors, 0.9);
    std::cout << std::format(
        "\n[score] {} / {}: {:.0f} points/frame, distance to true surface: "
        "median {:.2f} m, 90% {:.2f} m, {:.0f}% within 0.5 m\n",
        args.array, args.method, per_frame, median, p90, 100.0 * within);

    std::ofstream meta(fs::path(args.out_dir) / "meta.json");
    meta << std::format(
        "{{\n  \"frames\": {},\n  \"frame_dt_s\": {},\n  \"array\": \"{}\",\n"
        "  \"method\": \"{}\",\n  \"num_azimuth\": {},\n  \"num_elevation\": {},\n"
        "  \"points_per_frame\": {:.1f},\n  \"median_error_m\": {:.4f},\n"
        "  \"p90_error_m\": {:.4f},\n  \"fraction_within_0p5m\": {:.4f}\n}}\n",
        args.frames, args.frame_dt, args.array, args.method, array.num_rx,
        array.num_elevation, per_frame, median, p90, within);
    std::cout << "outputs written to " << args.out_dir << "\n";
    return 0;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        return run(parse(argc, argv));
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 2;
    }
}
