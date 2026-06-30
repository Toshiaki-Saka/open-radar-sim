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
// apps/cli_pipeline — open-radar-sim の本流パイプラインデモ
// ==========================================================================
// docs/intro/pipeline-overview.md に示すパイプライン図に1対1で対応した、
// プロジェクト唯一のメイン CLI。次の流れを一気に通す:
//
//   入力: シーンの真値(TargetSpec のリスト)
//     │
//     ▼
//   ① 信号波(IQ)の合成    — signal::FmcwSynthesizer
//     │   IQ キューブ [Nrx][Nchirp][Nsample] + 白色雑音
//     ▼
//   ② Range-Doppler FFT   — processing::compute_range_doppler
//     │   距離×速度の 2 次元強度マップ
//     ▼
//   ③ CFAR 検出           — processing::ca_cfar_2d + processing::angle_fft
//     │   距離・速度・角度・SNR を持つ検出
//     ▼
//   出力: 散発的な PointCloud2D(物体反射 + ランダムクラッタ)
//     │
//     ▼
//   ④ ユークリッドクラスタリング — shape::euclidean_cluster
//     │   密集した十数点のまとまりだけが追跡対象として残る
//     ▼
//   ⑤ L字フィッティング + 形状追跡 — shape::extract_objects / ShapeTracker
//         矩形(幅 W・長さ L・ヘディング角・参照点)を時系列追跡
//
// 出力は `--out DIR` で指定したディレクトリに、フレームごとに 3 種類の
// CSV を書き出す:
//   frame_XXX_cloud.csv    ... ③で生まれた点群(x, y, range, doppler, snr)
//   frame_XXX_boxes.csv    ... ⑤の確定オブジェクト(矩形 + 参照点)
//   frame_XXX_rdmap.csv    ... ②の Range-Doppler 強度マップ(任意)
//   meta.json              ... チャープ・アレイ設定とフレーム一覧
//
// この CSV を `tools/viz/render.py` に渡すと、点群・矩形・トラック軌跡を
// 静止画と動画(MP4/GIF)に描画できる。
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
// コマンドライン引数
// --------------------------------------------------------------------------
struct Args {
    int    frames      = 20;       ///< シミュレートするフレーム数
    double frame_dt    = 0.1;      ///< フレーム間の時間 [s]
    int    nchirp      = 128;      ///< 1フレームのチャープ数(2のべき)
    int    nsample     = 512;      ///< 1チャープのサンプル数(2のべき)
    int    nrx         = 4;        ///< 受信チャネル数
    double noise_sigma = 1.5;      ///< IQ 白色雑音 σ(散発クラッタを生む)
    double cfar_thr    = 1.7;      ///< CFAR しきい係数
    unsigned seed      = 1;
    std::string out_dir = "build/demo_outputs";
    bool   save_rdmap   = false;   ///< Range-Doppler マップ CSV を出すか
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
// シーン: 前方を移動する数台の車両。
// 1 台の車両は複数の点反射体(コーナーや車輪などの強い散乱中心に相当)で
// 表現する。レーダーから L 字状に並んだ反射点として観測される。
//
// 運動モデルは 2 種類:
//   Linear : 等速直線運動 (cx0,cy0 から vx,vy で移動)
//   Orbit  : 周回(円弧)運動 (中心 ox,oy / 半径 radius / 角速度 omega)
// 長時間(例 100 フレーム=10 s)走らせてもターゲットが視野(~38 m)に
// 留まるよう、既定シーンは緩やかな Orbit を用いる。
// --------------------------------------------------------------------------
enum class Motion { Linear, Orbit };

struct VehicleSpec {
    Motion motion = Motion::Linear;
    // Linear 用
    double cx0 = 0.0, cy0 = 0.0;   ///< t=0 の中心位置 [m]
    double vx  = 0.0, vy  = 0.0;   ///< 速度 [m/s]
    double heading = 0.0;          ///< 機首方位 [rad] (Linear のみ)
    // Orbit 用 (motion==Orbit のとき有効)
    double ox = 0.0, oy = 0.0;     ///< 周回中心 [m]
    double radius = 0.0;           ///< 周回半径 [m]
    double phase0 = 0.0;           ///< t=0 の位相角 [rad]
    double omega  = 0.0;           ///< 角速度 [rad/s] (符号で回転方向)
    // 形状
    double length = 4.5, width = 1.9;
    int    reflectors = 12;        ///< 配置する点反射体の数
};

/// 時刻 t における車両の中心位置・速度・機首方位。
struct VehicleState { double cx, cy, vx, vy, heading; };

/// 運動モデルに従って時刻 t の状態を求める。Orbit では速度は円の接線方向
/// (= 進行方向)となり、中心がレーダー原点からずれているため径方向速度
/// (ドップラー)が 0 にならない。
VehicleState vehicle_state(const VehicleSpec& v, double t) {
    if (v.motion == Motion::Orbit) {
        const double a  = v.phase0 + v.omega * t;
        const double cx = v.ox + v.radius * std::cos(a);
        const double cy = v.oy + v.radius * std::sin(a);
        const double vx = -v.radius * v.omega * std::sin(a);
        const double vy =  v.radius * v.omega * std::cos(a);
        return { cx, cy, vx, vy, std::atan2(vy, vx) };  // 機首は進行方向
    }
    return { v.cx0 + v.vx * t, v.cy0 + v.vy * t, v.vx, v.vy, v.heading };
}

std::vector<VehicleSpec> default_scene() {
    // 2 台を緩やかな円弧上で前方を横切らせる。dt=0.1 で 100 フレーム(=10 s)
    // 走らせても両車とも range ~5–28 m / 方位 ±32° 以内に留まり、互いの
    // 間隔も常に ~4 m 以上空くため追跡 ID が混ざらない。omega=±6°/s。
    return {
        // 接近しながら前方を左へ流れるセダン (range 約 28→8 m, 接近=負ドップラー)
        VehicleSpec{
            .motion = Motion::Orbit,
            .ox = 18.0, .oy = -20.0, .radius = 20.0,
            .phase0 = deg2rad(60.0), .omega = deg2rad(6.0),
            .length = 4.6, .width = 1.9, .reflectors = 12,
        },
        // 前方左から右へ遠ざかるトラック (range 約 5→18 m, 後退=正ドップラー)
        VehicleSpec{
            .motion = Motion::Orbit,
            .ox = 9.0, .oy = 15.0, .radius = 13.0,
            .phase0 = deg2rad(250.0), .omega = deg2rad(6.0),
            .length = 8.0, .width = 2.4, .reflectors = 14,
        },
    };
}

/// 1 台の車両を点反射体のリスト(TargetSpec)に展開する。
/// 反射点は、レーダーに向いた 2 辺(長辺と短辺の一方ずつ)に沿って配置し
/// L 字状に見えるようにする。
void add_vehicle_reflectors(std::vector<signal::TargetSpec>& targets,
                            const VehicleSpec& v, double t) {
    const VehicleState st = vehicle_state(v, t);
    const double cx = st.cx;
    const double cy = st.cy;
    const double c  = std::cos(st.heading);
    const double s  = std::sin(st.heading);
    const double fx = c,  fy = s;     // 長さ方向の単位ベクトル
    const double lx = -s, ly = c;     // 幅方向の単位ベクトル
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
        // 径方向速度 = 速度ベクトルを視線方向へ射影。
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
// 検出 -> デカルト点群への変換
//   range bin -> 距離 R [m]
//   detection を中心に Angle-FFT を打って方位角 θ を推定
//   (x, y) = (R cosθ, R sinθ)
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
        if (R < 0.5) continue;  // DC 近傍は捨てる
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
// CSV 出力ヘルパ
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
    // 1 行目: range axis(列ヘッダ)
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

    // ----- 出力ディレクトリ -----------------------------------------------
    fs::create_directories(args.out_dir);

    // ======================================================================
    // STEP 0. 波形と受信アレイの設定。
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

    // ----- 形状抽出&追跡の設定 -------------------------------------------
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
    // フレームループ
    // ======================================================================
    for (int f = 0; f < args.frames; ++f) {
        const double t = f * args.frame_dt;

        // --- STEP 1: 信号波(IQ)を合成 ----------------------------------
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

        // --- STEP 3: CFAR -> 検出 -> 点群(Angle-FFT で方位角を付与) -
        const auto dets  = processing::ca_cfar_2d(map2d, rdm.num_doppler(),
                                                  rdm.num_range(), cfar);
        const auto cloud = detections_to_cloud(dets, rdm, axes, ula);

        // --- STEP 4: クラスタリング + L字フィット ------------------------
        shape::PointCloud2D pc;
        for (const auto& p : cloud) pc.add(p.x, p.y, p.snr);
        const auto objs = shape::extract_objects(pc, ex);
        std::vector<shape::OrientedBox> boxes;
        boxes.reserve(objs.size());
        for (const auto& o : objs) boxes.push_back(o.box);

        // --- STEP 5: 形状追跡 ---------------------------------------------
        tracker.step(boxes, t);
        const auto confirmed = tracker.confirmed_objects();

        // --- 出力 ---------------------------------------------------------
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
