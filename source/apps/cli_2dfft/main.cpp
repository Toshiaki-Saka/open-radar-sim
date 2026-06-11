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
// apps/cli_2dfft — 2次元FFT (Range-Doppler マップ) 教育デモ
// ==========================================================================
// スライド p.21-25「Fast FMを使用した距離・ドップラー速度の計算」の
// 2段階 FFT 処理を実演する:
//
//   ① IQ 合成 (FmcwSynthesizer)
//        2 ターゲット (異なる距離・速度) の IQ キューブ [1 rx][Nchirp][Nsample]
//   ② Range FFT (fast-time 方向, chirp 内)
//        各チャープ行に FFT → [Nchirp × Nrange] 中間マップ
//        → 距離に対応したビート周波数ピークが全チャープで同じ列に現れる
//   ③ Doppler FFT (slow-time 方向, チャープ間)
//        各距離ビン列に FFT → [Ndop × Nrange] Range-Doppler マップ
//        → 距離と速度で分離した 2 つのピーク
//
// JSON 出力:
//   range_fft  : ②の中間マップ [Nchirp][Nrange/2]
//   rdmap      : ③の最終マップ [Ndop][Nrange/2]
//   各種軸配列 (range_m, velocity_mps, range_freq_hz)
// ==========================================================================

#include <cmath>
#include <format>
#include <iostream>
#include <span>
#include <string_view>
#include <vector>

#include "radarcore/core/types.hpp"
#include "radarcore/dsp/fft.hpp"
#include "radarcore/dsp/window.hpp"
#include "radarcore/processing/range_doppler.hpp"
#include "radarcore/signal/fmcw_chirp.hpp"
#include "radarcore/signal/multichannel.hpp"

using namespace radarcore;

namespace {

struct Args {
    bool json    = false;
    int  nchirp  = 64;
    int  nsample = 512;
};

Args parse(int argc, char* argv[]) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        std::string_view k{argv[i]};
        if      (k == "--json" || k == "-j")     a.json    = true;
        else if (k == "--nchirp"  && i+1 < argc) a.nchirp  = std::stoi(argv[++i]);
        else if (k == "--nsample" && i+1 < argc) a.nsample = std::stoi(argv[++i]);
    }
    return a;
}

void write_row(std::ostream& o, std::span<const double> data) {
    o << "[";
    for (std::size_t i = 0; i < data.size(); ++i) {
        if (i) o << ",";
        o << std::format("{:.6g}", data[i]);
    }
    o << "]";
}

// Range FFT 中間マップ: chirp ごとの正周波数振幅 [M][N/2]
// compute_range_doppler と同じ Hann 窓を適用してピーク位置を一致させる
std::vector<std::vector<double>> build_range_fft_matrix(
    const signal::IqCube& cube)
{
    const int M    = cube.num_chirps();
    const int N    = cube.num_samples();
    const int half = N / 2;

    auto win = dsp::hann(static_cast<std::size_t>(N));
    dsp::FFT fft(FftNorm::Backward);

    std::vector<double> re(static_cast<std::size_t>(N));
    std::vector<double> im(static_cast<std::size_t>(N));
    std::vector<std::vector<double>> mat(
        static_cast<std::size_t>(M),
        std::vector<double>(static_cast<std::size_t>(half)));

    for (int m = 0; m < M; ++m) {
        for (int n = 0; n < N; ++n) {
            const auto& c = cube.at(0, m, n);
            re[static_cast<std::size_t>(n)] = c.real() * win[static_cast<std::size_t>(n)];
            im[static_cast<std::size_t>(n)] = c.imag() * win[static_cast<std::size_t>(n)];
        }
        fft.forward(re, im);
        for (int k = 0; k < half; ++k) {
            const double mag = std::sqrt(
                re[static_cast<std::size_t>(k)] * re[static_cast<std::size_t>(k)] +
                im[static_cast<std::size_t>(k)] * im[static_cast<std::size_t>(k)]);
            mat[static_cast<std::size_t>(m)][static_cast<std::size_t>(k)] = mag;
        }
    }
    return mat;
}

}  // namespace

int main(int argc, char* argv[]) {
    const auto args = parse(argc, argv);

    // -----------------------------------------------------------------------
    // チャープ設定 (77 GHz 車載レーダー標準パラメータ)
    // -----------------------------------------------------------------------
    signal::FmcwChirp chirp;
    chirp.f0_hz          = 77.0e9;
    chirp.bandwidth_hz   = 1.0e9;
    chirp.chirp_time_s   = 50e-6;
    chirp.chirp_period_s = 60e-6;
    chirp.sample_rate_hz = 10e6;
    chirp.num_chirps     = args.nchirp;
    chirp.num_samples    = args.nsample;

    // -----------------------------------------------------------------------
    // 3 ターゲット
    //   15m に 2 つ (同一距離・異なる速度) → Range FFT では 1 本の線に重なる
    //                                        Doppler FFT で初めて切り分け可能
    //   35m に 1 つ → 比較用
    // -----------------------------------------------------------------------
    const std::vector<signal::TargetSpec> targets = {
        {15.0, +8.0, 0.0, 1.0, "Target-A"},
        {15.0, -5.0, 0.0, 1.0, "Target-B"},
        {35.0, +3.0, 0.0, 1.0, "Target-C"},
    };

    // -----------------------------------------------------------------------
    // IQ 合成 (1 受信チャネル)
    // -----------------------------------------------------------------------
    signal::UlaConfig ula;
    ula.num_rx                 = 1;
    ula.element_spacing_lambda = 0.5;

    signal::FmcwSynthesizer synth;
    synth.set_chirp(chirp);
    synth.set_array(ula);
    const auto cube = synth.synthesise(targets);

    // -----------------------------------------------------------------------
    // Range FFT 中間マップ [Nchirp × Nrange/2]
    // -----------------------------------------------------------------------
    const auto range_fft_mat = build_range_fft_matrix(cube);

    // -----------------------------------------------------------------------
    // 2D FFT: Range-Doppler マップ (fft_shift=true → 速度ゼロが中央)
    // -----------------------------------------------------------------------
    const auto rdm   = processing::compute_range_doppler(cube, /*fft_shift=*/true);
    const auto map2d = rdm.integrate_rx();   // [M * N] (N = full range axis)
    const auto axes  = processing::axes_from_chirp(chirp, /*fft_shift=*/true);

    const int N    = args.nsample;
    const int M    = args.nchirp;
    const int half = N / 2;

    // -----------------------------------------------------------------------
    // テキスト出力
    // -----------------------------------------------------------------------
    if (!args.json) {
        const double slope = chirp.slope_hz_per_s();
        std::cout << "Demo B: 2D FFT Range-Doppler Map\n";
        std::cout << std::format(
            "  Chirp  : {:.0f} GHz  BW={:.0f} MHz  {:.0f} us / {:.0f} us period\n",
            chirp.f0_hz/1e9, chirp.bandwidth_hz/1e6,
            chirp.chirp_time_s*1e6, chirp.chirp_period_s*1e6);
        std::cout << std::format(
            "  ADC    : {:.0f} MHz  {} samples x {} chirps\n",
            chirp.sample_rate_hz/1e6, N, M);
        std::cout << std::format(
            "  Range  : res={:.3f} m  bin={:.4f} m  max={:.1f} m\n",
            chirp.range_resolution_m(), axes.range_bin_spacing_m,
            chirp.max_range_m());
        std::cout << std::format(
            "  Doppler: res={:.4f} m/s  max=+/-{:.2f} m/s\n",
            chirp.velocity_resolution_mps(), chirp.max_velocity_mps());
        std::cout << "\nTargets (ground truth):\n";
        for (const auto& t : targets) {
            const double fb   = 2.0 * slope * t.range_m / kSpeedOfLight;
            const int    rbin = static_cast<int>(
                std::round(t.range_m / axes.range_bin_spacing_m));
            const int    dbin = static_cast<int>(
                std::round(t.velocity_mps / axes.velocity_resolution_mps)) + M/2;
            std::cout << std::format(
                "  {:8s}  range={:5.1f} m  vel={:+5.1f} m/s"
                "  beat={:.1f} kHz  R-bin={:3}  D-bin={:3}\n",
                t.name, t.range_m, t.velocity_mps, fb/1e3, rbin, dbin);
        }
        return 0;
    }

    // -----------------------------------------------------------------------
    // JSON 出力
    // -----------------------------------------------------------------------
    auto& o = std::cout;
    o << "{\n";

    // チャープパラメータ
    o << std::format("  \"f0_hz\": {:.0f},\n",              chirp.f0_hz);
    o << std::format("  \"bandwidth_hz\": {:.0f},\n",        chirp.bandwidth_hz);
    o << std::format("  \"num_chirps\": {},\n",               M);
    o << std::format("  \"num_samples\": {},\n",              N);
    o << std::format("  \"range_bin_spacing_m\": {:.8g},\n",  axes.range_bin_spacing_m);
    o << std::format("  \"vel_bin_spacing_mps\": {:.8g},\n",  axes.velocity_resolution_mps);
    o << std::format("  \"range_res_m\": {:.6g},\n",          chirp.range_resolution_m());
    o << std::format("  \"vel_res_mps\": {:.6g},\n",          chirp.velocity_resolution_mps());

    // ターゲット真値
    o << "  \"targets\": [\n";
    for (std::size_t i = 0; i < targets.size(); ++i) {
        const auto& t = targets[i];
        const double fb = 2.0 * chirp.slope_hz_per_s() * t.range_m / kSpeedOfLight;
        o << std::format(
            "    {{\"name\":\"{}\",\"range_m\":{:.1f},"
            "\"velocity_mps\":{:.1f},\"beat_freq_hz\":{:.1f}}}",
            t.name, t.range_m, t.velocity_mps, fb);
        if (i + 1 < targets.size()) o << ",";
        o << "\n";
    }
    o << "  ],\n";

    // 軸配列
    std::vector<double> range_m_ax(static_cast<std::size_t>(half));
    std::vector<double> vel_mps_ax(static_cast<std::size_t>(M));
    std::vector<double> range_freq_hz_ax(static_cast<std::size_t>(half));
    for (int r = 0; r < half; ++r) {
        range_m_ax[static_cast<std::size_t>(r)] =
            processing::range_bin_to_meters(r, axes);
        range_freq_hz_ax[static_cast<std::size_t>(r)] =
            static_cast<double>(r) * chirp.sample_rate_hz / static_cast<double>(N);
    }
    for (int d = 0; d < M; ++d)
        vel_mps_ax[static_cast<std::size_t>(d)] =
            processing::doppler_bin_to_velocity_mps(d, axes);

    o << "  \"range_m\": ";        write_row(o, range_m_ax);        o << ",\n";
    o << "  \"velocity_mps\": ";   write_row(o, vel_mps_ax);        o << ",\n";
    o << "  \"range_freq_hz\": ";  write_row(o, range_freq_hz_ax);  o << ",\n";

    // Range FFT 中間マップ [M][N/2]
    o << "  \"range_fft\": [\n";
    for (int m = 0; m < M; ++m) {
        o << "    ";
        write_row(o, range_fft_mat[static_cast<std::size_t>(m)]);
        if (m + 1 < M) o << ",";
        o << "\n";
    }
    o << "  ],\n";

    // Range-Doppler 最終マップ [M][N/2]
    o << "  \"rdmap\": [\n";
    for (int d = 0; d < M; ++d) {
        o << "    [";
        for (int r = 0; r < half; ++r) {
            if (r) o << ",";
            o << std::format("{:.6g}",
                map2d[static_cast<std::size_t>(d) * static_cast<std::size_t>(N) +
                      static_cast<std::size_t>(r)]);
        }
        o << "]";
        if (d + 1 < M) o << ",";
        o << "\n";
    }
    o << "  ]\n";
    o << "}\n";
    return 0;
}
