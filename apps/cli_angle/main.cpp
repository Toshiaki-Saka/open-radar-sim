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
// apps/cli_angle — angle estimation demo (ULA phase-difference method)
// ==========================================================================
// Demonstrates the phase-difference -> angle computation from slide p.27
// "Angle estimation algorithm".
//
// Configuration:
//   77 GHz, 1TX / 2RX, antenna spacing d = 0.000625 m
//   lambda = c / 77GHz ~ 3.896 mm  -> d/lambda ~ 0.1604
//
// Principle:
//   Phase difference between adjacent RX antennas  d_phi = 2*pi*(d/lambda)*sin(theta)
//   => angle estimate                              theta_hat = arcsin(d_phi / (2*pi*d/lambda))
//
// Target layout (separated by range via the Range FFT, then angle-estimated):
//   Target-1 : 10 m,  45 deg
//   Target-2 : 20 m,  60 deg
//
// JSON output:
//   targets        : ground truth + estimate (phase diff [rad/deg], estimated angle [deg])
//   range_m        : range axis
//   range_mag      : Range FFT magnitude (RX0, Doppler bin 0)
//   phase_diff_vs_range : phase difference d_phi [rad] per range bin
//   angle_spectrum_t1/t2 : zero-padded Angle-FFT spectrum
// ==========================================================================

#include <algorithm>
#include <cmath>
#include <format>
#include <iostream>
#include <numbers>
#include <string_view>
#include <vector>

#include "radarcore/core/types.hpp"
#include "radarcore/processing/angle_fft.hpp"
#include "radarcore/processing/range_doppler.hpp"
#include "radarcore/signal/fmcw_chirp.hpp"
#include "radarcore/signal/multichannel.hpp"

using namespace radarcore;

int main(int argc, char* argv[]) {
    bool json_mode = false;
    for (int i = 1; i < argc; ++i) {
        std::string_view k{argv[i]};
        if (k == "--json" || k == "-j") json_mode = true;
    }

    // -----------------------------------------------------------------------
    // Chirp configuration (shared with Demo B: standard 77 GHz automotive radar parameters)
    // -----------------------------------------------------------------------
    signal::FmcwChirp chirp;
    chirp.f0_hz          = 77.0e9;
    chirp.bandwidth_hz   = 1.0e9;
    chirp.chirp_time_s   = 50e-6;
    chirp.chirp_period_s = 60e-6;
    chirp.sample_rate_hz = 10e6;
    chirp.num_chirps     = 64;
    chirp.num_samples    = 512;

    // -----------------------------------------------------------------------
    // Antenna layout: 1TX / 2RX, d = 0.000625 m
    // -----------------------------------------------------------------------
    const double lambda        = kSpeedOfLight / chirp.f0_hz;   // ~3.896 mm
    const double d_m           = 0.000625;
    const double d_over_lambda = d_m / lambda;                  // ~0.1604

    signal::UlaConfig ula;
    ula.num_rx                 = 2;
    ula.element_spacing_lambda = d_over_lambda;

    // -----------------------------------------------------------------------
    // Targets: placed at different ranges, separated by the Range FFT, then angle-estimated
    // -----------------------------------------------------------------------
    constexpr double kDeg2Rad = std::numbers::pi / 180.0;
    constexpr double kRad2Deg = 180.0 / std::numbers::pi;

    const double az1_deg = 45.0;
    const double az2_deg = 60.0;

    const std::vector<signal::TargetSpec> targets = {
        {10.0, 0.0, az1_deg * kDeg2Rad, 1.0, "Target-1"},
        {20.0, 0.0, az2_deg * kDeg2Rad, 1.0, "Target-2"},
    };

    // -----------------------------------------------------------------------
    // IQ synthesis
    // -----------------------------------------------------------------------
    signal::FmcwSynthesizer synth;
    synth.set_chirp(chirp);
    synth.set_array(ula);
    const auto cube = synth.synthesise(targets);

    // -----------------------------------------------------------------------
    // Range-Doppler map (fft_shift=false: zero velocity at Doppler bin 0)
    // -----------------------------------------------------------------------
    const auto rdm  = processing::compute_range_doppler(cube, /*fft_shift=*/false);
    const auto axes = processing::axes_from_chirp(chirp, /*fft_shift=*/false);

    const int N    = chirp.num_samples;
    const int half = N / 2;

    // Range FFT peak bin for each target
    auto to_rbin = [&](double range_m) -> int {
        return static_cast<int>(std::round(range_m / axes.range_bin_spacing_m));
    };
    const int rbin1 = to_rbin(targets[0].range_m);
    const int rbin2 = to_rbin(targets[1].range_m);

    // -----------------------------------------------------------------------
    // Phase-difference computation: d_phi = arg(c_rx1 * conj(c_rx0))
    //   From the synthesis model, the rx-dependent phase = 2*pi*(d/lambda)*sin(theta)*rx
    //   -> phase(rx=1) - phase(rx=0) = d_phi = 2*pi*(d/lambda)*sin(theta)
    // -----------------------------------------------------------------------
    const double two_pi_d_lambda = 2.0 * std::numbers::pi * d_over_lambda;

    auto phase_diff_at = [&](int rbin) -> double {
        const auto c0 = rdm.cplx_at(0, 0, rbin);
        const auto c1 = rdm.cplx_at(1, 0, rbin);
        const auto cross = c1 * std::conj(c0);
        return std::atan2(cross.imag(), cross.real());
    };

    auto estimate_az_deg = [&](double dphi) -> double {
        const double sin_theta = dphi / two_pi_d_lambda;
        return std::asin(std::clamp(sin_theta, -1.0, 1.0)) * kRad2Deg;
    };

    const double dphi1 = phase_diff_at(rbin1);
    const double dphi2 = phase_diff_at(rbin2);
    const double est1  = estimate_az_deg(dphi1);
    const double est2  = estimate_az_deg(dphi2);

    // -----------------------------------------------------------------------
    // Angle-FFT spectrum (64-point zero padding)
    // -----------------------------------------------------------------------
    constexpr int kNAngle = 64;
    const auto spec1 = processing::angle_fft_at_cell(rdm, ula, rbin1, 0, kNAngle);
    const auto spec2 = processing::angle_fft_at_cell(rdm, ula, rbin2, 0, kNAngle);

    // -----------------------------------------------------------------------
    // Text output
    // -----------------------------------------------------------------------
    if (!json_mode) {
        std::cout << "Demo C: Angle Estimation  (1TX / 2RX  ULA phase-difference)\n";
        std::cout << std::format(
            "  77 GHz   lambda={:.4f} mm   d={:.4f} mm   d/lambda={:.5f}\n",
            lambda * 1e3, d_m * 1e3, d_over_lambda);
        std::cout << std::format(
            "  range_bin_spacing = {:.4f} m\n", axes.range_bin_spacing_m);
        std::cout << "\n  Target   Range   Az(truth)   Range-bin   "
                     "Delta-phi [rad]   Delta-phi [deg]   Az(est)\n";
        std::cout << std::format(
            "  {:8s}  {:5.1f} m  {:8.1f} deg  {:8}  {:14.4f} rad  {:14.2f} deg  {:7.2f} deg\n",
            targets[0].name, targets[0].range_m, az1_deg, rbin1,
            dphi1, dphi1 * kRad2Deg, est1);
        std::cout << std::format(
            "  {:8s}  {:5.1f} m  {:8.1f} deg  {:8}  {:14.4f} rad  {:14.2f} deg  {:7.2f} deg\n",
            targets[1].name, targets[1].range_m, az2_deg, rbin2,
            dphi2, dphi2 * kRad2Deg, est2);
        return 0;
    }

    // -----------------------------------------------------------------------
    // JSON output
    // -----------------------------------------------------------------------
    auto& o = std::cout;
    o << "{\n";
    o << std::format("  \"lambda_m\": {:.8g},\n",          lambda);
    o << std::format("  \"d_m\": {:.8g},\n",               d_m);
    o << std::format("  \"d_over_lambda\": {:.8g},\n",     d_over_lambda);
    o << std::format("  \"num_rx\": 2,\n");
    o << std::format("  \"range_bin_spacing_m\": {:.8g},\n", axes.range_bin_spacing_m);

    // Target information
    o << "  \"targets\": [\n";
    struct Info { const signal::TargetSpec& t; int rbin; double dphi; double est; };
    const Info infos[] = {
        {targets[0], rbin1, dphi1, est1},
        {targets[1], rbin2, dphi2, est2},
    };
    for (int i = 0; i < 2; ++i) {
        const auto& info = infos[i];
        o << std::format(
            "    {{\"name\":\"{}\",\"range_m\":{:.1f},"
            "\"azimuth_deg_truth\":{:.1f},"
            "\"range_bin\":{},"
            "\"phase_diff_rad\":{:.6g},"
            "\"phase_diff_deg\":{:.4g},"
            "\"azimuth_deg_est\":{:.4g}}}",
            info.t.name,
            info.t.range_m,
            info.t.azimuth_rad * kRad2Deg,
            info.rbin,
            info.dphi,
            info.dphi * kRad2Deg,
            info.est);
        if (i < 1) o << ",";
        o << "\n";
    }
    o << "  ],\n";

    // Range axis
    o << "  \"range_m\": [";
    for (int r = 0; r < half; ++r) {
        if (r) o << ",";
        o << std::format("{:.6g}", r * axes.range_bin_spacing_m);
    }
    o << "],\n";

    // Range vs magnitude (RX0, Doppler bin 0)
    o << "  \"range_mag\": [";
    for (int r = 0; r < half; ++r) {
        if (r) o << ",";
        o << std::format("{:.6g}", rdm.at(0, 0, r));
    }
    o << "],\n";

    // Range vs phase difference
    o << "  \"phase_diff_vs_range\": [";
    for (int r = 0; r < half; ++r) {
        if (r) o << ",";
        const auto c0 = rdm.cplx_at(0, 0, r);
        const auto c1 = rdm.cplx_at(1, 0, r);
        const double mag_sq = (c0.real()*c0.real() + c0.imag()*c0.imag()) *
                              (c1.real()*c1.real() + c1.imag()*c1.imag());
        double dphi_r = 0.0;
        if (mag_sq > 1e-60) {
            const auto cross = c1 * std::conj(c0);
            dphi_r = std::atan2(cross.imag(), cross.real());
        }
        o << std::format("{:.6g}", dphi_r);
    }
    o << "],\n";

    // Angle-FFT spectrum
    auto write_spectrum = [&](const processing::AngleSpectrum& spec,
                               std::string_view key) {
        o << "  \"" << key << "\": {\n";
        o << "    \"azimuth_deg\": [";
        for (std::size_t i = 0; i < spec.azimuth_rad.size(); ++i) {
            if (i) o << ",";
            o << std::format("{:.4g}", spec.azimuth_rad[i] * kRad2Deg);
        }
        o << "],\n    \"magnitude\": [";
        for (std::size_t i = 0; i < spec.magnitude.size(); ++i) {
            if (i) o << ",";
            o << std::format("{:.6g}", spec.magnitude[i]);
        }
        o << "]\n  }";
    };

    write_spectrum(spec1, "angle_spectrum_t1");
    o << ",\n";
    write_spectrum(spec2, "angle_spectrum_t2");
    o << "\n}\n";

    return 0;
}
