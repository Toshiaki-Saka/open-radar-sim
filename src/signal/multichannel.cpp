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
// signal/multichannel.cpp — multi-channel IQ synthesis implementation
// ==========================================================================
// Implementation of signal/multichannel.hpp. From a target spec (TargetSpec)
// and a ULA configuration, it analytically superimposes the range-dependent
// beat frequency, the per-chirp Doppler phase advance, and the inter-antenna
// angle phase difference to synthesize an [Nrx][Nchirp][Nsample] IQ cube.
// ==========================================================================

#include "radarcore/signal/multichannel.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <thread>
#include <vector>

namespace radarcore::signal {

IqCube FmcwSynthesizer::synthesise(std::span<const TargetSpec> targets) const {
    const int N  = chirp_.num_samples;
    const int M  = chirp_.num_chirps;
    const int K  = ula_.num_channels();

    IqCube cube(K, M, N);

    const double fs     = chirp_.sample_rate_hz;
    const double Tc     = chirp_.chirp_period_s;
    const double slope  = chirp_.slope_hz_per_s();
    const double lambda = chirp_.wavelength_m();
    const double d_lam  = ula_.element_spacing_lambda;  // d / lambda

    // For one target every (channel, chirp) row is the same range tone times a
    // constant phasor. Evaluate sin/cos of the tone once per target, then sum
    // all targets row by row. Split real / imaginary buffers let the compiler
    // vectorise, which keeps arrays with hundreds of channels affordable.
    struct Phases { double az, el, chirp; };
    const std::size_t len = static_cast<std::size_t>(N);
    std::vector<Phases> steps;
    std::vector<double> tone_re, tone_im;  // [target][sample]
    steps.reserve(targets.size());
    tone_re.reserve(targets.size() * len);
    tone_im.reserve(targets.size() * len);
    for (const auto& t : targets) {
        // Beat frequency = 2 * slope * R / c   +   2 * v / lambda
        // (Doppler also leaks into the range tone slightly; in the
        //  fast-chirp regime it is negligible and we follow the standard
        //  textbook approximation that cleanly separates the two.)
        const double f_beat = 2.0 * slope * t.range_m / kSpeedOfLight;

        // Initial phase from the round-trip range delay tau = 2R/c
        // (carrier wavelength term).
        const double phi0 = -kTwoPi * 2.0 * t.range_m / lambda;
        const double amp  = std::sqrt(std::max(t.rcs_m2, 0.0));
        for (int n = 0; n < N; ++n) {
            const double phi = phi0 + kTwoPi * f_beat * n / fs;
            tone_re.push_back(amp * std::cos(phi));
            tone_im.push_back(amp * std::sin(phi));
        }

        steps.push_back({
            // per column (azimuth) and per row (elevation) of the array
            kTwoPi * d_lam * std::cos(t.elevation_rad) * std::sin(t.azimuth_rad),
            kTwoPi * ula_.elevation_spacing_lambda * std::sin(t.elevation_rad),
            // per-chirp Doppler phase increment
            kTwoPi * 2.0 * t.velocity_mps / lambda * Tc,
        });
    }

    auto render_channels = [&](int first, int last) {
        std::vector<double> row_re(len), row_im(len);
        for (int k = first; k < last; ++k) {
            for (int m = 0; m < M; ++m) {
                std::fill(row_re.begin(), row_re.end(), 0.0);
                std::fill(row_im.begin(), row_im.end(), 0.0);
                for (std::size_t i = 0; i < steps.size(); ++i) {
                    const double phi = steps[i].az * (k % ula_.num_rx)
                                     + steps[i].el * (k / ula_.num_rx)
                                     + steps[i].chirp * m;
                    const double c = std::cos(phi), s = std::sin(phi);
                    const double* re = tone_re.data() + i * len;
                    const double* im = tone_im.data() + i * len;
                    double* out_re = row_re.data();
                    double* out_im = row_im.data();
                    for (std::size_t n = 0; n < len; ++n) {
                        out_re[n] += re[n] * c - im[n] * s;
                        out_im[n] += re[n] * s + im[n] * c;
                    }
                }
                for (int n = 0; n < N; ++n)
                    cube.at(k, m, n) = complexd{row_re[static_cast<std::size_t>(n)],
                                                row_im[static_cast<std::size_t>(n)]};
            }
        }
    };

    // Channels are independent, so large virtual arrays are split over threads.
    // The result does not depend on the thread count.
    const int workers = K < 32 ? 1 : std::clamp(
        static_cast<int>(std::thread::hardware_concurrency()), 1, 16);
    std::vector<std::thread> pool;
    for (int w = 1; w < workers; ++w)
        pool.emplace_back(render_channels, K * w / workers, K * (w + 1) / workers);
    render_channels(0, K / workers);
    for (auto& th : pool) th.join();

    return cube;
}

void FmcwSynthesizer::add_white_noise(IqCube& cube, double sigma,
                                      std::uint64_t seed) {
    if (sigma <= 0.0) return;
    std::mt19937_64 rng(seed);
    std::normal_distribution<double> dist(0.0, sigma);
    for (auto& v : cube.data()) {
        v += complexd{dist(rng), dist(rng)};
    }
}

}  // namespace radarcore::signal
