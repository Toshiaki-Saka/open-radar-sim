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

#include <cmath>
#include <random>

namespace radarcore::signal {

IqCube FmcwSynthesizer::synthesise(std::span<const TargetSpec> targets) const {
    const int N  = chirp_.num_samples;
    const int M  = chirp_.num_chirps;
    const int K  = ula_.num_rx;

    IqCube cube(K, M, N);

    const double fs     = chirp_.sample_rate_hz;
    const double Tc     = chirp_.chirp_period_s;
    const double slope  = chirp_.slope_hz_per_s();
    const double lambda = chirp_.wavelength_m();
    const double d_lam  = ula_.element_spacing_lambda;  // d / lambda

    // For each target, compute the per-sample / per-chirp / per-rx phase
    // increments once, then accumulate into the cube.
    for (const auto& t : targets) {
        // Beat frequency = 2 * slope * R / c   +   2 * v / lambda
        // (Doppler also leaks into the range tone slightly; in the
        //  fast-chirp regime it is negligible and we follow the standard
        //  textbook approximation that cleanly separates the two.)
        const double f_beat = 2.0 * slope * t.range_m / kSpeedOfLight;

        // Per-chirp Doppler phase increment
        const double dphi_chirp = kTwoPi * 2.0 * t.velocity_mps / lambda * Tc;

        // Per-rx array phase increment
        const double dphi_rx = kTwoPi * d_lam * std::sin(t.azimuth_rad);

        // Initial phase from the round-trip range delay tau = 2R/c
        // (carrier wavelength term).
        const double phi0 = -kTwoPi * 2.0 * t.range_m / lambda;

        const double amp = std::sqrt(std::max(t.rcs_m2, 0.0));

        for (int k = 0; k < K; ++k) {
            const double phi_rx = dphi_rx * k;
            for (int m = 0; m < M; ++m) {
                const double phi_chirp = dphi_chirp * m;
                for (int n = 0; n < N; ++n) {
                    const double phi_range = kTwoPi * f_beat * n / fs;
                    const double phi = phi0 + phi_range + phi_chirp + phi_rx;
                    cube.at(k, m, n) += complexd{amp * std::cos(phi),
                                                  amp * std::sin(phi)};
                }
            }
        }
    }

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
