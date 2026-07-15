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
// processing/angle_fft.cpp — angle estimation implementation
// ==========================================================================
// Implementation of processing/angle_fft.hpp. It extracts the data along the
// receive-channel direction at a specified (range, doppler) cell and applies
// a zero-padded angle FFT to compute the azimuth spectrum.
// ==========================================================================

#include "radarcore/processing/angle_fft.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "radarcore/dsp/fft.hpp"

namespace radarcore::processing {

namespace {

/// Returns true if n is a power of two and >= 1.
constexpr bool is_pow2(int n) noexcept {
    return n > 0 && (n & (n - 1)) == 0;
}

}  // namespace

AngleSpectrum angle_fft_at_cell(const RangeDopplerMap& rdm,
                                const signal::UlaConfig& array,
                                int range_bin, int doppler_bin,
                                int n_angle_fft) {
    const int K = rdm.num_rx();
    if (K <= 0)               throw std::invalid_argument("angle_fft: empty rdm");
    if (n_angle_fft < K)      n_angle_fft = K;
    if (!is_pow2(n_angle_fft))
        throw std::invalid_argument("angle_fft: n_angle_fft must be a power of two");

    if (range_bin   < 0 || range_bin   >= rdm.num_range())
        throw std::invalid_argument("angle_fft: range_bin out of range");
    if (doppler_bin < 0 || doppler_bin >= rdm.num_doppler())
        throw std::invalid_argument("angle_fft: doppler_bin out of range");

    // Pull the rx vector at (doppler_bin, range_bin)
    std::vector<double> re(static_cast<std::size_t>(n_angle_fft), 0.0);
    std::vector<double> im(static_cast<std::size_t>(n_angle_fft), 0.0);
    for (int k = 0; k < K; ++k) {
        const auto& v = rdm.cplx_at(k, doppler_bin, range_bin);
        re[static_cast<std::size_t>(k)] = v.real();
        im[static_cast<std::size_t>(k)] = v.imag();
    }

    dsp::FFT fft(FftNorm::Backward);
    fft.forward(re, im);

    // The Angle-FFT bin index `i` corresponds to spatial frequency
    //   xi_i = i / N_fft   (cycles per element, in [0, 1))
    // which maps to azimuth via
    //   sin(theta) = xi_unwrapped / (d / lambda)
    // with xi_unwrapped = xi_i if i < N/2, else xi_i - 1.
    AngleSpectrum spec;
    spec.azimuth_rad.reserve(static_cast<std::size_t>(n_angle_fft));
    spec.magnitude  .reserve(static_cast<std::size_t>(n_angle_fft));

    const double d_lam = array.element_spacing_lambda;

    // Build (azimuth, magnitude) pairs, drop bins whose sin(theta) maps
    // outside [-1, 1] (these are non-physical aliases when d/lambda > 0.5).
    struct Pair { double az; double mag; };
    std::vector<Pair> pairs;
    pairs.reserve(static_cast<std::size_t>(n_angle_fft));

    for (int i = 0; i < n_angle_fft; ++i) {
        double xi = static_cast<double>(i) / static_cast<double>(n_angle_fft);
        if (i >= n_angle_fft / 2) xi -= 1.0;
        const double sin_theta = xi / d_lam;
        if (sin_theta < -1.0 || sin_theta > 1.0) continue;
        const double mag = std::hypot(re[static_cast<std::size_t>(i)],
                                       im[static_cast<std::size_t>(i)]);
        pairs.push_back({std::asin(sin_theta), mag});
    }

    std::sort(pairs.begin(), pairs.end(),
              [](const Pair& a, const Pair& b){ return a.az < b.az; });

    for (const auto& p : pairs) {
        spec.azimuth_rad.push_back(p.az);
        spec.magnitude  .push_back(p.mag);
    }
    return spec;
}

double peak_azimuth_rad(const AngleSpectrum& spec) noexcept {
    if (spec.magnitude.empty()) return 0.0;
    auto it = std::max_element(spec.magnitude.begin(), spec.magnitude.end());
    const std::size_t i = static_cast<std::size_t>(it - spec.magnitude.begin());
    return spec.azimuth_rad[i];
}

}  // namespace radarcore::processing
