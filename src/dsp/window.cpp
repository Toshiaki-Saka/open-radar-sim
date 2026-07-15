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
// dsp/window.cpp — Window function implementation
// ==========================================================================
// Implementation of dsp/window.hpp. Generates the window coefficients for
// Hann / Hamming / Blackman / Blackman-Harris following the standard
// length-N definition formulas.
// ==========================================================================

#include "radarcore/dsp/window.hpp"

#include <cmath>

#include "radarcore/core/types.hpp"

namespace radarcore::dsp {

namespace {

/// Generic cosine-sum window:  w[k] = sum_i a_i * cos(i * 2pi * k / (N-1))
/// with alternating signs; covers Hann, Hamming, Blackman, Blackman-Harris.
template <std::size_t N>
std::vector<double> cosine_sum(std::size_t n, const double (&a)[N]) {
    std::vector<double> w(n);
    if (n == 1) { w[0] = 1.0; return w; }
    const double denom = static_cast<double>(n - 1);
    for (std::size_t k = 0; k < n; ++k) {
        double v = a[0];
        const double phase = kTwoPi * static_cast<double>(k) / denom;
        for (std::size_t i = 1; i < N; ++i) {
            v += ((i % 2) ? -1.0 : 1.0) * a[i] * std::cos(static_cast<double>(i) * phase);
        }
        w[k] = v;
    }
    return w;
}

}  // namespace

std::vector<double> hann(std::size_t n) {
    constexpr double a[] = {0.5, 0.5};
    return cosine_sum(n, a);
}

std::vector<double> hamming(std::size_t n) {
    constexpr double a[] = {0.54, 0.46};
    return cosine_sum(n, a);
}

std::vector<double> blackman(std::size_t n) {
    constexpr double a[] = {0.42, 0.5, 0.08};
    return cosine_sum(n, a);
}

std::vector<double> blackman_harris(std::size_t n) {
    constexpr double a[] = {0.35875, 0.48829, 0.14128, 0.01168};
    return cosine_sum(n, a);
}

}  // namespace radarcore::dsp
