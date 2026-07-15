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
// dsp/fft.cpp — Radix-2 FFT and peak detection implementation
// ==========================================================================
// Implementation of dsp/fft.hpp. Implements the radix-2 Cooley-Tukey FFT
// core (twiddle-factor table and bit-reversal permutation caches, plus
// normalization) and the peak-detection logic of find_peaks.
// ==========================================================================

#include "radarcore/dsp/fft.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace radarcore::dsp {

namespace {

constexpr double kPi = 3.14159265358979323846;

/// Returns true if n is a power of two and >= 1.
constexpr bool is_pow2(int n) noexcept {
    return n > 0 && (n & (n - 1)) == 0;
}

}  // namespace

void FFT::rebuild_tables(int n) {
    last_n_ = n;
    if (n == 0) return;
    const int n4 = n / 4;
    sin_tbl_.resize(static_cast<std::size_t>(n + n4));
    bitrev_.resize(static_cast<std::size_t>(n));
    make_sin_table(n, sin_tbl_.data());
    make_bit_rev (n, bitrev_.data());
}

int FFT::execute(int n, double* x, double* y, bool inverse) {
    if (!is_pow2(n)) return -1;

    if (n != last_n_) rebuild_tables(n);

    const int n4 = n / 4;

    // Bit-reversal permutation
    for (int i = 0; i < n; ++i) {
        const int j = bitrev_[static_cast<std::size_t>(i)];
        if (i < j) {
            std::swap(x[i], x[j]);
            std::swap(y[i], y[j]);
        }
    }

    // Butterfly stages
    for (int k = 1, k2; k < n; k = k2) {
        k2 = k + k;
        const int d = n / k2;
        int h = 0;
        for (int j = 0; j < k; ++j) {
            const double c =  sin_tbl_[static_cast<std::size_t>(h + n4)];
            const double s = inverse
                              ? -sin_tbl_[static_cast<std::size_t>(h)]
                              :  sin_tbl_[static_cast<std::size_t>(h)];
            for (int i = j; i < n; i += k2) {
                const int    ik = i + k;
                const double dx = s * y[ik] + c * x[ik];
                const double dy = c * y[ik] - s * x[ik];
                x[ik] = x[i] - dx;  x[i] += dx;
                y[ik] = y[i] - dy;  y[i] += dy;
            }
            h += d;
        }
    }

    // Apply normalisation -------------------------------------------------
    const double inv_n      = 1.0 / static_cast<double>(n);
    const double inv_sqrt_n = 1.0 / std::sqrt(static_cast<double>(n));

    auto scale = [&](double f) {
        for (int i = 0; i < n; ++i) { x[i] *= f; y[i] *= f; }
    };

    switch (norm_) {
        case FftNorm::Backward:
            if (inverse) scale(inv_n);
            break;
        case FftNorm::Forward:
            if (!inverse) scale(inv_n);
            break;
        case FftNorm::Ortho:
            scale(inv_sqrt_n);
            break;
    }

    return 0;
}

int FFT::forward(std::span<double> re, std::span<double> im) {
    if (re.size() != im.size()) return -1;
    return execute(static_cast<int>(re.size()), re.data(), im.data(), /*inverse*/false);
}

int FFT::inverse(std::span<double> re, std::span<double> im) {
    if (re.size() != im.size()) return -1;
    return execute(static_cast<int>(re.size()), re.data(), im.data(), /*inverse*/true);
}

void FFT::make_sin_table(int n, double* sin_tbl) {
    const int n2 = n / 2;
    const int n4 = n / 4;
    const int n8 = n / 8;
    double t  = std::sin(kPi / n);
    double dc = 2.0 * t * t;
    double ds = std::sqrt(dc * (2.0 - dc));
    t = 2.0 * dc;
    double c = sin_tbl[n4] = 1.0;
    double s = sin_tbl[0]  = 0.0;
    for (int i = 1; i < n8; ++i) {
        c -= dc;  dc += t * c;
        s += ds;  ds -= t * s;
        sin_tbl[i]      = s;
        sin_tbl[n4 - i] = c;
    }
    if (n8 != 0) sin_tbl[n8] = std::sqrt(0.5);
    for (int i = 0; i < n4; ++i)
        sin_tbl[n2 - i] = sin_tbl[i];
    for (int i = 0; i < n2 + n4; ++i)
        sin_tbl[i + n2] = -sin_tbl[i];
}

void FFT::make_bit_rev(int n, int* bitrev) {
    const int n2 = n / 2;
    int i = 0, j = 0;
    for (;;) {
        bitrev[i] = j;
        if (++i >= n) break;
        int k = n2;
        while (k <= j) { j -= k; k /= 2; }
        j += k;
    }
}

// -----------------------------------------------------------------------
// Peak finder
// -----------------------------------------------------------------------
std::vector<std::uint32_t> find_peaks(std::span<const double> spectrum,
                                      std::span<const double> noise_floor,
                                      double threshold,
                                      std::size_t max_peaks) {
    std::vector<std::uint32_t> peaks;
    const std::size_t n = spectrum.size();
    if (n < 3 || noise_floor.size() != n || max_peaks == 0) return peaks;

    // Mask: treat below-threshold bins as the global minimum so that they
    // never participate in a local-max comparison.
    const double min_val = *std::min_element(spectrum.begin(), spectrum.end());
    std::vector<double> masked(n);
    for (std::size_t k = 0; k < n; ++k) {
        masked[k] = (spectrum[k] < noise_floor[k] * threshold) ? min_val
                                                                : spectrum[k];
    }

    peaks.reserve(std::min(max_peaks, n));

    for (std::size_t k = 1; k + 1 < n && peaks.size() < max_peaks; ++k) {
        if (masked[k] > masked[k - 1] && masked[k] > masked[k + 1]) {
            peaks.push_back(static_cast<std::uint32_t>(k));
        }
    }

    // Endpoint handling. Note: we deliberately keep this simple. The
    // original 005/006 prototype had elaborate boundary logic that was hard
    // to test; we now expose a sharp, well-defined contract:
    //
    //   - bin 0 is reported only if it strictly exceeds bin 1 and threshold
    //   - bin n-1 is reported only if it strictly exceeds bin n-2 and threshold
    if (peaks.size() < max_peaks
        && spectrum[0] > spectrum[1]
        && spectrum[0] > noise_floor[0] * threshold) {
        peaks.insert(peaks.begin(), 0U);
    }
    if (peaks.size() < max_peaks
        && spectrum[n - 1] > spectrum[n - 2]
        && spectrum[n - 1] > noise_floor[n - 1] * threshold) {
        peaks.push_back(static_cast<std::uint32_t>(n - 1));
    }

    return peaks;
}

}  // namespace radarcore::dsp
