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
// processing/range_doppler.cpp — Range-Doppler generation implementation
// ==========================================================================
// Implementation of processing/range_doppler.hpp. For each receive channel it
// applies a range-direction FFT and a Doppler-direction FFT to build the
// Range-Doppler map. Non-coherent integration across receive channels is
// also performed here.
// ==========================================================================

#include "radarcore/processing/range_doppler.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "radarcore/dsp/fft.hpp"
#include "radarcore/dsp/window.hpp"

namespace radarcore::processing {

RangeDopplerMap::RangeDopplerMap(int n_rx, int n_dop, int n_rng)
    : nrx_{n_rx}, ndop_{n_dop}, nrng_{n_rng}
    , mag_  (static_cast<std::size_t>(n_rx) *
             static_cast<std::size_t>(n_dop) *
             static_cast<std::size_t>(n_rng), 0.0)
    , cmplx_(static_cast<std::size_t>(n_rx) *
             static_cast<std::size_t>(n_dop) *
             static_cast<std::size_t>(n_rng), complexd{0.0, 0.0})
{}

double& RangeDopplerMap::at(int rx, int d, int r) noexcept {
    return mag_[idx(rx, d, r)];
}
const double& RangeDopplerMap::at(int rx, int d, int r) const noexcept {
    return mag_[idx(rx, d, r)];
}

complexd& RangeDopplerMap::cplx_at(int rx, int d, int r) noexcept {
    return cmplx_[idx(rx, d, r)];
}
const complexd& RangeDopplerMap::cplx_at(int rx, int d, int r) const noexcept {
    return cmplx_[idx(rx, d, r)];
}

std::vector<double> RangeDopplerMap::integrate_rx() const {
    std::vector<double> out(static_cast<std::size_t>(ndop_) *
                            static_cast<std::size_t>(nrng_), 0.0);
    for (int k = 0; k < nrx_; ++k) {
        for (int d = 0; d < ndop_; ++d) {
            for (int r = 0; r < nrng_; ++r) {
                out[static_cast<std::size_t>(d) * static_cast<std::size_t>(nrng_)
                    + static_cast<std::size_t>(r)] += mag_[idx(k, d, r)];
            }
        }
    }
    const double inv = 1.0 / static_cast<double>(nrx_);
    for (auto& v : out) v *= inv;
    return out;
}

// =============================================================================
// Range-Doppler FFT
// =============================================================================
RangeDopplerMap compute_range_doppler(const signal::IqCube& cube, bool fft_shift) {
    const int K = cube.num_rx();
    const int M = cube.num_chirps();
    const int N = cube.num_samples();

    if (K <= 0 || M <= 0 || N <= 0) {
        throw std::invalid_argument("compute_range_doppler: empty cube");
    }
    // Both FFT lengths must be powers of two for our radix-2 FFT.
    auto is_pow2 = [](int x) { return x > 0 && (x & (x - 1)) == 0; };
    if (!is_pow2(N) || !is_pow2(M)) {
        throw std::invalid_argument(
            "compute_range_doppler: num_samples and num_chirps must be powers of two");
    }

    RangeDopplerMap rdm(K, M, N);

    // Per-rx scratch: copy the rx slab into (M x N) doubles, window+FFT.
    std::vector<double> range_re(static_cast<std::size_t>(N));
    std::vector<double> range_im(static_cast<std::size_t>(N));
    std::vector<double> dop_re  (static_cast<std::size_t>(M));
    std::vector<double> dop_im  (static_cast<std::size_t>(M));

    auto win_range  = dsp::hann(static_cast<std::size_t>(N));
    auto win_dop    = dsp::hann(static_cast<std::size_t>(M));

    dsp::FFT range_fft(FftNorm::Backward);
    dsp::FFT dop_fft  (FftNorm::Backward);

    // After Range-FFT we keep the full bilateral spectrum (size N) so that
    // any Doppler post-processing stays straightforward.  Range bins of
    // interest are [0, N/2) since negative frequencies correspond to
    // images that the dechirped signal does not produce for positive R.
    std::vector<complexd> range_axis(
        static_cast<std::size_t>(K) * static_cast<std::size_t>(M)
                                    * static_cast<std::size_t>(N));

    for (int k = 0; k < K; ++k) {
        for (int m = 0; m < M; ++m) {
            // Pull a chirp into temporary buffers
            for (int n = 0; n < N; ++n) {
                const auto& s = cube.at(k, m, n);
                range_re[static_cast<std::size_t>(n)] = s.real() * win_range[static_cast<std::size_t>(n)];
                range_im[static_cast<std::size_t>(n)] = s.imag() * win_range[static_cast<std::size_t>(n)];
            }
            range_fft.forward(range_re, range_im);
            for (int r = 0; r < N; ++r) {
                range_axis[(static_cast<std::size_t>(k) * static_cast<std::size_t>(M)
                          + static_cast<std::size_t>(m)) * static_cast<std::size_t>(N)
                          + static_cast<std::size_t>(r)] =
                    complexd{range_re[static_cast<std::size_t>(r)],
                             range_im[static_cast<std::size_t>(r)]};
            }
        }
    }

    // Doppler-FFT across the chirp axis, per (rx, range bin)
    for (int k = 0; k < K; ++k) {
        for (int r = 0; r < N; ++r) {
            for (int m = 0; m < M; ++m) {
                const auto& s = range_axis[
                    (static_cast<std::size_t>(k) * static_cast<std::size_t>(M)
                   + static_cast<std::size_t>(m)) * static_cast<std::size_t>(N)
                   + static_cast<std::size_t>(r)];
                const double w = win_dop[static_cast<std::size_t>(m)];
                dop_re[static_cast<std::size_t>(m)] = s.real() * w;
                dop_im[static_cast<std::size_t>(m)] = s.imag() * w;
            }
            dop_fft.forward(dop_re, dop_im);

            for (int d = 0; d < M; ++d) {
                int dst = d;
                if (fft_shift) {
                    dst = (d + M / 2) % M;   // shift so zero Doppler is in centre
                }
                const complexd c{dop_re[static_cast<std::size_t>(d)],
                                 dop_im[static_cast<std::size_t>(d)]};
                rdm.cplx_at(k, dst, r) = c;
                rdm.at(k, dst, r) = std::abs(c);
            }
        }
    }

    return rdm;
}

// =============================================================================
// Axes helpers
// =============================================================================
RangeDopplerAxes axes_from_chirp(const signal::FmcwChirp& chirp, bool fft_shift) {
    RangeDopplerAxes a{};
    a.range_resolution_m      = chirp.range_resolution_m();
    a.max_range_m             = chirp.max_range_m();
    a.velocity_resolution_mps = chirp.velocity_resolution_mps();
    a.max_velocity_mps        = chirp.max_velocity_mps();
    a.num_range_bins          = chirp.num_samples;
    a.num_doppler_bins        = chirp.num_chirps;
    a.doppler_shifted         = fft_shift;
    // Per-bin spacing of the Range-FFT: a length-N FFT of an fs-sampled
    // signal puts bin k at frequency k * fs / N. Converting via
    // f_beat = 2 * slope * R / c gives R(bin) = bin * c * fs / (2 * slope * N).
    a.range_bin_spacing_m =
        kSpeedOfLight * chirp.sample_rate_hz
        / (2.0 * chirp.slope_hz_per_s() * static_cast<double>(chirp.num_samples));
    return a;
}

double range_bin_to_meters(int bin, const RangeDopplerAxes& axes) noexcept {
    return static_cast<double>(bin) * axes.range_bin_spacing_m;
}

double doppler_bin_to_velocity_mps(int bin, const RangeDopplerAxes& axes) noexcept {
    const int M = axes.num_doppler_bins;
    if (M <= 0) return 0.0;
    int idx = bin;
    if (axes.doppler_shifted) {
        idx = bin - M / 2;
    } else if (idx >= M / 2) {
        idx -= M;
    }
    return idx * axes.velocity_resolution_mps;
}

}  // namespace radarcore::processing
