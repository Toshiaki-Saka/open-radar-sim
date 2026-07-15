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
// dsp/fft.hpp — radix-2 FFT and peak detection
// ==========================================================================
// Pure DSP primitives with no domain knowledge; reusable beyond radar.
//
// [What it provides]
//   - FFT class : in-place radix-2 Cooley-Tukey fast Fourier transform. The
//                 transform length is restricted to powers of two. It caches the
//                 twiddle-factor table and the bit-reversal permutation between
//                 calls of the same length, so the "repeated transforms of the
//                 same N" that are common in radar processing are fast. It is
//                 *not* thread-safe (because it caches state), so use one
//                 instance per thread.
//   - find_peaks : a 1-D peak detection function that finds local maxima in a
//                  real magnitude spectrum exceeding the per-bin noise floor
//                  times a threshold.
//
// [Role in radar processing]
//   The computational basis for the range FFT (beat frequency -> range), the
//   Doppler FFT (inter-chirp phase -> velocity), and the angle FFT (inter-antenna
//   phase -> azimuth angle). In radar, an object's range, velocity, and angle are
//   all obtained as "the peak position of an FFT along some axis".
// ==========================================================================

#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "radarcore/core/types.hpp"

namespace radarcore::dsp {

/// In-place radix-2 Cooley-Tukey FFT.
///
/// The transform length must be a power of two. The class caches the twiddle
/// factor table and the bit-reversal permutation between calls of the same
/// length, so repeated transforms of the same N (the common case in radar
/// processing) are cheap.
///
/// Usage:
///
///     FFT fft;
///     std::vector<double> re(N), im(N);
///     // ... fill re, im ...
///     fft.forward(re, im);   // forward transform
///     fft.inverse(re, im);   // inverse transform
///
/// Normalisation can be chosen via the constructor; the default
/// (FftNorm::Backward) matches FFTW / SciPy / NumPy behaviour.
///
/// @note This class is *not* thread-safe (because it caches state). Use one
///       instance per thread.
class FFT {
public:
    explicit FFT(FftNorm norm = FftNorm::Backward) noexcept : norm_{norm} {}

    /// Forward transform. `re` and `im` must have the same power-of-two size.
    /// Returns 0 on success, non-zero on error (size mismatch / not pow2).
    int forward(std::span<double> re, std::span<double> im);

    /// Inverse transform.
    int inverse(std::span<double> re, std::span<double> im);

    /// Active normalisation convention.
    [[nodiscard]] FftNorm norm() const noexcept { return norm_; }
    void set_norm(FftNorm n) noexcept { norm_ = n; }

private:
    int execute(int n, double* re, double* im, bool inverse);
    void rebuild_tables(int n);

    static void make_sin_table(int n, double* sin_tbl);
    static void make_bit_rev(int n, int* bitrev);

    std::vector<double> sin_tbl_;
    std::vector<int>    bitrev_;
    int                 last_n_{0};
    FftNorm             norm_;
};

/// Find local maxima in a real magnitude spectrum that exceed
/// `noise_floor[k] * threshold`.
///
/// This is intentionally a free function rather than a method on FFT, because
/// peak finding has nothing to do with the FFT itself.
///
/// @param spectrum     Magnitude (or power) spectrum to scan.
/// @param noise_floor  Per-bin noise floor estimate; same length as spectrum.
/// @param threshold    Multiplier applied to noise_floor before comparison.
/// @param max_peaks    Upper bound on the number of peaks returned.
/// @return  Indices into `spectrum` of detected peaks (sorted ascending).
std::vector<std::uint32_t> find_peaks(std::span<const double> spectrum,
                                      std::span<const double> noise_floor,
                                      double threshold,
                                      std::size_t max_peaks);

}  // namespace radarcore::dsp
