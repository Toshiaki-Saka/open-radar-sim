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
// processing/range_doppler.hpp — Range-Doppler map generation
// ==========================================================================
// Computes a Range-Doppler map (a 2D intensity map of range x velocity)
// from an IQ cube. The core stage of radar signal processing.
//
// [Processing steps]
//   For each receive channel, first a range-dimension FFT (transforming the
//   sample sequence within each chirp to obtain beat frequency = range),
//   then a Doppler-dimension FFT (transforming the sequence of the same
//   range bin across chirps to obtain phase advance = velocity). The result
//   is held in a [Nrx][Ndoppler][Nrange] row-major layout.
//   With fft_shift=true, the centre of the Doppler axis becomes zero
//   velocity. integrate_rx() performs non-coherent integration (amplitude
//   averaging) across the receive channels to obtain the 2D [doppler][range]
//   map fed to CFAR.
//
// [Correspondence] Equivalent to the Range DPU / Doppler DPU in
//   TI TIDEP-01034 Figure 2-4.
// ==========================================================================

#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "radarcore/core/types.hpp"
#include "radarcore/signal/fmcw_chirp.hpp"
#include "radarcore/signal/multichannel.hpp"

namespace radarcore::processing {

/// Per-rx Range-Doppler magnitude map.
///
/// Layout: [num_rx][num_doppler][num_range], stored row-major. The Doppler
/// bins are arranged with bin 0 = zero velocity in the centre after
/// `fft_shift = true`, or DC-first (bin 0 = 0) if `fft_shift = false`.
class RangeDopplerMap {
public:
    RangeDopplerMap() = default;
    RangeDopplerMap(int n_rx, int n_dop, int n_rng);

    [[nodiscard]] int num_rx()      const noexcept { return nrx_; }
    [[nodiscard]] int num_doppler() const noexcept { return ndop_; }
    [[nodiscard]] int num_range()   const noexcept { return nrng_; }

    /// Magnitude (|s|) at a given (rx, doppler bin, range bin).
    [[nodiscard]] double&       at(int rx, int d, int r) noexcept;
    [[nodiscard]] double  const&at(int rx, int d, int r) const noexcept;

    /// Non-coherent integration across rx channels: a 2D map of
    /// [doppler][range] = mean magnitude over rx.
    [[nodiscard]] std::vector<double> integrate_rx() const;

    /// Complex Doppler-FFT output, kept around so that downstream stages
    /// (Angle-FFT, tracker) can access the phase. Same shape as the
    /// magnitude map.
    [[nodiscard]] std::span<complexd>       complex_data()       noexcept { return cmplx_; }
    [[nodiscard]] std::span<const complexd> complex_data() const noexcept { return cmplx_; }
    [[nodiscard]] complexd&       cplx_at(int rx, int d, int r) noexcept;
    [[nodiscard]] complexd  const&cplx_at(int rx, int d, int r) const noexcept;

private:
    [[nodiscard]] std::size_t idx(int rx, int d, int r) const noexcept {
        return  (static_cast<std::size_t>(rx) * static_cast<std::size_t>(ndop_)
              +  static_cast<std::size_t>(d)) * static_cast<std::size_t>(nrng_)
              +  static_cast<std::size_t>(r);
    }
    int nrx_{0}, ndop_{0}, nrng_{0};
    std::vector<double>   mag_;
    std::vector<complexd> cmplx_;
};

/// Compute the Range-Doppler map.
///
/// For each rx channel, runs a Range-FFT of size `n_range` along the fast
/// time axis, then a Doppler-FFT of size `n_doppler` across chirps. Both
/// FFTs use Hann windowing. If `fft_shift` is true, the Doppler axis is
/// shifted so that zero velocity sits in the centre.
///
/// `n_range` must equal `cube.num_samples()` (no zero-padding in v0.2;
/// can be added later). `n_doppler` likewise equals `cube.num_chirps()`.
[[nodiscard]] RangeDopplerMap compute_range_doppler(const signal::IqCube& cube,
                                                    bool fft_shift = true);

/// Translate a (range_bin, doppler_bin) pair into physical (R, v).
///
/// `range_resolution_m` is the physical resolution set by the chirp
/// bandwidth (Δr = c / (2·BW)), used to express how finely two scatterers
/// can be separated in range. It is **not** the same as the per-bin spacing
/// of the Range-FFT output, which depends on the FFT length used. The
/// per-bin spacing is given separately as `range_bin_spacing_m`.
///   R(bin) = bin * range_bin_spacing_m
///
/// `velocity_resolution_mps` is both the physical resolution and the
/// per-bin spacing of the Doppler-FFT, since the Doppler-FFT length equals
/// the chirp count.
struct RangeDopplerAxes {
    double range_resolution_m{};       ///< theoretical Δr = c/(2·BW)
    double range_bin_spacing_m{};      ///< Range-FFT bin -> metres
    double max_range_m{};
    double velocity_resolution_mps{};  ///< Doppler-FFT bin -> m/s
    double max_velocity_mps{};
    int    num_range_bins{};
    int    num_doppler_bins{};
    bool   doppler_shifted{};
};

[[nodiscard]] RangeDopplerAxes axes_from_chirp(const signal::FmcwChirp& chirp,
                                                bool fft_shift = true);

/// Convert an FFT range bin to physical range in metres.
[[nodiscard]] double range_bin_to_meters(int bin, const RangeDopplerAxes& axes) noexcept;

/// Convert a doppler bin to a velocity in m/s, given the axis description.
[[nodiscard]] double doppler_bin_to_velocity_mps(int bin, const RangeDopplerAxes& axes) noexcept;

}  // namespace radarcore::processing
