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
// processing/angle_2d.hpp — joint azimuth / elevation estimation
// ==========================================================================
// Estimates the direction of every scatterer inside one Range-Doppler cell
// from the phases across a uniform rectangular array (URA).
//
// [Direction cosines]
//   The two phase gradients across the array measure
//       u = cos(elevation) * sin(azimuth)   (horizontal)
//       w = sin(elevation)                  (vertical)
//   so azimuth must be recovered as asin(u / cos(elevation)), not asin(u).
//
// [Three estimators, coarse to fine]
//   1. angle_fft_2d          : beamforming on an FFT grid.
//   2. estimate_angles_nls   : FFT peak -> off-grid refinement -> subtract ->
//                              repeat, then cyclic re-estimation (RELAX).
//                              An iterative nonlinear least-squares fit.
//   3. estimate_angles_esprit: subspace method using shift invariance;
//                              separates scatterers closer than a beamwidth
//                              when the SNR is high.
// ==========================================================================

#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "radarcore/core/types.hpp"
#include "radarcore/processing/range_doppler.hpp"
#include "radarcore/signal/multichannel.hpp"

namespace radarcore::processing {

/// 2-D beamforming spectrum on a (w, u) direction-cosine grid.
struct AngleSpectrum2D {
    std::vector<double> u;          ///< ascending horizontal direction cosine
    std::vector<double> w;          ///< ascending vertical direction cosine
    std::vector<double> magnitude;  ///< [w][u] row-major; 0 if not a real direction

    [[nodiscard]] double at(std::size_t iw, std::size_t iu) const {
        return magnitude[iw * u.size() + iu];
    }
};

/// Direction of one scatterer within a Range-Doppler cell.
struct AngleEstimate {
    double   azimuth_rad{};
    double   elevation_rad{};
    complexd amplitude{};          ///< per-channel complex amplitude
    double   snr_db{};             ///< after coherent gain over the array
    double   azimuth_std_rad{};    ///< Cramer-Rao bound (single source)
    double   elevation_std_rad{};
    AngleConfidence azimuth_confidence{AngleConfidence::None};
    AngleConfidence elevation_confidence{AngleConfidence::None};
};

struct NlsConfig {
    int    max_targets{4};          ///< scatterers per Range-Doppler cell
    double detection_snr_db{13.0};  ///< required SNR after array gain
    double dynamic_range_db{20.0};  ///< ignore sources this far below the strongest
    int    relax_iterations{4};     ///< cyclic re-estimation passes
    double min_separation{1.0};     ///< closest pair, in Rayleigh beamwidths
};

struct EspritConfig {
    int    max_targets{4};
    double detection_snr_db{13.0};  ///< eigenvalue threshold over noise power
    int    subarray_az{0};          ///< smoothing subarray; 0 = 2/3 of aperture
    int    subarray_el{0};
};

/// Copy the channel vector of one Range-Doppler cell.
[[nodiscard]] std::vector<complexd>
snapshot_at_cell(const RangeDopplerMap& rdm, int range_bin, int doppler_bin);

/// Complex noise power E|n|^2 from the mean magnitude of noise-only cells
/// (Rayleigh: mean = sqrt(pi * power) / 2).
[[nodiscard]] double noise_power_from_mean_magnitude(double mean) noexcept;

/// Zero-padded 2-D angle FFT. Lengths must be powers of two; they are raised
/// to cover the array if too small.
[[nodiscard]] AngleSpectrum2D
angle_fft_2d(std::span<const complexd> snapshot, const signal::UlaConfig& array,
             int n_azimuth_fft = 64, int n_elevation_fft = 32);

/// Iterative NLS estimator. `noise_power` is E|n|^2 per channel. Results are
/// ordered by descending SNR; empty if nothing exceeds the threshold.
[[nodiscard]] std::vector<AngleEstimate>
estimate_angles_nls(std::span<const complexd> snapshot,
                    const signal::UlaConfig& array, double noise_power,
                    const NlsConfig& cfg = {});

/// 2-D ESPRIT with spatial smoothing and forward-backward averaging, which
/// allow it to work on the single snapshot that one cell provides.
[[nodiscard]] std::vector<AngleEstimate>
estimate_angles_esprit(std::span<const complexd> snapshot,
                       const signal::UlaConfig& array, double noise_power,
                       const EspritConfig& cfg = {});

/// Grade a standard deviation: High < 0.25 deg, MidHigh < 0.5, MidLow < 1.
[[nodiscard]] AngleConfidence grade_angle_std(double std_rad) noexcept;

}  // namespace radarcore::processing
