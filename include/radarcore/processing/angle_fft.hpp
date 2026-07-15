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
// processing/angle_fft.hpp — Angle estimation (Angle-FFT)
// ==========================================================================
// Estimates the target's angle of arrival (azimuth) from the phase
// differences between receive antennas at a specific cell of the
// Range-Doppler map.
//
// [Principle]
//   In a uniform linear array (ULA), the more a target deviates from
//   boresight, the more the phase of the echo arriving at adjacent receive
//   antennas shifts by a constant amount. Running an FFT of this phase
//   gradient along the receive-channel dimension yields a peak whose
//   position corresponds to the angle of arrival. Choosing n_angle_fft
//   larger than the number of antennas acts as zero-padding, which smooths
//   the angular spectrum (the resolution itself is set by the array
//   aperture). With 0.5-lambda element spacing, +-90 degrees can be covered
//   without aliasing.
//
// [Correspondence] The Angle FFT portion of the AoA2D DPU in
//   TI TIDEP-01034 Figure 2-4.
// ==========================================================================

#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "radarcore/core/types.hpp"
#include "radarcore/processing/range_doppler.hpp"
#include "radarcore/signal/multichannel.hpp"

namespace radarcore::processing {

/// Result of an Angle-FFT at a single (range_bin, doppler_bin) cell.
struct AngleSpectrum {
    /// `azimuth_rad[i]` corresponds to spectrum bin `i`. Values cover the
    /// full -pi/2 .. +pi/2 range in monotonically-increasing order so that
    /// the consumer can plot or peak-pick directly.
    std::vector<double> azimuth_rad;
    std::vector<double> magnitude;
};

/// Run an Angle-FFT on the rx vector at one (range, doppler) cell of a
/// Range-Doppler map.
///
/// `n_angle_fft` is the FFT length used for angle estimation. Make it a
/// power of two and >= num_rx; the extra bins act as zero-padding which
/// produces a smoother angular spectrum without changing the underlying
/// resolution. `array.element_spacing_lambda` controls the angular range:
/// at the standard 0.5 it covers exactly +-90 degrees with no aliasing.
[[nodiscard]] AngleSpectrum angle_fft_at_cell(const RangeDopplerMap& rdm,
                                              const signal::UlaConfig& array,
                                              int range_bin,
                                              int doppler_bin,
                                              int n_angle_fft = 64);

/// Convenience: pick the highest-magnitude angle from an `AngleSpectrum`.
[[nodiscard]] double peak_azimuth_rad(const AngleSpectrum& spec) noexcept;

}  // namespace radarcore::processing
