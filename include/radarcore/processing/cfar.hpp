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
// processing/cfar.hpp — 2D CA-CFAR detector
// ==========================================================================
// Cell-Averaging CFAR (Constant False Alarm Rate) detector. Extracts the
// true targets buried in noise and clutter from the Range-Doppler map.
//
// [CFAR principle]
//   With a fixed threshold, false alarms and missed detections occur when
//   the noise floor varies with the environment (rain, road surface, etc.).
//   CA-CFAR estimates the local noise power from the average of the
//   "training cells" surrounding the cell under test (CUT), and declares a
//   detection only for cells that exceed "noise estimate x threshold
//   factor". "Guard cells" are placed immediately next to the CUT to prevent
//   the target's own energy from leaking into the noise estimate. This keeps
//   the false alarm rate constant regardless of the environment.
//
//       training | guard | CUT | guard | training
//
// [Correspondence] The CFAR DPU in TI TIDEP-01034 Figure 2-4 (detection in
//   both the range and Doppler dimensions).
// ==========================================================================

#pragma once

#include <span>
#include <vector>

namespace radarcore::processing {

/// Configuration for a 2D Cell-Averaging CFAR detector.
///
/// A CA-CFAR estimates the local noise power by averaging "training" cells
/// surrounding the cell under test (CUT), excluding a "guard band" close
/// to it. A detection is declared when the CUT magnitude exceeds the
/// average by `threshold_factor`.
///
///         training | guard | CUT | guard | training
///         ─────────┼───────┼─────┼───────┼─────────
///                  ◀── train ──▶
struct CfarConfig {
    int    train_doppler{4};   ///< training cells on each side along Doppler
    int    train_range  {8};   ///< training cells on each side along Range
    int    guard_doppler{2};   ///< guard cells on each side along Doppler
    int    guard_range  {4};   ///< guard cells on each side along Range
    double threshold_factor{4.0};  ///< multiplier applied to noise estimate
};

/// One detection from CA-CFAR (in bin coordinates, before axis conversion).
struct CfarDetection {
    int    doppler_bin{};
    int    range_bin{};
    double magnitude{};
    double noise_estimate{};
    double snr_linear{};       ///< magnitude / noise_estimate
};

/// Run 2D CA-CFAR on a magnitude map of shape [num_doppler][num_range],
/// stored row-major.
///
/// Detections are reported in arbitrary order (typically scan order).
/// Cells too close to the boundary to fit a full training window are
/// skipped.
[[nodiscard]] std::vector<CfarDetection>
ca_cfar_2d(std::span<const double> magnitude,
           int num_doppler, int num_range,
           const CfarConfig& cfg);

}  // namespace radarcore::processing
