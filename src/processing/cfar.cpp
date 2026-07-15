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
// processing/cfar.cpp — 2D CA-CFAR implementation
// ==========================================================================
// Implementation of processing/cfar.hpp. It scans the Range-Doppler magnitude
// map and, for each cell under test (CUT), estimates the noise from the mean
// of the training cells (excluding the guard band), then outputs cells that
// exceed the threshold factor as detections.
// ==========================================================================

#include "radarcore/processing/cfar.hpp"

#include <algorithm>
#include <stdexcept>

namespace radarcore::processing {

namespace {

inline std::size_t idx2(int d, int r, int nrng) noexcept {
    return static_cast<std::size_t>(d) * static_cast<std::size_t>(nrng)
         + static_cast<std::size_t>(r);
}

}  // namespace

std::vector<CfarDetection>
ca_cfar_2d(std::span<const double> magnitude,
           int num_doppler, int num_range,
           const CfarConfig& cfg) {
    std::vector<CfarDetection> dets;

    if (num_doppler <= 0 || num_range <= 0) return dets;
    if (magnitude.size() !=
        static_cast<std::size_t>(num_doppler) *
        static_cast<std::size_t>(num_range)) {
        throw std::invalid_argument("ca_cfar_2d: size mismatch");
    }
    if (cfg.train_doppler < 1 || cfg.train_range < 1) {
        throw std::invalid_argument("ca_cfar_2d: training widths must be >= 1");
    }
    if (cfg.guard_doppler < 0 || cfg.guard_range < 0) {
        throw std::invalid_argument("ca_cfar_2d: guard widths must be >= 0");
    }

    const int win_d = cfg.train_doppler + cfg.guard_doppler;  // half-window
    const int win_r = cfg.train_range   + cfg.guard_range;

    // Total area of the training annulus
    const int total_cells   = (2 * win_d + 1) * (2 * win_r + 1);
    const int guard_cells   = (2 * cfg.guard_doppler + 1) * (2 * cfg.guard_range + 1);
    const int train_cells   = total_cells - guard_cells;
    if (train_cells <= 0) {
        throw std::invalid_argument("ca_cfar_2d: training cell count is 0");
    }

    for (int d = win_d; d < num_doppler - win_d; ++d) {
        for (int r = win_r; r < num_range - win_r; ++r) {
            const double cut = magnitude[idx2(d, r, num_range)];

            // Sum the entire window, then subtract the guard+CUT region to
            // get the training-cell sum without an inner loop test.
            double window_sum = 0.0;
            for (int dd = d - win_d; dd <= d + win_d; ++dd) {
                for (int rr = r - win_r; rr <= r + win_r; ++rr) {
                    window_sum += magnitude[idx2(dd, rr, num_range)];
                }
            }
            double guard_sum = 0.0;
            for (int dd = d - cfg.guard_doppler; dd <= d + cfg.guard_doppler; ++dd) {
                for (int rr = r - cfg.guard_range; rr <= r + cfg.guard_range; ++rr) {
                    guard_sum += magnitude[idx2(dd, rr, num_range)];
                }
            }
            const double train_sum   = window_sum - guard_sum;
            const double noise_est   = train_sum / static_cast<double>(train_cells);
            const double threshold   = noise_est * cfg.threshold_factor;

            if (cut > threshold && noise_est > 0.0) {
                dets.push_back(CfarDetection{
                    d, r, cut, noise_est, cut / noise_est,
                });
            }
        }
    }
    return dets;
}

}  // namespace radarcore::processing
