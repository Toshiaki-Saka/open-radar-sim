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
// processing/cluster.hpp — Clustering of CFAR detections
// ==========================================================================
// Merges adjacent CFAR detection cells into a single cluster (peak).
//
// [Why it is needed]
//   A single strong target appears as several adjacent CFAR cells on the
//   Range-Doppler map. Passing these to the tracker as-is would generate
//   multiple tracks for one object. By connecting adjacent cells with
//   8-connectivity and collapsing each cluster into its strongest cell as
//   the "peak", we preserve "one object = one detection".
//
// [Correspondence] The "Peak grouping" of the CFAR DPU in
//   TI TIDEP-01034 Figure 2-4.
// ==========================================================================

#pragma once

#include <span>
#include <vector>

#include "radarcore/processing/cfar.hpp"

namespace radarcore::processing {

/// One cluster of adjacent CFAR detections, collapsed into a single peak.
///
/// `range_bin` and `doppler_bin` correspond to the strongest cell within
/// the cluster (i.e. the peak), not the centroid. `peak_magnitude` is the
/// cell magnitude at that peak, `member_count` is how many CFAR cells the
/// cluster contained.
struct ClusteredDetection {
    int    range_bin{};
    int    doppler_bin{};
    double peak_magnitude{};
    double snr_linear{};
    int    member_count{};
};

/// Group nearby CFAR detections into clusters using 8-connectivity within
/// `range_radius` x `doppler_radius` bins. Returns one cluster per group,
/// reporting the strongest cell as the cluster peak.
[[nodiscard]] std::vector<ClusteredDetection>
cluster_cfar_detections(std::span<const CfarDetection> dets,
                        int range_radius   = 1,
                        int doppler_radius = 1);

}  // namespace radarcore::processing
