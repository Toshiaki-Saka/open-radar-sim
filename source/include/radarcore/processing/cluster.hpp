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
// processing/cluster.hpp — CFAR 検出のクラスタリング
// ==========================================================================
// 隣接する CFAR 検出セルを 1 つのクラスタ(ピーク)に統合する。
//
// 【なぜ必要か】
//   1 つの強い目標は、Range-Doppler 上で隣接する複数の CFAR セルとして
//   現れる。これをそのまま追跡器に渡すと、1 物体に対して複数のトラックが
//   生成されてしまう。8 連結(8-connectivity)で隣接セルを連結し、各クラスタの
//   最強セルを「ピーク」として 1 つにまとめることで「1 物体 = 1 検出」を保つ。
//
// 【対応】 TI TIDEP-01034 図2-4 CFAR DPU の "Peak grouping"(ピークグループ化)。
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
