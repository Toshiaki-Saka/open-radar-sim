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
// processing/cluster.cpp — CFAR clustering implementation
// ==========================================================================
// Implementation of processing/cluster.hpp. It groups 8-connected adjacent
// CFAR detection cells into connected components and aggregates each cluster
// into a single detection, taking the strongest cell as the peak.
// ==========================================================================

#include "radarcore/processing/cluster.hpp"

#include <algorithm>
#include <numeric>

namespace radarcore::processing {

namespace {

/// Disjoint-set / union-find with path compression, used here to merge
/// detections whose bin coordinates are within the cluster radius.
class UnionFind {
public:
    explicit UnionFind(std::size_t n) : parent_(n) {
        std::iota(parent_.begin(), parent_.end(), std::size_t{0});
    }

    std::size_t find(std::size_t x) {
        while (parent_[x] != x) {
            parent_[x] = parent_[parent_[x]];   // path compression
            x = parent_[x];
        }
        return x;
    }
    void unite(std::size_t a, std::size_t b) {
        const std::size_t ra = find(a);
        const std::size_t rb = find(b);
        if (ra != rb) parent_[ra] = rb;
    }

private:
    std::vector<std::size_t> parent_;
};

}  // namespace

std::vector<ClusteredDetection>
cluster_cfar_detections(std::span<const CfarDetection> dets,
                        int range_radius, int doppler_radius) {
    if (dets.empty()) return {};

    // O(N^2) merge -- fine for typical CFAR output (<= a few thousand cells)
    UnionFind uf(dets.size());
    for (std::size_t i = 0; i < dets.size(); ++i) {
        for (std::size_t j = i + 1; j < dets.size(); ++j) {
            if (std::abs(dets[i].range_bin   - dets[j].range_bin)   <= range_radius &&
                std::abs(dets[i].doppler_bin - dets[j].doppler_bin) <= doppler_radius) {
                uf.unite(i, j);
            }
        }
    }

    // Bucket detections by their cluster root.
    std::vector<std::vector<std::size_t>> groups(dets.size());
    for (std::size_t i = 0; i < dets.size(); ++i) {
        groups[uf.find(i)].push_back(i);
    }

    std::vector<ClusteredDetection> out;
    out.reserve(dets.size());
    for (const auto& g : groups) {
        if (g.empty()) continue;
        // Pick the cell with the largest magnitude as the cluster peak.
        std::size_t peak = g.front();
        for (std::size_t idx : g) {
            if (dets[idx].magnitude > dets[peak].magnitude) peak = idx;
        }
        out.push_back(ClusteredDetection{
            dets[peak].range_bin,
            dets[peak].doppler_bin,
            dets[peak].magnitude,
            dets[peak].snr_linear,
            static_cast<int>(g.size()),
        });
    }
    return out;
}

}  // namespace radarcore::processing
