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
// shape/euclidean_cluster.cpp — Euclidean clustering implementation
// ==========================================================================
// Implementation of euclidean_cluster.hpp. Speeds up neighbour search with a
// uniform spatial grid (cell width = eps_m), and finds connected components
// (clusters) via breadth-first search. Runs in roughly O(N) for point clouds
// on the order of ~640 points.
// ==========================================================================

#include "radarcore/shape/euclidean_cluster.hpp"

#include <cmath>
#include <cstdint>
#include <queue>
#include <unordered_map>

namespace radarcore::shape {

namespace {

/// Integer grid-cell coordinate. Points are bucketed into cells of side
/// `eps_m`, so every neighbour within eps_m lies in the same cell or one
/// of the 8 surrounding cells.
struct CellKey {
    std::int64_t ix;
    std::int64_t iy;
    bool operator==(const CellKey& o) const noexcept {
        return ix == o.ix && iy == o.iy;
    }
};

struct CellKeyHash {
    std::size_t operator()(const CellKey& k) const noexcept {
        // Mix the two coordinates. The constants are large odd numbers;
        // this is a plain hash, collisions just cost a little speed.
        const std::uint64_t a = static_cast<std::uint64_t>(k.ix);
        const std::uint64_t b = static_cast<std::uint64_t>(k.iy);
        return static_cast<std::size_t>((a * 0x9E3779B97F4A7C15ULL) ^
                                        (b + 0x632BE59BD9B4E019ULL));
    }
};

}  // namespace

std::vector<PointCluster>
euclidean_cluster(const PointCloud2D& cloud, const ClusterConfig& cfg) {
    std::vector<PointCluster> clusters;
    const std::size_t n = cloud.size();
    if (n == 0) return clusters;

    const double eps  = (cfg.eps_m > 0.0) ? cfg.eps_m : 1e-6;
    const double eps2 = eps * eps;

    // ---- 1. Bucket every point into a grid cell of side `eps`. ----------
    auto cell_of = [eps](const Point2D& p) -> CellKey {
        return CellKey{
            static_cast<std::int64_t>(std::floor(p.x / eps)),
            static_cast<std::int64_t>(std::floor(p.y / eps)),
        };
    };

    std::unordered_map<CellKey, std::vector<std::size_t>, CellKeyHash> grid;
    grid.reserve(n * 2);
    for (std::size_t i = 0; i < n; ++i) {
        grid[cell_of(cloud.points[i])].push_back(i);
    }

    // ---- 2. Breadth-first flood fill to grow connected components. ------
    std::vector<bool> visited(n, false);

    for (std::size_t seed = 0; seed < n; ++seed) {
        if (visited[seed]) continue;

        // Start a new cluster from this unvisited point.
        PointCluster cluster;
        std::queue<std::size_t> frontier;
        frontier.push(seed);
        visited[seed] = true;

        while (!frontier.empty()) {
            const std::size_t cur = frontier.front();
            frontier.pop();
            cluster.point_indices.push_back(cur);
            cluster.points.push_back(cloud.points[cur]);

            const Point2D& pc = cloud.points[cur];
            const CellKey  cc = cell_of(pc);

            // Inspect the current cell and its 8 neighbours.
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                for (std::int64_t dx = -1; dx <= 1; ++dx) {
                    const CellKey nb{cc.ix + dx, cc.iy + dy};
                    const auto it = grid.find(nb);
                    if (it == grid.end()) continue;
                    for (std::size_t j : it->second) {
                        if (visited[j]) continue;
                        const Point2D& pj = cloud.points[j];
                        const double ddx = pj.x - pc.x;
                        const double ddy = pj.y - pc.y;
                        if (ddx * ddx + ddy * ddy <= eps2) {
                            visited[j] = true;
                            frontier.push(j);
                        }
                    }
                }
            }
        }

        // ---- 3. Keep the cluster only if it is large enough. -----------
        if (cluster.points.size() >= cfg.min_points) {
            clusters.push_back(std::move(cluster));
        }
    }

    return clusters;
}

}  // namespace radarcore::shape
