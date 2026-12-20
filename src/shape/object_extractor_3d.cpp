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
// shape/object_extractor_3d.cpp — 3D point cloud -> 3D object boxes
// ==========================================================================

#include "radarcore/shape/object_extractor_3d.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>

namespace radarcore::shape {

std::vector<std::vector<std::size_t>>
euclidean_cluster_3d(const PointCloud3D& cloud, const Cluster3DConfig& cfg) {
    // Sorting by x limits each neighbour search to a narrow x window.
    std::vector<std::size_t> order(cloud.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return cloud[a].x < cloud[b].x;
    });

    auto neighbours = [&](const Point3D& a, const Point3D& b) {
        return std::hypot(a.x - b.x, a.y - b.y) <= cfg.eps_xy_m
            && std::abs(a.z - b.z) <= cfg.eps_z_m
            && std::abs(a.velocity_mps - b.velocity_mps) <= cfg.eps_velocity_mps;
    };

    std::vector<std::vector<std::size_t>> clusters;
    std::vector<bool> visited(cloud.size(), false);  // indexed by sorted position
    for (std::size_t seed = 0; seed < order.size(); ++seed) {
        if (visited[seed]) continue;
        visited[seed] = true;
        std::vector<std::size_t> queue{seed};
        for (std::size_t head = 0; head < queue.size(); ++head) {
            const std::size_t pos = queue[head];
            const Point3D& p = cloud[order[pos]];
            auto visit = [&](std::size_t q) {
                if (!visited[q] && neighbours(p, cloud[order[q]])) {
                    visited[q] = true;
                    queue.push_back(q);
                }
            };
            for (std::size_t q = pos + 1;
                 q < order.size() && cloud[order[q]].x - p.x <= cfg.eps_xy_m; ++q)
                visit(q);
            for (std::size_t q = pos;
                 q > 0 && p.x - cloud[order[q - 1]].x <= cfg.eps_xy_m; --q)
                visit(q - 1);
        }
        if (queue.size() < cfg.min_points) continue;
        for (auto& q : queue) q = order[q];
        clusters.push_back(std::move(queue));
    }
    return clusters;
}

std::vector<ExtractedObject3D>
extract_objects_3d(const PointCloud3D& cloud, const Extractor3DConfig& cfg) {
    std::vector<ExtractedObject3D> out;
    for (auto& idx : euclidean_cluster_3d(cloud, cfg.cluster)) {
        std::vector<Point2D> top_down;
        std::vector<double>  heights;
        double velocity = 0.0;
        for (const std::size_t i : idx) {
            const Point3D& p = cloud[i];
            top_down.push_back({p.x, p.y, p.intensity});
            heights.push_back(p.z);
            velocity += p.velocity_mps;
        }
        auto box = fit_l_shape(top_down, cfg.lshape);
        if (!box || (cfg.max_length_m > 0.0 && box->length > cfg.max_length_m))
            continue;

        std::sort(heights.begin(), heights.end());
        const double trim = std::clamp(cfg.height_trim, 0.0, 0.49);
        const auto cut = static_cast<std::size_t>(
            trim * static_cast<double>(heights.size()));
        const double lo = heights[cut], hi = heights[heights.size() - 1 - cut];
        box->cz     = 0.5 * (lo + hi);
        box->height = hi - lo;

        const double n = static_cast<double>(idx.size());
        out.push_back({*box, std::move(idx), velocity / n});
    }
    return out;
}

}  // namespace radarcore::shape
