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
// shape/euclidean_cluster.hpp — Euclidean clustering of a point cloud
// ==========================================================================
// Partitions one frame's point cloud into groups of spatially close points
// (clusters). Each cluster becomes a candidate for a single object.
//
// [Why it is needed]
//   A radar point cloud mixes detection points from several objects. To
//   estimate a shape (box), we must first decide "which point belongs to
//   which object". Euclidean clustering is a density-based, simple and
//   robust method that groups points that have a neighbour within distance
//   eps_m into the same cluster (equivalent to the clustering part of
//   DBSCAN).
//
// [Difference from processing/cluster.hpp]
//   processing/cluster.hpp groups adjacent CFAR cells in the Range-Doppler
//   cell plane with 8-connectivity, collapsing them to "1 object = 1
//   detection point". This file instead operates on the point cloud after
//   conversion to Cartesian coordinates and regroups it as "1 object =
//   a cluster of multiple points". Because shape estimation requires
//   multiple points, the goal is to keep points as a group rather than
//   collapsing them to one.
//
// [Position in the radar processing pipeline]
//   point cloud -> Euclidean clustering (this file)
//   -> L-shape fitting -> OrientedBox.
// ==========================================================================

#pragma once

#include <cstddef>
#include <vector>

#include "radarcore/shape/point_cloud.hpp"

namespace radarcore::shape {

/// Tunables for Euclidean clustering.
struct ClusterConfig {
    /// Two points are considered neighbours if they lie within this
    /// distance of each other [m]. Larger values merge nearby objects;
    /// smaller values split a single sparse object into pieces.
    double eps_m{1.0};

    /// Clusters with fewer than this many points are discarded as noise.
    /// L-shape fitting needs a handful of points to be meaningful, so a
    /// minimum of 3-5 is typical.
    std::size_t min_points{4};
};

/// One cluster of points belonging (presumably) to a single object.
///
/// `point_indices` refers back into the input PointCloud2D, so callers can
/// recover intensities or any other per-point data. `points` is a
/// convenience copy of the cluster's coordinates for direct consumption by
/// the L-shape fitter.
struct PointCluster {
    std::vector<std::size_t> point_indices;
    std::vector<Point2D>     points;

    [[nodiscard]] std::size_t size()  const noexcept { return points.size(); }
    [[nodiscard]] bool        empty() const noexcept { return points.empty(); }
};

/// Partition a point cloud into Euclidean clusters.
///
/// Uses a uniform spatial grid (cell size = eps_m) so that neighbour
/// queries are O(1) on average, making the whole routine roughly O(N) for
/// the ~640-point clouds this project targets. Points that end up in a
/// cluster smaller than `cfg.min_points` are dropped from the output.
///
/// The returned clusters are in no particular order.
[[nodiscard]] std::vector<PointCluster>
euclidean_cluster(const PointCloud2D& cloud, const ClusterConfig& cfg = {});

}  // namespace radarcore::shape
