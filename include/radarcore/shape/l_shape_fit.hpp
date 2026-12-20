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
// shape/l_shape_fit.hpp — box (OrientedBox) estimation by L-shape fitting
// ==========================================================================
// Fits an "oriented box" to a single point cluster and estimates the
// object's width, length and heading angle.
//
// [What is L-shape fitting]
//   When a vehicle is viewed from a radar (or LiDAR), only two faces of the
//   body are visible -- the side and either the front or the rear -- so the
//   point cloud is distributed in an L shape. A minimum bounding box is
//   sensitive to outliers and its orientation is unstable. L-shape fitting,
//   also called "search-based rectangle fitting", finely rotates the box
//   orientation theta over the range 0-90 degrees, evaluates the goodness
//   of fit at each theta, and selects the best theta. Because the vertex of
//   the L (the corner where the two faces meet) naturally comes out as one
//   corner of the box, a reference point such as the "Ref.P Front Right
//   Corner" shown by a real device GUI is obtained directly.
//
// [Scoring criterion]
//   For each theta, the points are projected onto the box's two edge
//   directions and the fit is scored. This implementation provides two:
//     - Variance  : evaluates how small the variance of the projection
//                   residuals on each edge is (smaller variance means the
//                   points are closer to the edges). The most
//                   straightforward and robust option.
//     - Closeness : evaluates how close the points are to their nearest
//                   edge (the "closeness" criterion of Zhang et al.).
//                   Strong on point clouds with a well-defined L corner.
//
// [Reference]
//   X. Zhang, W. Xu, C. Dong, J. M. Dolan,
//   "Efficient L-Shape Fitting for Vehicle Detection Using Laser Scanners",
//   IEEE Intelligent Vehicles Symposium (IV), 2017.
//
// [Position in the radar processing pipeline]
//   point cloud -> Euclidean clustering
//   -> L-shape fitting (this file) -> OrientedBox -> shape tracking.
// ==========================================================================

#pragma once

#include <optional>

#include "radarcore/shape/euclidean_cluster.hpp"
#include "radarcore/shape/point_cloud.hpp"

namespace radarcore::shape {

/// Scoring criterion used by the orientation search.
enum class FitCriterion {
    /// Minimise the sum of projection-residual variances on the two edges.
    /// Robust and the recommended default.
    Variance,
    /// Maximise the "closeness" score of Zhang et al. (2017): reward points
    /// that sit very close to their nearest edge.
    Closeness,
};

/// Tunables for L-shape fitting.
struct LShapeConfig {
    /// Orientation search range. A rectangle has 90-degree rotational
    /// symmetry, so searching [0, 90) degrees covers every distinct box.
    double angle_min_deg{0.0};
    double angle_max_deg{90.0};

    /// Angular step of the coarse search [degrees]. Smaller is more
    /// accurate but slower; 1 degree is a good balance.
    double angle_step_deg{1.0};

    /// After the coarse search, optionally refine around the best angle
    /// with a finer step for sub-degree heading accuracy.
    bool   refine{true};
    double refine_step_deg{0.1};

    /// Which scoring criterion to use.
    FitCriterion criterion{FitCriterion::Variance};

    /// Closeness only: distance [m] below which a point counts as lying on
    /// the edge. Set it near the sensor's position noise; the 1 cm default
    /// suits laser scanners, 0.2 m suits imaging radar.
    double closeness_floor_m{0.01};

    /// Minimum points required to attempt a fit. Below this, fit_l_shape
    /// returns std::nullopt.
    std::size_t min_points{3};

    /// Heading disambiguation. The orientation search alone cannot tell
    /// the +length end from the -length end (a box is symmetric). When
    /// this is true, the heading is flipped if necessary so that the
    /// +length axis points away from the radar origin — a reasonable
    /// default for oncoming/receding traffic. Set false to keep the raw
    /// search angle.
    bool   orient_length_away_from_origin{true};
};

/// Fit an oriented rectangle to a single cluster of points.
///
/// Returns std::nullopt if the cluster has fewer than `cfg.min_points`
/// points. Otherwise returns the best-fitting OrientedBox, with `length`
/// the longer side, `width` the shorter side, `support_points` set to the
/// cluster size, and `fit_score` set to the winning criterion score.
[[nodiscard]] std::optional<OrientedBox>
fit_l_shape(const PointCluster& cluster, const LShapeConfig& cfg = {});

/// Convenience overload: fit directly to a list of points.
[[nodiscard]] std::optional<OrientedBox>
fit_l_shape(const std::vector<Point2D>& points, const LShapeConfig& cfg = {});

}  // namespace radarcore::shape
