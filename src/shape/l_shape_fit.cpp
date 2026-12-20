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
// shape/l_shape_fit.cpp — L-shape fitting implementation
// ==========================================================================
// Implementation of l_shape_fit.hpp. Searches the box orientation θ coarsely
// then finely; at each θ it projects the point cloud onto two orthogonal axes
// to score the fit, and builds an OrientedBox from the best θ.
//
// Algorithm outline (Zhang et al., 2017, "search-based rectangle fitting"):
//   1) Sweep θ from angle_min..angle_max in steps of angle_step.
//   2) At each θ, project all points onto directions e1=(cosθ,sinθ) and
//      e2=(-sinθ,cosθ).
//   3) Score the fit at that θ with the chosen criterion.
//   4) Pick the θ with the best score (refine around it if requested).
//   5) Recover the box centre, width, and length from the projection range
//      [min,max] at the winning θ.
// ==========================================================================

#include "radarcore/shape/l_shape_fit.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

namespace radarcore::shape {

namespace {

constexpr double kPi      = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;

/// Projections of the cluster onto one axis.
struct Projection {
    double min{};
    double max{};
};

/// Project every point onto a unit axis (ax, ay) and return [min, max].
Projection project(const std::vector<Point2D>& pts, double ax, double ay) {
    Projection pr;
    pr.min =  std::numeric_limits<double>::infinity();
    pr.max = -std::numeric_limits<double>::infinity();
    for (const auto& p : pts) {
        const double s = p.x * ax + p.y * ay;
        pr.min = std::min(pr.min, s);
        pr.max = std::max(pr.max, s);
    }
    return pr;
}

// --------------------------------------------------------------------------
// Scoring criteria.
//
// Both criteria take the per-point projections onto the two candidate edge
// directions and return a score where HIGHER means a BETTER fit. The search
// keeps the angle with the highest score.
// --------------------------------------------------------------------------

/// Variance criterion: a good rectangle orientation makes the points hug
/// the four edges, so each point's projection sits near one of the two
/// extremes on each axis. We measure, per axis, the squared distance from
/// every point to its nearer extreme, and reward small totals.
double score_variance(const std::vector<double>& proj1,
                      const std::vector<double>& proj2,
                      const Projection& r1, const Projection& r2) {
    double residual = 0.0;
    const std::size_t n = proj1.size();
    for (std::size_t i = 0; i < n; ++i) {
        // Distance to the nearer of the two edges on axis 1.
        const double d1 = std::min(proj1[i] - r1.min, r1.max - proj1[i]);
        const double d2 = std::min(proj2[i] - r2.min, r2.max - proj2[i]);
        residual += d1 * d1 + d2 * d2;
    }
    // Higher score = better fit, so negate the residual.
    return -residual;
}

/// Closeness criterion (Zhang et al., 2017): for each point, take the
/// distance to its nearest edge on each axis, and accumulate 1/max(d, eps).
/// Points lying right on an edge contribute a large reward.
double score_closeness(const std::vector<double>& proj1,
                       const std::vector<double>& proj2,
                       const Projection& r1, const Projection& r2,
                       double floor_m) {
    const double eps = std::max(floor_m, 1e-6);  // avoids division blow-up
    double score = 0.0;
    const std::size_t n = proj1.size();
    for (std::size_t i = 0; i < n; ++i) {
        const double d1 = std::min(proj1[i] - r1.min, r1.max - proj1[i]);
        const double d2 = std::min(proj2[i] - r2.min, r2.max - proj2[i]);
        const double d  = std::min(d1, d2);
        score += 1.0 / std::max(d, eps);
    }
    return score;
}

/// Evaluate the fit score for one candidate orientation `theta`.
double score_at_angle(const std::vector<Point2D>& pts, double theta,
                      const LShapeConfig& cfg,
                      Projection* out_r1 = nullptr,
                      Projection* out_r2 = nullptr) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    // Axis 1 = (c, s); axis 2 = (-s, c). Orthonormal pair.
    std::vector<double> proj1, proj2;
    proj1.reserve(pts.size());
    proj2.reserve(pts.size());
    for (const auto& p : pts) {
        proj1.push_back(p.x * c + p.y * s);
        proj2.push_back(-p.x * s + p.y * c);
    }
    const Projection r1 = project(pts, c, s);
    const Projection r2 = project(pts, -s, c);
    if (out_r1) *out_r1 = r1;
    if (out_r2) *out_r2 = r2;

    switch (cfg.criterion) {
        case FitCriterion::Closeness:
            return score_closeness(proj1, proj2, r1, r2, cfg.closeness_floor_m);
        case FitCriterion::Variance:
        default:
            return score_variance(proj1, proj2, r1, r2);
    }
}

}  // namespace

std::optional<OrientedBox>
fit_l_shape(const std::vector<Point2D>& points, const LShapeConfig& cfg) {
    if (points.size() < cfg.min_points) {
        return std::nullopt;
    }

    // ---- 1. Coarse orientation search. ----------------------------------
    double best_theta = cfg.angle_min_deg * kDegToRad;
    double best_score = -std::numeric_limits<double>::infinity();

    const double step = (cfg.angle_step_deg > 0.0) ? cfg.angle_step_deg : 1.0;
    for (double deg = cfg.angle_min_deg; deg < cfg.angle_max_deg; deg += step) {
        const double theta = deg * kDegToRad;
        const double sc = score_at_angle(points, theta, cfg);
        if (sc > best_score) {
            best_score = sc;
            best_theta = theta;
        }
    }

    // ---- 2. Optional fine refinement around the coarse winner. ----------
    if (cfg.refine && cfg.refine_step_deg > 0.0) {
        const double lo = best_theta - step * kDegToRad;
        const double hi = best_theta + step * kDegToRad;
        const double fine = cfg.refine_step_deg * kDegToRad;
        for (double theta = lo; theta <= hi; theta += fine) {
            const double sc = score_at_angle(points, theta, cfg);
            if (sc > best_score) {
                best_score = sc;
                best_theta = theta;
            }
        }
    }

    // ---- 3. Recover the box geometry at the winning orientation. --------
    Projection r1, r2;
    (void)score_at_angle(points, best_theta, cfg, &r1, &r2);

    const double c = std::cos(best_theta);
    const double s = std::sin(best_theta);

    // Extent along axis1 / axis2.
    const double ext1 = r1.max - r1.min;
    const double ext2 = r2.max - r2.min;

    // Centre = midpoint of the projection ranges, mapped back to x-y.
    const double mid1 = 0.5 * (r1.min + r1.max);
    const double mid2 = 0.5 * (r2.min + r2.max);
    // axis1 = (c, s), axis2 = (-s, c)  ->  centre = mid1*axis1 + mid2*axis2
    const double cx = mid1 * c + mid2 * (-s);
    const double cy = mid1 * s + mid2 * ( c);

    OrientedBox box;
    box.cx = cx;
    box.cy = cy;
    box.support_points = static_cast<int>(points.size());
    box.fit_score = best_score;

    // `length` is the longer side; choose the heading axis accordingly.
    if (ext1 >= ext2) {
        box.length = ext1;
        box.width  = ext2;
        box.heading_rad = best_theta;            // +length along axis1
    } else {
        box.length = ext2;
        box.width  = ext1;
        box.heading_rad = best_theta + 0.5 * kPi;  // +length along axis2
    }

    // ---- 4. Normalise the heading. --------------------------------------
    // Wrap heading into (-pi, pi].
    auto wrap = [](double a) {
        while (a >  kPi) a -= 2.0 * kPi;
        while (a <= -kPi) a += 2.0 * kPi;
        return a;
    };
    box.heading_rad = wrap(box.heading_rad);

    // The orientation search cannot distinguish the +length end from the
    // -length end. If requested, flip the heading by 180 degrees so the
    // +length axis points away from the radar origin.
    if (cfg.orient_length_away_from_origin) {
        // Vector from origin to box centre, dotted with the heading axis.
        const double hx = std::cos(box.heading_rad);
        const double hy = std::sin(box.heading_rad);
        if (cx * hx + cy * hy < 0.0) {
            box.heading_rad = wrap(box.heading_rad + kPi);
        }
    }

    return box;
}

std::optional<OrientedBox>
fit_l_shape(const PointCluster& cluster, const LShapeConfig& cfg) {
    return fit_l_shape(cluster.points, cfg);
}

}  // namespace radarcore::shape
