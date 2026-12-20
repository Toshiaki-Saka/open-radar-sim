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
// shape/point_cloud.hpp — types for a 2D point cloud and the object box (OrientedBox)
// ==========================================================================
// Defines the basic data types for estimating "object shape" from radar
// detection points.
//
// [What it provides]
//   - Point2D       : one detection point in Cartesian coordinates (x, y).
//                     It can also hold intensity (SNR).
//   - PointCloud2D  : a collection of Point2D. One frame's point cloud.
//   - OrientedBox   : the output of shape estimation. An "oriented box"
//                     with a centre, width (W), length (L) and heading
//                     angle. Corresponds to the outline of a single vehicle.
//   - BoxCorner     : the 4 corners of the box. Corresponds to the
//                     "reference point (Ref.P)" of a real device GUI.
//
// [Why an "oriented box"]
//   A real vehicle is observed as a collection of multiple reflection
//   points. Because the radar sees only two faces of the vehicle (the side
//   and the front/rear), the point cloud is arranged in an L shape. To
//   represent this as a single vehicle, an axis-aligned box is not enough;
//   a box tilted along the direction of travel -- an OrientedBox with a
//   width, length and heading angle -- is required.
//   (Corresponds to the "object" output by the group tracker in TI
//    TIDEP-01034 Fig. 2-7. The "Size W x L / Head / Ref.P" shown on a real
//    device GUI is this OrientedBox.)
//
// [Position in the radar processing pipeline]
//   CFAR detection -> clustering -> point cloud (PointCloud2D in this file)
//   -> Euclidean clustering -> L-shape fitting (produces OrientedBox)
//   -> shape tracking. A type used in the stages that handle "object shape"
//   rather than the point cloud itself.
// ==========================================================================

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace radarcore::shape {

/// One Cartesian detection point in the radar's x-y plane [metres].
///
/// The radar frame convention follows the rest of the project:
/// the origin is the radar, +x is boresight, +y is to the left.
struct Point2D {
    double x{};          ///< [m]
    double y{};          ///< [m]
    double intensity{};  ///< linear SNR or reflected power (optional, 0 if unused)
};

/// A point cloud: the set of Cartesian detections produced for one frame.
///
/// This is a thin wrapper around a vector of Point2D so that the shape
/// pipeline has a self-documenting input type. ~640 points per frame is a
/// representative size for an automotive corner radar scene.
struct PointCloud2D {
    std::vector<Point2D> points;

    [[nodiscard]] std::size_t size()  const noexcept { return points.size(); }
    [[nodiscard]] bool        empty() const noexcept { return points.empty(); }

    void add(double x, double y, double intensity = 0.0) {
        points.push_back(Point2D{x, y, intensity});
    }
};

/// Identifies one of the four corners of an OrientedBox.
///
/// Corners are named in the box's own (length, width) frame:
///   - "Front" is the +length end, "Rear" the -length end.
///   - "Left"  is the +width  side, "Right" the -width  side.
/// This mirrors the "Ref.P Front Right Corner" style label shown by
/// production automotive radar GUIs.
enum class BoxCorner {
    FrontLeft,
    FrontRight,
    RearLeft,
    RearRight,
};

/// Human-readable name for a BoxCorner (e.g. for CLI / JSON output).
[[nodiscard]] inline const char* to_string(BoxCorner c) noexcept {
    switch (c) {
        case BoxCorner::FrontLeft:  return "Front Left Corner";
        case BoxCorner::FrontRight: return "Front Right Corner";
        case BoxCorner::RearLeft:   return "Rear Left Corner";
        case BoxCorner::RearRight:  return "Rear Right Corner";
    }
    return "Unknown";
}

/// An oriented bounding box: the estimated outline of one physical object.
///
/// The box is defined by its centre, its size, and a heading angle. The
/// heading is the direction of the +length axis, measured in radians from
/// the radar's +x axis (counter-clockwise positive) — i.e. the same angle
/// convention as azimuth elsewhere in the project.
///
///        length (heading direction)
///      <───────────────────>
///    FL ┌──────────────────┐ FR      width
///       │        ·centre   │     ↑
///    RL └──────────────────┘ RR   ↓
///
/// `length` is always the longer dimension and `width` the shorter, so a
/// vehicle observed end-on and side-on yields a consistent labelling.
struct OrientedBox {
    double cx{};           ///< centre x [m]
    double cy{};           ///< centre y [m]
    double length{};       ///< extent along the heading axis [m] (longer side)
    double width{};        ///< extent across the heading axis [m] (shorter side)
    double heading_rad{};  ///< heading of the +length axis [rad]

    /// Number of cluster points that supported this estimate. A box fitted
    /// from very few points is less trustworthy.
    int    support_points{};

    /// Fit quality score from the L-shape search (higher is better). The
    /// absolute value is only meaningful relative to other candidate
    /// orientations for the same cluster.
    double fit_score{};

    /// Vertical extent. Both stay 0 in the 2D pipeline.
    double cz{};           ///< centre height [m]
    double height{};       ///< extent along z [m]

    /// Height of the underside, i.e. the clearance below the object.
    [[nodiscard]] double z_min() const noexcept { return cz - 0.5 * height; }

    /// Compute the four corner coordinates in the radar frame.
    ///
    /// Index order matches BoxCorner: [FrontLeft, FrontRight,
    /// RearLeft, RearRight].
    [[nodiscard]] std::array<Point2D, 4> corners() const {
        const double c = std::cos(heading_rad);
        const double s = std::sin(heading_rad);
        const double hl = 0.5 * length;  // half length (along heading)
        const double hw = 0.5 * width;   // half width  (across heading)

        // Unit vectors: `fwd` along +length, `left` along +width.
        const double fwd_x  =  c, fwd_y  =  s;
        const double left_x = -s, left_y =  c;

        auto corner = [&](double along, double across) {
            return Point2D{
                cx + along * fwd_x + across * left_x,
                cy + along * fwd_y + across * left_y,
                0.0};
        };
        return {
            corner(+hl, +hw),  // FrontLeft
            corner(+hl, -hw),  // FrontRight
            corner(-hl, +hw),  // RearLeft
            corner(-hl, -hw),  // RearRight
        };
    }

    /// Return the coordinates of a specific corner.
    [[nodiscard]] Point2D corner(BoxCorner which) const {
        return corners()[static_cast<std::size_t>(which)];
    }

    /// The corner closest to the radar origin. Production radar GUIs use
    /// the nearest corner as the reported reference point because it is
    /// the part of the object the radar observes most directly.
    [[nodiscard]] BoxCorner nearest_corner_to_origin() const {
        const auto cs = corners();
        BoxCorner best = BoxCorner::FrontLeft;
        double    best_d2 = -1.0;
        for (std::size_t i = 0; i < 4; ++i) {
            const double d2 = cs[i].x * cs[i].x + cs[i].y * cs[i].y;
            if (best_d2 < 0.0 || d2 < best_d2) {
                best_d2 = d2;
                best    = static_cast<BoxCorner>(i);
            }
        }
        return best;
    }
};

}  // namespace radarcore::shape
