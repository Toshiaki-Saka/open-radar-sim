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
// shape/object_extractor_3d.hpp — 3D point cloud -> 3D object boxes
// ==========================================================================
// 3D counterpart of object_extractor.hpp. Points carry height and radial
// velocity. Clustering uses all of them, so an overhead sign and a car parked
// underneath it become two objects even though they overlap in the x-y plane.
//
// The box is fitted in two steps: an L-shape fit on the top-down projection
// gives position, size and heading; robust height percentiles give the
// vertical extent. Vehicles stand on the road, so pitch is fixed at 0.
// ==========================================================================

#pragma once

#include <cstddef>
#include <vector>

#include "radarcore/shape/l_shape_fit.hpp"
#include "radarcore/shape/point_cloud.hpp"

namespace radarcore::shape {

/// One detection in Cartesian coordinates (+x boresight, +y left, +z up).
struct Point3D {
    double x{}, y{}, z{};      ///< [m]
    double velocity_mps{};     ///< radial velocity, positive = approaching
    double intensity{};
};

using PointCloud3D = std::vector<Point3D>;

/// Two points are neighbours if all three separations are within the limits.
struct Cluster3DConfig {
    double      eps_xy_m{1.5};
    double      eps_z_m{1.5};
    double      eps_velocity_mps{2.0};
    std::size_t min_points{5};
};

struct Extractor3DConfig {
    Cluster3DConfig cluster{};
    /// Closeness, unlike Variance, also finds the heading of flat objects
    /// such as signs, whose points form a single line.
    LShapeConfig    lshape{.criterion = FitCriterion::Closeness,
                           .closeness_floor_m = 0.2};
    double max_length_m{20.0};  ///< reject longer boxes; 0 disables the gate
    /// Fraction of points trimmed at the top and at the bottom before
    /// measuring height, because single elevation outliers inflate the box.
    double height_trim{0.05};
};

struct ExtractedObject3D {
    OrientedBox              box;              ///< with cz and height filled in
    std::vector<std::size_t> point_indices;
    double                   mean_velocity_mps{};
};

/// Density clustering in (xy, z, velocity). Returns point indices.
[[nodiscard]] std::vector<std::vector<std::size_t>>
euclidean_cluster_3d(const PointCloud3D& cloud, const Cluster3DConfig& cfg = {});

[[nodiscard]] std::vector<ExtractedObject3D>
extract_objects_3d(const PointCloud3D& cloud, const Extractor3DConfig& cfg = {});

}  // namespace radarcore::shape
