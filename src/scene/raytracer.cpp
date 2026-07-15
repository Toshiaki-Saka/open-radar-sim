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
// scene/raytracer.cpp — 2D ray tracer implementation
// ==========================================================================
// Implementation of scene/raytracer.hpp. Implements nearest-hit search,
// single-ray tracing, and angular-sweep scanning, converting a scene into a
// detection list or a polyline for visualization.
// ==========================================================================

#include "radarcore/scene/raytracer.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "radarcore/core/types.hpp"
#include "radarcore/scene/intersection.hpp"

namespace radarcore::scene {

namespace {

/// Distance the ray is nudged off a bounce point to avoid self-intersection.
constexpr double kBounceOffset = 1e-4;

/// Length added past the last hit when the ray escapes the scene; only
/// affects path-point visualisation, not detection logic.
constexpr double kMissExtension = 10.0;

}  // namespace

RadarRayTracer2D::RadarRayTracer2D()
    : radar_pos{0.0, 0.0}
    , targets{
        // Demo scene mirroring the original 041 prototype so that the new
        // CLI produces the same baseline output.
        CircleTarget{{ 6.5,  1.5}, 0.45, 1.0, "Target A"},
        CircleTarget{{ 8.0, -1.0}, 0.55, 0.9, "Target B"},
        CircleTarget{{11.0,  0.5}, 0.45, 0.8, "Target C"},
    }
    , walls{
        Wall{{ 5.0, -3.5}, { 5.0, -0.3}, 0.7, "Divider"},
        Wall{{ 2.0,  3.5}, {13.0,  3.5}, 0.6, "Top"},
        Wall{{ 2.0, -3.5}, {13.0, -3.5}, 0.6, "Bottom"},
        Wall{{13.0, -3.5}, {13.0,  3.5}, 0.5, "Back"},
    }
{}

std::optional<HitResult>
RadarRayTracer2D::find_nearest_hit(Vec2 origin, Vec2 direction) const {
    std::optional<HitResult> nearest;

    for (const auto& t : targets) {
        auto hit = intersect_circle(origin, direction, t);
        if (hit && (!nearest || hit->distance < nearest->distance))
            nearest = std::move(hit);
    }
    for (const auto& w : walls) {
        auto hit = intersect_wall(origin, direction, w);
        if (hit && (!nearest || hit->distance < nearest->distance))
            nearest = std::move(hit);
    }
    return nearest;
}

TraceResult RadarRayTracer2D::trace_single_ray(double angle_rad,
                                               int max_bounce) const {
    Vec2 direction{std::cos(angle_rad), std::sin(angle_rad)};
    Vec2 origin   = radar_pos;

    std::vector<Vec2> path_points{origin};
    double total_distance = 0.0;
    double path_power     = 1.0;

    for (int bounce = 0; bounce <= max_bounce; ++bounce) {
        auto hit = find_nearest_hit(origin, direction);

        if (!hit) {
            path_points.push_back(origin + direction * kMissExtension);
            return {std::move(path_points), std::nullopt};
        }

        path_points.push_back(hit->point);
        total_distance += hit->distance;

        if (const auto* circle = std::get_if<const CircleTarget*>(&hit->obj)) {
            // Educational simplified model:
            //   power = (product of reflectivities)  /  range^4
            // The "range^4" is a hand-wavy stand-in for the round-trip path
            // loss in the radar equation. See README for the caveat.
            const double power = path_power * (*circle)->reflectivity
                               / std::max(std::pow(total_distance, 4.0), 1e-6);
            RayDetection det{total_distance, power, path_points,
                             (*circle)->name};
            return {std::move(path_points), std::move(det)};
        }

        if (const auto* wall_ptr = std::get_if<const Wall*>(&hit->obj)) {
            if (bounce >= max_bounce)
                return {std::move(path_points), std::nullopt};
            path_power *= (*wall_ptr)->reflectivity;
            direction = normalize(reflect(direction, hit->normal));
            origin    = hit->point + direction * kBounceOffset;
        }
    }
    return {std::move(path_points), std::nullopt};
}

ScanResult RadarRayTracer2D::scan(double fov_deg, int ray_count,
                                  int max_bounce) const {
    ScanResult result;
    result.paths.reserve(static_cast<std::size_t>(ray_count));

    const double half_fov = fov_deg * 0.5 * kDegToRad;
    const double start    = -half_fov;
    const double end      =  half_fov;
    const double step     = (ray_count > 1)
                             ? (end - start) / (ray_count - 1)
                             : 0.0;

    for (int i = 0; i < ray_count; ++i) {
        const double angle = start + i * step;
        auto [path, detection] = trace_single_ray(angle, max_bounce);
        result.paths.push_back(std::move(path));
        if (detection) result.detections.push_back(std::move(*detection));
    }

    return result;
}

}  // namespace radarcore::scene
