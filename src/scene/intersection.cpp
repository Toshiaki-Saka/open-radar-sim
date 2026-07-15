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
// scene/intersection.cpp — Ray intersection test implementation
// ==========================================================================
// Implementation of scene/intersection.hpp. A geometry kernel that computes
// ray-circle and ray-segment intersections via a quadratic equation and a
// segment-parameter solution.
// ==========================================================================

#include "radarcore/scene/intersection.hpp"

#include <cmath>

namespace radarcore::scene {

namespace {

/// Numerical epsilon used to reject hits arbitrarily close to the ray
/// origin. Chosen empirically to be small relative to typical world units
/// (metres) but large enough to avoid self-intersection at bounce points.
constexpr double kRayEps = 1e-6;

}  // namespace

std::optional<HitResult> intersect_circle(Vec2 origin, Vec2 direction,
                                          const CircleTarget& circle) {
    const Vec2 oc = origin - circle.center;

    const double a = direction.dot(direction);
    const double b = 2.0 * oc.dot(direction);
    const double c = oc.dot(oc) - circle.radius * circle.radius;

    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0) return std::nullopt;

    const double sqrt_disc = std::sqrt(disc);
    const double t1 = (-b - sqrt_disc) / (2.0 * a);
    const double t2 = (-b + sqrt_disc) / (2.0 * a);

    double t{};
    if      (t1 > kRayEps) t = t1;
    else if (t2 > kRayEps) t = t2;
    else return std::nullopt;

    const Vec2 point  = origin + direction * t;
    const Vec2 normal = normalize(point - circle.center);

    return HitResult{t, point, normal, &circle};
}

std::optional<HitResult> intersect_wall(Vec2 origin, Vec2 direction,
                                        const Wall& wall) {
    // Solve: origin + t*direction == wall.p1 + u*(wall.p2 - wall.p1)
    const Vec2 r = direction;
    const Vec2 s = wall.p2 - wall.p1;

    const double cross_rs = r.cross(s);
    if (std::abs(cross_rs) < 1e-9) return std::nullopt;  // parallel

    const Vec2   qp = wall.p1 - origin;
    const double t  = qp.cross(s) / cross_rs;
    const double u  = qp.cross(r) / cross_rs;

    if (t <= kRayEps)         return std::nullopt;     // behind origin
    if (u < 0.0 || u > 1.0)   return std::nullopt;     // outside the segment

    const Vec2 point    = origin + direction * t;
    const Vec2 wall_dir = normalize(s);
    Vec2 normal{-wall_dir.y, wall_dir.x};

    // Make the normal face the incoming ray.
    if (normal.dot(direction) > 0.0) normal = -normal;

    return HitResult{t, point, normal, &wall};
}

}  // namespace radarcore::scene
