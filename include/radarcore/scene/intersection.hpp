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
// scene/intersection.hpp — ray-object intersection tests
// ==========================================================================
// Provides geometric intersection tests between a ray (half-line) and
// circles / line segments.
//
// [Contents]
//   - intersect_circle  : intersection of a ray with a circle target.
//                         Returns the closest valid hit (parameter t > eps).
//                         Making the direction vector unit length makes t
//                         equal the metric distance.
//   - intersect_segment : intersection of a ray with a wall segment.
//   The geometric kernel the ray tracer uses to find echo paths and ranges.
// ==========================================================================

#pragma once

#include <optional>

#include "radarcore/scene/objects.hpp"

namespace radarcore::scene {

/// Ray-circle intersection.
///
/// Returns the closest valid hit (parametric t > epsilon).
/// `direction` does not need to be unit-length; t is reported in the same
/// units as |direction|. Pass a unit direction to make t equal the metric
/// distance.
[[nodiscard]] std::optional<HitResult>
intersect_circle(Vec2 origin, Vec2 direction, const CircleTarget& circle);

/// Ray-segment intersection. Returns no hit if the ray is parallel to the
/// segment, hits behind the origin, or hits outside [p1, p2].
[[nodiscard]] std::optional<HitResult>
intersect_wall(Vec2 origin, Vec2 direction, const Wall& wall);

}  // namespace radarcore::scene
