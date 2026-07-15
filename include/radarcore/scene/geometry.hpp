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
// scene/geometry.hpp — 2D vector type
// ==========================================================================
// Defines Vec2, the minimal 2D vector type used by the ray tracer.
// Provides basic operations such as dot product, cross product, and
// normalization.
//
// [Design intent]
//   Deliberately kept as a plain aggregate struct so that it is trivially
//   copyable and easy to pass across language boundaries (C/Python
//   bindings).
// ==========================================================================

#pragma once

#include <cmath>

namespace radarcore::scene {

/// Minimal 2D vector type used by the ray tracer.
///
/// Kept as a plain aggregate-style struct on purpose so that it is trivially
/// copyable and easy to expose across language boundaries.
struct Vec2 {
    double x{};
    double y{};

    constexpr Vec2() = default;
    constexpr Vec2(double x_, double y_) noexcept : x(x_), y(y_) {}

    constexpr Vec2 operator+(const Vec2& r) const noexcept { return {x + r.x, y + r.y}; }
    constexpr Vec2 operator-(const Vec2& r) const noexcept { return {x - r.x, y - r.y}; }
    constexpr Vec2 operator*(double s)      const noexcept { return {x * s, y * s}; }
    constexpr Vec2 operator/(double s)      const noexcept { return {x / s, y / s}; }
    constexpr Vec2 operator-()              const noexcept { return {-x, -y}; }

    constexpr double dot  (const Vec2& r) const noexcept { return x * r.x + y * r.y; }
    constexpr double cross(const Vec2& r) const noexcept { return x * r.y - y * r.x; }

    [[nodiscard]] double norm() const noexcept { return std::sqrt(x * x + y * y); }
};

constexpr inline Vec2 operator*(double s, const Vec2& v) noexcept {
    return {s * v.x, s * v.y};
}

/// Return a unit-length copy of `v`. Returns `v` unchanged if `|v| == 0`.
[[nodiscard]] Vec2 normalize(Vec2 v) noexcept;

/// Mirror reflection: r = d - 2(d.n)n. `normal` should be unit length.
[[nodiscard]] Vec2 reflect(Vec2 direction, Vec2 normal) noexcept;

}  // namespace radarcore::scene
