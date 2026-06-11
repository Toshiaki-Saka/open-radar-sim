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
// scene/geometry.cpp — 2次元ベクトル演算の実装
// ==========================================================================
// scene/geometry.hpp の実装。Vec2 の各種幾何演算を実装する。
// ==========================================================================

#include "radarcore/scene/geometry.hpp"

namespace radarcore::scene {

Vec2 normalize(Vec2 v) noexcept {
    const double n = v.norm();
    if (n == 0.0) return v;
    return v / n;
}

Vec2 reflect(Vec2 direction, Vec2 normal) noexcept {
    return direction - 2.0 * direction.dot(normal) * normal;
}

}  // namespace radarcore::scene
