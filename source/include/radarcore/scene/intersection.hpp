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
// scene/intersection.hpp — レイと物体の交差判定
// ==========================================================================
// レイ(半直線)と円・線分の幾何的な交差判定を提供する。
//
// 【内容】
//   - intersect_circle  : レイと円目標の交差。最も近い有効な交点(媒介変数
//                         t > ε)を返す。方向ベクトルを単位長にすれば t が
//                         そのまま距離になる。
//   - intersect_segment : レイと壁線分の交差。
//   レイトレーサがエコーの到達経路と距離を求めるための幾何カーネル。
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
