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
// scene/objects.hpp — シーンを構成する物体(円・壁)
// ==========================================================================
// レイトレーシング用シーンの構成要素を定義する。
//
// 【提供するもの】
//   - CircleTarget : 円形の点目標。指定した反射率を持つ等方性反射体として
//                    振る舞う(車両・歩行者などの簡易モデル)。
//   - WallSegment  : 壁を表す線分。遮蔽(オクルージョン)や反射に用いる。
//   - RayDetection / HitResult : レイと物体の交差結果。
//
// 【役割】 物理的なシーンを記述し、レイトレーサが距離・角度を持つ検出を生成
//          するための入力となる(信号合成の代わりに使える、より物理的な経路)。
// ==========================================================================

#pragma once

#include <string>
#include <variant>
#include <vector>

#include "radarcore/scene/geometry.hpp"

namespace radarcore::scene {

/// A circular point target. Acts like an isotropic reflector of the given
/// reflectivity.
struct CircleTarget {
    Vec2        center{};
    double      radius{};
    double      reflectivity{1.0};   ///< 0..1, applied to the returned power
    std::string name;
};

/// An infinitely-thin straight-line wall segment from `p1` to `p2`.
struct Wall {
    Vec2        p1{};
    Vec2        p2{};
    double      reflectivity{0.5};
    std::string name;
};

/// Non-owning reference to a hit object. Variant alternatives are pointers
/// into a `Scene` instance and remain valid only while that scene is alive
/// and not mutated.
using SceneObjectRef = std::variant<const CircleTarget*, const Wall*>;

/// A single ray-object intersection record.
struct HitResult {
    double         distance{};   ///< parametric distance along the ray
    Vec2           point{};      ///< intersection point in world coordinates
    Vec2           normal{};     ///< surface normal at the intersection point
    SceneObjectRef obj{};
};

/// One radar detection produced by the ray tracer.
struct RayDetection {
    double            range_m{};       ///< total path length [m]
    double            power{};         ///< received power, arbitrary units
    std::vector<Vec2> path_points;     ///< polyline of the ray, including bounces
    std::string       target_name;
};

}  // namespace radarcore::scene
