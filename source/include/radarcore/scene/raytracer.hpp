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
// scene/raytracer.hpp — 2次元レーダー レイトレーサ
// ==========================================================================
// 円形目標と壁線分からなる 2 次元世界を対象とする、レーダー用の簡易
// レイトレーサ RadarRayTracer2D を提供する。
//
// 【主な機能】
//   - find_nearest_hit  : ある方向に最も近い反射点を求める。
//   - trace_single_ray  : 1 本のレイを追跡し、経路と検出を返す。
//   - scan              : 角度掃引を行い、シーン全体をスキャンする。
//
// 【役割】
//   シーンを「検出のリスト」または「可視化用の折れ線群」に変換する。
//   壁による遮蔽を扱えるため、信号合成だけでは表現しにくい
// オクルージョン場面のテストに使える。
// ==========================================================================

#pragma once

#include <optional>
#include <vector>

#include "radarcore/scene/objects.hpp"

namespace radarcore::scene {

/// Result of tracing a single ray.
struct TraceResult {
    std::vector<Vec2>           path_points;
    std::optional<RayDetection> detection;
};

/// Result of a full angular sweep.
struct ScanResult {
    std::vector<std::vector<Vec2>> paths;
    std::vector<RayDetection>      detections;
};

/// 2D ray-tracing radar scene.
///
/// The radar is a single point source/receiver located at `radar_pos`.
/// Targets are modeled as filled circles; walls are line segments with a
/// scalar reflectivity. The tracer launches rays in a fan over `fov_deg`
/// and reports detections when a ray reaches a target either directly or
/// after up to `max_bounce` reflections off walls.
///
/// The received-power model used is the simple
///     P  =  Π_i reflectivity_i  /  range^4
/// where `range` is the total polyline length. This is *not* the full radar
/// equation; it is intended for educational use and side-by-side comparison
/// with the analytical signal-synthesis path.
class RadarRayTracer2D {
public:
    RadarRayTracer2D();

    /// Find the nearest object hit by a ray from `origin` in `direction`.
    [[nodiscard]] std::optional<HitResult>
    find_nearest_hit(Vec2 origin, Vec2 direction) const;

    /// Trace a single ray at angle `angle_rad` from the +x axis.
    [[nodiscard]] TraceResult
    trace_single_ray(double angle_rad, int max_bounce = 1) const;

    /// Trace a fan of `ray_count` rays uniformly distributed across the
    /// horizontal field of view of `fov_deg`, centered on +x.
    [[nodiscard]] ScanResult
    scan(double fov_deg = 90.0, int ray_count = 121, int max_bounce = 1) const;

    // Public scene description --------------------------------------------
    Vec2                      radar_pos{};
    std::vector<CircleTarget> targets;
    std::vector<Wall>         walls;
};

}  // namespace radarcore::scene
