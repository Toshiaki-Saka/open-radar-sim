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
// shape/point_cloud.hpp — 2次元点群とオブジェクト矩形(OrientedBox)の型
// ==========================================================================
// レーダーの検出点から「物体の形状」を推定するための基本データ型を定義する。
//
// 【提供するもの】
//   - Point2D       : デカルト座標 (x, y) の 1 検出点。強度(SNR)も保持できる。
//   - PointCloud2D  : Point2D の集まり。1 フレーム分のポイントクラウド。
//   - OrientedBox   : 形状推定の出力。中心・幅(W)・長さ(L)・ヘディング角を
//                     持つ「向きのある矩形」。車両 1 台の外形に相当する。
//   - BoxCorner     : 矩形の 4 隅。実機 GUI の「参照点(Ref.P)」に対応する。
//
// 【なぜ「向きのある矩形」か】
//   現実の車両は複数の反射点の集まりとして観測される。レーダーからは車両の
//   2 面(側面と前/後面)しか見えないため、点群は L 字状に並ぶ。これを 1 台の
//   車両として表現するには、軸に平行な矩形では足りず、進行方向に沿って傾いた
//   矩形——幅・長さ・ヘディング角を持つ OrientedBox——が必要になる。
//   (TI TIDEP-01034 図2-7 のグループトラッカーが出力する「物体」に相当。
//    実機 GUI 表示の "Size W×L / Head / Ref.P" がこの OrientedBox である。)
//
// 【レーダー処理パイプラインでの位置づけ】
//   CFAR 検出 → クラスタリング → ポイントクラウド(本ファイルの PointCloud2D)
//   → ユークリッドクラスタリング → L 字フィッティング(OrientedBox を生成)
//   → 形状追跡。点群そのものではなく「物体形状」を扱う段で使われる型。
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
