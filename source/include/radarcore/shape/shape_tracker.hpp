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
// shape/shape_tracker.hpp — オブジェクト矩形の時系列追跡
// ==========================================================================
// フレームごとに抽出された OrientedBox(物体矩形)を、時間方向に追跡する。
// 各物体に永続的な ID を与え、中心位置・速度・サイズ・ヘディング角を
// なめらかに保つ。実機 GUI が表示する「VCAN Tracks(ID / Size / Head /
// Ref.P / Pos)」に相当する出力を生成する段。
//
// 【設計】
//   - 物体の中心 (cx, cy) の運動追跡は、既存の tracking::Tracker
//     (等速度カルマン + ハンガリアン法 GNN)をそのまま再利用する。
//     こうすることで、点群追跡で実績のある関連付け・確定・外挿の
//     ロジックを形状追跡でも共有できる。
//   - サイズ(W, L)とヘディング角は運動モデルを持たないため、各フレームの
//     L 字フィット結果を指数移動平均(EMA)でなめらかにする。レーダーの
//     L 字フィットはフレーム間で多少ばらつくため、生値をそのまま出すと
//     箱がちらつく。EMA はこのちらつきを抑える。
//   - ヘディング角は ±180 度を跨ぐため、単純平均ではなく角度補間を行う。
//
// 【出力 TrackedObject と実機 GUI の対応】
//   id            ←→ ID
//   box.width/length ←→ Size W / L
//   box.heading_rad  ←→ Head
//   reference_corner ←→ Ref.P(原点に最も近い隅)
//   box.cx/cy        ←→ C.Pos(中心位置)
//   ref_corner 座標  ←→ R.Pos(参照点位置)
//
// 【レーダー処理パイプラインでの位置づけ】
//   点群 → extract_objects → OrientedBox のリスト
//   → ShapeTracker(本ファイル)→ TrackedObject の時系列。
// ==========================================================================

#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "radarcore/shape/point_cloud.hpp"
#include "radarcore/tracking/track.hpp"
#include "radarcore/tracking/tracker.hpp"

namespace radarcore::shape {

/// Lifecycle state of a tracked object. Mirrors tracking::TrackState but
/// is re-exported here so shape-side callers need not include track.hpp.
enum class ObjectState {
    Tentative,  ///< just spawned, waiting for confirmation
    Confirmed,  ///< confirmed as a real object
    Coasted,    ///< confirmed but missed recent updates (predicted only)
};

/// One tracked physical object across time.
struct TrackedObject {
    std::uint64_t id{0};
    ObjectState   state{ObjectState::Tentative};

    /// Smoothed oriented box. `cx, cy` come from the Kalman centroid;
    /// `width, length, heading_rad` are EMA-smoothed L-shape estimates.
    OrientedBox box;

    /// Smoothed centroid velocity [m/s], from the Kalman CV model.
    double vx{};
    double vy{};

    /// Reference point: the box corner nearest the radar origin, matching
    /// the "Ref.P" field of production automotive radar GUIs.
    BoxCorner reference_corner{BoxCorner::FrontRight};

    int    hits{0};       ///< total associations so far
    int    misses{0};     ///< consecutive missed frames
    double last_update_s{0.0};

    /// Convenience: world coordinates of the reference corner.
    [[nodiscard]] Point2D reference_point() const {
        return box.corner(reference_corner);
    }
};

/// Tunables for the shape tracker.
struct ShapeTrackerConfig {
    /// Configuration for the underlying centroid GNN tracker.
    tracking::TrackerConfig motion{};

    /// EMA smoothing factor for size and heading, in [0, 1]. Each frame:
    ///   smoothed = (1 - alpha) * smoothed + alpha * measured.
    /// 1.0 = no smoothing (use the raw fit), small = heavy smoothing.
    double size_smoothing_alpha{0.4};
    double heading_smoothing_alpha{0.5};
};

/// Tracks oriented-box objects over successive frames.
///
/// Per frame, call `step()` with the boxes extracted from that frame's
/// point cloud (see shape/object_extractor.hpp). The tracker associates
/// them to existing objects by centroid, updates the smoothed size and
/// heading, and exposes the confirmed objects.
class ShapeTracker {
public:
    ShapeTracker() = default;
    explicit ShapeTracker(ShapeTrackerConfig cfg);

    /// Process one frame of detected boxes observed at time `now` [s].
    void step(std::span<const OrientedBox> boxes, double now);

    /// All objects currently held (any lifecycle state).
    [[nodiscard]] std::span<const TrackedObject> objects() const noexcept {
        return objects_;
    }

    /// Only the confirmed objects — the ones safe to report downstream.
    [[nodiscard]] std::vector<TrackedObject> confirmed_objects() const;

private:
    ShapeTrackerConfig         cfg_{};
    tracking::Tracker          motion_;
    std::vector<TrackedObject> objects_;
    /// Kalman filter state, one entry per object in `objects_`, kept in
    /// strict index lock-step with it (a parallel array rather than an
    /// extra field of TrackedObject, so the public type stays Eigen-free
    /// for callers that only read results).
    std::vector<tracking::Track> kf_state_;
    std::uint64_t              next_id_{1};
};

}  // namespace radarcore::shape
