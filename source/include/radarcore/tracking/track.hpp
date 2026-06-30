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
// tracking/track.hpp — トラック(被追跡物体)とそのライフサイクル
// ==========================================================================
// 1 つの被追跡物体(トラック)と、その状態遷移を定義する。
//
// 【トラックのライフサイクル(状態遷移)】
//   - Tentative(仮)  : 単一(または少数)の検出から初期化された直後の状態。
//                        確定に必要な追加の関連付けを待っている。
//   - Confirmed(確定): 十分な回数関連付けられ、本物の物体として確定した状態。
//   - Coasted(外挿)  : 確定トラックが直近の更新を逃した状態。運動モデルによる
//                        予測のみで追跡を継続し、再関連付けされるか、許容ミス
//                        回数を超えると削除される。
//   状態量は 4 次元ベクトル [x, y, vx, vy](位置と速度)で、永続的な ID を持つ。
//
// 【対応】 TI TIDEP-01034 表2-4 の appStateParams(FREE/DETECT/ACTIVE)。
// ==========================================================================

#pragma once

#include <cstdint>

#include <Eigen/Dense>

namespace radarcore::tracking {

/// Lifecycle state of a track.
///
/// Tentative tracks have just been initialised from a single (or few)
/// detection(s) and are waiting for additional confirmations before being
/// promoted to Confirmed. Coasted tracks are confirmed tracks that have
/// missed one or more recent updates; they are kept alive by their motion
/// model until they either are re-associated to a new detection or
/// exceed the missed-update budget.
enum class TrackState {
    Tentative,
    Confirmed,
    Coasted,
    Deleted,
};

/// One tracked object with a CV (constant-velocity) motion model.
///
/// State vector x = [x, y, vx, vy] (positions in metres, velocities in m/s)
/// Covariance P is 4x4.
struct Track {
    using StateVec = Eigen::Vector4d;
    using StateCov = Eigen::Matrix4d;

    std::uint64_t id{0};
    TrackState    state{TrackState::Tentative};
    double        last_update_time_s{0.0};

    StateVec x{StateVec::Zero()};
    StateCov P{StateCov::Identity()};

    int hits{0};            ///< total number of associations so far
    int misses{0};          ///< consecutive missed frames since last update
    int frames_alive{0};    ///< total frames since spawn

    /// De-aliased radial (Doppler) velocity [m/s], positive = approaching.
    /// Populated only when the tracker has Doppler de-aliasing enabled and
    /// the associated measurement carried a radial velocity (see
    /// TrackerConfig::max_unambiguous_velocity_mps). Unlike the Cartesian
    /// velocity, this is unwrapped past the folding limit using the track's
    /// predicted range-rate as the reference.
    double radial_velocity_mps{0.0};
    bool   has_radial_velocity{false};

    [[nodiscard]] double position_x() const noexcept { return x(0); }
    [[nodiscard]] double position_y() const noexcept { return x(1); }
    [[nodiscard]] double velocity_x() const noexcept { return x(2); }
    [[nodiscard]] double velocity_y() const noexcept { return x(3); }
    [[nodiscard]] double radial_velocity() const noexcept {
        return radial_velocity_mps;
    }
};

}  // namespace radarcore::tracking
