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
// tracking/track.hpp — track (tracked object) and its lifecycle
// ==========================================================================
// Defines a single tracked object (track) and its state transitions.
//
// [Track lifecycle (state transitions)]
//   - Tentative        : The state right after initialisation from a single
//                        (or a few) detection(s). Waiting for the additional
//                        associations required for confirmation.
//   - Confirmed        : Associated enough times to be confirmed as a real
//                        object.
//   - Coasted          : A confirmed track that missed its most recent update.
//                        Tracking continues on motion-model prediction alone
//                        until it is re-associated, or is deleted once the
//                        allowed number of misses is exceeded.
//   The state is a 4-dimensional vector [x, y, vx, vy] (position and velocity)
//   and carries a persistent ID.
//
// [Correspondence] appStateParams (FREE/DETECT/ACTIVE) in TI TIDEP-01034
//                  Table 2-4.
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
