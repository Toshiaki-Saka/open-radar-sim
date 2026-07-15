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
// tracking/tracker.hpp — multi-target tracker (orchestration layer)
// ==========================================================================
// Tracker: the orchestration class that takes detections from the processing
// stage as input and tracks multiple objects over time.
//
// [Input/output]
//   Input  : a set of detections (Measurement) in Cartesian coordinates
//            [x, y].
//   Output : a set of confirmed tracks with a persistent ID and a
//            4-dimensional state [x, y, vx, vy].
//
// [Internal responsibilities]
//   - Prediction  : advance each track's KalmanCV by one step.
//   - Association : build a cost matrix via gating and assign with
//                   hungarian_assign.
//   - Update      : Kalman update with the assigned detection.
//   - Maintenance : confirm tentative tracks with the M-of-N rule, Coast
//                   confirmed tracks for a configured number of frames, and
//                   suppress spawning new tracks from detections too close to
//                   an existing track (absorbing duplicate tracks caused by
//                   CFAR sidelobes).
//
// [Correspondence] The whole group tracker in TI TIDEP-01034 Figure 2-7
//                  (Prediction / Association / Allocation / Updating /
//                  Maintenance).
// ==========================================================================

#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "radarcore/tracking/kalman.hpp"
#include "radarcore/tracking/track.hpp"

namespace radarcore::tracking {

/// One Cartesian measurement entering the tracker, in metres.
struct Measurement {
    double x_m{};
    double y_m{};

    /// Folded (aliased) radial velocity from the Doppler FFT [m/s],
    /// positive = approaching. Only consulted when `has_radial_velocity`
    /// is true and the tracker has de-aliasing enabled
    /// (TrackerConfig::max_unambiguous_velocity_mps > 0).
    double radial_velocity_mps{0.0};
    bool   has_radial_velocity{false};
};

/// Tunables for the GNN tracker.
struct TrackerConfig {
    double measurement_noise_std{0.5};   ///< [m]
    double process_noise_std{1.0};       ///< [m/s^2]

    /// Mahalanobis^2 gate. Detections farther than this from a predicted
    /// track are forbidden from associating to it. The chi-squared
    /// distribution with 2 d.o.f. has 99% mass below ~9.21.
    double gate_chi2{9.21};

    /// Spawn-suppression radius in metres. After GNN association, an
    /// unassigned measurement that lies within this radius of any existing
    /// (non-Tentative) track is discarded instead of spawning a new track.
    /// Set to 0 to disable spawn suppression.
    double spawn_min_distance_m{1.5};

    /// M-of-N rule for confirmation: a tentative track becomes confirmed
    /// once it has at least `min_hits_to_confirm` hits within its first
    /// `n_window_for_confirm` frames.
    int    min_hits_to_confirm{3};
    int    n_window_for_confirm{5};

    /// Coast budget: a confirmed track survives this many consecutive
    /// missed updates before it is deleted.
    int    max_misses_before_delete{5};

    /// One-sided maximum unambiguous radial speed [m/s], typically
    /// FmcwChirp::max_velocity_mps(). When > 0 and a measurement carries a
    /// radial velocity, the tracker resolves Doppler folding by matching the
    /// (folded) measured velocity against each track's predicted range-rate
    /// — which is derived from the unambiguous position history and so does
    /// not fold. Set to 0 to disable Doppler de-aliasing (the default).
    double max_unambiguous_velocity_mps{0.0};
};

/// Multi-target tracker using a Kalman CV motion model and Hungarian-based
/// global nearest neighbour data association.
///
/// Workflow per frame:
///
///     tracker.predict(now);                        // advance all tracks
///     tracker.associate_and_update(measurements);  // GNN + Kalman update
///     tracker.spawn_new_tracks(unassigned);        // creates Tentative tracks
///     tracker.prune();                             // delete stale tracks
///
/// `step()` runs all four stages in order; use the lower-level entry
/// points if you need to introspect intermediate state (e.g. for tests
/// or visualisation).
class Tracker {
public:
    Tracker() = default;
    explicit Tracker(TrackerConfig cfg)
        : cfg_{cfg}, kf_{cfg.measurement_noise_std, cfg.process_noise_std} {}

    void set_config(TrackerConfig cfg) {
        cfg_ = cfg;
        kf_  = KalmanCV(cfg.measurement_noise_std, cfg.process_noise_std);
    }
    [[nodiscard]] const TrackerConfig& config() const noexcept { return cfg_; }

    /// One-shot interface: predict, associate, spawn, prune.
    void step(std::span<const Measurement> measurements, double now);

    // ------------------------------------------------------------------
    // Lower-level steps, exposed for tests and instrumentation.
    // ------------------------------------------------------------------
    void predict(double now);
    /// Returns the indices of measurements that did NOT associate to any
    /// track (these are candidates for spawning new tracks).
    [[nodiscard]] std::vector<int>
    associate_and_update(std::span<const Measurement> measurements, double now);
    void spawn_new_tracks(std::span<const Measurement> measurements,
                          std::span<const int> unassigned_idx, double now);
    void prune();

    [[nodiscard]] std::span<const Track> tracks() const noexcept { return tracks_; }
    [[nodiscard]] std::vector<Track>     confirmed_tracks() const;

private:
    TrackerConfig cfg_{};
    KalmanCV      kf_{cfg_.measurement_noise_std, cfg_.process_noise_std};
    std::vector<Track> tracks_;
    std::uint64_t      next_id_{1};
    double             last_time_s_{0.0};
    bool               has_last_time_{false};
};

}  // namespace radarcore::tracking
