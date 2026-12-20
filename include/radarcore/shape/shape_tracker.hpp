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
// shape/shape_tracker.hpp — time-series tracking of object boxes
// ==========================================================================
// Tracks the OrientedBox (object box) extracted per frame over time.
// Gives each object a persistent ID and keeps its centre position,
// velocity, size and heading angle smooth. This is the stage that produces
// output equivalent to the "VCAN Tracks (ID / Size / Head / Ref.P / Pos)"
// shown by a real device GUI.
//
// [Design]
//   - Motion tracking of the object centre (cx, cy) directly reuses the
//     existing tracking::Tracker (constant-velocity Kalman + Hungarian-
//     method GNN). This lets shape tracking share the same association,
//     confirmation and extrapolation logic that is proven in point-cloud
//     tracking.
//   - Height is tracked by a second constant-velocity filter on cz. With
//     equal, independent noise per axis this is identical to one filter
//     with the 6-dimensional state [x, y, z, vx, vy, vz]. 2D boxes have
//     cz = 0 and are unaffected.
//   - Because size (W, L) and heading angle have no motion model, each
//     frame's L-shape fit result is smoothed with an exponential moving
//     average (EMA). Because the radar L-shape fit varies somewhat between
//     frames, emitting the raw values as-is makes the box flicker. The EMA
//     suppresses this flicker.
//   - Because the heading angle crosses +/-180 degrees, angular
//     interpolation is used instead of a simple average.
//
// [Correspondence between the output TrackedObject and the real device GUI]
//   id               <-> ID
//   box.width/length <-> Size W / L
//   box.heading_rad  <-> Head
//   reference_corner <-> Ref.P (the corner nearest the origin)
//   box.cx/cy        <-> C.Pos (centre position)
//   ref_corner coords <-> R.Pos (reference point position)
//
// [Position in the radar processing pipeline]
//   point cloud -> extract_objects -> list of OrientedBox
//   -> ShapeTracker (this file) -> time series of TrackedObject.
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

    double vz{};          ///< vertical velocity [m/s]; 0 for 2D input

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
    std::vector<tracking::Track> kf_height_;  ///< same lock-step, (cz, unused)
    std::uint64_t              next_id_{1};
};

}  // namespace radarcore::shape
