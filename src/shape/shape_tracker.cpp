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
// shape/shape_tracker.cpp — time-series tracking of object boxes
// ==========================================================================
// Implementation of shape_tracker.hpp. Associates each frame's OrientedBox
// with an existing object by nearest-neighbour matching on the object centre
// (Hungarian algorithm), and smooths the size and heading angle with an
// exponential moving average. The centre position and velocity are smoothed
// and extrapolated with a constant-velocity Kalman filter.
//
// The Kalman states kf_state_ (x, y) and kf_height_ (z) are kept
// index-for-index in lock-step with objects_ (parallel arrays). Creation,
// deletion, and reordering must always be applied to all of them at once.
// ==========================================================================

#include "radarcore/shape/shape_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "radarcore/tracking/hungarian.hpp"
#include "radarcore/tracking/kalman.hpp"

namespace radarcore::shape {

namespace {

constexpr double kPi = std::numbers::pi_v<double>;

/// Wrap an angle into (-pi, pi].
double wrap_pi(double a) {
    while (a >  kPi) a -= 2.0 * kPi;
    while (a <= -kPi) a += 2.0 * kPi;
    return a;
}

/// Exponential moving average for a plain scalar.
double ema(double prev, double meas, double alpha) {
    return (1.0 - alpha) * prev + alpha * meas;
}

/// EMA for an angle, done via the shortest signed difference so the
/// average behaves correctly across the +-pi wrap-around.
double ema_angle(double prev, double meas, double alpha) {
    const double delta = wrap_pi(meas - prev);
    return wrap_pi(prev + alpha * delta);
}

/// A box has 180-degree heading ambiguity from a single frame. Pick the
/// representation (heading or heading+pi) closest to the existing track,
/// so EMA smoothing does not fight a spurious 180-degree flip.
double disambiguate_heading(double measured, double reference) {
    const double flipped   = wrap_pi(measured + kPi);
    const double d_meas    = std::abs(wrap_pi(measured - reference));
    const double d_flipped = std::abs(wrap_pi(flipped  - reference));
    return (d_flipped < d_meas) ? flipped : measured;
}

}  // namespace

ShapeTracker::ShapeTracker(ShapeTrackerConfig cfg) : cfg_{cfg} {
    motion_.set_config(cfg_.motion);
}

void ShapeTracker::step(std::span<const OrientedBox> boxes, double now) {
    using tracking::KalmanCV;
    using tracking::Track;

    const KalmanCV kf{cfg_.motion.measurement_noise_std,
                      cfg_.motion.process_noise_std};

    // ---- 1. Predict every existing object forward to `now`. -------------
    for (std::size_t i = 0; i < objects_.size(); ++i) {
        TrackedObject& obj = objects_[i];
        Track&         tr  = kf_state_[i];
        const double dt = now - obj.last_update_s;
        if (dt > 0.0) {
            kf.predict(tr, dt);
            kf.predict(kf_height_[i], dt);
        }
        obj.box.cz = kf_height_[i].position_x();
        obj.vz     = kf_height_[i].velocity_x();
        obj.box.cx = tr.position_x();
        obj.box.cy = tr.position_y();
        obj.vx     = tr.velocity_x();
        obj.vy     = tr.velocity_y();
    }

    const std::size_t n_obj = objects_.size();
    const std::size_t n_box = boxes.size();

    // ---- 2. Build the association cost matrix (object x box). -----------
    // Cost = squared centroid distance; gated by a generous radius so a
    // fast object that jumped between frames can still associate.
    const double gate  = 6.0;             // [m]
    const double gate2 = gate * gate;
    const double kBig  = 1e9;

    std::vector<int> assignment;          // assignment[obj] = box index or -1
    if (n_obj > 0 && n_box > 0) {
        // Row-major flat cost matrix: cost[i * n_box + j].
        std::vector<double> cost(n_obj * n_box, kBig);
        for (std::size_t i = 0; i < n_obj; ++i) {
            for (std::size_t j = 0; j < n_box; ++j) {
                const double dx = objects_[i].box.cx - boxes[j].cx;
                const double dy = objects_[i].box.cy - boxes[j].cy;
                const double dz = objects_[i].box.cz - boxes[j].cz;
                const double d2 = dx * dx + dy * dy + dz * dz;
                cost[i * n_box + j] = (d2 <= gate2) ? d2 : kBig;
            }
        }
        assignment = tracking::hungarian_assign(
            cost, static_cast<int>(n_obj), static_cast<int>(n_box));
    } else {
        assignment.assign(n_obj, -1);
    }

    std::vector<bool> box_used(n_box, false);

    // ---- 3. Update associated objects. ----------------------------------
    for (std::size_t i = 0; i < n_obj; ++i) {
        TrackedObject& obj = objects_[i];
        Track&         tr  = kf_state_[i];
        const int j = (i < assignment.size()) ? assignment[i] : -1;

        // Reject a paired-but-gated-out assignment (cost == kBig).
        bool associated = false;
        if (j >= 0 && static_cast<std::size_t>(j) < n_box) {
            const std::size_t jb = static_cast<std::size_t>(j);
            const double dx = obj.box.cx - boxes[jb].cx;
            const double dy = obj.box.cy - boxes[jb].cy;
            const double dz = obj.box.cz - boxes[jb].cz;
            if (dx * dx + dy * dy + dz * dz <= gate2) associated = true;
        }

        if (associated) {
            const OrientedBox& m = boxes[static_cast<std::size_t>(j)];
            box_used[static_cast<std::size_t>(j)] = true;

            // Kalman update on the centroid.
            kf.update(tr, Eigen::Vector2d{m.cx, m.cy}, now);
            kf.update(kf_height_[i], Eigen::Vector2d{m.cz, 0.0}, now);
            obj.box.cz = kf_height_[i].position_x();
            obj.vz     = kf_height_[i].velocity_x();
            obj.box.cx = tr.position_x();
            obj.box.cy = tr.position_y();
            obj.vx     = tr.velocity_x();
            obj.vy     = tr.velocity_y();

            // EMA-smooth size and heading.
            const double a_sz = cfg_.size_smoothing_alpha;
            const double a_hd = cfg_.heading_smoothing_alpha;
            obj.box.width  = ema(obj.box.width,  m.width,  a_sz);
            obj.box.length = ema(obj.box.length, m.length, a_sz);
            obj.box.height = ema(obj.box.height, m.height, a_sz);
            const double meas_hd =
                disambiguate_heading(m.heading_rad, obj.box.heading_rad);
            obj.box.heading_rad =
                ema_angle(obj.box.heading_rad, meas_hd, a_hd);

            obj.box.support_points = m.support_points;
            obj.box.fit_score      = m.fit_score;
            obj.reference_corner   = obj.box.nearest_corner_to_origin();

            obj.hits         += 1;
            obj.misses        = 0;
            obj.last_update_s = now;

            // M-of-N confirmation / recover from coast.
            if (obj.state == ObjectState::Tentative &&
                obj.hits >= cfg_.motion.min_hits_to_confirm) {
                obj.state = ObjectState::Confirmed;
            } else if (obj.state == ObjectState::Coasted) {
                obj.state = ObjectState::Confirmed;
            }
        } else {
            // Missed this frame: coast.
            obj.misses += 1;
            if (obj.state == ObjectState::Confirmed) {
                obj.state = ObjectState::Coasted;
            }
            obj.last_update_s = now;
        }
    }

    // ---- 4. Spawn new tentative objects for unassociated boxes. ---------
    for (std::size_t j = 0; j < n_box; ++j) {
        if (box_used[j]) continue;

        // Spawn suppression: skip a box that sits on top of an existing
        // (non-tentative) object — likely a duplicate detection.
        bool suppressed = false;
        if (cfg_.motion.spawn_min_distance_m > 0.0) {
            const double r2 = cfg_.motion.spawn_min_distance_m *
                              cfg_.motion.spawn_min_distance_m;
            for (const auto& obj : objects_) {
                if (obj.state == ObjectState::Tentative) continue;
                const double dx = obj.box.cx - boxes[j].cx;
                const double dy = obj.box.cy - boxes[j].cy;
                const double dz = obj.box.cz - boxes[j].cz;
                if (dx * dx + dy * dy + dz * dz < r2) { suppressed = true; break; }
            }
        }
        if (suppressed) continue;

        TrackedObject obj;
        obj.id               = next_id_++;
        obj.state            = ObjectState::Tentative;
        obj.box              = boxes[j];
        obj.hits             = 1;
        obj.misses           = 0;
        obj.last_update_s    = now;
        obj.reference_corner = obj.box.nearest_corner_to_origin();

        Track tr;
        kf.init_track(tr, Eigen::Vector2d{boxes[j].cx, boxes[j].cy}, now);
        obj.vx = tr.velocity_x();
        obj.vy = tr.velocity_y();

        Track height;
        kf.init_track(height, Eigen::Vector2d{boxes[j].cz, 0.0}, now);

        // Push object and its Kalman states together to keep lock-step.
        objects_.push_back(obj);
        kf_state_.push_back(tr);
        kf_height_.push_back(height);
    }

    // ---- 5. Prune stale objects. ----------------------------------------
    // Compact all parallel arrays in place at identical indices.
    const int budget = cfg_.motion.max_misses_before_delete;
    std::size_t w = 0;
    for (std::size_t r = 0; r < objects_.size(); ++r) {
        if (objects_[r].misses <= budget) {
            if (w != r) {
                objects_[w]  = objects_[r];
                kf_state_[w] = kf_state_[r];
                kf_height_[w] = kf_height_[r];
            }
            ++w;
        }
    }
    objects_.resize(w);
    kf_state_.resize(w);
    kf_height_.resize(w);
}

std::vector<TrackedObject> ShapeTracker::confirmed_objects() const {
    std::vector<TrackedObject> out;
    for (const auto& obj : objects_) {
        if (obj.state == ObjectState::Confirmed ||
            obj.state == ObjectState::Coasted) {
            out.push_back(obj);
        }
    }
    return out;
}

}  // namespace radarcore::shape
