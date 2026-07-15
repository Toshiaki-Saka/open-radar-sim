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
// tracking/tracker.cpp — multi-target tracker implementation
// ==========================================================================
// Implementation of tracking/tracker.hpp. Implements the single-frame pipeline:
// predict -> gating -> assignment -> update -> maintenance (confirmation,
// coasting, deletion, spawn suppression).
// ==========================================================================

#include "radarcore/tracking/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "radarcore/signal/doppler_ambiguity.hpp"
#include "radarcore/tracking/hungarian.hpp"

namespace radarcore::tracking {

namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();
}

void Tracker::step(std::span<const Measurement> measurements, double now) {
    predict(now);
    auto unassigned = associate_and_update(measurements, now);
    spawn_new_tracks(measurements, unassigned, now);
    prune();
}

void Tracker::predict(double now) {
    if (!has_last_time_) {
        has_last_time_ = true;
        last_time_s_   = now;
        return;
    }
    const double dt = now - last_time_s_;
    last_time_s_ = now;
    for (auto& t : tracks_) {
        if (t.state == TrackState::Deleted) continue;
        kf_.predict(t, dt);
        ++t.frames_alive;
    }
}

std::vector<int>
Tracker::associate_and_update(std::span<const Measurement> measurements,
                              double now) {
    const int n_tracks  = static_cast<int>(tracks_.size());
    const int n_meas    = static_cast<int>(measurements.size());

    if (n_tracks == 0) {
        std::vector<int> all(static_cast<std::size_t>(n_meas));
        for (int i = 0; i < n_meas; ++i) all[static_cast<std::size_t>(i)] = i;
        return all;
    }
    if (n_meas == 0) {
        // All tracks miss this frame.
        for (auto& t : tracks_) {
            if (t.state == TrackState::Deleted) continue;
            ++t.misses;
        }
        return {};
    }

    // Build cost matrix: rows = tracks, cols = measurements.
    // Cost = Mahalanobis^2; +inf if outside the gate or for deleted tracks.
    std::vector<double> cost(static_cast<std::size_t>(n_tracks)
                           * static_cast<std::size_t>(n_meas), kInf);
    for (int i = 0; i < n_tracks; ++i) {
        if (tracks_[static_cast<std::size_t>(i)].state == TrackState::Deleted) continue;
        for (int j = 0; j < n_meas; ++j) {
            Eigen::Vector2d z(measurements[static_cast<std::size_t>(j)].x_m,
                              measurements[static_cast<std::size_t>(j)].y_m);
            const double d2 = kf_.mahalanobis_sq(
                tracks_[static_cast<std::size_t>(i)], z);
            if (d2 <= cfg_.gate_chi2) {
                cost[static_cast<std::size_t>(i) * static_cast<std::size_t>(n_meas)
                   + static_cast<std::size_t>(j)] = d2;
            }
        }
    }

    auto assignment = hungarian_assign(cost, n_tracks, n_meas);

    std::vector<char> meas_used(static_cast<std::size_t>(n_meas), 0);
    for (int i = 0; i < n_tracks; ++i) {
        auto& tr = tracks_[static_cast<std::size_t>(i)];
        if (tr.state == TrackState::Deleted) continue;

        const int j = assignment[static_cast<std::size_t>(i)];
        if (j < 0) {
            ++tr.misses;
            continue;
        }
        // Hungarian may pair a track to a measurement at infinite cost
        // when no valid alternative exists; reject those.
        const double c = cost[static_cast<std::size_t>(i)
                            * static_cast<std::size_t>(n_meas)
                            + static_cast<std::size_t>(j)];
        if (c >= kInf) {
            ++tr.misses;
            continue;
        }
        const auto& m = measurements[static_cast<std::size_t>(j)];
        Eigen::Vector2d z(m.x_m, m.y_m);
        kf_.update(tr, z, now);
        meas_used[static_cast<std::size_t>(j)] = 1;

        // Doppler de-aliasing (range-rate consistency). The Cartesian state
        // tracks the *unambiguous* motion (position differences never fold),
        // so the track's predicted range-rate is a reliable reference for
        // unwrapping the folded radial velocity reported by the Doppler FFT.
        if (cfg_.max_unambiguous_velocity_mps > 0.0 && m.has_radial_velocity) {
            const double px = tr.position_x();
            const double py = tr.position_y();
            const double r  = std::hypot(px, py);
            if (r > 1e-6) {
                // Range-rate dR/dt = (r . v) / |r|; approaching (R shrinking)
                // is a positive Doppler, hence the sign flip.
                const double range_rate =
                    (px * tr.velocity_x() + py * tr.velocity_y()) / r;
                const double predicted_doppler = -range_rate;
                tr.radial_velocity_mps = signal::dealias_velocity(
                    m.radial_velocity_mps, predicted_doppler,
                    cfg_.max_unambiguous_velocity_mps);
                tr.has_radial_velocity = true;
            }
        }
    }

    std::vector<int> unassigned;
    unassigned.reserve(static_cast<std::size_t>(n_meas));
    for (int j = 0; j < n_meas; ++j) {
        if (!meas_used[static_cast<std::size_t>(j)]) unassigned.push_back(j);
    }
    return unassigned;
}

void Tracker::spawn_new_tracks(std::span<const Measurement> measurements,
                               std::span<const int> unassigned_idx,
                               double now) {
    for (int j : unassigned_idx) {
        if (j < 0 || j >= static_cast<int>(measurements.size())) continue;
        const auto& m = measurements[static_cast<std::size_t>(j)];

        // Spawn suppression: skip the measurement if there is already a
        // track close enough that it almost certainly comes from the same
        // physical object. This includes:
        //   - Confirmed/Coasted tracks that just failed to gate this
        //     frame (e.g. the sidelobe-driven measurement landed too far
        //     for the gate but not far enough to be a new object), and
        //   - Tentative tracks already spawned within this frame, which
        //     prevents the very first frame from registering one track
        //     per CFAR sidelobe of a single strong target.
        if (cfg_.spawn_min_distance_m > 0.0) {
            const double r2 = cfg_.spawn_min_distance_m
                            * cfg_.spawn_min_distance_m;
            bool too_close = false;
            for (const auto& t : tracks_) {
                if (t.state == TrackState::Deleted) continue;
                const double dx = t.position_x() - m.x_m;
                const double dy = t.position_y() - m.y_m;
                if (dx*dx + dy*dy < r2) { too_close = true; break; }
            }
            if (too_close) continue;
        }

        Track t;
        t.id = next_id_++;
        t.state = TrackState::Tentative;
        kf_.init_track(t, Eigen::Vector2d(m.x_m, m.y_m), now);
        t.frames_alive = 1;
        tracks_.push_back(std::move(t));
    }
}

void Tracker::prune() {
    for (auto& t : tracks_) {
        if (t.state == TrackState::Deleted) continue;

        // Promote from Tentative to Confirmed via M-of-N rule.
        if (t.state == TrackState::Tentative) {
            if (t.hits >= cfg_.min_hits_to_confirm) {
                t.state = TrackState::Confirmed;
            } else if (t.frames_alive >= cfg_.n_window_for_confirm) {
                t.state = TrackState::Deleted;
            }
        }
        // Mark Confirmed tracks as Coasted on a missed update; delete them
        // once they have coasted for too long.
        if (t.state == TrackState::Confirmed && t.misses > 0) {
            t.state = TrackState::Coasted;
        }
        if (t.state == TrackState::Coasted) {
            if (t.misses == 0) {
                t.state = TrackState::Confirmed;
            } else if (t.misses >= cfg_.max_misses_before_delete) {
                t.state = TrackState::Deleted;
            }
        }
    }
    // Remove deleted tracks to keep the vector small.
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                                  [](const Track& t){
                                      return t.state == TrackState::Deleted;
                                  }),
                  tracks_.end());
}

std::vector<Track> Tracker::confirmed_tracks() const {
    std::vector<Track> out;
    out.reserve(tracks_.size());
    for (const auto& t : tracks_) {
        if (t.state == TrackState::Confirmed || t.state == TrackState::Coasted) {
            out.push_back(t);
        }
    }
    return out;
}

}  // namespace radarcore::tracking
