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
#include <random>

#include <gtest/gtest.h>

#include "radarcore/signal/doppler_ambiguity.hpp"
#include "radarcore/tracking/tracker.hpp"

using namespace radarcore::tracking;

namespace {

TrackerConfig default_cfg() {
    TrackerConfig c;
    c.measurement_noise_std    = 0.5;
    c.process_noise_std        = 1.0;
    c.gate_chi2                = 9.21;
    c.min_hits_to_confirm      = 3;
    c.n_window_for_confirm     = 5;
    c.max_misses_before_delete = 3;
    return c;
}

}  // namespace

TEST(Tracker, SingleTargetBecomesConfirmed) {
    Tracker tr(default_cfg());

    constexpr double dt = 0.05;
    constexpr double vx = 5.0;
    constexpr double vy = 1.0;

    for (int k = 0; k < 10; ++k) {
        const double t = k * dt;
        Measurement m{vx * t, vy * t};
        tr.step(std::span<const Measurement>(&m, 1), t);
    }

    auto confirmed = tr.confirmed_tracks();
    ASSERT_EQ(confirmed.size(), 1u);
    EXPECT_NEAR(confirmed[0].velocity_x(), vx, 0.5);
    EXPECT_NEAR(confirmed[0].velocity_y(), vy, 0.5);
}

TEST(Tracker, NoMeasurementsLeaveTracksEmpty) {
    Tracker tr(default_cfg());
    tr.step({}, 0.0);
    tr.step({}, 0.05);
    EXPECT_TRUE(tr.confirmed_tracks().empty());
}

TEST(Tracker, TwoTargetsAssociateCorrectly) {
    // Two well-separated targets moving in different directions; the GNN
    // step must keep them distinct.
    Tracker tr(default_cfg());

    constexpr double dt = 0.05;
    for (int k = 0; k < 10; ++k) {
        const double t = k * dt;
        std::vector<Measurement> ms = {
            { 10.0 + 5.0 * t,  0.0 },     // target A
            { -5.0 - 3.0 * t,  2.0 },     // target B
        };
        tr.step(ms, t);
    }
    auto cs = tr.confirmed_tracks();
    EXPECT_EQ(cs.size(), 2u);

    // Find the two ids and check their positions are on the right sides.
    bool found_a = false;
    bool found_b = false;
    for (const auto& t : cs) {
        if (t.position_x() > 0.0) found_a = true;
        if (t.position_x() < 0.0) found_b = true;
    }
    EXPECT_TRUE(found_a);
    EXPECT_TRUE(found_b);
}

TEST(Tracker, CoastsThenDeletesAfterMissBudget) {
    auto cfg = default_cfg();
    cfg.max_misses_before_delete = 3;
    Tracker tr(cfg);

    // Confirm a track first.
    constexpr double dt = 0.05;
    for (int k = 0; k < 5; ++k) {
        const double t = k * dt;
        Measurement m{1.0 * t, 0.0};
        tr.step(std::span<const Measurement>(&m, 1), t);
    }
    EXPECT_EQ(tr.confirmed_tracks().size(), 1u);

    // Now feed empty frames; the track should coast then be deleted.
    for (int k = 5; k < 5 + 3; ++k) {
        tr.step({}, k * dt);
    }
    // After max_misses_before_delete missed frames, the track is gone.
    EXPECT_TRUE(tr.confirmed_tracks().empty());
}

TEST(Tracker, NoisyMeasurementsStillTrackTrueVelocity) {
    auto cfg = default_cfg();
    cfg.measurement_noise_std = 0.5;
    Tracker tr(cfg);

    std::mt19937_64 rng(42);
    std::normal_distribution<double> noise(0.0, 0.3);

    constexpr double dt = 0.05;
    constexpr double vx_true = 8.0;
    for (int k = 0; k < 30; ++k) {
        const double t = k * dt;
        Measurement m{vx_true * t + noise(rng), 0.0 + noise(rng)};
        tr.step(std::span<const Measurement>(&m, 1), t);
    }
    auto cs = tr.confirmed_tracks();
    ASSERT_EQ(cs.size(), 1u);
    EXPECT_NEAR(cs[0].velocity_x(), vx_true, 1.0);
}

TEST(Tracker, SpawnSuppressionKeepsSidelobesOut) {
    // A real target at (10, 0) plus a sidelobe-like ghost at (10.5, 0)
    // arriving in tandem every frame. The tracker should converge on a
    // single confirmed track, not two.
    auto cfg = default_cfg();
    cfg.spawn_min_distance_m = 2.0;
    Tracker tr(cfg);

    constexpr double dt = 0.05;
    for (int k = 0; k < 12; ++k) {
        const double t  = k * dt;
        const double x  = 10.0 + 1.0 * t;
        std::vector<Measurement> ms = {
            {x,        0.0},     // real target
            {x + 0.5,  0.0},     // sidelobe ghost in the same range cell
        };
        tr.step(ms, t);
    }
    EXPECT_EQ(tr.confirmed_tracks().size(), 1u);
}

TEST(Tracker, DopplerFoldingResolvedByRangeRate) {
    // A target recedes along +x at 25 m/s. Its true radial velocity is
    // -25 m/s (receding => negative Doppler with "approaching positive"
    // convention), which exceeds the ±16 m/s unambiguous limit and folds to
    // +7 m/s — i.e. it would look like a slow approaching target. The tracker
    // must recover -25 m/s from the (unambiguous) position-derived range-rate.
    constexpr double v_max   = 16.0;
    constexpr double vx_true = 25.0;   // recession speed along +x
    const double folded = radarcore::signal::fold_velocity(-vx_true, v_max);
    ASSERT_NEAR(folded, 7.0, 1e-9);    // sanity: the aliased measurement

    auto cfg = default_cfg();
    cfg.max_unambiguous_velocity_mps = v_max;
    Tracker tr(cfg);

    constexpr double dt = 0.05;
    constexpr double x0 = 12.0;
    for (int k = 0; k < 25; ++k) {
        const double t = k * dt;
        Measurement m{x0 + vx_true * t, 0.0, folded, /*has_radial=*/true};
        tr.step(std::span<const Measurement>(&m, 1), t);
    }

    auto cs = tr.confirmed_tracks();
    ASSERT_EQ(cs.size(), 1u);
    EXPECT_NEAR(cs[0].velocity_x(), vx_true, 1.0);
    EXPECT_TRUE(cs[0].has_radial_velocity);
    // De-aliased radial velocity snaps back to the true -25 m/s.
    EXPECT_NEAR(cs[0].radial_velocity(), -vx_true, 1e-6);
}

TEST(Tracker, DopplerDealiasingDisabledByDefault) {
    // With max_unambiguous_velocity_mps left at 0, the tracker ignores the
    // radial-velocity field entirely.
    Tracker tr(default_cfg());
    constexpr double dt = 0.05;
    for (int k = 0; k < 10; ++k) {
        const double t = k * dt;
        Measurement m{5.0 * t, 0.0, /*radial=*/7.0, /*has_radial=*/true};
        tr.step(std::span<const Measurement>(&m, 1), t);
    }
    auto cs = tr.confirmed_tracks();
    ASSERT_EQ(cs.size(), 1u);
    EXPECT_FALSE(cs[0].has_radial_velocity);
}
