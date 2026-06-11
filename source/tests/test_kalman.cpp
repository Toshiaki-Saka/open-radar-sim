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
#include <gtest/gtest.h>

#include "radarcore/tracking/kalman.hpp"

using namespace radarcore::tracking;

TEST(KalmanCV, InitTrackPlacesPositionAtMeasurement) {
    KalmanCV kf(0.5, 1.0);
    Track t;
    kf.init_track(t, Eigen::Vector2d(10.0, -3.0), /*t0=*/1.0);
    EXPECT_DOUBLE_EQ(t.x(0), 10.0);
    EXPECT_DOUBLE_EQ(t.x(1), -3.0);
    EXPECT_DOUBLE_EQ(t.last_update_time_s, 1.0);
    EXPECT_EQ(t.hits, 1);
}

TEST(KalmanCV, PredictAdvancesPositionByVelocity) {
    KalmanCV kf;
    Track t;
    kf.init_track(t, Eigen::Vector2d(0.0, 0.0), 0.0);
    t.x(2) = 5.0;     // vx = 5 m/s
    t.x(3) = 0.0;
    kf.predict(t, /*dt=*/0.5);
    EXPECT_NEAR(t.x(0), 2.5, 1e-12);
    EXPECT_NEAR(t.x(1), 0.0, 1e-12);
}

TEST(KalmanCV, UpdatePullsStateTowardMeasurement) {
    KalmanCV kf(0.1, 1.0);     // small measurement noise
    Track t;
    kf.init_track(t, Eigen::Vector2d(0.0, 0.0), 0.0);
    t.x(2) = 0.0;
    t.x(3) = 0.0;
    kf.predict(t, 1.0);
    kf.update (t, Eigen::Vector2d(1.0, 1.0), 1.0);

    // After observing a non-zero position, the state should move toward it.
    EXPECT_GT(t.x(0), 0.5);
    EXPECT_GT(t.x(1), 0.5);
    EXPECT_LE(t.x(0), 1.0);
    EXPECT_LE(t.x(1), 1.0);
}

TEST(KalmanCV, MahalanobisIsSmallForExpectedMeasurement) {
    KalmanCV kf;
    Track t;
    kf.init_track(t, Eigen::Vector2d(10.0, 0.0), 0.0);
    const double d_close = kf.mahalanobis_sq(t, Eigen::Vector2d(10.0, 0.0));
    const double d_far   = kf.mahalanobis_sq(t, Eigen::Vector2d(50.0, 0.0));
    EXPECT_LT(d_close, d_far);
}

TEST(KalmanCV, ConvergesUnderNoiselessTrack) {
    // Drive the filter with the truth of a constant-velocity object.
    KalmanCV kf(0.1, 1.0);
    Track t;
    kf.init_track(t, Eigen::Vector2d(0.0, 0.0), 0.0);

    constexpr double dt = 0.05;
    constexpr double vx_true = 5.0;
    constexpr double vy_true = 1.0;

    for (int k = 1; k <= 60; ++k) {
        kf.predict(t, dt);
        const double tk = k * dt;
        kf.update(t, Eigen::Vector2d(vx_true * tk, vy_true * tk), tk);
    }
    EXPECT_NEAR(t.x(2), vx_true, 0.5);
    EXPECT_NEAR(t.x(3), vy_true, 0.5);
}
