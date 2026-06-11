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
#include <vector>

#include <gtest/gtest.h>

#include "radarcore/processing/cfar.hpp"

using namespace radarcore::processing;

TEST(CaCfar2d, EmptyOnFlatNoise) {
    constexpr int D = 32, R = 64;
    std::vector<double> map(D * R, 1.0);  // perfectly flat
    auto dets = ca_cfar_2d(map, D, R, CfarConfig{});
    EXPECT_TRUE(dets.empty());
}

TEST(CaCfar2d, DetectsSingleStrongSpike) {
    constexpr int D = 32, R = 64;
    std::vector<double> map(D * R, 1.0);

    // Place a strong target well inside the boundaries.
    constexpr int td = 10, tr = 30;
    map[static_cast<std::size_t>(td) * R + tr] = 100.0;

    CfarConfig cfg;
    cfg.train_doppler = 4;
    cfg.train_range   = 8;
    cfg.guard_doppler = 2;
    cfg.guard_range   = 4;
    cfg.threshold_factor = 5.0;

    auto dets = ca_cfar_2d(map, D, R, cfg);
    ASSERT_FALSE(dets.empty());

    bool found = false;
    for (const auto& det : dets) {
        if (det.doppler_bin == td && det.range_bin == tr) {
            found = true;
            EXPECT_GT(det.snr_linear, 5.0);
        }
    }
    EXPECT_TRUE(found);
}

TEST(CaCfar2d, IgnoresWeakSpikeBelowThreshold) {
    constexpr int D = 32, R = 64;
    std::vector<double> map(D * R, 1.0);
    map[static_cast<std::size_t>(10) * R + 30] = 1.5;  // only 1.5x noise

    CfarConfig cfg;
    cfg.threshold_factor = 5.0;
    auto dets = ca_cfar_2d(map, D, R, cfg);
    EXPECT_TRUE(dets.empty());
}

TEST(CaCfar2d, RejectsSizeMismatch) {
    std::vector<double> map(10, 0.0);
    EXPECT_THROW(ca_cfar_2d(map, 5, 5, CfarConfig{}),
                 std::invalid_argument);
}

TEST(CaCfar2d, RejectsBadConfig) {
    std::vector<double> map(64, 1.0);
    CfarConfig bad;
    bad.train_doppler = 0;
    EXPECT_THROW(ca_cfar_2d(map, 8, 8, bad), std::invalid_argument);
}
