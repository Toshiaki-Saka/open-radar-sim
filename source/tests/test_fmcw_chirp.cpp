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

#include "radarcore/signal/fmcw_chirp.hpp"

using radarcore::kSpeedOfLight;
using radarcore::signal::FmcwChirp;

namespace {

FmcwChirp make_typical() {
    FmcwChirp c{};
    c.f0_hz          = 77.0e9;
    c.bandwidth_hz   =  1.0e9;     // 1 GHz
    c.chirp_time_s   = 50e-6;      // 50 us
    c.chirp_period_s = 60e-6;
    c.sample_rate_hz = 10e6;       // 10 MHz IF
    c.num_chirps     = 128;
    c.num_samples    = 256;
    return c;
}

}  // namespace

TEST(FmcwChirp, RangeResolutionMatchesTextbook) {
    const auto c = make_typical();
    // Δr = c / (2 * BW) ~ 0.15 m for BW = 1 GHz, using the IUPAC speed of light.
    EXPECT_NEAR(c.range_resolution_m(), kSpeedOfLight / (2.0 * 1.0e9), 1e-12);
    EXPECT_NEAR(c.range_resolution_m(), 0.15, 1e-3);
}

TEST(FmcwChirp, MaxRangeFromIfBandwidth) {
    const auto c = make_typical();
    // R_max = (fs/2) * c / (2 * slope), the IF Nyquist limit.
    const double expected = 0.5 * 10e6 * kSpeedOfLight
                          / (2.0 * (1.0e9 / 50e-6));
    EXPECT_NEAR(c.max_range_m(), expected, 1e-9);
    EXPECT_NEAR(c.max_range_m(), 37.5, 0.1);
}

TEST(FmcwChirp, WavelengthMatches77GHz) {
    const auto c = make_typical();
    // f_center = 77.5 GHz, lambda = c / f_center ~ 3.868 mm
    EXPECT_NEAR(c.wavelength_m(),
                kSpeedOfLight / 77.5e9, 1e-12);
}

TEST(FmcwChirp, VelocityResolutionShrinksWithMoreChirps) {
    auto c1 = make_typical();
    auto c2 = c1;
    c2.num_chirps *= 2;
    EXPECT_GT(c1.velocity_resolution_mps(),
              c2.velocity_resolution_mps());
}

TEST(FmcwChirp, MaxVelocityIndependentOfNumChirps) {
    auto c1 = make_typical();
    auto c2 = c1;
    c2.num_chirps *= 2;
    EXPECT_DOUBLE_EQ(c1.max_velocity_mps(),
                     c2.max_velocity_mps());
}
