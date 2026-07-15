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
#include <algorithm>
#include <cmath>

#include <gtest/gtest.h>

#include "radarcore/core/types.hpp"
#include "radarcore/processing/angle_fft.hpp"
#include "radarcore/processing/range_doppler.hpp"
#include "radarcore/signal/multichannel.hpp"

using namespace radarcore;
using namespace radarcore::signal;
using namespace radarcore::processing;

namespace {

FmcwChirp make_chirp() {
    FmcwChirp c{};
    c.f0_hz          = 77.0e9;
    c.bandwidth_hz   =  1.0e9;
    c.chirp_time_s   = 50e-6;
    c.chirp_period_s = 60e-6;
    c.sample_rate_hz = 10e6;
    c.num_chirps     = 32;
    c.num_samples    = 64;
    return c;
}

/// Locate the (doppler_bin, range_bin) of the strongest cell in the
/// rx-integrated magnitude map.
std::pair<int,int> argmax2(const RangeDopplerMap& rdm) {
    auto m   = rdm.integrate_rx();
    auto it  = std::max_element(m.begin(), m.end());
    const std::size_t flat = static_cast<std::size_t>(it - m.begin());
    return {static_cast<int>(flat / static_cast<std::size_t>(rdm.num_range())),
            static_cast<int>(flat % static_cast<std::size_t>(rdm.num_range()))};
}

double estimate_azimuth(double az_truth) {
    FmcwSynthesizer synth;
    synth.set_chirp(make_chirp());
    UlaConfig ula{8, 0.5};   // 8-rx ULA gives a sharper Angle-FFT
    synth.set_array(ula);

    TargetSpec t;
    t.range_m     = 30.0;
    t.azimuth_rad = az_truth;
    t.rcs_m2      = 1.0;
    auto cube = synth.synthesise(std::span<const TargetSpec>(&t, 1));

    auto rdm = compute_range_doppler(cube, /*fft_shift=*/true);
    auto [d, r] = argmax2(rdm);

    auto spec = angle_fft_at_cell(rdm, ula, r, d, /*n_angle_fft=*/64);
    return peak_azimuth_rad(spec);
}

}  // namespace

TEST(AngleFft, RecoversBoresightTarget) {
    EXPECT_NEAR(estimate_azimuth(0.0), 0.0, 0.06);  // ~3.5 deg
}

TEST(AngleFft, RecoversPositiveAzimuth) {
    EXPECT_NEAR(estimate_azimuth(0.30), 0.30, 0.06);
}

TEST(AngleFft, RecoversNegativeAzimuth) {
    EXPECT_NEAR(estimate_azimuth(-0.20), -0.20, 0.06);
}

TEST(AngleFft, RejectsBadCellIndex) {
    RangeDopplerMap rdm(1, 16, 16);
    UlaConfig ula{4, 0.5};
    EXPECT_THROW(angle_fft_at_cell(rdm, ula, /*range=*/-1, 0),
                 std::invalid_argument);
    EXPECT_THROW(angle_fft_at_cell(rdm, ula, 0, /*doppler=*/100),
                 std::invalid_argument);
}
