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
#include <cstddef>
#include <vector>

#include <gtest/gtest.h>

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

/// Find the (doppler_bin, range_bin) of the single global maximum in the
/// rx-integrated map.
std::pair<int,int> argmax2(const std::vector<double>& m, int /*ndop*/, int nrng) {
    auto it = std::max_element(m.begin(), m.end());
    const std::size_t flat = static_cast<std::size_t>(it - m.begin());
    return {static_cast<int>(flat / static_cast<std::size_t>(nrng)),
            static_cast<int>(flat % static_cast<std::size_t>(nrng))};
}

}  // namespace

TEST(RangeDoppler, StationaryTargetEnergyAtCorrectRange) {
    FmcwSynthesizer synth;
    auto chirp = make_chirp();
    synth.set_chirp(chirp);
    synth.set_array(UlaConfig{1, 0.5});

    TargetSpec t; t.range_m = 30.0; t.velocity_mps = 0.0; t.rcs_m2 = 1.0;
    auto cube = synth.synthesise(std::span<const TargetSpec>(&t, 1));

    auto rdm   = compute_range_doppler(cube, /*fft_shift=*/true);
    auto map2d = rdm.integrate_rx();
    auto [d, r] = argmax2(map2d, rdm.num_doppler(), rdm.num_range());

    const auto axes = axes_from_chirp(chirp, /*fft_shift=*/true);
    const double observed_range = range_bin_to_meters(r, axes);

    EXPECT_NEAR(observed_range, 30.0, axes.range_bin_spacing_m * 1.5);
    EXPECT_EQ(d, rdm.num_doppler() / 2);
}

TEST(RangeDoppler, MovingTargetShiftsDopplerBin) {
    FmcwSynthesizer synth;
    auto chirp = make_chirp();
    synth.set_chirp(chirp);
    synth.set_array(UlaConfig{1, 0.5});

    TargetSpec t;
    t.range_m      = 30.0;
    t.velocity_mps = 4.0;
    t.rcs_m2       = 1.0;
    auto cube = synth.synthesise(std::span<const TargetSpec>(&t, 1));

    auto rdm   = compute_range_doppler(cube, /*fft_shift=*/true);
    auto map2d = rdm.integrate_rx();
    auto [d, r] = argmax2(map2d, rdm.num_doppler(), rdm.num_range());

    const auto axes = axes_from_chirp(chirp, /*fft_shift=*/true);
    const double v_obs = doppler_bin_to_velocity_mps(d, axes);

    EXPECT_NEAR(v_obs, t.velocity_mps, axes.velocity_resolution_mps * 1.5);
    EXPECT_NEAR(range_bin_to_meters(r, axes), 30.0,
                axes.range_bin_spacing_m * 1.5);
}

TEST(RangeDoppler, RejectsNonPow2Lengths) {
    IqCube cube(1, 30, 60);   // not powers of two
    EXPECT_THROW(compute_range_doppler(cube), std::invalid_argument);
}

TEST(RangeDopplerAxes, DopplerBinMappingIsBijective) {
    auto chirp = make_chirp();
    auto axes  = axes_from_chirp(chirp, /*fft_shift=*/true);

    // After FFT-shift, bin = M/2 maps to v = 0 m/s.
    EXPECT_NEAR(doppler_bin_to_velocity_mps(chirp.num_chirps / 2, axes),
                0.0, 1e-12);

    // Edge bins are at +-max_velocity (one resolution short on the +ve side).
    const double v_min = doppler_bin_to_velocity_mps(0, axes);
    EXPECT_NEAR(v_min, -axes.max_velocity_mps, 1e-9);
}
