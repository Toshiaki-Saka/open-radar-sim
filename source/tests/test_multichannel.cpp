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
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "radarcore/core/types.hpp"
#include "radarcore/signal/multichannel.hpp"

using namespace radarcore;
using namespace radarcore::signal;

namespace {

FmcwChirp make_chirp() {
    FmcwChirp c{};
    c.f0_hz          = 77.0e9;
    c.bandwidth_hz   =  1.0e9;
    c.chirp_time_s   = 50e-6;
    c.chirp_period_s = 60e-6;
    c.sample_rate_hz = 10e6;
    c.num_chirps     = 16;
    c.num_samples    = 64;
    return c;
}

}  // namespace

TEST(IqCube, ZeroInitialised) {
    IqCube cube(4, 16, 64);
    EXPECT_EQ(cube.num_rx(), 4);
    EXPECT_EQ(cube.num_chirps(), 16);
    EXPECT_EQ(cube.num_samples(), 64);
    for (const auto& v : cube.data()) {
        EXPECT_DOUBLE_EQ(v.real(), 0.0);
        EXPECT_DOUBLE_EQ(v.imag(), 0.0);
    }
}

TEST(FmcwSynthesizer, SingleStaticTargetRangePhaseRamp) {
    // A target at range R with v=0 should produce a phase ramp along the
    // sample axis with frequency f_beat = 2 * slope * R / c.
    FmcwSynthesizer synth;
    synth.set_chirp(make_chirp());
    UlaConfig ula{1, 0.5};   // single rx so array term vanishes
    synth.set_array(ula);

    TargetSpec t;
    t.range_m      = 30.0;
    t.velocity_mps = 0.0;
    t.azimuth_rad  = 0.0;
    t.rcs_m2       = 1.0;

    auto cube = synth.synthesise(std::span<const TargetSpec>(&t, 1));

    // Compare the per-sample phase increment to the predicted f_beat.
    const auto& chirp = synth.chirp();
    const double f_beat_expected = 2.0 * chirp.slope_hz_per_s() * t.range_m
                                 / kSpeedOfLight;
    const double dphi_expected   = kTwoPi * f_beat_expected / chirp.sample_rate_hz;

    const auto& s0 = cube.at(0, 0, 10);
    const auto& s1 = cube.at(0, 0, 11);
    const double dphi = std::arg(s1 / s0);
    EXPECT_NEAR(dphi, dphi_expected, 1e-9);
}

TEST(FmcwSynthesizer, DopplerPhaseAcrossChirps) {
    FmcwSynthesizer synth;
    synth.set_chirp(make_chirp());
    UlaConfig ula{1, 0.5};
    synth.set_array(ula);

    TargetSpec t;
    t.range_m      = 25.0;
    t.velocity_mps = 5.0;       // closing
    t.rcs_m2       = 1.0;

    auto cube = synth.synthesise(std::span<const TargetSpec>(&t, 1));

    // Phase advance from one chirp to the next at a fixed sample index.
    const auto& chirp = synth.chirp();
    const double dphi_expected = kTwoPi * 2.0 * t.velocity_mps
                              / chirp.wavelength_m() * chirp.chirp_period_s;
    const auto& s_m0 = cube.at(0, 0, 10);
    const auto& s_m1 = cube.at(0, 1, 10);
    const double dphi = std::arg(s_m1 / s_m0);
    EXPECT_NEAR(dphi, dphi_expected, 1e-9);
}

TEST(FmcwSynthesizer, AzimuthPhaseAcrossRx) {
    FmcwSynthesizer synth;
    synth.set_chirp(make_chirp());
    UlaConfig ula{4, 0.5};
    synth.set_array(ula);

    TargetSpec t;
    t.range_m     = 10.0;
    t.azimuth_rad = 0.30;       // ~17 deg
    t.rcs_m2      = 1.0;

    auto cube = synth.synthesise(std::span<const TargetSpec>(&t, 1));

    const double dphi_expected = kTwoPi * ula.element_spacing_lambda
                                * std::sin(t.azimuth_rad);
    const auto& s_k0 = cube.at(0, 0, 5);
    const auto& s_k1 = cube.at(1, 0, 5);
    const double dphi = std::arg(s_k1 / s_k0);
    EXPECT_NEAR(dphi, dphi_expected, 1e-9);
}

TEST(FmcwSynthesizer, MultipleTargetsSuperpose) {
    FmcwSynthesizer synth;
    synth.set_chirp(make_chirp());
    UlaConfig ula{4, 0.5};
    synth.set_array(ula);

    TargetSpec a; a.range_m = 10.0; a.azimuth_rad =  0.0; a.rcs_m2 = 1.0;
    TargetSpec b; b.range_m = 20.0; b.azimuth_rad =  0.4; b.rcs_m2 = 1.0;

    std::vector<TargetSpec> both = {a, b};
    auto cube_both = synth.synthesise(both);

    auto cube_a = synth.synthesise(std::span<const TargetSpec>(&a, 1));
    auto cube_b = synth.synthesise(std::span<const TargetSpec>(&b, 1));

    // Linearity: synthesise(a+b) == synthesise(a) + synthesise(b)
    for (std::size_t i = 0; i < cube_both.data().size(); ++i) {
        EXPECT_NEAR((cube_both.data()[i] - cube_a.data()[i]
                                          - cube_b.data()[i]).real(), 0.0, 1e-9);
        EXPECT_NEAR((cube_both.data()[i] - cube_a.data()[i]
                                          - cube_b.data()[i]).imag(), 0.0, 1e-9);
    }
}
