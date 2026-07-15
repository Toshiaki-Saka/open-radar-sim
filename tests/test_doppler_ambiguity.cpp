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
#include <cstddef>
#include <span>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "radarcore/processing/range_doppler.hpp"
#include "radarcore/signal/doppler_ambiguity.hpp"
#include "radarcore/signal/multichannel.hpp"

using radarcore::signal::dealias_velocity;
using radarcore::signal::dealias_velocity_dual_prf;
using radarcore::signal::fold_velocity;
using radarcore::signal::velocity_fold_index;

namespace {
constexpr double kVmax = 16.0;  // one-sided max unambiguous speed [m/s]
}

TEST(DopplerAmbiguity, FoldWrapsIntoUnambiguousInterval) {
    // Inside the interval: unchanged.
    EXPECT_NEAR(fold_velocity(10.0, kVmax), 10.0, 1e-9);
    EXPECT_NEAR(fold_velocity(-15.0, kVmax), -15.0, 1e-9);

    // Outside: wraps by multiples of 2*v_max (= 32).
    EXPECT_NEAR(fold_velocity(20.0, kVmax), -12.0, 1e-9);   // 20 - 32
    EXPECT_NEAR(fold_velocity(-25.0, kVmax), 7.0, 1e-9);    // -25 + 32
    EXPECT_NEAR(fold_velocity(50.0, kVmax), -14.0, 1e-9);   // 50 - 64

    const double folded = fold_velocity(20.0, kVmax);
    EXPECT_LE(folded, kVmax);
    EXPECT_GE(folded, -kVmax);
}

TEST(DopplerAmbiguity, FoldIsDisabledForNonPositiveVmax) {
    EXPECT_NEAR(fold_velocity(123.0, 0.0), 123.0, 1e-9);
    EXPECT_NEAR(fold_velocity(123.0, -5.0), 123.0, 1e-9);
}

TEST(DopplerAmbiguity, DealiasRecoversTrueVelocityNearReference) {
    // True 20 m/s folds to -12; with a good reference it is recovered.
    EXPECT_NEAR(dealias_velocity(-12.0, 20.0, kVmax), 20.0, 1e-9);
    // True -25 m/s folds to +7; reference near -25 recovers it (sign flips).
    EXPECT_NEAR(dealias_velocity(7.0, -25.0, kVmax), -25.0, 1e-9);
    EXPECT_EQ(velocity_fold_index(7.0, -25.0, kVmax), -1);
}

TEST(DopplerAmbiguity, RoundTripFoldThenDealias) {
    for (double v_true = -60.0; v_true <= 60.0; v_true += 3.0) {
        const double folded = fold_velocity(v_true, kVmax);
        // Reference is the true velocity perturbed by less than v_max, as a
        // real range-rate estimate would be: de-aliasing must still snap back.
        const double v_ref = v_true + 4.0;
        EXPECT_NEAR(dealias_velocity(folded, v_ref, kVmax), v_true, 1e-9)
            << "v_true=" << v_true;
    }
}

TEST(DopplerAmbiguity, DealiasIsIdentityWhenDisabled) {
    EXPECT_NEAR(dealias_velocity(7.0, -25.0, 0.0), 7.0, 1e-9);
}

// ---------------------------------------------------------------------------
// Multiple-PRF (staggered chirp) de-aliasing
// ---------------------------------------------------------------------------

TEST(DopplerAmbiguityDualPrf, ResolvesBeyondBothLimits) {
    constexpr double vmax1 = 16.0;  // span1 = 32
    constexpr double vmax2 = 20.0;  // span2 = 40
    // Combined unambiguous span repeats at lcm(32,40)=160 -> one-sided ~80.
    for (double v_true = -60.0; v_true <= 60.0; v_true += 2.5) {
        const double v1 = fold_velocity(v_true, vmax1);
        const double v2 = fold_velocity(v_true, vmax2);
        const double resolved =
            dealias_velocity_dual_prf(v1, vmax1, v2, vmax2, /*v_search_max=*/70.0);
        EXPECT_NEAR(resolved, v_true, 1e-9) << "v_true=" << v_true;
    }
}

TEST(DopplerAmbiguityDualPrf, RobustToMeasurementQuantization) {
    constexpr double vmax1 = 16.12;
    constexpr double vmax2 = 20.15;
    const double v_true = 25.0;
    // Emulate Doppler-bin quantization: fold then perturb by < half a bin.
    const double v1 = fold_velocity(v_true, vmax1) + 0.4;
    const double v2 = fold_velocity(v_true, vmax2) - 0.5;
    const double resolved =
        dealias_velocity_dual_prf(v1, vmax1, v2, vmax2, /*v_search_max=*/60.0);
    EXPECT_NEAR(resolved, v_true, 1.0);
}

TEST(DopplerAmbiguityDualPrf, IdentityWhenDisabled) {
    EXPECT_NEAR(dealias_velocity_dual_prf(7.0, 0.0, -15.0, 20.0, 60.0), 7.0, 1e-9);
}

namespace {

using radarcore::processing::axes_from_chirp;
using radarcore::processing::compute_range_doppler;
using radarcore::processing::doppler_bin_to_velocity_mps;
using radarcore::signal::FmcwChirp;
using radarcore::signal::FmcwSynthesizer;
using radarcore::signal::TargetSpec;
using radarcore::signal::UlaConfig;

/// Synthesise one target with the given chirp period, run Range-Doppler, and
/// return the (folded) radial velocity read off the strongest Doppler bin.
double measured_velocity(double chirp_period_s, const TargetSpec& target) {
    FmcwChirp c{};
    c.f0_hz          = 77.0e9;
    c.bandwidth_hz   =  1.0e9;
    c.chirp_time_s   = 40e-6;
    c.chirp_period_s = chirp_period_s;
    c.sample_rate_hz = 10e6;
    c.num_chirps     = 64;
    c.num_samples    = 64;

    FmcwSynthesizer synth;
    synth.set_chirp(c);
    synth.set_array(UlaConfig{1, 0.5});
    auto cube  = synth.synthesise(std::span<const TargetSpec>(&target, 1));
    auto rdm   = compute_range_doppler(cube, /*fft_shift=*/true);
    auto map2d = rdm.integrate_rx();

    auto it = std::max_element(map2d.begin(), map2d.end());
    const auto flat = static_cast<std::size_t>(it - map2d.begin());
    const int d = static_cast<int>(flat / static_cast<std::size_t>(rdm.num_range()));

    return doppler_bin_to_velocity_mps(d, axes_from_chirp(c, /*fft_shift=*/true));
}

}  // namespace

TEST(DopplerAmbiguityDualPrf, EndToEndTwoChirpPeriodsResolveFastTarget) {
    // A target approaching at 25 m/s exceeds the unambiguous limit of both
    // chirp periods, so each Range-Doppler map reports a folded velocity.
    // Combining the two recovers the true 25 m/s.
    TargetSpec t;
    t.range_m      = 30.0;
    t.velocity_mps = 25.0;   // beyond both v_max (~16 and ~20 m/s)
    t.rcs_m2       = 1.0;

    constexpr double tc1 = 60e-6;   // v_max ~ 16.1 m/s
    constexpr double tc2 = 48e-6;   // v_max ~ 20.1 m/s

    const double lambda = radarcore::kSpeedOfLight / (77.0e9 + 0.5e9);
    const double vmax1  = lambda / (4.0 * tc1);
    const double vmax2  = lambda / (4.0 * tc2);

    const double v1 = measured_velocity(tc1, t);
    const double v2 = measured_velocity(tc2, t);

    // Each map alone is wrong (folded); sanity-check they really aliased.
    EXPECT_LT(std::abs(v1), vmax1);
    EXPECT_LT(std::abs(v2), vmax2);

    const double resolved =
        dealias_velocity_dual_prf(v1, vmax1, v2, vmax2, /*v_search_max=*/60.0);
    EXPECT_NEAR(resolved, t.velocity_mps, 2.0);
}
