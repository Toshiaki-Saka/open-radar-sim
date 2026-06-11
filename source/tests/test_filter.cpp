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
#include "radarcore/dsp/filter.hpp"

using namespace radarcore;
using namespace radarcore::dsp;

namespace {

constexpr double kFs       = 1000.0;       // sample rate [Hz]
constexpr double kPeriodS  = 1.0 / kFs;
constexpr int    kSettleN  = 4000;          // run a few seconds to let IIR settle

double rms(const std::vector<double>& v, int from) {
    double s = 0.0;
    int    n = 0;
    for (int i = from; i < static_cast<int>(v.size()); ++i, ++n) {
        s += v[static_cast<std::size_t>(i)] * v[static_cast<std::size_t>(i)];
    }
    return n > 0 ? std::sqrt(s / n) : 0.0;
}

std::vector<double> drive_sine(BiquadFilter& f, double freq_hz, int N) {
    std::vector<double> out(static_cast<std::size_t>(N));
    for (int i = 0; i < N; ++i) {
        const double in = std::sin(kTwoPi * freq_hz * i * kPeriodS);
        out[static_cast<std::size_t>(i)] = f.process(in);
    }
    return out;
}

}  // namespace

// ----------------------------------------------------------------------------
// Low-pass: passes 10 Hz, kills 400 Hz when cutoff = 50 Hz
// ----------------------------------------------------------------------------
TEST(BiquadFilter, LowPassPassesBelowCutoff) {
    BiquadFilter f;
    f.set_low_pass(50.0, /*Q=*/0.707, kPeriodS);
    auto y = drive_sine(f, 10.0, kSettleN);
    EXPECT_GT(rms(y, kSettleN / 2), 0.5);    // passes
}

TEST(BiquadFilter, LowPassAttenuatesAboveCutoff) {
    BiquadFilter f;
    f.set_low_pass(50.0, 0.707, kPeriodS);
    auto y = drive_sine(f, 400.0, kSettleN);
    EXPECT_LT(rms(y, kSettleN / 2), 0.1);    // strongly attenuated
}

// ----------------------------------------------------------------------------
// High-pass: passes 400 Hz, kills 10 Hz when cutoff = 50 Hz
// ----------------------------------------------------------------------------
TEST(BiquadFilter, HighPassAttenuatesBelowCutoff) {
    BiquadFilter f;
    f.set_high_pass(50.0, 0.707, kPeriodS);
    auto y = drive_sine(f, 10.0, kSettleN);
    EXPECT_LT(rms(y, kSettleN / 2), 0.1);
}

TEST(BiquadFilter, HighPassPassesAboveCutoff) {
    BiquadFilter f;
    f.set_high_pass(50.0, 0.707, kPeriodS);
    auto y = drive_sine(f, 400.0, kSettleN);
    EXPECT_GT(rms(y, kSettleN / 2), 0.5);
}

// ----------------------------------------------------------------------------
// Reset clears state but not coefficients
// ----------------------------------------------------------------------------
TEST(BiquadFilter, ResetClearsState) {
    BiquadFilter f;
    f.set_low_pass(50.0, 0.707, kPeriodS);
    for (int i = 0; i < 100; ++i) (void)f.process(1.0);

    f.reset();
    // After reset, processing 0 should yield 0 (assuming b0/a0 finite).
    EXPECT_DOUBLE_EQ(f.process(0.0), 0.0);
}

// ----------------------------------------------------------------------------
// Notch: rejects on-frequency, passes off-frequency
// ----------------------------------------------------------------------------
TEST(BiquadFilter, NotchRejectsCenterFrequency) {
    BiquadFilter f;
    f.set_notch(/*freq=*/100.0, /*bw=*/0.5, kPeriodS);
    auto y = drive_sine(f, 100.0, kSettleN);
    EXPECT_LT(rms(y, kSettleN / 2), 0.2);
}

TEST(BiquadFilter, NotchPassesAwayFromCenter) {
    BiquadFilter f;
    f.set_notch(100.0, 0.5, kPeriodS);
    auto y = drive_sine(f, 300.0, kSettleN);
    EXPECT_GT(rms(y, kSettleN / 2), 0.5);
}
