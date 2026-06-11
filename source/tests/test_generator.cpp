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

#include "radarcore/signal/generator.hpp"

using namespace radarcore::signal;

namespace {
constexpr double kPeriodS = 1e-3;  // 1 kHz sample rate
}

// ----------------------------------------------------------------------------
// SineGenerator
// ----------------------------------------------------------------------------

TEST(SineGenerator, FirstSampleIsZeroForZeroPhase) {
    SineGenerator g({.freq_hz = 100.0, .amplitude = 1.0,
                     .phase_deg = 0.0, .period_s = kPeriodS});
    EXPECT_NEAR(g.next(), 0.0, 1e-12);  // sin(0) = 0
}

TEST(SineGenerator, MatchesAnalyticalFormula) {
    constexpr double freq      = 50.0;
    constexpr double amp       = 0.7;
    constexpr double offset    = 0.1;
    constexpr double phase_deg = 30.0;

    SineGenerator g({.freq_hz   = freq,
                     .amplitude = amp,
                     .offset    = offset,
                     .phase_deg = phase_deg,
                     .period_s  = kPeriodS});

    constexpr int N = 100;
    for (int n = 0; n < N; ++n) {
        const double expected = amp * std::sin(2.0 * M_PI * freq * n * kPeriodS
                                               + phase_deg * M_PI / 180.0)
                              + offset;
        EXPECT_NEAR(g.next(), expected, 1e-9) << "n=" << n;
    }
}

TEST(SineGenerator, ResetReturnsToFirstSample) {
    SineGenerator g({.freq_hz = 25.0, .amplitude = 1.0, .period_s = kPeriodS});
    for (int i = 0; i < 50; ++i) (void)g.next();
    g.reset();
    EXPECT_NEAR(g.next(), 0.0, 1e-12);   // back to step 0
}

TEST(SineGenerator, StartSampleDelaysOutput) {
    SineGenerator g({.freq_hz     = 25.0,
                     .amplitude   = 1.0,
                     .start_sample = 3,
                     .period_s    = kPeriodS});
    EXPECT_EQ(g.next(), 0.0);
    EXPECT_EQ(g.next(), 0.0);
    EXPECT_EQ(g.next(), 0.0);
    EXPECT_NEAR(g.next(), 0.0, 1e-12);   // first real sample (step=0, sin=0)
}

TEST(SineGenerator, BatchFillsBuffer) {
    SineGenerator g;
    std::vector<double> buf(64);
    g.batch({.freq_hz = 100.0, .amplitude = 1.0, .period_s = kPeriodS}, buf);

    // All entries should be in [-1, 1]
    for (double v : buf) EXPECT_LE(std::abs(v), 1.0 + 1e-9);
}

// ----------------------------------------------------------------------------
// StepGenerator
// ----------------------------------------------------------------------------

TEST(StepGenerator, ConstantOutput) {
    StepGenerator g({.amplitude = 2.0, .offset = 0.5, .period_s = kPeriodS});
    for (int i = 0; i < 10; ++i) {
        EXPECT_DOUBLE_EQ(g.next(), 2.5);
    }
}

TEST(StepGenerator, StartSampleDelays) {
    StepGenerator g({.amplitude = 1.0, .offset = 0.0,
                     .start_sample = 2, .period_s = kPeriodS});
    EXPECT_EQ(g.next(), 0.0);
    EXPECT_EQ(g.next(), 0.0);
    EXPECT_DOUBLE_EQ(g.next(), 1.0);
}

// ----------------------------------------------------------------------------
// PulseGenerator
// ----------------------------------------------------------------------------

TEST(PulseGenerator, BinaryOutput) {
    PulseGenerator g({.freq_hz = 100.0, .amplitude = 1.0,
                      .period_s = kPeriodS});
    for (int i = 0; i < 100; ++i) {
        const double v = g.next();
        EXPECT_TRUE(v == 0.0 || v == 1.0) << "v=" << v;
    }
}
