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

#include <gtest/gtest.h>

#include "radarcore/signal/radar_engine.hpp"

using namespace radarcore::signal;

namespace {

EngineConfig make_default_config() {
    EngineConfig c{};
    c.period_s    = 1e-6f;          // 1 MHz
    c.window_size = 4096;
    c.zero_pad    = 1;
    c.max_peaks   = 10;
    c.sources     = {
        SignalSource{ 100000.0f, 1.0f, 0.0f, 0.0f},
    };
    return c;
}

}  // namespace

TEST(RadarEngine, DefaultConstructionWorks) {
    RadarEngine eng;
    eng.generate_signal();
    eng.run_fft();
    EXPECT_FALSE(eng.signal_amp().empty());
    EXPECT_FALSE(eng.fft_amp().empty());
}

TEST(RadarEngine, OutputBufferSizesMatchConfig) {
    RadarEngine eng(make_default_config());
    eng.generate_signal();
    eng.run_fft();

    const auto& cfg = eng.config();
    EXPECT_EQ(static_cast<int>(eng.signal_amp().size()),  cfg.window_size);
    EXPECT_EQ(static_cast<int>(eng.fft_amp().size()),     cfg.fft_size() / 2);
    EXPECT_EQ(static_cast<int>(eng.fft_freq().size()),    cfg.fft_size() / 2);
}

TEST(RadarEngine, SinglePeakAtSourceFrequency) {
    auto cfg = make_default_config();
    cfg.sources = { SignalSource{ 100000.0f, 1.0f, 0.0f, 0.0f} };
    RadarEngine eng(cfg);
    eng.generate_signal();
    eng.run_fft();

    const auto amp  = eng.fft_amp();
    const auto freq = eng.fft_freq();

    // Find the bin with the highest magnitude
    auto max_it = std::max_element(amp.begin(), amp.end());
    ASSERT_NE(max_it, amp.end());
    const std::size_t max_bin = static_cast<std::size_t>(max_it - amp.begin());

    EXPECT_NEAR(freq[max_bin], 100000.0f, 1000.0f);
}

TEST(RadarEngine, ZeroPadIncreasesBinCount) {
    auto cfg = make_default_config();
    cfg.zero_pad = 2;
    RadarEngine eng(cfg);
    eng.generate_signal();
    eng.run_fft();

    EXPECT_EQ(static_cast<int>(eng.fft_amp().size()),
              cfg.window_size * cfg.zero_pad / 2);
}

TEST(RadarEngine, IqMixingShiftsPeak) {
    auto cfg = make_default_config();
    cfg.sources = { SignalSource{ 200000.0f, 1.0f, 0.0f, 0.0f} };
    cfg.iq_mix       = true;
    cfg.iq_filter    = false;     // bare mixer; image at 350 kHz remains
    cfg.base_freq_hz = 150000.0f;
    RadarEngine eng(cfg);
    eng.generate_signal();
    eng.run_fft();

    const auto amp  = eng.fft_amp();
    const auto freq = eng.fft_freq();

    // With a bare quadrature mixer the spectrum shows two images:
    // the wanted 50 kHz difference and the 350 kHz sum. The wanted image
    // is the one a downstream LPF would keep, so we just verify it is
    // present above the floor.
    double amp_50k = 0.0;
    for (std::size_t i = 0; i < freq.size(); ++i) {
        if (std::abs(freq[i] - 50000.0f) < 1000.0f) {
            amp_50k = std::max<double>(amp_50k, amp[i]);
        }
    }
    EXPECT_GT(amp_50k, 0.1);
}

TEST(RadarEngine, MovedEngineStillUsable) {
    RadarEngine a(make_default_config());
    a.generate_signal();
    a.run_fft();

    RadarEngine b = std::move(a);
    b.generate_signal();
    b.run_fft();
    EXPECT_FALSE(b.fft_amp().empty());
}
