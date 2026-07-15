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
#include "radarcore/dsp/fft.hpp"

using namespace radarcore;
using namespace radarcore::dsp;

namespace {

constexpr double kTol = 1e-9;

// Generate a real signal: amp * sin(2*pi*f*n/N + phase)
std::vector<double> make_sine(int N, double freq_bin, double amp = 1.0,
                              double phase = 0.0) {
    std::vector<double> v(static_cast<std::size_t>(N));
    for (int n = 0; n < N; ++n) {
        v[static_cast<std::size_t>(n)] =
            amp * std::sin(kTwoPi * freq_bin * n / N + phase);
    }
    return v;
}

}  // namespace

// -----------------------------------------------------------------------------
// Round-trip identity tests for each normalisation
// -----------------------------------------------------------------------------
class FFTRoundTripTest : public ::testing::TestWithParam<FftNorm> {};

TEST_P(FFTRoundTripTest, ForwardThenInverseRecoversInput) {
    constexpr int N = 1024;
    auto re_orig = make_sine(N, 5.0);
    auto im_orig = std::vector<double>(N, 0.0);

    FFT fft(GetParam());
    std::vector<double> re = re_orig;
    std::vector<double> im = im_orig;
    ASSERT_EQ(fft.forward(re, im), 0);
    ASSERT_EQ(fft.inverse(re, im), 0);

    for (int i = 0; i < N; ++i) {
        EXPECT_NEAR(re[static_cast<std::size_t>(i)],
                    re_orig[static_cast<std::size_t>(i)], kTol);
        EXPECT_NEAR(im[static_cast<std::size_t>(i)],
                    im_orig[static_cast<std::size_t>(i)], kTol);
    }
}

INSTANTIATE_TEST_SUITE_P(AllNorms, FFTRoundTripTest,
    ::testing::Values(FftNorm::Backward, FftNorm::Forward, FftNorm::Ortho));

// -----------------------------------------------------------------------------
// Parseval/Plancherel theorem under Ortho normalisation
// -----------------------------------------------------------------------------
TEST(FFT, OrthoConservesEnergy) {
    constexpr int N = 256;
    auto re = make_sine(N, 7.0, 0.7);
    auto im = std::vector<double>(N, 0.0);

    double e_time = 0.0;
    for (auto v : re) e_time += v * v;
    for (auto v : im) e_time += v * v;

    FFT fft(FftNorm::Ortho);
    fft.forward(re, im);

    double e_freq = 0.0;
    for (auto v : re) e_freq += v * v;
    for (auto v : im) e_freq += v * v;

    EXPECT_NEAR(e_time, e_freq, 1e-9);
}

// -----------------------------------------------------------------------------
// Forward FFT of a single sinusoid: energy concentrates at the right bin
// -----------------------------------------------------------------------------
TEST(FFT, ForwardConcentratesEnergyAtCorrectBin) {
    constexpr int N = 1024;
    constexpr int BIN = 17;
    auto re = make_sine(N, BIN, 1.0);
    auto im = std::vector<double>(N, 0.0);

    FFT fft(FftNorm::Backward);
    fft.forward(re, im);

    // Magnitude spectrum
    std::vector<double> mag(N);
    for (int k = 0; k < N; ++k) {
        mag[static_cast<std::size_t>(k)] =
            std::hypot(re[static_cast<std::size_t>(k)],
                       im[static_cast<std::size_t>(k)]);
    }

    // The peak in [0, N/2) should be at BIN.
    int peak_bin = 0;
    double peak_val = 0.0;
    for (int k = 0; k < N / 2; ++k) {
        if (mag[static_cast<std::size_t>(k)] > peak_val) {
            peak_val = mag[static_cast<std::size_t>(k)];
            peak_bin = k;
        }
    }
    EXPECT_EQ(peak_bin, BIN);
}

// -----------------------------------------------------------------------------
// Reject non-power-of-two
// -----------------------------------------------------------------------------
TEST(FFT, RejectsNonPow2Length) {
    std::vector<double> re(100, 0.0), im(100, 0.0);
    FFT fft;
    EXPECT_NE(fft.forward(re, im), 0);
}

TEST(FFT, RejectsMismatchedSpans) {
    std::vector<double> re(64, 0.0), im(32, 0.0);
    FFT fft;
    EXPECT_NE(fft.forward(re, im), 0);
}

// -----------------------------------------------------------------------------
// Peak detector
// -----------------------------------------------------------------------------
TEST(FindPeaks, DetectsThreeIsolatedPeaks) {
    // Spectrum with well-separated peaks at indices 10, 50, 90.
    std::vector<double> spec(128, 0.1);
    spec[10] = 1.0;
    spec[50] = 0.9;
    spec[90] = 0.8;
    std::vector<double> noise(128, 0.1);

    auto peaks = find_peaks(spec, noise, /*threshold=*/2.0, /*max_peaks=*/16);
    ASSERT_EQ(peaks.size(), 3u);
    EXPECT_EQ(peaks[0], 10u);
    EXPECT_EQ(peaks[1], 50u);
    EXPECT_EQ(peaks[2], 90u);
}

TEST(FindPeaks, EmptyOnFlatSpectrum) {
    std::vector<double> spec(128, 0.5);
    std::vector<double> noise(128, 0.1);
    auto peaks = find_peaks(spec, noise, 2.0, 16);
    EXPECT_TRUE(peaks.empty());
}

TEST(FindPeaks, RespectsMaxPeaks) {
    std::vector<double> spec(128, 0.1);
    for (int k = 5; k < 100; k += 10) spec[static_cast<std::size_t>(k)] = 1.0;
    std::vector<double> noise(128, 0.1);

    auto peaks = find_peaks(spec, noise, 2.0, /*max_peaks=*/3);
    EXPECT_LE(peaks.size(), 3u);
}
