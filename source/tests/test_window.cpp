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

#include <gtest/gtest.h>

#include "radarcore/dsp/window.hpp"

using namespace radarcore::dsp;

namespace {

// Property: a symmetric window of length N must satisfy w[k] == w[N-1-k]
template <typename Fn>
void check_symmetric(Fn make, std::size_t N) {
    auto w = make(N);
    ASSERT_EQ(w.size(), N);
    for (std::size_t k = 0; k < N / 2; ++k) {
        EXPECT_NEAR(w[k], w[N - 1 - k], 1e-12)
            << "window asymmetric at k=" << k << " N=" << N;
    }
}

// Property: window endpoints should be small (Hann/Blackman start at 0,
// Hamming at 0.08). Just check they are well below the peak.
template <typename Fn>
void check_endpoints_small(Fn make, std::size_t N, double max_endpoint) {
    auto w = make(N);
    EXPECT_LE(std::abs(w[0]),     max_endpoint);
    EXPECT_LE(std::abs(w[N - 1]), max_endpoint);
}

}  // namespace

TEST(Window, HannSymmetric)             { check_symmetric(hann,            64); }
TEST(Window, HammingSymmetric)          { check_symmetric(hamming,         64); }
TEST(Window, BlackmanSymmetric)         { check_symmetric(blackman,        64); }
TEST(Window, BlackmanHarrisSymmetric)   { check_symmetric(blackman_harris, 64); }

// Hann is exactly zero at endpoints (definition). Use a generous tolerance to
// account for the cosine evaluation.
TEST(Window, HannZeroAtEndpoints) {
    auto w = hann(64);
    EXPECT_NEAR(w[0],     0.0, 1e-12);
    EXPECT_NEAR(w[63],    0.0, 1e-12);
}

// Hamming has its 0.08 floor; Blackman is also small but not zero.
TEST(Window, HammingHasFloor)  { check_endpoints_small(hamming,         64, 0.1); }
TEST(Window, BlackmanSmall)    { check_endpoints_small(blackman,        64, 0.05); }
TEST(Window, BlackmanHarrisSmall) { check_endpoints_small(blackman_harris, 64, 0.05); }

// Center of every window should be close to 1.
TEST(Window, PeaksNearOne) {
    constexpr std::size_t N = 65;  // odd, so the center is exactly w[32]
    EXPECT_NEAR(hann(N)           [N / 2], 1.0, 1e-12);
    EXPECT_NEAR(hamming(N)        [N / 2], 1.0, 1e-12);
    EXPECT_NEAR(blackman(N)       [N / 2], 1.0, 1e-12);
    EXPECT_NEAR(blackman_harris(N)[N / 2], 1.0, 1e-12);
}

TEST(Window, SizeOneReturnsUnit) {
    EXPECT_EQ(hann(1).size(),            1u);
    EXPECT_EQ(hamming(1).size(),         1u);
    EXPECT_EQ(blackman(1).size(),        1u);
    EXPECT_EQ(blackman_harris(1).size(), 1u);
    // Avoid divide-by-zero for N=1 -- the implementation returns 1.0
    EXPECT_DOUBLE_EQ(hann(1)[0], 1.0);
}
