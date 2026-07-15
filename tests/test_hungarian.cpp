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
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "radarcore/tracking/hungarian.hpp"

using radarcore::tracking::hungarian_assign;

namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();
}

TEST(Hungarian, SquareIdentityCost) {
    // Identity-cost square matrix: any permutation works, total cost = 0.
    std::vector<double> cost = {
        0.0, 1.0, 2.0,
        1.0, 0.0, 1.0,
        2.0, 1.0, 0.0,
    };
    auto a = hungarian_assign(cost, 3, 3);
    ASSERT_EQ(a.size(), 3u);
    EXPECT_EQ(a[0], 0);
    EXPECT_EQ(a[1], 1);
    EXPECT_EQ(a[2], 2);
}

TEST(Hungarian, MinimisesTotalCost) {
    // Hand-crafted matrix with a known optimum.
    std::vector<double> cost = {
        4.0, 1.0, 3.0,
        2.0, 0.0, 5.0,
        3.0, 2.0, 2.0,
    };
    // Optimal assignment: row 0 -> col 1, row 1 -> col 0, row 2 -> col 2
    //   total = 1 + 2 + 2 = 5
    auto a = hungarian_assign(cost, 3, 3);
    double total = 0.0;
    for (int i = 0; i < 3; ++i) {
        ASSERT_GE(a[i], 0);
        total += cost[i * 3 + a[i]];
    }
    EXPECT_DOUBLE_EQ(total, 5.0);
}

TEST(Hungarian, RectangularMoreColsThanRows) {
    std::vector<double> cost = {
        1.0, 9.0, 2.0,
        9.0, 1.0, 9.0,
    };
    auto a = hungarian_assign(cost, 2, 3);
    ASSERT_EQ(a.size(), 2u);
    EXPECT_EQ(a[0], 0);
    EXPECT_EQ(a[1], 1);
}

TEST(Hungarian, RectangularMoreRowsThanCols) {
    std::vector<double> cost = {
        1.0, 9.0,
        9.0, 1.0,
        5.0, 5.0,
    };
    auto a = hungarian_assign(cost, 3, 2);
    ASSERT_EQ(a.size(), 3u);
    // First two rows take their cheap option; the third has nothing left.
    EXPECT_EQ(a[0], 0);
    EXPECT_EQ(a[1], 1);
    EXPECT_EQ(a[2], -1);
}

TEST(Hungarian, ForbiddenEdgesRejected) {
    std::vector<double> cost = {
        kInf, 1.0,
        1.0,  kInf,
    };
    auto a = hungarian_assign(cost, 2, 2);
    ASSERT_EQ(a.size(), 2u);
    EXPECT_EQ(a[0], 1);
    EXPECT_EQ(a[1], 0);
}

TEST(Hungarian, EmptyInputs) {
    auto a0 = hungarian_assign({}, 0, 0);
    EXPECT_TRUE(a0.empty());
    auto a1 = hungarian_assign({}, 3, 0);
    ASSERT_EQ(a1.size(), 3u);
    EXPECT_EQ(a1[0], -1);
    EXPECT_EQ(a1[1], -1);
    EXPECT_EQ(a1[2], -1);
}
