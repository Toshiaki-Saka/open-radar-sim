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
#include <gtest/gtest.h>

#include "radarcore/scene/intersection.hpp"

using namespace radarcore::scene;

namespace {
constexpr double kTol = 1e-9;
}

// ----------------------------------------------------------------------------
// Circle
// ----------------------------------------------------------------------------

TEST(IntersectCircle, RayHitsHeadOn) {
    CircleTarget c{{10.0, 0.0}, 1.0, 1.0, "C"};
    auto hit = intersect_circle({0.0, 0.0}, {1.0, 0.0}, c);
    ASSERT_TRUE(hit.has_value());
    EXPECT_NEAR(hit->distance, 9.0, kTol);     // hits near side
    EXPECT_NEAR(hit->point.x,  9.0, kTol);
    EXPECT_NEAR(hit->point.y,  0.0, kTol);
    EXPECT_NEAR(hit->normal.x, -1.0, kTol);    // pointing back toward origin
}

TEST(IntersectCircle, RayMissesCompletely) {
    CircleTarget c{{10.0, 0.0}, 1.0, 1.0, "C"};
    auto hit = intersect_circle({0.0, 0.0}, {0.0, 1.0}, c);
    EXPECT_FALSE(hit.has_value());
}

TEST(IntersectCircle, RayOriginInsideUsesFarSide) {
    CircleTarget c{{0.0, 0.0}, 5.0, 1.0, "C"};
    auto hit = intersect_circle({0.0, 0.0}, {1.0, 0.0}, c);
    ASSERT_TRUE(hit.has_value());
    EXPECT_NEAR(hit->distance, 5.0, kTol);
}

TEST(IntersectCircle, RayBehindOriginIsRejected) {
    CircleTarget c{{-10.0, 0.0}, 1.0, 1.0, "C"};
    auto hit = intersect_circle({0.0, 0.0}, {1.0, 0.0}, c);
    EXPECT_FALSE(hit.has_value());
}

TEST(IntersectCircle, NormalIsUnitLength) {
    CircleTarget c{{5.0, 5.0}, 2.0, 1.0, "C"};
    auto hit = intersect_circle({0.0, 0.0}, {1.0, 1.0}, c);
    ASSERT_TRUE(hit.has_value());
    EXPECT_NEAR(hit->normal.norm(), 1.0, kTol);
}

// ----------------------------------------------------------------------------
// Wall
// ----------------------------------------------------------------------------

TEST(IntersectWall, RayHitsSegment) {
    Wall w{{5.0, -1.0}, {5.0, 1.0}, 0.5, "W"};
    auto hit = intersect_wall({0.0, 0.0}, {1.0, 0.0}, w);
    ASSERT_TRUE(hit.has_value());
    EXPECT_NEAR(hit->distance, 5.0, kTol);
    EXPECT_NEAR(hit->point.x, 5.0, kTol);
    EXPECT_NEAR(hit->point.y, 0.0, kTol);
}

TEST(IntersectWall, RayMissesPastEndpoint) {
    Wall w{{5.0, 2.0}, {5.0, 4.0}, 0.5, "W"};
    auto hit = intersect_wall({0.0, 0.0}, {1.0, 0.0}, w);
    EXPECT_FALSE(hit.has_value());
}

TEST(IntersectWall, RayParallelToSegmentMisses) {
    Wall w{{5.0, 0.0}, {10.0, 0.0}, 0.5, "W"};
    auto hit = intersect_wall({0.0, 0.0}, {1.0, 0.0}, w);
    EXPECT_FALSE(hit.has_value());
}

TEST(IntersectWall, NormalFacesIncomingRay) {
    Wall w{{5.0, -1.0}, {5.0, 1.0}, 0.5, "W"};
    auto hit = intersect_wall({0.0, 0.0}, {1.0, 0.0}, w);
    ASSERT_TRUE(hit.has_value());
    // Incoming direction is +x; normal must have a negative x component.
    EXPECT_LT(hit->normal.x, 0.0);
    EXPECT_NEAR(hit->normal.norm(), 1.0, kTol);
}

TEST(IntersectWall, BehindOriginIsRejected) {
    Wall w{{-5.0, -1.0}, {-5.0, 1.0}, 0.5, "W"};
    auto hit = intersect_wall({0.0, 0.0}, {1.0, 0.0}, w);
    EXPECT_FALSE(hit.has_value());
}
