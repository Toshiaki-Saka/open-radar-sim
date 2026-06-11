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

#include "radarcore/scene/geometry.hpp"

using radarcore::scene::Vec2;
using radarcore::scene::normalize;
using radarcore::scene::reflect;

namespace {
constexpr double kTol = 1e-12;
}

TEST(Vec2, ArithmeticBasics) {
    Vec2 a{3.0, 4.0};
    Vec2 b{1.0, 2.0};
    EXPECT_EQ((a + b).x, 4.0);
    EXPECT_EQ((a + b).y, 6.0);
    EXPECT_EQ((a - b).x, 2.0);
    EXPECT_EQ((a - b).y, 2.0);
    EXPECT_EQ((a * 2.0).x, 6.0);
    EXPECT_EQ((2.0 * a).y, 8.0);
}

TEST(Vec2, Norm) {
    Vec2 v{3.0, 4.0};
    EXPECT_NEAR(v.norm(), 5.0, kTol);
}

TEST(Vec2, Dot) {
    Vec2 a{3.0, 4.0};
    Vec2 b{1.0, 2.0};
    EXPECT_DOUBLE_EQ(a.dot(b), 11.0);
    EXPECT_DOUBLE_EQ(a.dot(a), 25.0);
}

TEST(Vec2, Cross) {
    Vec2 a{1.0, 0.0};
    Vec2 b{0.0, 1.0};
    EXPECT_DOUBLE_EQ(a.cross(b),  1.0);
    EXPECT_DOUBLE_EQ(b.cross(a), -1.0);
}

TEST(Geometry, NormalizeReturnsUnitVector) {
    Vec2 v{3.0, 4.0};
    Vec2 u = normalize(v);
    EXPECT_NEAR(u.norm(), 1.0, kTol);
    EXPECT_NEAR(u.x, 0.6, kTol);
    EXPECT_NEAR(u.y, 0.8, kTol);
}

TEST(Geometry, NormalizeZeroVectorReturnsZero) {
    Vec2 z{0.0, 0.0};
    Vec2 u = normalize(z);
    EXPECT_DOUBLE_EQ(u.x, 0.0);
    EXPECT_DOUBLE_EQ(u.y, 0.0);
}

TEST(Geometry, ReflectAcrossHorizontalSurface) {
    // Ray going down-right hits a floor (normal pointing up).
    Vec2 d{ 1.0, -1.0};
    Vec2 n{ 0.0,  1.0};
    Vec2 r = reflect(d, n);
    EXPECT_NEAR(r.x,  1.0, kTol);
    EXPECT_NEAR(r.y,  1.0, kTol);   // y component flipped
}

TEST(Geometry, ReflectAcrossVerticalSurface) {
    Vec2 d{ 1.0, 0.5};
    Vec2 n{-1.0, 0.0};   // wall on the right with leftward normal
    Vec2 r = reflect(d, n);
    EXPECT_NEAR(r.x, -1.0, kTol);
    EXPECT_NEAR(r.y,  0.5, kTol);
}

TEST(Geometry, ReflectPreservesMagnitude) {
    Vec2 d{0.6, 0.8};        // unit length
    Vec2 n{0.0, 1.0};
    Vec2 r = reflect(d, n);
    EXPECT_NEAR(r.norm(), 1.0, kTol);
}
