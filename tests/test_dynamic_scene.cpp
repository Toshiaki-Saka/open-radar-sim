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

#include "radarcore/scene/dynamic_scene.hpp"

using namespace radarcore::scene;

TEST(JsonParser, MinimalSceneWorks) {
    constexpr const char* json = R"({
        "duration": 1.5,
        "frame_rate": 25,
        "targets": [
            {"name":"a","x":10,"y":0,"vx":-5,"vy":0,"rcs":1.0},
            {"name":"b","x":0,"y":20,"vx":0,"vy":-2,"rcs":0.5}
        ]
    })";
    auto s = parse_scene_json(json);
    EXPECT_DOUBLE_EQ(s.duration_s,    1.5);
    EXPECT_DOUBLE_EQ(s.frame_rate_hz, 25.0);
    ASSERT_EQ(s.targets.size(), 2u);
    EXPECT_EQ(s.targets[0].name, "a");
    EXPECT_DOUBLE_EQ(s.targets[0].x0_m,   10.0);
    EXPECT_DOUBLE_EQ(s.targets[0].vx_mps, -5.0);
    EXPECT_DOUBLE_EQ(s.targets[1].rcs_m2, 0.5);
}

TEST(JsonParser, DefaultsApplied) {
    constexpr const char* json = R"({"targets":[{"x":10}]})";
    auto s = parse_scene_json(json);
    EXPECT_DOUBLE_EQ(s.duration_s,    2.0);
    EXPECT_DOUBLE_EQ(s.frame_rate_hz, 20.0);
    ASSERT_EQ(s.targets.size(), 1u);
    EXPECT_DOUBLE_EQ(s.targets[0].x0_m,   10.0);
    EXPECT_DOUBLE_EQ(s.targets[0].y0_m,    0.0);
    EXPECT_DOUBLE_EQ(s.targets[0].vx_mps,  0.0);
    EXPECT_DOUBLE_EQ(s.targets[0].rcs_m2,  1.0);
    EXPECT_EQ(s.targets[0].name, "target");
}

TEST(JsonParser, LineCommentsAccepted) {
    constexpr const char* json = R"({
        // a comment
        "targets": [
            // another
            {"x": 1.0}
        ]
    })";
    auto s = parse_scene_json(json);
    EXPECT_EQ(s.targets.size(), 1u);
}

TEST(JsonParser, MissingTargetsThrows) {
    EXPECT_THROW(parse_scene_json("{}"), std::runtime_error);
}

TEST(JsonParser, MalformedThrows) {
    EXPECT_THROW(parse_scene_json("{nope}"), std::runtime_error);
}

TEST(JsonParser, WallsParsed) {
    constexpr const char* json = R"({
        "targets": [{"x":10}],
        "walls": [
            {"name":"left","x1":5,"y1":-1,"x2":5,"y2":1,"reflectivity":0.7}
        ]
    })";
    auto s = parse_scene_json(json);
    ASSERT_EQ(s.walls.size(), 1u);
    EXPECT_EQ(s.walls[0].name, "left");
    EXPECT_DOUBLE_EQ(s.walls[0].x1_m, 5.0);
    EXPECT_DOUBLE_EQ(s.walls[0].y2_m, 1.0);
    EXPECT_DOUBLE_EQ(s.walls[0].reflectivity, 0.7);
}

TEST(JsonParser, RadiusDefault) {
    auto s = parse_scene_json(R"({"targets":[{"x":1}]})");
    ASSERT_EQ(s.targets.size(), 1u);
    EXPECT_DOUBLE_EQ(s.targets[0].radius_m, 0.5);   // default
}

TEST(JsonParser, RadiusOverride) {
    auto s = parse_scene_json(R"({"targets":[{"x":1,"radius":0.8}]})");
    EXPECT_DOUBLE_EQ(s.targets[0].radius_m, 0.8);
}

TEST(DynamicScene, SnapshotPositionsTrackTime) {
    DynamicScene s;
    DynamicTarget tg;
    tg.name = "approaching";
    tg.x0_m = 10.0; tg.y0_m = 0.0;
    tg.vx_mps = -5.0; tg.vy_mps = 0.0;
    tg.rcs_m2 = 1.0;
    s.targets = {tg};

    const auto t0 = s.snapshot(0.0);
    ASSERT_EQ(t0.size(), 1u);
    EXPECT_NEAR(t0[0].range_m,      10.0, 1e-12);
    EXPECT_NEAR(t0[0].velocity_mps,  5.0, 1e-12);   // closing
    EXPECT_NEAR(t0[0].azimuth_rad,   0.0, 1e-12);

    const auto t1 = s.snapshot(1.0);
    ASSERT_EQ(t1.size(), 1u);
    EXPECT_NEAR(t1[0].range_m,       5.0, 1e-12);
    EXPECT_NEAR(t1[0].velocity_mps,  5.0, 1e-12);
}

TEST(DynamicScene, SnapshotComputesAzimuth) {
    DynamicScene s;
    DynamicTarget tg;
    tg.x0_m = 10.0; tg.y0_m = 10.0;     // 45 deg off boresight
    s.targets = {tg};

    const auto out = s.snapshot(0.0);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_NEAR(out[0].azimuth_rad, 0.7853981633974483, 1e-9);
    EXPECT_NEAR(out[0].range_m, 14.142135623730951, 1e-9);
}
