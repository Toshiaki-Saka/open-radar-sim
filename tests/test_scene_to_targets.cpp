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

#include "radarcore/scene/scene_to_targets.hpp"

using namespace radarcore;
using namespace radarcore::scene;

namespace {

DynamicScene make_single_target_scene() {
    DynamicScene s;
    DynamicTarget t;
    t.name     = "ahead";
    t.x0_m     = 10.0;
    t.y0_m     = 0.0;
    t.vx_mps   = -2.0;
    t.vy_mps   =  0.0;
    t.rcs_m2   = 1.0;
    t.radius_m = 0.5;
    s.targets = {t};
    return s;
}

}  // namespace

TEST(BuildTracerAt, MapsTargetsToCircles) {
    auto s = make_single_target_scene();
    auto tr = build_tracer_at(s, /*t=*/1.0);
    ASSERT_EQ(tr.targets.size(), 1u);
    EXPECT_NEAR(tr.targets[0].center.x, 8.0, 1e-12);
    EXPECT_NEAR(tr.targets[0].center.y, 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(tr.targets[0].radius, 0.5);
    EXPECT_EQ(tr.targets[0].name, "ahead");
}

TEST(BuildTracerAt, MapsWalls) {
    DynamicScene s;
    DynamicWall w;
    w.name = "fence";
    w.x1_m = 5.0; w.y1_m = -2.0;
    w.x2_m = 5.0; w.y2_m =  2.0;
    w.reflectivity = 0.7;
    s.walls = {w};

    auto tr = build_tracer_at(s, 0.0);
    ASSERT_EQ(tr.walls.size(), 1u);
    EXPECT_NEAR(tr.walls[0].p1.x, 5.0, 1e-12);
    EXPECT_NEAR(tr.walls[0].p2.y, 2.0, 1e-12);
    EXPECT_DOUBLE_EQ(tr.walls[0].reflectivity, 0.7);
}

TEST(RaytraceToTargets, RecoversBoresightTarget) {
    auto s = make_single_target_scene();

    RayTraceSourceConfig cfg;
    cfg.fov_deg = 30.0;
    cfg.ray_count = 51;
    cfg.max_bounce = 0;

    // At t=0 the target is at (10, 0).
    auto specs = raytrace_to_targets(s, 0.0, cfg);
    ASSERT_FALSE(specs.empty());

    // Pick the highest-RCS detection (the centre of the target lobe).
    std::size_t best = 0;
    for (std::size_t i = 0; i < specs.size(); ++i) {
        if (specs[i].rcs_m2 > specs[best].rcs_m2) best = i;
    }

    EXPECT_NEAR(specs[best].azimuth_rad, 0.0,  0.05);
    EXPECT_NEAR(specs[best].range_m,     9.5,  0.6);   // 10 - radius
    // Target is closing at 2 m/s along +x; outgoing ray points along +x;
    // closing velocity is +2 m/s.
    EXPECT_NEAR(specs[best].velocity_mps, 2.0, 0.5);
}

TEST(RaytraceToTargets, EmptyForRaysMissingEverything) {
    DynamicScene empty_scene;
    RayTraceSourceConfig cfg;
    cfg.fov_deg   = 30.0;
    cfg.ray_count = 21;
    auto specs = raytrace_to_targets(empty_scene, 0.0, cfg);
    EXPECT_TRUE(specs.empty());
}

TEST(RaytraceToTargets, DopplerSignFlipsForReceding) {
    auto s = make_single_target_scene();
    s.targets[0].vx_mps = +3.0;     // flip to receding
    RayTraceSourceConfig cfg;
    cfg.fov_deg = 20.0;
    cfg.ray_count = 41;
    auto specs = raytrace_to_targets(s, 0.0, cfg);
    ASSERT_FALSE(specs.empty());
    std::size_t best = 0;
    for (std::size_t i = 0; i < specs.size(); ++i) {
        if (specs[i].rcs_m2 > specs[best].rcs_m2) best = i;
    }
    EXPECT_LT(specs[best].velocity_mps, 0.0);   // receding -> negative
}
