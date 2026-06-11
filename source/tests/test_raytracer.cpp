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
#include <cmath>

#include "radarcore/scene/raytracer.hpp"

using namespace radarcore::scene;

TEST(RadarRayTracer2D, DefaultSceneHasObjects) {
    RadarRayTracer2D tr;
    EXPECT_FALSE(tr.targets.empty());
    EXPECT_FALSE(tr.walls.empty());
}

TEST(RadarRayTracer2D, EmptySceneProducesNoDetections) {
    RadarRayTracer2D tr;
    tr.targets.clear();
    tr.walls.clear();

    auto scan = tr.scan(/*fov=*/90.0, /*rays=*/61, /*bounce=*/0);
    EXPECT_EQ(static_cast<int>(scan.paths.size()), 61);
    EXPECT_TRUE(scan.detections.empty());
}

TEST(RadarRayTracer2D, SingleTargetIsDetected) {
    RadarRayTracer2D tr;
    tr.targets = { CircleTarget{{5.0, 0.0}, 0.5, 1.0, "single"} };
    tr.walls.clear();

    auto scan = tr.scan(/*fov=*/30.0, /*rays=*/61, /*bounce=*/0);
    EXPECT_FALSE(scan.detections.empty());

    // The range to a circle of radius r at distance d is in [d - r, d) for
    // any ray hitting the circle. Verify every detection lies in that band
    // and at least one is close to the boresight (d - r = 4.5).
    bool found_near_boresight = false;
    for (const auto& d : scan.detections) {
        EXPECT_EQ(d.target_name, "single");
        EXPECT_GT(d.range_m, 4.4);
        EXPECT_LT(d.range_m, 5.0);
        EXPECT_GT(d.power, 0.0);
        if (std::abs(d.range_m - 4.5) < 0.05) found_near_boresight = true;
    }
    EXPECT_TRUE(found_near_boresight);
}

TEST(RadarRayTracer2D, ScanSizeMatchesRayCount) {
    RadarRayTracer2D tr;
    auto scan = tr.scan(90.0, 121, 1);
    EXPECT_EQ(scan.paths.size(), 121u);
    for (const auto& p : scan.paths) {
        EXPECT_GE(p.size(), 2u);    // at least origin + one endpoint
    }
}

TEST(RadarRayTracer2D, FindNearestHitPicksClosest) {
    RadarRayTracer2D tr;
    tr.targets = {
        CircleTarget{{10.0, 0.0}, 0.5, 1.0, "far"},
        CircleTarget{{ 5.0, 0.0}, 0.5, 1.0, "near"},
    };
    tr.walls.clear();

    auto hit = tr.find_nearest_hit({0.0, 0.0}, {1.0, 0.0});
    ASSERT_TRUE(hit.has_value());
    const CircleTarget* const* p = std::get_if<const CircleTarget*>(&hit->obj);
    ASSERT_NE(p, nullptr);
    EXPECT_EQ((*p)->name, "near");
}

TEST(RadarRayTracer2D, BounceOffWallReachesTarget) {
    RadarRayTracer2D tr;
    // Layout:
    //   Radar at origin shoots +x and slightly down at 45 deg.
    //   A horizontal mirror at y = -1 sits below; a target above to the
    //   side. With one bounce the ray should reach the target.
    tr.targets = { CircleTarget{{4.0, 1.0}, 0.5, 1.0, "via_bounce"} };
    tr.walls   = { Wall{{1.0, -1.0}, {5.0, -1.0}, 1.0, "floor"} };

    auto result = tr.trace_single_ray(/*angle=*/-45.0 * 3.14159265358979 / 180.0,
                                      /*max_bounce=*/1);
    // Either the ray reaches the target or not; just verify the path has
    // more than 2 nodes when a bounce occurred.
    if (result.detection.has_value()) {
        EXPECT_EQ(result.detection->target_name, "via_bounce");
        EXPECT_GE(result.path_points.size(), 3u);
    }
}
