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
// ==========================================================================
// test_shape.cpp — shape module (clustering / L-shape fit / shape tracking)
// ==========================================================================
// Verifies the behavior of Euclidean clustering, L-shape fitting, object
// extraction, and the shape tracker.

#include <cmath>
#include <numbers>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "radarcore/shape/euclidean_cluster.hpp"
#include "radarcore/shape/l_shape_fit.hpp"
#include "radarcore/shape/object_extractor.hpp"
#include "radarcore/shape/point_cloud.hpp"
#include "radarcore/shape/shape_tracker.hpp"

using namespace radarcore::shape;

namespace {

constexpr double kPi = std::numbers::pi_v<double>;

/// Generate an L-shaped point set for a rectangle of (length x width)
/// centred at (cx, cy), rotated by `heading` rad. Only the two edges
/// facing the radar origin are sampled, mimicking what a radar sees.
std::vector<Point2D> make_l_shape(double cx, double cy,
                                  double length, double width,
                                  double heading,
                                  int pts_per_edge = 12,
                                  double jitter = 0.0,
                                  unsigned seed = 1) {
    std::mt19937 rng(seed);
    // sigma must be > 0; when jitter==0 the distribution is unused.
    std::normal_distribution<double> noise(0.0, jitter > 0.0 ? jitter : 1.0);

    const double c = std::cos(heading);
    const double s = std::sin(heading);
    // Heading axis (fwd) and cross axis (left).
    const double fx = c,  fy = s;
    const double lx = -s, ly = c;
    const double hl = 0.5 * length;
    const double hw = 0.5 * width;

    auto pt = [&](double along, double across) {
        const double nx = jitter > 0.0 ? noise(rng) : 0.0;
        const double ny = jitter > 0.0 ? noise(rng) : 0.0;
        return Point2D{
            cx + along * fx + across * lx + nx,
            cy + along * fy + across * ly + ny,
            1.0};
    };

    std::vector<Point2D> out;
    // Edge 1: the -width side, sampled along the full length.
    for (int i = 0; i < pts_per_edge; ++i) {
        const double t = -hl + (2.0 * hl) * i / (pts_per_edge - 1);
        out.push_back(pt(t, -hw));
    }
    // Edge 2: the -length (rear) side, sampled across the width.
    for (int i = 0; i < pts_per_edge; ++i) {
        const double t = -hw + (2.0 * hw) * i / (pts_per_edge - 1);
        out.push_back(pt(-hl, t));
    }
    return out;
}

}  // namespace

// ===========================================================================
// Euclidean clustering
// ===========================================================================

TEST(EuclideanCluster, SeparatesTwoFarApartBlobs) {
    PointCloud2D cloud;
    // Blob A around (0, 0).
    for (int i = 0; i < 10; ++i) cloud.add(0.1 * i, 0.0);
    // Blob B around (50, 50) — far away.
    for (int i = 0; i < 10; ++i) cloud.add(50.0 + 0.1 * i, 50.0);

    ClusterConfig cfg;
    cfg.eps_m = 1.0;
    cfg.min_points = 3;
    const auto clusters = euclidean_cluster(cloud, cfg);

    ASSERT_EQ(clusters.size(), 2u);
    EXPECT_EQ(clusters[0].size() + clusters[1].size(), 20u);
}

TEST(EuclideanCluster, DropsTinyNoiseClusters) {
    PointCloud2D cloud;
    // One real blob of 8 points.
    for (int i = 0; i < 8; ++i) cloud.add(0.1 * i, 0.0);
    // One stray noise point, isolated.
    cloud.add(100.0, 100.0);

    ClusterConfig cfg;
    cfg.eps_m = 1.0;
    cfg.min_points = 4;
    const auto clusters = euclidean_cluster(cloud, cfg);

    ASSERT_EQ(clusters.size(), 1u);   // the stray point is discarded
    EXPECT_EQ(clusters[0].size(), 8u);
}

TEST(EuclideanCluster, EmptyCloudYieldsNoClusters) {
    PointCloud2D cloud;
    EXPECT_TRUE(euclidean_cluster(cloud).empty());
}

// ===========================================================================
// L-shape fitting
// ===========================================================================

TEST(LShapeFit, RecoversAxisAlignedBox) {
    // A 4.0 x 1.8 box, axis-aligned, centred at (10, 3).
    const auto pts = make_l_shape(10.0, 3.0, 4.0, 1.8, 0.0);

    const auto box = fit_l_shape(pts);
    ASSERT_TRUE(box.has_value());

    EXPECT_NEAR(box->length, 4.0, 0.25);
    EXPECT_NEAR(box->width,  1.8, 0.25);
    EXPECT_NEAR(box->cx, 10.0, 0.25);
    EXPECT_NEAR(box->cy,  3.0, 0.25);
}

TEST(LShapeFit, RecoversRotatedBoxHeading) {
    // Same box rotated by 30 degrees.
    const double heading = 30.0 * kPi / 180.0;
    const auto pts = make_l_shape(15.0, -4.0, 4.5, 1.9, heading);

    const auto box = fit_l_shape(pts);
    ASSERT_TRUE(box.has_value());

    EXPECT_NEAR(box->length, 4.5, 0.3);
    EXPECT_NEAR(box->width,  1.9, 0.3);

    // Heading is modulo 180 degrees (a box has no front/back from geometry
    // alone); compare the principal axis direction.
    double dh = std::fmod(std::abs(box->heading_rad - heading), kPi);
    if (dh > 0.5 * kPi) dh = kPi - dh;
    EXPECT_LT(dh, 5.0 * kPi / 180.0);   // within 5 degrees
}

TEST(LShapeFit, RobustToModerateJitter) {
    const double heading = 50.0 * kPi / 180.0;
    const auto pts = make_l_shape(20.0, 8.0, 4.0, 2.0, heading,
                                  /*pts_per_edge=*/20, /*jitter=*/0.05);

    const auto box = fit_l_shape(pts);
    ASSERT_TRUE(box.has_value());
    EXPECT_NEAR(box->length, 4.0, 0.5);
    EXPECT_NEAR(box->width,  2.0, 0.5);
}

TEST(LShapeFit, RejectsTooFewPoints) {
    std::vector<Point2D> pts{{0, 0, 1}, {1, 0, 1}};  // only 2 points
    LShapeConfig cfg;
    cfg.min_points = 3;
    EXPECT_FALSE(fit_l_shape(pts, cfg).has_value());
}

TEST(LShapeFit, ClosenessCriterionAlsoWorks) {
    const double heading = 20.0 * kPi / 180.0;
    const auto pts = make_l_shape(12.0, 2.0, 4.0, 1.8, heading);

    LShapeConfig cfg;
    cfg.criterion = FitCriterion::Closeness;
    const auto box = fit_l_shape(pts, cfg);
    ASSERT_TRUE(box.has_value());
    EXPECT_NEAR(box->length, 4.0, 0.4);
    EXPECT_NEAR(box->width,  1.8, 0.4);
}

TEST(LShapeFit, LengthIsAlwaysTheLongerSide) {
    // Deliberately sample so the "width" edge is longer in raw axis terms;
    // the fitter must still label the longer extent as `length`.
    const auto pts = make_l_shape(8.0, 0.0, 2.0 /*L*/, 5.0 /*W*/, 0.7);
    const auto box = fit_l_shape(pts);
    ASSERT_TRUE(box.has_value());
    EXPECT_GE(box->length, box->width);
}

// ===========================================================================
// OrientedBox geometry
// ===========================================================================

TEST(OrientedBox, CornersFormTheRightSize) {
    OrientedBox b;
    b.cx = 0.0; b.cy = 0.0;
    b.length = 4.0; b.width = 2.0; b.heading_rad = 0.0;

    const auto cs = b.corners();
    // Front-left and rear-left differ by `length` along x.
    EXPECT_NEAR(cs[0].x - cs[2].x, 4.0, 1e-9);
    // Front-left and front-right differ by `width` along y.
    EXPECT_NEAR(cs[0].y - cs[1].y, 2.0, 1e-9);
}

TEST(OrientedBox, NearestCornerToOrigin) {
    // Box sitting in the +x +y quadrant; the rear-right corner is closest
    // to the origin.
    OrientedBox b;
    b.cx = 10.0; b.cy = 10.0;
    b.length = 4.0; b.width = 2.0; b.heading_rad = 0.0;

    const BoxCorner nearest = b.nearest_corner_to_origin();
    const Point2D   p = b.corner(nearest);
    // Whatever corner it picks, it must be the minimum-distance one.
    for (const auto& c : b.corners()) {
        EXPECT_LE(p.x * p.x + p.y * p.y, c.x * c.x + c.y * c.y + 1e-9);
    }
}

// ===========================================================================
// Object extraction (clustering + fitting end to end)
// ===========================================================================

TEST(ObjectExtractor, FindsTwoVehiclesInOneCloud) {
    PointCloud2D cloud;
    // Vehicle 1: 4.5 x 1.9 near (12, -3), heading 10 deg.
    for (const auto& p : make_l_shape(12.0, -3.0, 4.5, 1.9,
                                      10.0 * kPi / 180.0, 14, 0.03, 1)) {
        cloud.points.push_back(p);
    }
    // Vehicle 2: 4.0 x 1.8 near (25, 8), heading -40 deg.
    for (const auto& p : make_l_shape(25.0, 8.0, 4.0, 1.8,
                                      -40.0 * kPi / 180.0, 14, 0.03, 2)) {
        cloud.points.push_back(p);
    }

    ExtractorConfig cfg;
    cfg.cluster.eps_m = 1.0;
    cfg.cluster.min_points = 5;

    const auto objects = extract_objects(cloud, cfg);
    ASSERT_EQ(objects.size(), 2u);

    // Both extracted boxes should be vehicle-sized.
    for (const auto& obj : objects) {
        EXPECT_GT(obj.box.length, 3.0);
        EXPECT_LT(obj.box.length, 6.0);
        EXPECT_GT(obj.box.width,  1.0);
        EXPECT_LT(obj.box.width,  3.0);
        EXPECT_GE(obj.box.support_points, 5);
    }
}

TEST(ObjectExtractor, SizeGatingRejectsOversizedCluster) {
    PointCloud2D cloud;
    // One very long cluster (two vehicles' worth merged): 30 m long.
    for (const auto& p : make_l_shape(20.0, 0.0, 30.0, 2.0, 0.0, 30)) {
        cloud.points.push_back(p);
    }
    ExtractorConfig cfg;
    cfg.cluster.eps_m = 1.5;
    cfg.cluster.min_points = 5;
    cfg.max_length_m = 20.0;     // reject anything longer than 20 m

    const auto objects = extract_objects(cloud, cfg);
    EXPECT_TRUE(objects.empty());
}

// ===========================================================================
// Shape tracker (time series)
// ===========================================================================

TEST(ShapeTracker, ConfirmsAndTracksAMovingObject) {
    ShapeTrackerConfig cfg;
    cfg.motion.min_hits_to_confirm = 3;
    ShapeTracker tracker(cfg);

    // A vehicle moving in +x at 5 m/s, observed for 10 frames at 10 Hz.
    const double dt = 0.1;
    std::uint64_t tracked_id = 0;
    for (int f = 0; f < 10; ++f) {
        const double t  = f * dt;
        const double cx = 10.0 + 5.0 * t;

        OrientedBox box;
        box.cx = cx; box.cy = 2.0;
        box.length = 4.5; box.width = 1.9;
        box.heading_rad = 0.0;
        box.support_points = 20;

        std::vector<OrientedBox> frame{box};
        tracker.step(frame, t);

        if (f >= 3) {
            const auto confirmed = tracker.confirmed_objects();
            ASSERT_EQ(confirmed.size(), 1u);
            // The same object keeps its ID across frames.
            if (tracked_id == 0) tracked_id = confirmed[0].id;
            EXPECT_EQ(confirmed[0].id, tracked_id);
        }
    }

    const auto confirmed = tracker.confirmed_objects();
    ASSERT_EQ(confirmed.size(), 1u);
    // After ramp-up the CV filter should recover roughly +5 m/s in x.
    EXPECT_NEAR(confirmed[0].vx, 5.0, 1.5);
    EXPECT_NEAR(confirmed[0].vy, 0.0, 1.5);
    // Smoothed size stays vehicle-like.
    EXPECT_NEAR(confirmed[0].box.length, 4.5, 0.4);
    EXPECT_NEAR(confirmed[0].box.width,  1.9, 0.4);
}

TEST(ShapeTracker, KeepsTwoObjectsSeparate) {
    ShapeTrackerConfig cfg;
    cfg.motion.min_hits_to_confirm = 2;
    ShapeTracker tracker(cfg);

    for (int f = 0; f < 6; ++f) {
        const double t = f * 0.1;
        OrientedBox a;
        a.cx = 10.0; a.cy = -5.0; a.length = 4.0; a.width = 1.8;
        OrientedBox b;
        b.cx = 30.0; b.cy = 10.0; b.length = 4.5; b.width = 2.0;
        std::vector<OrientedBox> frame{a, b};
        tracker.step(frame, t);
    }

    const auto confirmed = tracker.confirmed_objects();
    EXPECT_EQ(confirmed.size(), 2u);
}

TEST(ShapeTracker, CoastsThroughAMissedFrame) {
    ShapeTrackerConfig cfg;
    cfg.motion.min_hits_to_confirm      = 2;
    cfg.motion.max_misses_before_delete = 4;
    ShapeTracker tracker(cfg);

    OrientedBox box;
    box.cx = 10.0; box.cy = 0.0; box.length = 4.0; box.width = 1.8;

    // 3 frames present -> confirmed.
    for (int f = 0; f < 3; ++f) {
        std::vector<OrientedBox> frame{box};
        tracker.step(frame, f * 0.1);
    }
    ASSERT_EQ(tracker.confirmed_objects().size(), 1u);

    // One empty frame: the object must coast, not vanish.
    tracker.step({}, 0.3);
    const auto coasted = tracker.confirmed_objects();
    ASSERT_EQ(coasted.size(), 1u);
    EXPECT_EQ(coasted[0].state, ObjectState::Coasted);
}
