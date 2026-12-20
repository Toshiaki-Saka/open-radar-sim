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
//
// Tests for the 3D extension: URA synthesis, MIMO virtual array, joint
// azimuth/elevation estimation, 3D boxes and height tracking.

#include <cmath>
#include <random>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "radarcore/processing/angle_2d.hpp"
#include "radarcore/shape/object_extractor_3d.hpp"
#include "radarcore/shape/shape_tracker.hpp"
#include "radarcore/signal/mimo.hpp"

using namespace radarcore;
using namespace radarcore::signal;
using namespace radarcore::processing;

namespace {

UlaConfig ura(int na, int ne) {
    UlaConfig a;
    a.num_rx = na;
    a.num_elevation = ne;
    return a;
}

struct Src { double az_deg, el_deg, amp, phase; };

/// Independent model of the array response, written from the geometry.
std::vector<complexd> make_snapshot(const UlaConfig& a, const std::vector<Src>& srcs,
                                    double noise_power, unsigned seed = 1) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> n(0.0, std::sqrt(noise_power / 2.0));
    std::vector<complexd> x;
    for (int l = 0; l < a.num_elevation; ++l) {
        for (int k = 0; k < a.num_rx; ++k) {
            complexd v{n(rng), n(rng)};
            for (const auto& s : srcs) {
                const double az = s.az_deg * kDegToRad, el = s.el_deg * kDegToRad;
                const double path = k * a.element_spacing_lambda * std::cos(el) * std::sin(az)
                                  + l * a.elevation_spacing_lambda * std::sin(el);
                v += std::polar(s.amp, kTwoPi * path + s.phase);
            }
            x.push_back(v);
        }
    }
    return x;
}

void expect_direction(const std::vector<AngleEstimate>& est, double az, double el,
                      double tol_deg) {
    for (const auto& e : est)
        if (std::abs(e.azimuth_rad * kRadToDeg - az) < tol_deg &&
            std::abs(e.elevation_rad * kRadToDeg - el) < tol_deg) return;
    ADD_FAILURE() << "no estimate near az=" << az << " el=" << el
                  << " among " << est.size();
}

}  // namespace

TEST(Mimo, VirtualArrayIsTheFilledUraUsedBySynthesis) {
    MimoConfig m;
    m.tx_az = 4; m.tx_el = 4; m.rx_az = 8; m.rx_el = 4;
    const auto v = virtual_elements(m);
    const auto a = virtual_array(m);
    ASSERT_EQ(a.num_channels(), 512);
    ASSERT_EQ(static_cast<int>(v.size()), m.num_virtual());
    for (int i = 0; i < a.num_channels(); ++i) {
        EXPECT_DOUBLE_EQ(v[static_cast<std::size_t>(i)].y_lambda, (i % a.num_rx) * 0.5);
        EXPECT_DOUBLE_EQ(v[static_cast<std::size_t>(i)].z_lambda, (i / a.num_rx) * 0.5);
    }
}

TEST(Synth3D, ElevationFoldsIntoBothPhaseAxes) {
    FmcwChirp c;
    c.num_chirps = 4; c.num_samples = 8;
    FmcwSynthesizer s;
    s.set_chirp(c);
    const auto a = ura(4, 3);
    s.set_array(a);
    TargetSpec t;
    t.range_m = 20.0; t.azimuth_rad = 0.4; t.elevation_rad = 0.3;
    const auto cube = s.synthesise(std::vector<TargetSpec>{t});
    ASSERT_EQ(cube.num_rx(), 12);
    const complexd ref = cube.at(0, 1, 2);
    const auto az_step = cube.at(1, 1, 2) / ref;
    const auto el_step = cube.at(4, 1, 2) / ref;
    const auto az_want = std::polar(1.0, kPi * std::cos(0.3) * std::sin(0.4));
    const auto el_want = std::polar(1.0, kPi * std::sin(0.3));
    EXPECT_NEAR(std::abs(az_step - az_want), 0.0, 1e-9);
    EXPECT_NEAR(std::abs(el_step - el_want), 0.0, 1e-9);
}

TEST(Angle2D, FullChainRecoversAzimuthAndElevation) {
    FmcwChirp c;
    c.num_chirps = 32; c.num_samples = 128;
    FmcwSynthesizer s;
    s.set_chirp(c);
    const auto a = ura(16, 8);
    s.set_array(a);
    const auto axes = axes_from_chirp(c);
    TargetSpec t;
    t.range_m = 30 * axes.range_bin_spacing_m;
    t.azimuth_rad = 25.0 * kDegToRad; t.elevation_rad = -12.0 * kDegToRad;
    const auto rdm = compute_range_doppler(s.synthesise(std::vector<TargetSpec>{t}));
    const auto x = snapshot_at_cell(rdm, 30, 16);
    const auto est = estimate_angles_nls(x, a, std::norm(x[0]) * 1e-3);
    ASSERT_EQ(est.size(), 1u);
    expect_direction(est, 25.0, -12.0, 0.01);
}

TEST(Angle2D, FftPeakIsWithinOneBin) {
    const auto a = ura(16, 8);
    const auto sp = angle_fft_2d(make_snapshot(a, {{20, 10, 1, 0}}, 1e-6), a);
    std::size_t best = 0;
    for (std::size_t i = 0; i < sp.magnitude.size(); ++i)
        if (sp.magnitude[i] > sp.magnitude[best]) best = i;
    EXPECT_NEAR(sp.u[best % sp.u.size()],
                std::cos(10 * kDegToRad) * std::sin(20 * kDegToRad), 2.0 / 64);
    EXPECT_NEAR(sp.w[best / sp.u.size()], std::sin(10 * kDegToRad), 2.0 / 32);
}

TEST(Angle2D, NlsSeparatesSourcesWithEqualAzimuth) {
    // The overhead-sign case: same azimuth, different elevation.
    const auto a = ura(32, 16);
    const auto est = estimate_angles_nls(
        make_snapshot(a, {{-2, 0, 1, 0.3}, {-2, 10, 0.8, 1.9}}, 0.1), a, 0.1);
    ASSERT_EQ(est.size(), 2u);
    expect_direction(est, -2, 0, 0.3);
    expect_direction(est, -2, 10, 0.3);
}

TEST(Angle2D, EspritResolvesBelowTheBeamwidthAndPairsAngles) {
    // 16 x 8 elements: 3 dB beamwidth 6.3 x 12.7 deg. The sources are 4 and 6
    // deg apart, i.e. inside one beam on both axes.
    const auto a = ura(16, 8);
    const auto x = make_snapshot(a, {{0, 0, 1, 0.0}, {4, 6, 1, 1.5}}, 1e-4);
    const auto est = estimate_angles_esprit(x, a, 1e-4);
    ASSERT_EQ(est.size(), 2u);
    expect_direction(est, 0, 0, 0.5);
    expect_direction(est, 4, 6, 0.5);
}

TEST(Angle2D, EspritWorksOnAzimuthOnlyArray) {
    const auto a = ura(16, 1);
    const auto est = estimate_angles_esprit(
        make_snapshot(a, {{-20, 0, 1, 0}, {15, 0, 1, 1}}, 1e-3), a, 1e-3);
    ASSERT_EQ(est.size(), 2u);
    expect_direction(est, -20, 0, 0.5);
    expect_direction(est, 15, 0, 0.5);
    EXPECT_EQ(est[0].elevation_confidence, AngleConfidence::None);
}

TEST(Angle2D, NoiseOnlyGivesFewDetections) {
    const auto a = ura(32, 16);
    int false_alarms = 0;
    for (unsigned seed = 1; seed <= 100; ++seed)
        false_alarms += static_cast<int>(
            estimate_angles_nls(make_snapshot(a, {}, 1.0, seed), a, 1.0).size());
    EXPECT_LE(false_alarms, 1);
}

TEST(Angle2D, ReportedStdMatchesActualScatter) {
    const auto a = ura(16, 8);
    double se_az = 0, se_el = 0, crb_az = 0, crb_el = 0;
    const unsigned runs = 200;
    for (unsigned i = 0; i < runs; ++i) {
        const auto est = estimate_angles_nls(
            make_snapshot(a, {{10, 5, 1, 0.7}}, 1.0, 100 + i), a, 1.0);
        ASSERT_GE(est.size(), 1u);
        se_az += std::pow(est[0].azimuth_rad - 10 * kDegToRad, 2);
        se_el += std::pow(est[0].elevation_rad - 5 * kDegToRad, 2);
        crb_az += est[0].azimuth_std_rad;
        crb_el += est[0].elevation_std_rad;
    }
    EXPECT_NEAR(std::sqrt(se_az / runs) / (crb_az / runs), 1.0, 0.25);
    EXPECT_NEAR(std::sqrt(se_el / runs) / (crb_el / runs), 1.0, 0.25);
}

TEST(Angle2D, ConfidenceFollowsSnr) {
    const auto a = ura(32, 16);
    const auto strong = estimate_angles_nls(make_snapshot(a, {{0, 0, 1, 0}}, 0.01), a, 0.01);
    const auto weak   = estimate_angles_nls(make_snapshot(a, {{0, 0, 1, 0}}, 15.0), a, 15.0);
    ASSERT_FALSE(strong.empty());
    ASSERT_FALSE(weak.empty());
    EXPECT_EQ(strong[0].elevation_confidence, AngleConfidence::High);
    EXPECT_LT(weak[0].elevation_confidence, strong[0].elevation_confidence);
}

TEST(Angle2D, RejectsInvalidSizes) {
    const std::vector<complexd> x(5);
    EXPECT_THROW((void)estimate_angles_nls(x, ura(4, 2), 1.0), std::invalid_argument);
    EXPECT_THROW((void)angle_fft_2d(x, ura(5, 1), 12), std::invalid_argument);
}

TEST(Shape3D, SignAndCarBelowItAreSeparateObjects) {
    shape::PointCloud3D cloud;
    for (int i = 0; i <= 8; ++i) {
        for (int j = 0; j <= 3; ++j) {
            cloud.push_back({28.0, -4.0 + i, 5.0 + 0.4 * j, 0.0, 1.0});        // sign
            cloud.push_back({28.0 + 0.5 * i, -1.0, 0.2 + 0.4 * j, 0.0, 1.0});  // car
        }
    }
    shape::Extractor3DConfig cfg;
    cfg.height_trim = 0.0;
    auto objs = shape::extract_objects_3d(cloud, cfg);
    ASSERT_EQ(objs.size(), 2u);
    if (objs[0].box.cz > objs[1].box.cz) std::swap(objs[0], objs[1]);
    EXPECT_NEAR(objs[0].box.cz, 0.8, 1e-9);
    EXPECT_NEAR(objs[0].box.height, 1.2, 1e-9);
    EXPECT_NEAR(objs[1].box.z_min(), 5.0, 1e-9);
    EXPECT_NEAR(objs[1].box.length, 8.0, 0.1);
}

TEST(Shape3D, FlatObjectKeepsItsHeading) {
    // Only one face of a sign is visible, so its points form a noisy line.
    std::mt19937 rng(3);
    std::normal_distribution<double> noise(0.0, 0.05);
    shape::PointCloud3D cloud;
    for (int i = 0; i <= 16; ++i)
        cloud.push_back({28.0 + noise(rng), -5.0 + 0.5 * i, 5.5, 0.0, 1.0});
    const auto objs = shape::extract_objects_3d(cloud);
    ASSERT_EQ(objs.size(), 1u);
    EXPECT_NEAR(std::abs(std::sin(objs[0].box.heading_rad)), 1.0, 0.01);
    EXPECT_NEAR(objs[0].box.length, 8.0, 0.2);
}

TEST(Shape3D, VelocitySeparatesOverlappingClusters) {
    shape::PointCloud3D cloud;
    for (int i = 0; i < 10; ++i) {
        cloud.push_back({10.0 + 0.2 * i, 0.0, 1.0, 0.0, 1.0});
        cloud.push_back({10.0 + 0.2 * i, 0.3, 1.0, 8.0, 1.0});
    }
    EXPECT_EQ(shape::euclidean_cluster_3d(cloud).size(), 2u);
}

TEST(Shape3D, TrackerEstimatesVerticalMotion) {
    shape::ShapeTracker tracker;
    for (int f = 0; f < 40; ++f) {
        shape::OrientedBox b;
        b.cx = 10.0; b.length = 2.0; b.width = 1.0; b.height = 1.5;
        b.cz = 1.0 + 0.5 * 0.1 * f;
        tracker.step(std::vector{b}, 0.1 * f);
    }
    ASSERT_EQ(tracker.objects().size(), 1u);
    const auto& o = tracker.objects()[0];
    EXPECT_NEAR(o.box.cz, 1.0 + 0.5 * 3.9, 0.05);
    EXPECT_NEAR(o.vz, 0.5, 0.05);
    EXPECT_NEAR(o.box.height, 1.5, 1e-9);
}

TEST(Shape3D, TrackerKeepsStackedObjectsApart) {
    shape::ShapeTracker tracker;
    for (int f = 0; f < 5; ++f) {
        shape::OrientedBox low, high;
        low.cx = high.cx = 28.0;
        low.length = high.length = 4.0;
        low.width = high.width = 1.0;
        low.cz = 0.8; high.cz = 5.5;
        // Swap the order every frame: only height can identify them.
        tracker.step(f % 2 ? std::vector{low, high} : std::vector{high, low}, 0.1 * f);
    }
    ASSERT_EQ(tracker.objects().size(), 2u);
    EXPECT_NEAR(std::abs(tracker.objects()[0].box.cz - tracker.objects()[1].box.cz),
                4.7, 1e-6);
}
