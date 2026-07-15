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
#include <vector>

#include <gtest/gtest.h>

#include "radarcore/processing/cluster.hpp"

using namespace radarcore::processing;

TEST(Cluster, EmptyInputProducesEmptyOutput) {
    auto out = cluster_cfar_detections({});
    EXPECT_TRUE(out.empty());
}

TEST(Cluster, IsolatedDetectionsRemainIntact) {
    std::vector<CfarDetection> in = {
        {10, 20, 5.0, 1.0, 5.0},
        {30, 50, 4.0, 1.0, 4.0},   // far from the first
    };
    auto out = cluster_cfar_detections(in, 1, 1);
    EXPECT_EQ(out.size(), 2u);
}

TEST(Cluster, AdjacentDetectionsCollapseToOnePeak) {
    // Five detections in a 3x2 patch; the strongest should win.
    std::vector<CfarDetection> in = {
        {10, 20, 1.0, 1.0, 1.0},
        {10, 21, 5.0, 1.0, 5.0},   // peak
        {11, 20, 2.0, 1.0, 2.0},
        {11, 21, 3.0, 1.0, 3.0},
        {11, 22, 1.5, 1.0, 1.5},
    };
    auto out = cluster_cfar_detections(in, 1, 1);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0].doppler_bin, 10);
    EXPECT_EQ(out[0].range_bin,   21);
    EXPECT_DOUBLE_EQ(out[0].peak_magnitude, 5.0);
    EXPECT_EQ(out[0].member_count, 5);
}

TEST(Cluster, RadiusControlsConnectivity) {
    // Two cells two bins apart -- merged at radius 2, separate at radius 1.
    std::vector<CfarDetection> in = {
        {10, 20, 5.0, 1.0, 5.0},
        {10, 22, 4.0, 1.0, 4.0},
    };
    EXPECT_EQ(cluster_cfar_detections(in, 1, 1).size(), 2u);
    EXPECT_EQ(cluster_cfar_detections(in, 2, 2).size(), 1u);
}

TEST(Cluster, TransitiveMergeAcrossChain) {
    // (0,0), (0,1), (0,2) at radius 1 should all merge into one cluster.
    std::vector<CfarDetection> in = {
        {0, 0, 1.0, 1.0, 1.0},
        {0, 1, 5.0, 1.0, 5.0},
        {0, 2, 1.0, 1.0, 1.0},
    };
    auto out = cluster_cfar_detections(in, 1, 1);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0].member_count, 3);
    EXPECT_EQ(out[0].range_bin, 1);    // peak
}
