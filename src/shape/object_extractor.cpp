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
// shape/object_extractor.cpp — point cloud -> object box list extraction
// ==========================================================================
// Implementation of object_extractor.hpp. Splits the cloud into clusters with
// euclidean_cluster, applies fit_l_shape to each cluster, and rejects clearly
// invalid boxes with a size gate.
// ==========================================================================

#include "radarcore/shape/object_extractor.hpp"

namespace radarcore::shape {

std::vector<ExtractedObject>
extract_objects(const PointCloud2D& cloud, const ExtractorConfig& cfg) {
    std::vector<ExtractedObject> objects;

    // ---- 1. Split the cloud into per-object clusters. -------------------
    const auto clusters = euclidean_cluster(cloud, cfg.cluster);
    objects.reserve(clusters.size());

    for (const auto& cluster : clusters) {
        // ---- 2. Fit an oriented rectangle to the cluster. --------------
        const auto box = fit_l_shape(cluster, cfg.lshape);
        if (!box.has_value()) {
            continue;  // too few points to fit
        }

        // ---- 3. Size-sanity gating. ------------------------------------
        if (cfg.max_length_m > 0.0 && box->length > cfg.max_length_m) {
            continue;  // cluster probably merged two objects
        }
        if (cfg.min_length_m > 0.0 && box->length < cfg.min_length_m) {
            continue;  // cluster probably noise
        }

        objects.push_back(ExtractedObject{*box, cluster});
    }

    return objects;
}

}  // namespace radarcore::shape
