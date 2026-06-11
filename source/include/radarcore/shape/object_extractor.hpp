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
// shape/object_extractor.hpp — 点群→オブジェクト矩形リストの一括抽出
// ==========================================================================
// 1 フレームのポイントクラウドを受け取り、「クラスタリング → L 字
// フィッティング」をまとめて適用し、その場にある物体の OrientedBox の
// リストを返す高水準エントリポイント。
//
// 【役割】
//   shape モジュールの 2 段(euclidean_cluster と l_shape_fit)を結線し、
//   CLI や形状トラッカーが 1 関数で「点群 → 物体形状リスト」を得られる
//   ようにする。各段を個別に呼びたい場合は euclidean_cluster.hpp /
//   l_shape_fit.hpp を直接使えばよい。
//
// 【レーダー処理パイプラインでの位置づけ】
//   ポイントクラウド → extract_objects(本ファイル)→ OrientedBox のリスト
//   → 形状トラッカー(shape/shape_tracker.hpp)。
// ==========================================================================

#pragma once

#include <optional>
#include <vector>

#include "radarcore/shape/euclidean_cluster.hpp"
#include "radarcore/shape/l_shape_fit.hpp"
#include "radarcore/shape/point_cloud.hpp"

namespace radarcore::shape {

/// Tunables for one-shot object extraction. Bundles the cluster and
/// L-shape configs plus a couple of post-fit sanity gates.
struct ExtractorConfig {
    ClusterConfig cluster{};
    LShapeConfig  lshape{};

    /// Reject boxes whose longer side exceeds this [m]. Guards against a
    /// cluster that accidentally merged two vehicles. 0 disables the gate.
    double max_length_m{20.0};

    /// Reject boxes whose longer side is below this [m]. Guards against a
    /// tiny noise cluster. 0 disables the gate.
    double min_length_m{0.3};
};

/// One extracted object: its fitted box plus a back-reference to the
/// cluster it came from (useful for visualisation / debugging).
struct ExtractedObject {
    OrientedBox box;
    PointCluster cluster;
};

/// Extract all objects from a point cloud in one call.
///
/// Pipeline: euclidean_cluster -> fit_l_shape per cluster -> size gating.
/// Clusters that fail to fit, or whose box fails the size gates, are
/// dropped. The returned objects are in no particular order.
[[nodiscard]] std::vector<ExtractedObject>
extract_objects(const PointCloud2D& cloud, const ExtractorConfig& cfg = {});

}  // namespace radarcore::shape
