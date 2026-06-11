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
// shape/euclidean_cluster.hpp — ポイントクラウドのユークリッドクラスタリング
// ==========================================================================
// 1 フレームのポイントクラウドを、空間的に近い点どうしのまとまり
// (クラスタ)に分割する。各クラスタが「物体 1 つの候補」となる。
//
// 【なぜ必要か】
//   レーダーのポイントクラウドには複数の物体の検出点が混在する。形状
//   (矩形)を推定するには、まず「どの点がどの物体に属するか」を決めねば
//   ならない。ユークリッドクラスタリングは、距離 eps_m 以内に隣接点がある
//   点どうしを同じクラスタにまとめる、密度ベースの単純で頑健な手法である
//   (DBSCAN のクラスタリング部分に相当)。
//
// 【processing/cluster.hpp との違い】
//   processing/cluster.hpp は Range-Doppler セル平面で隣接 CFAR セルを
//   8 連結でまとめ、「1 物体 = 1 検出点」に集約する。一方こちらは、デカルト
//   座標に変換したあとのポイントクラウドを対象に、「1 物体 = 複数点の
//   クラスタ」としてまとめ直す。形状推定は複数点を必要とするため、点を
//   1 つに潰さずグループとして残すのがねらい。
//
// 【レーダー処理パイプラインでの位置づけ】
//   ポイントクラウド → ユークリッドクラスタリング(本ファイル)
//   → L 字フィッティング → OrientedBox。
// ==========================================================================

#pragma once

#include <cstddef>
#include <vector>

#include "radarcore/shape/point_cloud.hpp"

namespace radarcore::shape {

/// Tunables for Euclidean clustering.
struct ClusterConfig {
    /// Two points are considered neighbours if they lie within this
    /// distance of each other [m]. Larger values merge nearby objects;
    /// smaller values split a single sparse object into pieces.
    double eps_m{1.0};

    /// Clusters with fewer than this many points are discarded as noise.
    /// L-shape fitting needs a handful of points to be meaningful, so a
    /// minimum of 3-5 is typical.
    std::size_t min_points{4};
};

/// One cluster of points belonging (presumably) to a single object.
///
/// `point_indices` refers back into the input PointCloud2D, so callers can
/// recover intensities or any other per-point data. `points` is a
/// convenience copy of the cluster's coordinates for direct consumption by
/// the L-shape fitter.
struct PointCluster {
    std::vector<std::size_t> point_indices;
    std::vector<Point2D>     points;

    [[nodiscard]] std::size_t size()  const noexcept { return points.size(); }
    [[nodiscard]] bool        empty() const noexcept { return points.empty(); }
};

/// Partition a point cloud into Euclidean clusters.
///
/// Uses a uniform spatial grid (cell size = eps_m) so that neighbour
/// queries are O(1) on average, making the whole routine roughly O(N) for
/// the ~640-point clouds this project targets. Points that end up in a
/// cluster smaller than `cfg.min_points` are dropped from the output.
///
/// The returned clusters are in no particular order.
[[nodiscard]] std::vector<PointCluster>
euclidean_cluster(const PointCloud2D& cloud, const ClusterConfig& cfg = {});

}  // namespace radarcore::shape
