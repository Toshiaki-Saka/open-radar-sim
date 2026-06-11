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
// shape/l_shape_fit.hpp — L字フィッティングによる矩形(OrientedBox)推定
// ==========================================================================
// 1 つの点クラスタに「向きのある矩形」を当てはめ、物体の幅・長さ・ヘディング角
// を推定する。
//
// 【L 字フィッティングとは】
//   レーダー(や LiDAR)から車両を見ると、見えるのは車体の 2 面——側面と
//   前面または後面——だけで、点群は L 字状に分布する。最小外接矩形では
//   外れ値に弱く、向きも安定しない。L 字フィッティングは「探索ベースの矩形
//   当てはめ」とも呼ばれ、矩形の向き θ を 0〜90 度の範囲で細かく回しながら
//   各 θ での当てはまりの良さを評価し、最良の θ を選ぶ。L 字の頂点(2 面が
//   交わる角)が自然に矩形の 1 隅として求まるため、実機 GUI の
//   「Ref.P Front Right Corner」のような参照点もそのまま得られる。
//
// 【評価基準(クライテリア)】
//   各 θ について、点群を矩形の 2 辺方向に射影し、当てはまりを採点する。
//   本実装は次の 2 つを提供する。
//     - Variance  : 各辺への射影残差の分散の小ささを評価(分散が小さい
//                   ほど点が辺に近い)。最も素直で頑健。
//     - Closeness : 点と最近接辺との距離の近さを評価(Zhang らの
//                   "closeness" 基準)。L 字の角がはっきりした点群に強い。
//
// 【参考】
//   X. Zhang, W. Xu, C. Dong, J. M. Dolan,
//   "Efficient L-Shape Fitting for Vehicle Detection Using Laser Scanners",
//   IEEE Intelligent Vehicles Symposium (IV), 2017.
//
// 【レーダー処理パイプラインでの位置づけ】
//   ポイントクラウド → ユークリッドクラスタリング
//   → L 字フィッティング(本ファイル)→ OrientedBox → 形状追跡。
// ==========================================================================

#pragma once

#include <optional>

#include "radarcore/shape/euclidean_cluster.hpp"
#include "radarcore/shape/point_cloud.hpp"

namespace radarcore::shape {

/// Scoring criterion used by the orientation search.
enum class FitCriterion {
    /// Minimise the sum of projection-residual variances on the two edges.
    /// Robust and the recommended default.
    Variance,
    /// Maximise the "closeness" score of Zhang et al. (2017): reward points
    /// that sit very close to their nearest edge.
    Closeness,
};

/// Tunables for L-shape fitting.
struct LShapeConfig {
    /// Orientation search range. A rectangle has 90-degree rotational
    /// symmetry, so searching [0, 90) degrees covers every distinct box.
    double angle_min_deg{0.0};
    double angle_max_deg{90.0};

    /// Angular step of the coarse search [degrees]. Smaller is more
    /// accurate but slower; 1 degree is a good balance.
    double angle_step_deg{1.0};

    /// After the coarse search, optionally refine around the best angle
    /// with a finer step for sub-degree heading accuracy.
    bool   refine{true};
    double refine_step_deg{0.1};

    /// Which scoring criterion to use.
    FitCriterion criterion{FitCriterion::Variance};

    /// Minimum points required to attempt a fit. Below this, fit_l_shape
    /// returns std::nullopt.
    std::size_t min_points{3};

    /// Heading disambiguation. The orientation search alone cannot tell
    /// the +length end from the -length end (a box is symmetric). When
    /// this is true, the heading is flipped if necessary so that the
    /// +length axis points away from the radar origin — a reasonable
    /// default for oncoming/receding traffic. Set false to keep the raw
    /// search angle.
    bool   orient_length_away_from_origin{true};
};

/// Fit an oriented rectangle to a single cluster of points.
///
/// Returns std::nullopt if the cluster has fewer than `cfg.min_points`
/// points. Otherwise returns the best-fitting OrientedBox, with `length`
/// the longer side, `width` the shorter side, `support_points` set to the
/// cluster size, and `fit_score` set to the winning criterion score.
[[nodiscard]] std::optional<OrientedBox>
fit_l_shape(const PointCluster& cluster, const LShapeConfig& cfg = {});

/// Convenience overload: fit directly to a list of points.
[[nodiscard]] std::optional<OrientedBox>
fit_l_shape(const std::vector<Point2D>& points, const LShapeConfig& cfg = {});

}  // namespace radarcore::shape
