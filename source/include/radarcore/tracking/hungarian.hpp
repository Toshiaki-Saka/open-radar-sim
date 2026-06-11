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
// tracking/hungarian.hpp — ハンガリアン法による割り当て
// ==========================================================================
// ハンガリアン法(Jonker-Volgenant 法)による最適割り当てソルバ。
//
// 【役割】
//   マルチターゲット追跡では、毎フレームの複数の検出点を複数の既存トラックに
//   1 対 1 で対応づける必要がある。コスト行列(検出×トラックのマハラノビス
//   距離など)を与えると、総コストを最小化する割り当てを求める。これが大域
//   最近傍(GNN: Global Nearest Neighbor)データ関連付けの中核。
//
// 【数値的な工夫】
//   ゲート外(マハラノビス距離がしきい値超過)の「禁止辺」は +∞ ではなく、
//   有限の大きな値(big-M)で表現する。これにより双対変数の更新が数値的に
//   安定する。
//
// 【対応】 TI TIDEP-01034 図2-7 Association ブロックの Assignment。
// ==========================================================================

#pragma once

#include <span>
#include <vector>

namespace radarcore::tracking {

/// Solve the rectangular assignment problem via the Hungarian algorithm
/// (Jonker-Volgenant style augmenting-path implementation).
///
/// `cost` is a row-major matrix of shape `n_rows` x `n_cols`. Rows are the
/// objects on one side of the bipartite graph (e.g. tracks), columns are
/// the objects on the other side (e.g. measurements). The function finds
/// the assignment of rows to columns that minimises the total cost.
///
/// Returns a vector of size `n_rows` where entry `i` is the column index
/// assigned to row `i`, or `-1` if row `i` is left unassigned (only
/// possible when n_rows > n_cols).
///
/// Costs of `+infinity` are treated as forbidden assignments.
[[nodiscard]] std::vector<int>
hungarian_assign(std::span<const double> cost, int n_rows, int n_cols);

}  // namespace radarcore::tracking
