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
// tracking/hungarian.hpp — assignment via the Hungarian algorithm
// ==========================================================================
// Optimal assignment solver based on the Hungarian algorithm
// (Jonker-Volgenant method).
//
// [Role]
//   In multi-target tracking, the multiple detection points of each frame
//   must be matched one-to-one with the multiple existing tracks. Given a
//   cost matrix (e.g. the Mahalanobis distance of detection x track), it
//   finds the assignment that minimises the total cost. This is the core of
//   global nearest neighbour (GNN) data association.
//
// [Numerical considerations]
//   Out-of-gate "forbidden edges" (Mahalanobis distance exceeding the
//   threshold) are represented not by +infinity but by a large finite value
//   (big-M). This keeps the dual-variable updates numerically stable.
//
// [Correspondence] The Assignment within the Association block in TI
//                  TIDEP-01034 Figure 2-7.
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
