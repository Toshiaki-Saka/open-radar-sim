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
// tracking/hungarian.cpp — optimal solver for the linear assignment problem (LAP)
// ==========================================================================
// Implementation of tracking/hungarian.hpp. Computes the optimal assignment of
// a cost matrix via the Jonker-Volgenant (JV) method (JV and the Hungarian
// algorithm / Kuhn-Munkres are different algorithms; the function name
// hungarian_assign is historical, the actual implementation is JV).
// Forbidden edges are treated as finite big-M values.
// ==========================================================================

#include "radarcore/tracking/hungarian.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace radarcore::tracking {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

}  // namespace

std::vector<int> hungarian_assign(std::span<const double> cost,
                                   int n_rows, int n_cols) {
    if (n_rows < 0 || n_cols < 0) {
        throw std::invalid_argument("hungarian_assign: negative dimensions");
    }
    if (cost.size() !=
        static_cast<std::size_t>(n_rows) * static_cast<std::size_t>(n_cols)) {
        throw std::invalid_argument("hungarian_assign: cost size mismatch");
    }

    if (n_rows == 0) return {};
    if (n_cols == 0) return std::vector<int>(static_cast<std::size_t>(n_rows), -1);

    // Find the largest finite cost; we use it as the basis for "big" sentinel
    // values that mark forbidden / dummy edges. Using a finite stand-in
    // avoids the numerical issues caused by mixing infinities into the
    // running primal/dual updates.
    double max_finite = 0.0;
    for (double c : cost) {
        if (std::isfinite(c) && c > max_finite) max_finite = c;
    }
    const double kBig = (max_finite + 1.0) * 1e6 + 1e6;

    // Square padding for the augmenting-path solver.
    const int n = std::max(n_rows, n_cols);

    std::vector<std::vector<double>> a(static_cast<std::size_t>(n + 1),
        std::vector<double>(static_cast<std::size_t>(n + 1), 0.0));
    for (int i = 1; i <= n_rows; ++i) {
        for (int j = 1; j <= n_cols; ++j) {
            const double c = cost[static_cast<std::size_t>(i - 1)
                                * static_cast<std::size_t>(n_cols)
                                + static_cast<std::size_t>(j - 1)];
            a[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] =
                std::isfinite(c) ? c : kBig;
        }
    }
    // Padding cells:
    //  - dummy rows when n_rows < n_cols: zero-cost; lets the solver leave
    //    real columns unmatched without penalty.
    //  - dummy cols when n_cols < n_rows: kBig-cost; real rows avoid them
    //    if any real column is still available.
    if (n_cols < n_rows) {
        for (int i = 1; i <= n; ++i) {
            for (int j = n_cols + 1; j <= n; ++j) {
                a[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = kBig;
            }
        }
    }
    // (rows < cols case already filled with 0.0 above)

    std::vector<double> u(static_cast<std::size_t>(n + 1), 0.0);
    std::vector<double> v(static_cast<std::size_t>(n + 1), 0.0);
    std::vector<int>    p(static_cast<std::size_t>(n + 1), 0);
    std::vector<int>    way(static_cast<std::size_t>(n + 1), 0);

    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<double> minv(static_cast<std::size_t>(n + 1), kInf);
        std::vector<char>   used(static_cast<std::size_t>(n + 1), 0);

        do {
            used[static_cast<std::size_t>(j0)] = 1;
            const int i0 = p[static_cast<std::size_t>(j0)];
            double delta = kInf;
            int    j1    = 0;
            for (int j = 1; j <= n; ++j) {
                if (used[static_cast<std::size_t>(j)]) continue;
                const double cur =
                    a[static_cast<std::size_t>(i0)][static_cast<std::size_t>(j)]
                    - u[static_cast<std::size_t>(i0)]
                    - v[static_cast<std::size_t>(j)];
                if (cur < minv[static_cast<std::size_t>(j)]) {
                    minv[static_cast<std::size_t>(j)] = cur;
                    way [static_cast<std::size_t>(j)] = j0;
                }
                if (minv[static_cast<std::size_t>(j)] < delta) {
                    delta = minv[static_cast<std::size_t>(j)];
                    j1    = j;
                }
            }
            for (int j = 0; j <= n; ++j) {
                if (used[static_cast<std::size_t>(j)]) {
                    u[static_cast<std::size_t>(p[static_cast<std::size_t>(j)])] += delta;
                    v[static_cast<std::size_t>(j)]                              -= delta;
                } else {
                    minv[static_cast<std::size_t>(j)] -= delta;
                }
            }
            j0 = j1;
        } while (p[static_cast<std::size_t>(j0)] != 0);

        do {
            const int j1 = way[static_cast<std::size_t>(j0)];
            p[static_cast<std::size_t>(j0)] = p[static_cast<std::size_t>(j1)];
            j0 = j1;
        } while (j0);
    }

    // p[j] = i means column j is assigned to row i. Invert to row-major
    // and reject any assignment that landed on a kBig sentinel (forbidden
    // edge or dummy column).
    std::vector<int> result(static_cast<std::size_t>(n_rows), -1);
    for (int j = 1; j <= n; ++j) {
        const int i = p[static_cast<std::size_t>(j)];
        if (i >= 1 && i <= n_rows && j <= n_cols) {
            const double c = a[static_cast<std::size_t>(i)]
                              [static_cast<std::size_t>(j)];
            if (c < kBig) {
                result[static_cast<std::size_t>(i - 1)] = j - 1;
            }
        }
    }
    return result;
}

}  // namespace radarcore::tracking
