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
// signal/doppler_ambiguity.hpp — Doppler velocity folding (aliasing) resolution
// ==========================================================================
// The Doppler FFT measures velocity from the phase difference between chirps,
// so when the phase exceeds +/-pi — that is, when the radial velocity exceeds
// the maximum unambiguous velocity v_max = lambda / (4 * chirp_period) — the
// measurement is observed "folded" into [-v_max, +v_max).
//
// The true value v_true is observed as a value folded within a window of
// width 2*v_max:
//     v_meas = v_true - 2*v_max * round(v_true / (2*v_max))
//
// De-aliasing recovers the true value by choosing the folding branch closest
// to a reference velocity v_ref obtained through another path (e.g. a
// range-rate estimated by the tracker from the time series of positions, which
// does not fold):
//     k          = round((v_ref - v_meas) / (2*v_max))
//     v_true_est = v_meas + 2*v_max * k
//
// This header provides pure functions that take v_max as an argument, used in
// combination with FmcwChirp::max_velocity_mps()
// (include/radarcore/signal/fmcw_chirp.hpp).
// ==========================================================================

#pragma once

#include <cmath>
#include <limits>

namespace radarcore::signal {

/// Forward folding model: how a true radial velocity `v_true` is *observed*
/// after Doppler aliasing, wrapped into the unambiguous interval
/// [-v_max, +v_max). Useful for synthesising/aliasing test signals.
///
/// `v_max` is the one-sided maximum unambiguous radial speed
/// (FmcwChirp::max_velocity_mps()). If `v_max <= 0` the input is returned
/// unchanged (folding disabled).
[[nodiscard]] inline double fold_velocity(double v_true, double v_max) noexcept {
    if (!(v_max > 0.0)) return v_true;
    const double span = 2.0 * v_max;
    return v_true - span * std::round(v_true / span);
}

/// Number of 2*v_max windows to add to a folded measurement `v_meas` so that
/// it lands closest to the reference (unaliased) velocity `v_ref`. Returns 0
/// when de-aliasing is disabled (`v_max <= 0`).
///
/// `v_ref` is typically a track's predicted range-rate, which does not fold.
[[nodiscard]] inline int
velocity_fold_index(double v_meas, double v_ref, double v_max) noexcept {
    if (!(v_max > 0.0)) return 0;
    const double span = 2.0 * v_max;
    return static_cast<int>(std::lround((v_ref - v_meas) / span));
}

/// Resolve the Doppler folding ambiguity: unwrap a folded measurement
/// `v_meas` toward a reference (unaliased) velocity `v_ref`, returning the
/// estimated true radial velocity. With `v_max <= 0` the measurement is
/// returned unchanged.
[[nodiscard]] inline double
dealias_velocity(double v_meas, double v_ref, double v_max) noexcept {
    if (!(v_max > 0.0)) return v_meas;
    return v_meas + 2.0 * v_max * velocity_fold_index(v_meas, v_ref, v_max);
}

/// Multiple-PRF (staggered chirp) de-aliasing.
///
/// The same target measured with two different chirp periods folds into two
/// different unambiguous intervals: `v1` in [-v_max1, v_max1) and `v2` in
/// [-v_max2, v_max2). The true velocity is the value consistent with *both*
/// foldings; an aliased value is consistent with only one. This searches the
/// unfoldings of `v1` (in steps of 2*v_max1, up to |v| <= v_search_max) and
/// returns the candidate whose residual against `v2` (modulo 2*v_max2) is
/// smallest — i.e. the velocity the two PRFs agree on.
///
/// This needs no tracker and resolves within a single frame, at the cost of
/// transmitting/processing two chirp configurations. The combined
/// unambiguous span is much larger than either v_max alone (it repeats at the
/// least common multiple of 2*v_max1 and 2*v_max2). `v_search_max` bounds the
/// search to the physically plausible speed range. With either v_max <= 0 the
/// first measurement is returned unchanged.
[[nodiscard]] inline double
dealias_velocity_dual_prf(double v1, double v_max1,
                          double v2, double v_max2,
                          double v_search_max) noexcept {
    if (!(v_max1 > 0.0) || !(v_max2 > 0.0)) return v1;
    const double span1 = 2.0 * v_max1;
    const int kmax = static_cast<int>(std::ceil(v_search_max / span1));
    double best       = v1;
    double best_resid = std::numeric_limits<double>::infinity();
    for (int k = -kmax; k <= kmax; ++k) {
        const double cand = v1 + span1 * k;
        if (std::abs(cand) > v_search_max) continue;
        // Residual = how far `cand` is from being congruent to v2 modulo the
        // second PRF's unambiguous span. Zero means perfect agreement.
        const double resid = std::abs(fold_velocity(cand - v2, v_max2));
        if (resid < best_resid) {
            best_resid = resid;
            best       = cand;
        }
    }
    return best;
}

}  // namespace radarcore::signal
