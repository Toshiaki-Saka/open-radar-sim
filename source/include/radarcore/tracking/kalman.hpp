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
// tracking/kalman.hpp — 等速度モデルのカルマンフィルタ
// ==========================================================================
// 等速度(constant-velocity)運動モデルに基づくカルマンフィルタ KalmanCV。
// トラック 1 本ごとの状態推定の中核。
//
// 【予測と更新のサイクル】
//   - predict : 等速度モデルで次フレームの状態 [x,y,vx,vy] と誤差共分散を
//               外挿する。プロセスノイズは「軸ごとの加速度標準偏差」1 つで
//               パラメータ化し、そこから離散時間のプロセスノイズ行列 Q を導出。
//   - update  : 観測(検出点のデカルト座標 [x,y])を取り込み、カルマンゲインで
//               重み付けして状態と共分散を補正する。
//
// 【対応】 TI TIDEP-01034 図2-7 グループトラッカーの白色サブブロック
//          (古典的な拡張カルマンフィルタ演算: 予測・更新)。本実装は観測モデルが
//          線形(デカルト座標観測)なので線形カルマンフィルタで足りる。
// ==========================================================================

#pragma once

#include <Eigen/Dense>

#include "radarcore/tracking/track.hpp"

namespace radarcore::tracking {

/// Constant-velocity Kalman filter operating on Track::x and Track::P.
///
/// State:        x = [x, y, vx, vy]^T
/// Measurement:  z = [x_obs, y_obs]^T
/// Process:      x_{k+1} = F(dt) * x_k + w,   w ~ N(0, Q(dt))
/// Measurement:  z_k     = H * x_k + v,        v ~ N(0, R)
///
/// `process_noise_std` is the per-axis standard deviation of the
/// continuous-time acceleration noise (in m/s^2). The discrete-time Q
/// matrix is derived from it via the standard discrete-white-noise model.
class KalmanCV {
public:
    KalmanCV() = default;

    /// Build with measurement noise [m] and process acceleration noise [m/s^2].
    KalmanCV(double measurement_noise_std, double process_noise_std) noexcept
        : meas_std_{measurement_noise_std}
        , proc_std_{process_noise_std}
    {}

    void set_measurement_noise(double s) noexcept { meas_std_ = s; }
    void set_process_noise   (double s) noexcept { proc_std_  = s; }

    /// Initialise a fresh track from a single (x, y) measurement, using a
    /// large initial velocity uncertainty.
    void init_track(Track& t, const Eigen::Vector2d& z, double t0) const;

    /// Advance state and covariance by `dt` seconds (no measurement).
    void predict(Track& t, double dt) const;

    /// Apply a measurement update with z = (x_obs, y_obs).
    void update(Track& t, const Eigen::Vector2d& z, double now) const;

    /// Squared Mahalanobis distance between a predicted track and a
    /// candidate measurement, used by the data-association layer.
    [[nodiscard]] double mahalanobis_sq(const Track& t,
                                        const Eigen::Vector2d& z) const;

    [[nodiscard]] Eigen::Matrix2d innovation_covariance(const Track& t) const;

private:
    [[nodiscard]] Eigen::Matrix4d transition  (double dt) const;
    [[nodiscard]] Eigen::Matrix4d process_noise(double dt) const;

    double meas_std_{0.5};   ///< [m]
    double proc_std_{1.0};   ///< [m/s^2]
};

}  // namespace radarcore::tracking
