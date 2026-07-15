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
// tracking/kalman.hpp — constant-velocity model Kalman filter
// ==========================================================================
// KalmanCV: a Kalman filter based on a constant-velocity motion model.
// The core of per-track state estimation.
//
// [Predict/update cycle]
//   - predict : extrapolate the next frame's state [x, y, vx, vy] and error
//               covariance with the constant-velocity model. The process
//               noise is parameterised by a single "per-axis acceleration
//               standard deviation", from which the discrete-time process
//               noise matrix Q is derived.
//   - update  : ingest the measurement (a detection point's Cartesian
//               coordinates [x, y]) and correct the state and covariance,
//               weighting by the Kalman gain.
//
// [Correspondence] The white sub-block of the group tracker in TI TIDEP-01034
//                  Figure 2-7 (classic extended Kalman filter operations:
//                  predict/update). Since the measurement model here is linear
//                  (Cartesian-coordinate observation), a linear Kalman filter
//                  suffices.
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
