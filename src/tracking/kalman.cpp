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
// tracking/kalman.cpp — Kalman filter implementation
// ==========================================================================
// Implementation of tracking/kalman.hpp. Builds the state-transition matrix,
// measurement matrix, and process-noise matrix Q for the constant-velocity
// model, and implements the predict / update steps.
// ==========================================================================

#include "radarcore/tracking/kalman.hpp"

namespace radarcore::tracking {

namespace {

/// Measurement matrix H: pulls (x, y) from the state vector.
const Eigen::Matrix<double, 2, 4>& H_matrix() {
    static const Eigen::Matrix<double, 2, 4> H = []{
        Eigen::Matrix<double, 2, 4> m;
        m << 1, 0, 0, 0,
             0, 1, 0, 0;
        return m;
    }();
    return H;
}

}  // namespace

Eigen::Matrix4d KalmanCV::transition(double dt) const {
    Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
    F(0, 2) = dt;
    F(1, 3) = dt;
    return F;
}

Eigen::Matrix4d KalmanCV::process_noise(double dt) const {
    // Discrete-time process noise for a constant-velocity model driven by
    // white acceleration of variance sigma_a^2.
    //
    //   Q = sigma_a^2 * [[ dt^4/4   0       dt^3/2  0      ]
    //                    [ 0        dt^4/4  0       dt^3/2 ]
    //                    [ dt^3/2   0       dt^2    0      ]
    //                    [ 0        dt^3/2  0       dt^2   ]]
    const double sa2 = proc_std_ * proc_std_;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt3 * dt;

    Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
    Q(0, 0) = dt4 / 4.0;
    Q(1, 1) = dt4 / 4.0;
    Q(2, 2) = dt2;
    Q(3, 3) = dt2;
    Q(0, 2) = dt3 / 2.0;  Q(2, 0) = dt3 / 2.0;
    Q(1, 3) = dt3 / 2.0;  Q(3, 1) = dt3 / 2.0;
    return sa2 * Q;
}

void KalmanCV::init_track(Track& t, const Eigen::Vector2d& z, double t0) const {
    t.x.setZero();
    t.x(0) = z(0);
    t.x(1) = z(1);

    // Initial covariance: position uncertainty at the measurement noise
    // level, velocity uncertainty large (we don't know the speed yet).
    const double r = meas_std_ * meas_std_;
    t.P.setZero();
    t.P(0, 0) = r;
    t.P(1, 1) = r;
    t.P(2, 2) = 100.0;   // (10 m/s)^2
    t.P(3, 3) = 100.0;

    t.last_update_time_s = t0;
    t.hits   = 1;
    t.misses = 0;
}

void KalmanCV::predict(Track& t, double dt) const {
    if (dt <= 0.0) return;
    const Eigen::Matrix4d F = transition(dt);
    const Eigen::Matrix4d Q = process_noise(dt);
    t.x = F * t.x;
    t.P = F * t.P * F.transpose() + Q;
}

Eigen::Matrix2d KalmanCV::innovation_covariance(const Track& t) const {
    const auto&         H = H_matrix();
    const Eigen::Matrix2d R = (meas_std_ * meas_std_) * Eigen::Matrix2d::Identity();
    return H * t.P * H.transpose() + R;
}

double KalmanCV::mahalanobis_sq(const Track& t, const Eigen::Vector2d& z) const {
    const auto&           H = H_matrix();
    const Eigen::Vector2d y = z - H * t.x;
    const Eigen::Matrix2d S = innovation_covariance(t);
    return y.transpose() * S.ldlt().solve(y);
}

void KalmanCV::update(Track& t, const Eigen::Vector2d& z, double now) const {
    const auto&           H = H_matrix();
    const Eigen::Matrix2d R = (meas_std_ * meas_std_) * Eigen::Matrix2d::Identity();
    const Eigen::Vector2d y = z - H * t.x;
    const Eigen::Matrix2d S = H * t.P * H.transpose() + R;
    const Eigen::Matrix<double, 4, 2> K = t.P * H.transpose() * S.inverse();
    t.x = t.x + K * y;
    t.P = (Eigen::Matrix4d::Identity() - K * H) * t.P;
    t.last_update_time_s = now;
    ++t.hits;
    t.misses = 0;
}

}  // namespace radarcore::tracking
