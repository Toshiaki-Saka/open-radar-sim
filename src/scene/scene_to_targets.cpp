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
// scene/scene_to_targets.cpp — Scene-to-target conversion implementation
// ==========================================================================
// Implementation of scene/scene_to_targets.hpp. Builds a ray tracer from a
// time slice of the dynamic scene and converts it into the list of
// TargetSpec entries consumed by the signal synthesis side.
// ==========================================================================

#include "radarcore/scene/scene_to_targets.hpp"

#include <cmath>
#include <unordered_map>

namespace radarcore::scene {

namespace {

/// Map a `RayDetection.target_name` back to the underlying DynamicTarget
/// so we can read its truth velocity for the Doppler component.
struct VelocityLookup {
    std::unordered_map<std::string, std::pair<double, double>> by_name;

    explicit VelocityLookup(const DynamicScene& scene) {
        by_name.reserve(scene.targets.size());
        for (const auto& t : scene.targets) {
            by_name.emplace(t.name, std::make_pair(t.vx_mps, t.vy_mps));
        }
    }

    [[nodiscard]] std::pair<double, double>
    operator()(const std::string& name) const {
        auto it = by_name.find(name);
        if (it == by_name.end()) return {0.0, 0.0};
        return it->second;
    }
};

}  // namespace

RadarRayTracer2D build_tracer_at(const DynamicScene& scene, double t_s) {
    RadarRayTracer2D tr;
    tr.radar_pos = Vec2{0.0, 0.0};
    tr.targets.clear();
    tr.walls.clear();

    tr.targets.reserve(scene.targets.size());
    for (const auto& dt : scene.targets) {
        const double cx = dt.x0_m + dt.vx_mps * t_s;
        const double cy = dt.y0_m + dt.vy_mps * t_s;
        // Map RCS [m^2] onto a [0, 1] reflectivity by tanh-saturating; this
        // is purely a visual/educational choice -- the underlying ray tracer
        // does not implement the radar equation.
        const double refl = std::tanh(dt.rcs_m2 / 5.0) * 0.9 + 0.1;
        tr.targets.push_back(CircleTarget{
            Vec2{cx, cy}, dt.radius_m, refl, dt.name});
    }

    tr.walls.reserve(scene.walls.size());
    for (const auto& dw : scene.walls) {
        tr.walls.push_back(Wall{
            Vec2{dw.x1_m, dw.y1_m},
            Vec2{dw.x2_m, dw.y2_m},
            dw.reflectivity, dw.name});
    }
    return tr;
}

std::vector<signal::TargetSpec>
raytrace_to_targets(const DynamicScene& scene, double t_s,
                    const RayTraceSourceConfig& cfg) {
    auto tracer = build_tracer_at(scene, t_s);
    auto scan   = tracer.scan(cfg.fov_deg, cfg.ray_count, cfg.max_bounce);

    VelocityLookup vel(scene);

    std::vector<signal::TargetSpec> out;
    out.reserve(scan.detections.size());

    for (const auto& d : scan.detections) {
        if (cfg.min_power > 0.0 && d.power < cfg.min_power) continue;
        if (d.path_points.size() < 2)                       continue;

        // Outgoing-ray direction: from the radar toward the first segment
        // of the path. Encodes the angle the radar would attribute to this
        // detection regardless of any wall bounces along the way.
        const Vec2 dir = d.path_points[1] - d.path_points[0];
        const double az = std::atan2(dir.y, dir.x);

        // Radial velocity: project the matching target's truth velocity
        // onto the outgoing-ray direction. For direct hits this is the
        // standard line-of-sight projection. For bounce hits, the radar
        // perceives the apparent position along the outgoing ray, so the
        // matching apparent velocity is along the same direction.
        auto [vx, vy] = vel(d.target_name);
        const double inv_len = 1.0 / std::max(dir.norm(), 1e-12);
        const double dx_hat  = dir.x * inv_len;
        const double dy_hat  = dir.y * inv_len;
        // Positive = closing (radar sees range decreasing). The component
        // of the target's velocity *away* from the radar is (vx, vy) . dir_hat;
        // closing velocity is the negative of that.
        const double v_radial = -(vx * dx_hat + vy * dy_hat);

        signal::TargetSpec ts{};
        ts.range_m      = d.range_m;
        ts.velocity_mps = v_radial;
        ts.azimuth_rad  = az;
        // Use received power (already reflectivity * 1/r^4 from the tracer)
        // as the synthesis amplitude scaler. We rescale it into a usable
        // range so that the FMCW synthesiser does not see vanishingly
        // small numbers; the tracer's intrinsic 1/r^4 spread is already
        // captured here.
        ts.rcs_m2       = d.power * 1e6;     // empirical scaling
        ts.name         = d.target_name;
        out.push_back(std::move(ts));
    }
    return out;
}

}  // namespace radarcore::scene
