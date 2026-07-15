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
// scene/scene_to_targets.hpp — scene-to-target-list conversion
// ==========================================================================
// An adapter that bridges the time-evolving scene (DynamicScene) and the
// ray tracer (RadarRayTracer2D).
//
// [Contents]
//   - build_tracer_at : builds a ray tracer whose targets and walls match
//                       the scene at time t (the radar is placed at the
//                       origin).
//   - Configuration and conversion functions for obtaining TargetSpec via
//     ray tracing.
//
// [Role]
//   Connects the two input paths — "analytical signal synthesis" and
//   "physical detection generation via ray tracing" — to the tracking
//   pipeline through a common interface.
// ==========================================================================

#pragma once

#include <vector>

#include "radarcore/scene/dynamic_scene.hpp"
#include "radarcore/scene/raytracer.hpp"
#include "radarcore/signal/multichannel.hpp"

namespace radarcore::scene {

/// Build a `RadarRayTracer2D` instance whose targets / walls match the
/// scene at time `t_s`. The radar is placed at the origin.
[[nodiscard]] RadarRayTracer2D build_tracer_at(const DynamicScene& scene,
                                                double t_s);

/// Configuration for the ray-tracing source path.
///
/// `fov_deg` and `ray_count` control the angular fan that the radar
/// emits. `max_bounce` allows ray reflections off walls. `min_power`
/// filters out very weak detections (which would not have crossed CFAR
/// in a real radar anyway and only inflate the detection list).
struct RayTraceSourceConfig {
    double fov_deg{120.0};
    int    ray_count{361};      ///< number of rays in the fan
    int    max_bounce{1};
    double min_power{0.0};      ///< drop detections below this received power
};

/// Run a full ray-tracing scan against `scene` at time `t_s` and convert
/// the resulting hit list into a vector of `signal::TargetSpec` ready for
/// the analytical FMCW synthesiser.
///
/// The conversion preserves the **measured** geometry from ray tracing:
///   range_m  := total path length from radar to the target hit
///   azimuth  := direction of the *outgoing* ray from the radar
///   rcs_m2   := the ray's accumulated power, used as an SNR proxy
///
/// Doppler is taken from the matching DynamicTarget's truth velocity,
/// projected onto the **outgoing-ray direction** (not the line-of-sight
/// from the radar to the target). For direct-line hits the two
/// directions coincide; for bounce hits using the outgoing-ray direction
/// keeps the apparent radial velocity consistent with the apparent
/// position the radar will see.
///
/// Hits whose origin target cannot be matched by name (e.g. ghost
/// reflections off walls without a labeled target) are reported with
/// zero radial velocity.
[[nodiscard]] std::vector<signal::TargetSpec>
raytrace_to_targets(const DynamicScene& scene, double t_s,
                    const RayTraceSourceConfig& cfg);

}  // namespace radarcore::scene
