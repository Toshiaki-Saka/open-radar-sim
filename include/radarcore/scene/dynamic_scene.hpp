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
// scene/dynamic_scene.hpp — time-evolving scene and JSON parser
// ==========================================================================
// A module that adds the notion of "time" to a static scene.
//
// [Contents]
//   - DynamicTarget : a target with a constant-velocity linear motion model.
//                     In the radar coordinate frame the origin is the radar
//                     position and +x is boresight (straight ahead).
//   - DynamicScene  : a scene made up of multiple DynamicTarget instances.
//   - parse_scene_json : parser that loads a scene-description JSON.
//   - snapshot(t)   : converts the state of each target at time t into a
//                     list of signal::TargetSpec used by the signal-
//                     synthesis side.
//
// [Role]
//   radar_track_cli calls this snapshot every frame to drive the synthesis
//   loop. The v0.4 ray-tracing closed loop takes the same JSON format as
//   input.
// ==========================================================================

#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "radarcore/signal/multichannel.hpp"

namespace radarcore::scene {

/// One target with a constant-velocity motion model in radar Cartesian
/// coordinates. The radar is at the origin with +x as boresight.
struct DynamicTarget {
    std::string name;
    double      x0_m{};      ///< position at t = 0
    double      y0_m{};
    double      vx_mps{};    ///< velocity (constant in v0.3)
    double      vy_mps{};
    double      rcs_m2{1.0};

    /// Physical radius for the ray-tracing path. Has no effect on the
    /// analytical synthesis path, where targets are point reflectors.
    double      radius_m{0.5};
};

/// A static line-segment wall in the scene. Walls only affect the
/// ray-tracing source path; the analytical path ignores them.
struct DynamicWall {
    std::string name;
    double      x1_m{}, y1_m{};
    double      x2_m{}, y2_m{};
    double      reflectivity{0.5};
};

/// Description of an entire dynamic scene the simulator will replay.
struct DynamicScene {
    std::vector<DynamicTarget> targets;
    std::vector<DynamicWall>   walls;
    double duration_s{2.0};   ///< total simulation time
    double frame_rate_hz{20}; ///< how often to emit a frame

    /// Snapshot the scene at time `t` (seconds since t=0) and return one
    /// `signal::TargetSpec` per target. Targets whose range collapses to
    /// numerical zero (vehicle passes through the radar) are dropped.
    [[nodiscard]] std::vector<signal::TargetSpec>
    snapshot(double t_s) const;
};

/// Parse a scene description from the minimal JSON dialect documented in
/// `examples/scenes/README.md`. Throws `std::runtime_error` on any syntax
/// or schema error, with a message that includes the byte offset.
[[nodiscard]] DynamicScene parse_scene_json(std::string_view text);

/// Convenience: read the file at `path`, then call `parse_scene_json`.
[[nodiscard]] DynamicScene load_scene_json(const std::string& path);

}  // namespace radarcore::scene
