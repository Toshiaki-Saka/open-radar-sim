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
//
// radar_raytrace_cli
// ------------------
// Demonstration command-line frontend for the 2D ray-tracing scene
// generator. Sweeps a fan of rays through the default demo scene and
// writes either a human-readable summary (default) or a structured
// JSON document (`--json`) suitable for downstream visualisation.
// ==========================================================================
// apps/cli_raytrace — ray-tracing demo CLI
// ==========================================================================
// A CLI tool that performs an angle sweep with the radar ray tracer over a
// 2D scene and outputs detections or paths for visualization.
// ==========================================================================

#include <algorithm>
#include <format>
#include <iostream>
#include <string>
#include <string_view>

#include "radarcore/scene/raytracer.hpp"

using radarcore::scene::RadarRayTracer2D;
using radarcore::scene::ScanResult;
using radarcore::scene::Vec2;

namespace {

struct Args {
    bool   json       = false;
    double fov_deg    = 90.0;
    int    ray_count  = 121;
    int    max_bounce = 1;
};

Args parse(int argc, char* argv[]) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        std::string_view k{argv[i]};
        if      (k == "--json"   || k == "-j") a.json = true;
        else if (k == "--fov"    && i + 1 < argc) a.fov_deg    = std::stod(argv[++i]);
        else if (k == "--rays"   && i + 1 < argc) a.ray_count  = std::stoi(argv[++i]);
        else if (k == "--bounce" && i + 1 < argc) a.max_bounce = std::stoi(argv[++i]);
    }
    return a;
}

std::string vec2j(Vec2 v) {
    return std::format("[{:.6g}, {:.6g}]", v.x, v.y);
}

void print_json(const RadarRayTracer2D& tr, const ScanResult& scan) {
    auto& o = std::cout;

    o << "{\n  \"scene\": {\n";
    o << std::format("    \"radar_pos\": {},\n", vec2j(tr.radar_pos));

    o << "    \"targets\": [\n";
    for (std::size_t i = 0; i < tr.targets.size(); ++i) {
        const auto& t = tr.targets[i];
        o << std::format(
            "      {{\"name\": \"{}\", \"center\": {}, \"radius\": {:.6g},"
            " \"reflectivity\": {:.6g}}}",
            t.name, vec2j(t.center), t.radius, t.reflectivity);
        o << (i + 1 < tr.targets.size() ? ",\n" : "\n");
    }
    o << "    ],\n";

    o << "    \"walls\": [\n";
    for (std::size_t i = 0; i < tr.walls.size(); ++i) {
        const auto& w = tr.walls[i];
        o << std::format(
            "      {{\"name\": \"{}\", \"p1\": {}, \"p2\": {},"
            " \"reflectivity\": {:.6g}}}",
            w.name, vec2j(w.p1), vec2j(w.p2), w.reflectivity);
        o << (i + 1 < tr.walls.size() ? ",\n" : "\n");
    }
    o << "    ]\n  },\n";

    o << "  \"paths\": [\n";
    for (std::size_t i = 0; i < scan.paths.size(); ++i) {
        o << "    [";
        for (std::size_t j = 0; j < scan.paths[i].size(); ++j) {
            o << vec2j(scan.paths[i][j]);
            if (j + 1 < scan.paths[i].size()) o << ", ";
        }
        o << "]" << (i + 1 < scan.paths.size() ? ",\n" : "\n");
    }
    o << "  ],\n";

    o << "  \"detections\": [\n";
    for (std::size_t i = 0; i < scan.detections.size(); ++i) {
        const auto& d = scan.detections[i];
        o << std::format(
            "    {{\"target_name\": \"{}\", \"range_m\": {:.4f},"
            " \"power\": {:.6e},\n     \"path_points\": [",
            d.target_name, d.range_m, d.power);
        for (std::size_t j = 0; j < d.path_points.size(); ++j) {
            o << vec2j(d.path_points[j]);
            if (j + 1 < d.path_points.size()) o << ", ";
        }
        o << "]}" << (i + 1 < scan.detections.size() ? ",\n" : "\n");
    }
    o << "  ]\n}\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    const auto args = parse(argc, argv);

    RadarRayTracer2D tracer;
    auto scan = tracer.scan(args.fov_deg, args.ray_count, args.max_bounce);

    if (args.json) {
        print_json(tracer, scan);
        return 0;
    }

    std::cout << "Radar ray tracing CLI\n";
    std::cout << std::format("  rays      : {}\n", scan.paths.size());
    std::cout << std::format("  detections: {}\n", scan.detections.size());

    const std::size_t limit = std::min<std::size_t>(20, scan.detections.size());
    for (std::size_t i = 0; i < limit; ++i) {
        const auto& d = scan.detections[i];
        std::cout << std::format("  {:<10} range={:6.2f} m  power={:.3e}\n",
                                 d.target_name, d.range_m, d.power);
    }
    return 0;
}
