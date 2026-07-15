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
// scene/dynamic_scene.cpp — Dynamic scene and JSON parser implementation
// ==========================================================================
// Implementation of scene/dynamic_scene.hpp. Implements the state
// computation at time t (snapshot) using a constant-velocity linear-motion
// model, along with parsing of the scene-description JSON.
// ==========================================================================

#include "radarcore/scene/dynamic_scene.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cctype>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <variant>

namespace radarcore::scene {

// =============================================================================
// Snapshot
// =============================================================================
std::vector<signal::TargetSpec>
DynamicScene::snapshot(double t_s) const {
    std::vector<signal::TargetSpec> out;
    out.reserve(targets.size());
    for (const auto& tg : targets) {
        const double x = tg.x0_m + tg.vx_mps * t_s;
        const double y = tg.y0_m + tg.vy_mps * t_s;
        const double r = std::hypot(x, y);
        if (r < 1e-3) continue;   // target sits on top of the radar; skip

        // Radial velocity = (v . r_hat). Positive = closing (i.e. r is
        // decreasing). Computed exactly so we don't have to rely on a
        // finite-difference estimate.
        const double vr = -(tg.vx_mps * x + tg.vy_mps * y) / r;

        signal::TargetSpec ts{};
        ts.range_m      = r;
        ts.velocity_mps = vr;
        ts.azimuth_rad  = std::atan2(y, x);
        ts.rcs_m2       = tg.rcs_m2;
        ts.name         = tg.name;
        out.push_back(std::move(ts));
    }
    return out;
}

// =============================================================================
// Tiny JSON parser (just enough for the scene schema).
//
// Grammar:
//   value  := object | array | string | number | "true" | "false" | "null"
//   object := '{' [ pair (',' pair)* ] '}'
//   pair   := string ':' value
//   array  := '[' [ value (',' value)* ] ']'
// =============================================================================
namespace {

struct JNull   {};
struct JBool   { bool v; };
struct JNumber { double v; };
struct JString { std::string v; };
struct JArray;
struct JObject;
using  JValue = std::variant<JNull, JBool, JNumber, JString,
                              std::shared_ptr<JArray>,
                              std::shared_ptr<JObject>>;
struct JArray  { std::vector<JValue> v; };
struct JObject { std::vector<std::pair<std::string, JValue>> v;
                 [[nodiscard]] const JValue* find(std::string_view key) const {
                     for (const auto& p : v) if (p.first == key) return &p.second;
                     return nullptr;
                 } };

class Parser {
public:
    explicit Parser(std::string_view s) : s_{s} {}

    JValue parse() {
        skip_ws();
        JValue v = parse_value();
        skip_ws();
        if (pos_ != s_.size()) throw err("trailing content");
        return v;
    }

private:
    std::runtime_error err(std::string_view msg) const {
        std::ostringstream os;
        os << "JSON parse error at byte " << pos_ << ": " << msg;
        return std::runtime_error(os.str());
    }

    char peek() {
        if (pos_ >= s_.size()) throw err("unexpected end of input");
        return s_[pos_];
    }
    char eat() {
        if (pos_ >= s_.size()) throw err("unexpected end of input");
        return s_[pos_++];
    }
    void expect(char c) {
        if (eat() != c) throw err(std::string("expected '") + c + "'");
    }
    void skip_ws() {
        while (pos_ < s_.size()) {
            const char c = s_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') { ++pos_; }
            // Line comments (// ...) - convenient for hand-edited scenes,
            // not standard JSON but the kind of thing a learner expects.
            else if (c == '/' && pos_ + 1 < s_.size() && s_[pos_ + 1] == '/') {
                while (pos_ < s_.size() && s_[pos_] != '\n') ++pos_;
            } else break;
        }
    }

    JValue parse_value() {
        skip_ws();
        if (pos_ >= s_.size()) throw err("expected value");
        const char c = s_[pos_];
        if (c == '{') return parse_object();
        if (c == '[') return parse_array();
        if (c == '"') return JValue{JString{parse_string()}};
        if (c == 't' || c == 'f') return parse_bool();
        if (c == 'n') return parse_null();
        if (c == '-' || (c >= '0' && c <= '9')) return parse_number();
        throw err("unexpected character");
    }

    JValue parse_bool() {
        if (s_.compare(pos_, 4, "true") == 0) { pos_ += 4; return JValue{JBool{true}}; }
        if (s_.compare(pos_, 5, "false") == 0) { pos_ += 5; return JValue{JBool{false}}; }
        throw err("expected boolean");
    }
    JValue parse_null() {
        if (s_.compare(pos_, 4, "null") == 0) { pos_ += 4; return JValue{JNull{}}; }
        throw err("expected null");
    }
    JValue parse_number() {
        const std::size_t start = pos_;
        if (peek() == '-') ++pos_;
        while (pos_ < s_.size() && (std::isdigit(static_cast<unsigned char>(s_[pos_]))
                                  || s_[pos_] == '.' || s_[pos_] == 'e'
                                  || s_[pos_] == 'E' || s_[pos_] == '+'
                                  || s_[pos_] == '-')) ++pos_;
        const std::string txt(s_.substr(start, pos_ - start));
        char* end = nullptr;
        const double v = std::strtod(txt.c_str(), &end);
        if (!end || *end != '\0') throw err("malformed number");
        return JValue{JNumber{v}};
    }
    std::string parse_string() {
        expect('"');
        std::string out;
        while (true) {
            if (pos_ >= s_.size()) throw err("unterminated string");
            const char c = s_[pos_++];
            if (c == '"') return out;
            if (c == '\\') {
                if (pos_ >= s_.size()) throw err("bad escape");
                const char e = s_[pos_++];
                switch (e) {
                    case '"':  out.push_back('"');  break;
                    case '\\': out.push_back('\\'); break;
                    case '/':  out.push_back('/');  break;
                    case 'n':  out.push_back('\n'); break;
                    case 't':  out.push_back('\t'); break;
                    case 'r':  out.push_back('\r'); break;
                    case 'b':  out.push_back('\b'); break;
                    case 'f':  out.push_back('\f'); break;
                    default: throw err("unsupported escape sequence");
                }
            } else {
                out.push_back(c);
            }
        }
    }

    JValue parse_array() {
        expect('[');
        auto arr = std::make_shared<JArray>();
        skip_ws();
        if (pos_ < s_.size() && s_[pos_] == ']') { ++pos_; return JValue{arr}; }
        while (true) {
            arr->v.push_back(parse_value());
            skip_ws();
            if (pos_ >= s_.size()) throw err("unterminated array");
            if (s_[pos_] == ',') { ++pos_; skip_ws(); continue; }
            if (s_[pos_] == ']') { ++pos_; return JValue{arr}; }
            throw err("expected ',' or ']'");
        }
    }

    JValue parse_object() {
        expect('{');
        auto obj = std::make_shared<JObject>();
        skip_ws();
        if (pos_ < s_.size() && s_[pos_] == '}') { ++pos_; return JValue{obj}; }
        while (true) {
            skip_ws();
            std::string key = parse_string();
            skip_ws();
            expect(':');
            JValue val = parse_value();
            obj->v.emplace_back(std::move(key), std::move(val));
            skip_ws();
            if (pos_ >= s_.size()) throw err("unterminated object");
            if (s_[pos_] == ',') { ++pos_; continue; }
            if (s_[pos_] == '}') { ++pos_; return JValue{obj}; }
            throw err("expected ',' or '}'");
        }
    }

    std::string_view s_;
    std::size_t      pos_{0};
};

// Helpers to extract typed values --------------------------------------------
const JObject& as_object(const JValue& v, std::string_view ctx) {
    if (const auto* p = std::get_if<std::shared_ptr<JObject>>(&v); p && *p) return **p;
    throw std::runtime_error(std::string("expected object: ") + std::string(ctx));
}
const JArray& as_array(const JValue& v, std::string_view ctx) {
    if (const auto* p = std::get_if<std::shared_ptr<JArray>>(&v); p && *p) return **p;
    throw std::runtime_error(std::string("expected array: ") + std::string(ctx));
}
double as_number(const JValue& v, std::string_view ctx, double def = 0.0,
                  bool has_default = false) {
    if (const auto* p = std::get_if<JNumber>(&v)) return p->v;
    if (has_default) return def;
    throw std::runtime_error(std::string("expected number: ") + std::string(ctx));
}
std::string as_string(const JValue& v, std::string_view ctx,
                       const std::string& def = "", bool has_default = false) {
    if (const auto* p = std::get_if<JString>(&v)) return p->v;
    if (has_default) return def;
    throw std::runtime_error(std::string("expected string: ") + std::string(ctx));
}

double obj_number_or(const JObject& o, std::string_view key, double def) {
    if (const auto* v = o.find(key)) return as_number(*v, key, def, true);
    return def;
}
std::string obj_string_or(const JObject& o, std::string_view key,
                           const std::string& def) {
    if (const auto* v = o.find(key)) return as_string(*v, key, def, true);
    return def;
}

}  // namespace

// =============================================================================
// Schema mapping
// =============================================================================
DynamicScene parse_scene_json(std::string_view text) {
    Parser  p(text);
    JValue  root = p.parse();
    const auto& root_obj = as_object(root, "<root>");

    DynamicScene scene;
    scene.duration_s    = obj_number_or(root_obj, "duration",   2.0);
    scene.frame_rate_hz = obj_number_or(root_obj, "frame_rate", 20.0);

    const auto* targets_node = root_obj.find("targets");
    if (!targets_node) throw std::runtime_error("scene: missing 'targets'");

    const auto& arr = as_array(*targets_node, "targets");
    scene.targets.reserve(arr.v.size());
    for (const auto& tv : arr.v) {
        const auto& t = as_object(tv, "targets[*]");
        DynamicTarget dt{};
        dt.name     = obj_string_or(t, "name", "target");
        dt.x0_m     = obj_number_or(t, "x", 0.0);
        dt.y0_m     = obj_number_or(t, "y", 0.0);
        dt.vx_mps   = obj_number_or(t, "vx", 0.0);
        dt.vy_mps   = obj_number_or(t, "vy", 0.0);
        dt.rcs_m2   = obj_number_or(t, "rcs", 1.0);
        dt.radius_m = obj_number_or(t, "radius", 0.5);
        scene.targets.push_back(std::move(dt));
    }

    // Walls are optional; they only affect the ray-tracing source path.
    if (const auto* walls_node = root_obj.find("walls")) {
        const auto& warr = as_array(*walls_node, "walls");
        scene.walls.reserve(warr.v.size());
        for (const auto& wv : warr.v) {
            const auto& w = as_object(wv, "walls[*]");
            DynamicWall dw{};
            dw.name         = obj_string_or(w, "name", "wall");
            dw.x1_m         = obj_number_or(w, "x1", 0.0);
            dw.y1_m         = obj_number_or(w, "y1", 0.0);
            dw.x2_m         = obj_number_or(w, "x2", 0.0);
            dw.y2_m         = obj_number_or(w, "y2", 0.0);
            dw.reflectivity = obj_number_or(w, "reflectivity", 0.5);
            scene.walls.push_back(std::move(dw));
        }
    }
    return scene;
}

DynamicScene load_scene_json(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("scene: cannot open " + path);
    std::ostringstream buf;
    buf << in.rdbuf();
    return parse_scene_json(buf.str());
}

}  // namespace radarcore::scene
