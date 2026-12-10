#include "camera_orient.h"

#include <atomic>
#include <string>
#include <cctype>
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>


namespace rv {

namespace {

std::mutex g_mu;
CameraOrientation g_latched;
std::atomic<uint64_t> g_frames{0};
std::atomic<bool> g_is_latched{false};

std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

// cc_parse_int: strtol over the whole (non-empty) string
bool parse_int(const std::string& s, long& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    errno = 0;
    const long v = std::strtol(s.c_str(), &end, 10);
    if (end == nullptr || *end != '\0') return false;
    out = v;
    return true;
}

}  // namespace

CameraOrientation parse_camera_conf(const std::string& text) {
    CameraOrientation c;
    // fgets(line, 128, fp): chunks of at most 127 bytes, each ending after a '\n' when one comes first
    size_t pos = 0;
    while (pos < text.size()) {
        size_t end = pos;
        while (end < text.size() && end - pos < 127) {
            if (text[end++] == '\n') break;
        }
        std::string line = text.substr(pos, end - pos);
        pos = end;
        const size_t nul = line.find('\0');
        if (nul != std::string::npos) line.resize(nul);
        const std::string p = trim(line);
        if (p.empty() || p[0] == '#') continue;
        const size_t eq = p.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = trim(p.substr(0, eq));
        long v = 0;
        if (!parse_int(trim(p.substr(eq + 1)), v)) continue;
        if (key == "CAM_MIRROR") {
            if (v == 0 || v == 1) c.mirror = v == 1;
        } else if (key == "CAM_FLIP") {
            if (v == 0 || v == 1) c.flip = v == 1;
        } else if (key == "CAM_ROTATION") {
            if (v == 0 || v == 180) c.rotation = static_cast<int>(v);
        }
    }
    return c;
}

CameraOrientation load_camera_conf(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return {};
    std::ostringstream ss;
    ss << f.rdbuf();
    return parse_camera_conf(ss.str());
}

const char* effective_orientation(const CameraOrientation& c) {
    const bool r = c.rotation == 180;
    const bool h = c.mirror != r, v = c.flip != r;
    if (!h && !v) return "deg0";
    if (h && v) return "deg180";
    return h ? "mirrored" : "flipped";
}

int effective_rotation(const CameraOrientation& c) {
    const std::string e = effective_orientation(c);
    if (e == "deg0") return 0;
    if (e == "deg180") return 180;
    return -1;
}

void latch_vi_orientation(bool mirror, bool flip) {
    std::lock_guard<std::mutex> lock(g_mu);
    g_latched = CameraOrientation{mirror, flip, 0};
    g_frames = 0;
    g_is_latched = true;
}

bool camera_latched() { return g_is_latched.load(); }

uint64_t note_delivered_frame() {
    std::lock_guard<std::mutex> lock(g_mu);
    return g_frames.fetch_add(1) + 1;
}

uint64_t delivered_frames() { return g_frames.load(); }

bool orientation_feature_on() {
    const char* v = std::getenv("ARMD_CAMERA_ORIENTATION");  // set by the init script with armd's
    return v != nullptr && std::string(v) == "on";
}

bool pose_valid(int captured) {
    if (!orientation_feature_on()) return true;  // feature off: poses as before 1.6.8 (fix7 4)
    const int eff = effective_rotation(latched_camera_orientation());  // -1: mirrored / flipped
    return eff >= 0 && (captured < 0 || eff == captured);
}

CameraOrientation latched_camera_orientation() {
    std::lock_guard<std::mutex> lock(g_mu);
    return g_latched;
}

void put_camera_orientation(nlohmann::json& j) {
    // one consistent tuple: orientation, latch and frame count read under the latch lock
    std::lock_guard<std::mutex> lock(g_mu);
    const CameraOrientation c = g_latched;
    const bool latched = g_is_latched.load();
    const uint64_t frames = g_frames.load();
    j["camera_orientation"] = {{"mirror", c.mirror ? 1 : 0},
                               {"flip", c.flip ? 1 : 0},
                               {"effective", latched ? nlohmann::json(effective_orientation(c)) : nlohmann::json(nullptr)},
                               {"frame_seq", frames}};
}

}  // namespace rv
