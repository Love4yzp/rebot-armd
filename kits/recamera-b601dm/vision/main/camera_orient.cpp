#include "camera_orient.h"

#include <atomic>
#include <cctype>
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>

#include "intrinsics.h"

namespace rv {

namespace {

std::mutex g_mu;
CameraOrientation g_latched;
std::string g_path = kCameraConfPath;
std::atomic<uint64_t> g_frames{0};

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

void latch_camera_orientation(const std::string& path) {
    const CameraOrientation c = load_camera_conf(path);
    std::lock_guard<std::mutex> lock(g_mu);
    g_latched = c;
    g_path = path;
    g_frames = 0;
}

bool note_delivered_frame() {
    if (g_frames.fetch_add(1) != 0) return true;
    std::string path;
    CameraOrientation before;
    {
        std::lock_guard<std::mutex> lock(g_mu);
        path = g_path;
        before = g_latched;
    }
    const CameraOrientation after = load_camera_conf(path);
    return after.mirror == before.mirror && after.flip == before.flip && after.rotation == before.rotation;
}

uint64_t delivered_frames() { return g_frames.load(); }

CameraOrientation latched_camera_orientation() {
    std::lock_guard<std::mutex> lock(g_mu);
    return g_latched;
}

void put_camera_orientation(nlohmann::json& j) {
    const CameraOrientation c = latched_camera_orientation();
    j["camera_orientation"] = {{"mirror", c.mirror ? 1 : 0},
                               {"flip", c.flip ? 1 : 0},
                               {"rotation", c.rotation},
                               {"effective", effective_orientation(c)},
                               {"frame_seq", delivered_frames()}};
}

aruco::CameraModel cam_for_image(const aruco::CameraModel& cam, int captured, int image, int width, int height) {
    if (image < 0 || (captured == 180) == (image == 180)) return cam;
    aruco::CameraModel out = cam;
    out.cx = width - 1 - cam.cx;
    out.cy = height - 1 - cam.cy;
    out.p1 = -cam.p1;
    out.p2 = -cam.p2;
    return out;
}

aruco::CameraModel cam_for_latched_image(const aruco::CameraModel& cam, int captured) {
    return cam_for_image(cam, captured, effective_rotation(latched_camera_orientation()), kIntrinsicsWidth,
                         kIntrinsicsHeight);
}

}  // namespace rv
