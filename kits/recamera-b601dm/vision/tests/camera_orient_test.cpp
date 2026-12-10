// camera.conf parsing (parity with the VI loader and armd's src/camera_orientation/conf.rs),
// latched status JSON and the ArUco intrinsics turned between 0° and 180° images.
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#include "camera_orient.h"
#include "intrinsics.h"
#include "json.hpp"

using namespace rv;

static int g_fail = 0;
#define CHECK(c)                                                     \
    do {                                                             \
        if (!(c)) {                                                  \
            std::fprintf(stderr, "%s:%d: CHECK(%s)\n", __FILE__, __LINE__, #c); \
            ++g_fail;                                                \
        }                                                            \
    } while (0)

static bool same(const CameraOrientation& c, bool m, bool f, int r) {
    return c.mirror == m && c.flip == f && c.rotation == r;
}

int main() {
    // the vectors of armd's parser_matches_the_vi_loader_vectors
    CHECK(same(parse_camera_conf(""), false, false, 0));
    CHECK(same(parse_camera_conf("CAM_MIRROR=1\nCAM_FLIP=1\nCAM_ROTATION=180\n"), true, true, 180));
    CHECK(same(parse_camera_conf("# CAM_MIRROR=1\n\n  CAM_FLIP = 1 \r\n\tCAM_ROTATION\t=\t180\t\n"), false, true, 180));
    CHECK(same(parse_camera_conf("CAM_MIRROR=+1\nCAM_FLIP=01\nCAM_ROTATION=0180\n"), true, true, 180));
    CHECK(same(parse_camera_conf("CAM_MIRROR=-0\nCAM_FLIP=1x\nCAM_ROTATION=180.0\n"), false, false, 0));
    CHECK(same(parse_camera_conf("CAM_MIRROR=0x1\nCAM_FLIP=true\nCAM_ROTATION=\n"), false, false, 0));
    CHECK(same(parse_camera_conf("CAM_ROTATION=180\nCAM_ROTATION=90\nCAM_MIRROR=1\nCAM_MIRROR=2\n"), true, false, 180));
    CHECK(same(parse_camera_conf("CAM_ROTATION=180\nCAM_ROTATION=0\n"), false, false, 0));
    CHECK(same(parse_camera_conf("CAM_ROTATION=270\nCAM_ROTATION=-180\nCAM_ROTATION=99999999999999999999999\n"), false, false, 0));
    CHECK(same(parse_camera_conf("cam_mirror=1\nCAM_MIRRORX=1\nCAM_FLIP=\"1\"\n"), false, false, 0));
    CHECK(same(parse_camera_conf("CAM_MIRROR\nCAM_FLIP==1\nCAM_ROTATION=180=\n"), false, false, 0));
    CHECK(same(parse_camera_conf("CAM_FLIP=1"), false, true, 0));
    CHECK(same(parse_camera_conf(std::string("CAM_MIRROR=1\0garbage\nCAM_FLIP=1\n", 32)), true, true, 0));
    CHECK(parse_camera_conf(std::string(127, '#') + "CAM_ROTATION=180\n").rotation == 180);
    CHECK(!parse_camera_conf("CAM_FLIP=" + std::string(130, ' ') + "1\n").flip);

    CHECK(std::string(effective_orientation({false, false, 0})) == "deg0");
    CHECK(std::string(effective_orientation({true, true, 0})) == "deg180");
    CHECK(std::string(effective_orientation({false, false, 180})) == "deg180");
    CHECK(std::string(effective_orientation({true, false, 0})) == "mirrored");
    CHECK(std::string(effective_orientation({true, false, 180})) == "flipped");
    CHECK(effective_rotation({false, true, 0}) == -1);

    // latch + status JSON; a missing file is 0°
    char path[] = "/tmp/camera_orient_testXXXXXX";
    const int fd = mkstemp(path);
    CHECK(fd >= 0);
    close(fd);
    {
        std::ofstream(path) << "CAM_ROTATION=180\n";
    }
    latch_camera_orientation(path);
    nlohmann::json j;
    put_camera_orientation(j);
    CHECK(j["camera_orientation"]["effective"] == "deg180");
    CHECK(j["camera_orientation"]["rotation"] == 180);
    // frame_seq counts delivered frames; the first frame re-reads the file
    CHECK(note_delivered_frame() && note_delivered_frame() && delivered_frames() == 2);
    j = nlohmann::json();
    put_camera_orientation(j);
    CHECK(j["camera_orientation"]["frame_seq"] == 2);
    latch_camera_orientation(path);
    {
        std::ofstream(path) << "CAM_ROTATION=0\n";
    }
    CHECK(!note_delivered_frame());  // changed between the camera start and its first frame
    unlink(path);
    latch_camera_orientation(path);
    CHECK(same(latched_camera_orientation(), false, false, 0));

    // intrinsics turned between images: zero-based centre, tangential terms negated
    aruco::CameraModel c;
    c.fx = 820;
    c.fy = 818;
    c.cx = 331;
    c.cy = 170.5;
    c.k1 = 0.1;
    c.p1 = 0.002;
    c.p2 = -0.001;
    const aruco::CameraModel t = cam_for_image(c, 0, 180, 640, 360);
    CHECK(t.cx == 639 - 331 && t.cy == 359 - 170.5 && t.p1 == -0.002 && t.p2 == 0.001 && t.k1 == 0.1 && t.fx == 820);
    const aruco::CameraModel back = cam_for_image(t, 180, 0, 640, 360);
    CHECK(back.cx == c.cx && back.cy == c.cy && back.p1 == c.p1 && back.p2 == c.p2);
    CHECK(cam_for_image(c, 180, 180, 640, 360).cx == c.cx);
    CHECK(cam_for_image(c, 0, -1, 640, 360).cx == c.cx);
    // a distorted point maps to the turned point: distortion is consistent with the 180° turn
    double dx = 0, dy = 0, tx = 0, ty = 0;
    c.distort(120.0, 80.0, dx, dy);
    t.distort(639 - 120.0, 359 - 80.0, tx, ty);
    CHECK(std::fabs(tx - (639 - dx)) < 1e-9 && std::fabs(ty - (359 - dy)) < 1e-9);

    // PUT /api/calibration/intrinsics carries the capture rotation; vision.json keeps it only for 180
    const std::string put = R"({"fx":820,"fy":818,"cx":331,"cy":170.5,"k1":0,"k2":0,"p1":0,"p2":0,"k3":0,)"
                            R"("width":640,"height":360,"expected_revision":0)";
    Intrinsics cur, in;
    uint64_t rev = 0;
    std::string field, msg, out, err;
    CHECK(parse_intrinsics_put(put + "}", cur, in, rev, field, msg) && in.capture_rotation_deg == 0);
    CHECK(parse_intrinsics_put(put + R"(,"capture_rotation_deg":180})", cur, in, rev, field, msg) && in.capture_rotation_deg == 180);
    CHECK(!parse_intrinsics_put(put + R"(,"capture_rotation_deg":90})", cur, in, rev, field, msg) && field == "capture_rotation_deg");
    CHECK(merge_intrinsics_config("{}", in, out, err) && nlohmann::json::parse(out)["capture_rotation_deg"] == 180);
    in.capture_rotation_deg = 0;
    CHECK(merge_intrinsics_config(out, in, out, err) && !nlohmann::json::parse(out).contains("capture_rotation_deg"));

    if (g_fail) {
        std::fprintf(stderr, "camera_orient_test: %d failure(s)\n", g_fail);
        return 1;
    }
    std::printf("camera_orient_test: all passed\n");
    return 0;
}
