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

    // before the latch: no orientation, no frames counted
    nlohmann::json j;
    put_camera_orientation(j);
    CHECK(!camera_latched() && j["camera_orientation"]["effective"].is_null() && j["camera_orientation"]["frame_seq"] == 0);
    // the VI's bits are the orientation: mirror + flip = 180°, no file read
    latch_vi_orientation(true, true);
    j = nlohmann::json();
    put_camera_orientation(j);
    CHECK(camera_latched() && j["camera_orientation"]["effective"] == "deg180");
    CHECK(note_delivered_frame() == 1 && note_delivered_frame() == 2 && delivered_frames() == 2);
    j = nlohmann::json();
    put_camera_orientation(j);
    CHECK(j["camera_orientation"]["frame_seq"] == 2);
    latch_vi_orientation(true, false);
    CHECK(same(latched_camera_orientation(), true, false, 0) && delivered_frames() == 0);
    CHECK(std::string(effective_orientation(latched_camera_orientation())) == "mirrored");
    setenv("ARMD_CAMERA_ORIENTATION", "on", 1);  // the pose gate below is the feature-on one
    CHECK(!pose_valid(0) && !pose_valid(180) && !pose_valid(-1));  // mirrored: no pose, also unstamped
    latch_vi_orientation(true, true);              // 180°
    CHECK(pose_valid(180) && !pose_valid(0) && pose_valid(kNoCaptureRotation));  // unstamped preset: any orientation
    {   // fix6 5: an unstamped record is orientation-free only when it is preset / retired
        Intrinsics preset;
        preset.cam.cx = 320.4; preset.cam.cy = 179.7;  // centre within 1 px, no distortion
        CHECK(pose_rotation(preset) == kNoCaptureRotation && pose_valid(pose_rotation(preset)));
        Intrinsics legacy = preset;  // a calibration from before the stamp: off-centre, distorted
        legacy.cam.cx = 318.2; legacy.cam.k1 = 0.05;
        CHECK(pose_rotation(legacy) == 0 && !pose_valid(pose_rotation(legacy)));
        legacy.capture_rotation_deg = 180;
        CHECK(pose_rotation(legacy) == 180 && pose_valid(pose_rotation(legacy)));
    }
    latch_vi_orientation(false, false);
    CHECK(pose_valid(0) && !pose_valid(180) && pose_valid(kNoCaptureRotation));

    // PUT /api/calibration/intrinsics carries the capture rotation (armd: 0 or 180; a retire sends
    // none); vision.json keeps the stamp as written, no key without one
    const std::string put = R"({"fx":820,"fy":818,"cx":331,"cy":170.5,"k1":0,"k2":0,"p1":0,"p2":0,"k3":0,)"
                            R"("width":640,"height":360,"expected_revision":0)";
    Intrinsics cur, in;
    uint64_t rev = 0;
    std::string field, msg, out, err;
    CHECK(parse_intrinsics_put(put + "}", cur, in, rev, field, msg) && in.capture_rotation_deg == kNoCaptureRotation);
    CHECK(parse_intrinsics_put(put + R"(,"capture_rotation_deg":0})", cur, in, rev, field, msg) && in.capture_rotation_deg == 0);
    CHECK(parse_intrinsics_put(put + R"(,"capture_rotation_deg":180})", cur, in, rev, field, msg) && in.capture_rotation_deg == 180);
    CHECK(!parse_intrinsics_put(put + R"(,"capture_rotation_deg":90})", cur, in, rev, field, msg) && field == "capture_rotation_deg");
    CHECK(merge_intrinsics_config("{}", in, out, err) && nlohmann::json::parse(out)["capture_rotation_deg"] == 180);
    in.capture_rotation_deg = 0;
    CHECK(merge_intrinsics_config(out, in, out, err) && nlohmann::json::parse(out)["capture_rotation_deg"] == 0);
    in.capture_rotation_deg = kNoCaptureRotation;  // retired
    CHECK(merge_intrinsics_config(out, in, out, err) && !nlohmann::json::parse(out).contains("capture_rotation_deg"));

    // feature off (fix7 4): no pose gate, also for an unstamped legacy record at 180°
    unsetenv("ARMD_CAMERA_ORIENTATION");
    latch_vi_orientation(true, true);
    {
        Intrinsics legacy;
        legacy.cam.cx = 318.2; legacy.cam.k1 = 0.05;
        CHECK(!orientation_feature_on() && pose_valid(pose_rotation(legacy)) && pose_valid(0));
    }
    setenv("ARMD_CAMERA_ORIENTATION", "on", 1);
    CHECK(orientation_feature_on());

    if (g_fail) {
        std::fprintf(stderr, "camera_orient_test: %d failure(s)\n", g_fail);
        return 1;
    }
    std::printf("camera_orient_test: all passed\n");
    return 0;
}
