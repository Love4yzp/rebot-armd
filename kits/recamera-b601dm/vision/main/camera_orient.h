// Camera image orientation as rebot-vision sees it: the VI's mirror / flip bits latched at this
// process's first frame (reported in /api/status "camera_orientation" with frame_seq), the
// camera.conf parser (parity tests with the VI loader), and the ArUco intrinsics turned into the
// latched image when they were calibrated in the other 180° orientation. Portable (no SDK);
// host tests in tests/camera_orient_test.cpp.
#ifndef REBOT_VISION_CAMERA_ORIENT_H_
#define REBOT_VISION_CAMERA_ORIENT_H_

#include <cstdint>
#include <string>

#include "camera_model.h"
#include "json.hpp"

namespace rv {

constexpr const char* kCameraConfPath = "/userdata/local/camera.conf";

struct CameraOrientation {
    bool mirror = false;
    bool flip = false;
    int rotation = 0;  // 0 or 180
};

/** camera.conf text parsed exactly as the VI loader (sophgo video camera_conf.c) does. */
CameraOrientation parse_camera_conf(const std::string& text);

/** parse_camera_conf of the file; a missing or unreadable file is all defaults. */
CameraOrientation load_camera_conf(const std::string& path);

/** "deg0" | "deg180" | "mirrored" | "flipped" (h = mirror ^ r180, v = flip ^ r180). */
const char* effective_orientation(const CameraOrientation& c);

/** 0 or 180 for a rotation, -1 for a mirrored or flipped image. */
int effective_rotation(const CameraOrientation& c);

/**
 * Latch the orientation the VI consumed (the mirror / flip bits the video component set from its
 * one camera.conf read before VI init: getVideoMirror() / getVideoFlip() after the camera
 * started). Called on the first frame, before the frame is delivered; until then no frame counts.
 */
void latch_vi_orientation(bool mirror, bool flip);

/** latch_vi_orientation ran. */
bool camera_latched();

/** Count one delivered frame (after the latch); returns its frame_seq (1, 2, ...). */
uint64_t note_delivered_frame();

/** Frames counted by note_delivered_frame. */
uint64_t delivered_frames();

/** The latched orientation (rotation 0: the VI bits are final). */
CameraOrientation latched_camera_orientation();

/** /api/status "camera_orientation": {mirror, flip, effective, frame_seq}; effective null before the latch. */
void put_camera_orientation(nlohmann::json& j);

/**
 * Intrinsics calibrated in image rotation `captured` (0 / 180) expressed in image rotation
 * `image` at width x height (zero-based pixel centres): when they differ by 180°,
 * cx' = w - 1 - cx, cy' = h - 1 - cy, p1' = -p1, p2' = -p2 (radial terms unchanged).
 * `image` < 0 (mirrored / flipped) returns `cam` unchanged.
 */
aruco::CameraModel cam_for_image(const aruco::CameraModel& cam, int captured, int image, int width, int height);

/** cam_for_image into the latched image at the intrinsics size (640 x 360). */
aruco::CameraModel cam_for_latched_image(const aruco::CameraModel& cam, int captured);

}  // namespace rv

#endif  // REBOT_VISION_CAMERA_ORIENT_H_
