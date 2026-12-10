// Camera image orientation (/userdata/local/camera.conf) as rebot-vision sees it: the value the
// VI layer applied at this process's camera start (latched once, reported in /api/status
// "camera_orientation"), and the ArUco intrinsics turned into that image when they were
// calibrated in the other 180° orientation. Portable (no SDK); host tests in
// tests/camera_orient_test.cpp.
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

/** Read camera.conf before the camera starts (the VI layer reads it at its start). */
void latch_camera_orientation(const std::string& path = kCameraConfPath);

/**
 * Count one delivered camera frame (frame_seq in /api/status). On the first frame camera.conf is
 * read again: the VI consumed it between the two reads, so equal reads are what the VI applied.
 * Returns false (once) when the second read differs: the reported orientation may be wrong and
 * the process must exit nonzero so it is started again.
 */
bool note_delivered_frame();

/** Frames counted by note_delivered_frame. */
uint64_t delivered_frames();

/** What latch_camera_orientation read (defaults before it ran). */
CameraOrientation latched_camera_orientation();

/** /api/status "camera_orientation": {mirror, flip, rotation, effective, frame_seq} of the latched value. */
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
