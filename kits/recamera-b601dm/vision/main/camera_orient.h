// Camera image orientation as rebot-vision sees it: the VI's mirror / flip bits latched at this
// process's first frame (reported in /api/status "camera_orientation" with frame_seq) and the
// camera.conf parser (parity tests with the VI loader). The
// stored intrinsics' capture orientation is recorded but never converted (CO-D3: a calibration
// is valid only in the orientation it was captured in). Portable (no SDK); host tests in
// tests/camera_orient_test.cpp.
#ifndef REBOT_VISION_CAMERA_ORIENT_H_
#define REBOT_VISION_CAMERA_ORIENT_H_

#include <cstdint>
#include <string>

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
// The H.264 / JPEG stream to the cockpit (RTSP / WS, af framework) starts with the camera and is
// framework-owned: it is not gated by this latch. Only detections, triggers and status (what armd
// computes geometry from) wait for it; armd opens camera geometry only after the latch.

/** latch_vi_orientation ran. */
bool camera_latched();

/** Count one delivered frame (after the latch); returns its frame_seq (1, 2, ...). */
uint64_t note_delivered_frame();

/** Frames counted by note_delivered_frame. */
uint64_t delivered_frames();

/** The camera orientation feature is on (`ARMD_CAMERA_ORIENTATION=on`, set by the init script for
 *  armd and rebot-vision alike). Off: no pose gate (as before 1.6.8). */
bool orientation_feature_on();

/** ArUco pose is valid (feature off: always): intrinsics calibrated in `captured` (0 / 180) match the latched image; an
 *  unstamped record (`captured` < 0: never calibrated or retired) is valid at 0 and 180. */
bool pose_valid(int captured);

/** The latched orientation (rotation 0: the VI bits are final). */
CameraOrientation latched_camera_orientation();

/** /api/status "camera_orientation": {mirror, flip, effective, frame_seq}; effective null before the latch. */
void put_camera_orientation(nlohmann::json& j);

}  // namespace rv

#endif  // REBOT_VISION_CAMERA_ORIENT_H_
