#pragma once

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace rv {

struct MaskStageMs {
    float decode = 0;
    float cross = 0;
    float contour = 0;
    float normalize = 0;
    float proto_copy = 0;
};

using MaskClock = std::chrono::steady_clock;

inline void finish_mask_stage(MaskClock::time_point& start, float& elapsed_ms) {
    const auto now = MaskClock::now();
    elapsed_ms += std::chrono::duration<float, std::milli>(now - start).count();
    start = now;
}

inline bool proto_copy_enabled() {
    constexpr bool default_enabled = true;
    const char* value = std::getenv("REBOT_VISION_PROTO_COPY");
    if (value && std::strcmp(value, "0") == 0) return false;
    if (value && std::strcmp(value, "1") == 0) return true;
    return default_enabled;
}

// Call once at the first mask of a frame. Keep CHW layout and float bits intact.
inline const float* mask_proto_for_frame(const float* proto, size_t count, bool copy,
                                        std::vector<float>& buffer) {
    if (!copy || !proto) return proto;
    buffer.resize(count);
    std::memcpy(buffer.data(), proto, count * sizeof(float));
    return buffer.data();
}

}  // namespace rv
