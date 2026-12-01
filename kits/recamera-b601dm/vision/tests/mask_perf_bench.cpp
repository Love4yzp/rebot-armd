// Standalone host benchmark. Compile this file and main/mask_geom.cpp with g++ -O2
// and -I main. Pass an output filename, then cmp the binary outputs of two builds.
#include "mask_geom.h"
#include "mask_stage.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <utility>

using namespace rv;
using Clock = std::chrono::steady_clock;

double median(std::vector<double> times) {
    std::sort(times.begin(), times.end());
    return (times[24] + times[25]) / 2;
}

int main(int argc, char** argv) {
    constexpr int pw = 160, ph = 96, channels = 32;
    FILE* out = argc > 1 ? std::fopen(argv[1], "wb") : nullptr;
    if (!out) return 1;
    std::printf("crop_hxw foreground vertices decode_us cross_us contour_us normalize_us total_us (p50, 50 runs)\n");
    for (const auto& [h, w] : {std::pair{20, 20}, {40, 60}, {80, 120}, {96, 160}}) {
        const int x0 = (pw - w) / 2, y0 = (ph - h) / 2;
        std::vector<float> proto(pw * ph * channels), logits(w * h);
        std::vector<uint8_t> mask(w * h);
        float coef[channels];
        uint32_t rng = 12345;
        for (int k = 0; k < channels; ++k) {
            coef[k] = k == 0 ? 1.0f : (k % 2 == 0 ? 0.25f : -0.25f);
            for (int y = 0; y < ph; ++y)
                for (int x = 0; x < pw; ++x) {
                    rng = rng * 1664525u + 1013904223u;
                    const float dx = (x - 79.2f) / (w * 0.43f), dy = (y - 47.3f) / (h * 0.40f);
                    const float noise = (static_cast<int>(rng >> 24) - 128) / 512.0f;
                    proto[(k * ph + y) * pw + x] = noise + (k == 0 ? 1 - dx * dx - dy * dy : 0);
                }
        }
        std::vector<double> samples[5];
        CrossSection cs{};
        Contour contour, raw;
        std::vector<float> proto_buffer;
        const bool copy = proto_copy_enabled();
        for (int run = 0; run < 55; ++run) {
            const float* frame_proto = mask_proto_for_frame(proto.data(), proto.size(), copy, proto_buffer);
            if ((frame_proto != proto.data()) != copy) return 2;
            Clock::time_point t[5];
            t[0] = Clock::now();
            decode_crop_mask(frame_proto, pw, ph, channels, coef, x0, y0, w, h, mask.data(), logits.data());
            t[1] = Clock::now();
            cs = mask_cross_section(MaskView{mask.data(), w, h, w, 4.0f, 4.0f});
            t[2] = Clock::now();
            auto c = mask_exterior_contour(mask.data(), w, h, w, kMaxContourVertices, 0.7f, logits.data(), w);
            t[3] = Clock::now();
            raw = c;
            const auto norm_start = Clock::now();
            contour_to_frame_norm(c, CellToFrame{4, 4, x0, y0, 0, 12, 1, 0, 140, 640, 640});
            t[4] = Clock::now();
            if (run >= 5) {
                for (int i = 0; i < 4; ++i)
                    samples[i].push_back(std::chrono::duration<double, std::micro>(t[i + 1] - (i == 3 ? norm_start : t[i])).count());
                samples[4].push_back(std::chrono::duration<double, std::micro>(t[4] - norm_start + t[3] - t[0]).count());
            }
            contour = std::move(c);
            std::fwrite(mask.data(), 1, mask.size(), out);
            std::fwrite(logits.data(), sizeof(float), logits.size(), out);
            const double fields[] = {cs.angle_deg, cs.conf, cs.width_px};
            std::fwrite(fields, sizeof(double), 3, out);
            std::fwrite(&cs.ok, sizeof(bool), 1, out);
            const size_t count = contour.size();
            std::fwrite(&count, sizeof(count), 1, out);
            std::fwrite(raw.data(), sizeof(Contour::value_type), count, out);
            std::fwrite(contour.data(), sizeof(Contour::value_type), count, out);
        }
        std::printf("%dx%d %td %zu %.3f %.3f %.3f %.3f %.3f\n", h, w,
                    std::count(mask.begin(), mask.end(), 1), contour.size(), median(samples[0]),
                    median(samples[1]), median(samples[2]), median(samples[3]), median(samples[4]));
    }
    return std::fclose(out) != 0;
}
