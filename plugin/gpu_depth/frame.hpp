#pragma once

#include <cstdint>

namespace gpu_depth {
constexpr uint32_t kWidth = 320;
constexpr uint32_t kHeight = 200;
constexpr uint32_t kPixels = kWidth * kHeight;

struct Frame {
    uint64_t capture_ms;
    uint32_t source_width;
    uint32_t source_height;
    float pixels[kPixels];
};
static_assert(sizeof(Frame) == 16 + kPixels * sizeof(float));
}
