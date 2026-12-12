#pragma once
#include <cmath>

namespace lidar {
constexpr float pi = 3.14159265358979323846f;
constexpr int rays = 48;
constexpr int phases = 4;
constexpr int bins = rays * phases;
constexpr float increment = 2.f * pi / bins;

// First two sweeps preserve the original A/B angular coverage. The next
// two bisect the gaps. Unsampled slots must stay zero, never infinity.
constexpr int native_bin(int slot, int phase) {
    constexpr int offsets[] = {0, 2, 1, 3};
    return slot * phases + offsets[phase];
}

inline int nearest_bin(float angle) {
    int bin = static_cast<int>(std::lround((angle + pi) / increment)) % bins;
    return bin < 0 ? bin + bins : bin;
}

inline int merge_pedestrians(float* scan, const float* pedestrians) {
    int hits = 0;
    for (int i = 0; i < bins; ++i) {
        const float r = pedestrians[i];
        if (std::isfinite(r) && (scan[i] == 0.f || r < scan[i])) {
            scan[i] = r;
            ++hits;
        }
    }
    return hits;
}

// Sample the downward layer every other pair, retaining all four upper layers.
constexpr int aux_ring(int batch) {
    const int pair = (batch / 2) % 8;
    return pair % 2 == 0 ? 1 : 2 + pair / 2;
}
} // namespace lidar
