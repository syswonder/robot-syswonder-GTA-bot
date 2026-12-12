#include "../src/scan.hpp"
#include <cassert>

int main() {
    using namespace lidar;
    int seen[bins]{};
    for (int phase = 0; phase < phases; ++phase) {
        float scan[bins]{};
        float ped[bins];
        for (auto& r : ped) r = INFINITY;
        for (int i = 0; i < rays; ++i) {
            int b = native_bin(i, phase);
            assert(b >= 0 && b < bins);
            ++seen[b];
            assert(nearest_bin(-pi + b * increment) == b);
            scan[b] = INFINITY;
        }
        int b = native_bin(0, phase);
        scan[b] = 2.f;
        ped[b] = 3.f;
        ped[b + 4] = 4.f;
        ped[b + 1] = 5.f;
        assert(merge_pedestrians(scan, ped) == 2);
        assert(scan[b] == 2.f && scan[b + 4] == 4.f && scan[b + 1] == 5.f);
        assert(scan[b + 2] == 0.f && std::isinf(scan[b + 8]));
    }
    for (int n : seen) assert(n == 1);
    assert(nearest_bin(pi) == 0 && nearest_bin(-pi) == 0);
    int layers[6]{};
    for (int i = 0; i < 16; ++i) ++layers[aux_ring(i)];
    assert(layers[1] == 8);
    for (int i = 2; i <= 5; ++i) assert(layers[i] == 2);
}
