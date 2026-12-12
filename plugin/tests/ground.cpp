#include "../src/ground.hpp"
#include <cassert>

int main() {
    GroundReference ground;
    assert(!ground.update(1, 31.f, false, 0.f));
    assert(!ground.calibrated && ground.offset == 0.f);
    assert(ground.update(1, 31.f, true, 30.f));
    assert(ground.offset == 1.f);
    assert(!ground.update(1, 32.f, true, -1.f));
    assert(!ground.update(1, 32.f, true, 31.9f));
    assert(!ground.update(1, 32.f, true, NAN));
    assert(!ground.update(1, 32.f, false, 0.f));
    assert(ground.offset == 1.f);
    assert(ground.update(1, 32.f, true, 31.125f));
    assert(ground.offset == 0.875f);
    assert(!ground.update(2, 20.f, false, 0.f));
    assert(ground.offset == 0.f);
    assert(ground.update(2, 20.f, true, 20.f));
    assert(!ground.update(2, 20.f, true, 19.f));
    assert(!ground.update(2, 20.f, true, 19.f));
    assert(ground.update(2, 20.f, true, 19.f));
    assert(ground.offset == 1.f);
}
