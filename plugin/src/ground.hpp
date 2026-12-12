#pragma once

#include <cmath>

// GTA returns the character entity origin. Use the road directly under this
// character, never sea level or a distant road under a bridge. Reuse only an
// offset, not an absolute elevation, if the streamed ground is unavailable.
struct GroundReference {
    int ped = 0;
    float offset = 0.f;
    bool calibrated = false;
    float candidate = 0.f;
    int confirmations = 0;

    bool update(int id, float entity_z, bool found, float ground_z) {
        if (id != ped) {
            ped = id;
            offset = 0.f;
            calibrated = false;
            confirmations = 0;
        }
        const float measured = entity_z - ground_z;
        if (!found || !std::isfinite(measured) || measured < -0.05f || measured > 1.4f) {
            confirmations = 0;
            return false;
        }
        // Reject an unrelated surface while stepping under an overhang.
        // Allow recovery from a bad initial sample after three consistent fixes.
        if (calibrated && std::fabs(measured - offset) > 0.35f) {
            if (std::fabs(measured - candidate) > 0.05f) confirmations = 0;
            candidate = measured;
            if (++confirmations < 3) return false;
        }
        confirmations = 0;
        offset = measured;
        calibrated = true;
        return true;
    }
};
