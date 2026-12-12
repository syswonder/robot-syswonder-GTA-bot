// GtaRobonix.asi — minimal Script Hook V plugin for the GTA x Robonix bridge.
//
// Responsibilities, all on the game script thread except the socket I/O thread:
//   * sample real player pose/heading, gate `ready` on controllable story state
//   * apply bounded forward+turn commands from the bridge each frame
//   * release input promptly on stop / stale / disconnect / not-ready
//   * emit local JSONL and talk JSONL v1 over 127.0.0.1 to the Linux bridge
//   * best-effort async shape-test laser scan (feature-flagged)
//
// DllMain only registers the script thread. Every game native is called from
// that thread. The network thread never touches natives.
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include "sdk.hpp"
#include "ground.hpp"
#include "../gpu_depth/frame.hpp"

#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <cstdint>
#include <cstring>
#include <cstdlib>

namespace {

constexpr int kProtoVersion = 1;
constexpr int kMaxLine = 64 * 1024;
constexpr int kScanBins = 48;              // 48-64 bins keeps a ring >=5 Hz at 60 fps
constexpr int kScanMaxInFlight = 8;        // shape-tests outstanding at once
constexpr int kScanMaxInFlightWithDepth = 6;  // laser leaves up to 2 slots for depth
constexpr float kScanSweepTimeoutSec = 0.20f;
constexpr int kScanMaxHandleAttempts = 2;  // bounded skip for invalid handles
constexpr float kScanRangeMin = 0.2f;
constexpr float kScanRangeMax = 12.0f;
constexpr int kDefaultCollisionFlags = 0x17;   // world, vehicles, pedestrians, objects
constexpr int kAllowedCollisionFlags = 0x17f;  // all selectable classes except water
constexpr int kGlassCollisionFlag = 0x40;
constexpr int kPedestrianCollisionFlag = 0x04;
constexpr int kPedestrianOccluders = 0x01 | 0x02 | 0x10; // world, vehicles and props
constexpr int kPedestrianPoolCapacity = 256;
constexpr float kPedestrianRadiusM = 0.24f;
constexpr float kPedestrianElevationToleranceM = 1.0f;

constexpr int kDepthWidth = 12;
constexpr int kDepthHeight = 8;
constexpr int kDepthPixels = kDepthWidth * kDepthHeight;
constexpr int kDepthMaxInFlight = 2;       // never more than 2 of the shared 8 slots
constexpr float kDepthSweepTimeoutSec = 2.0f;
constexpr float kDepthDrainTimeoutSec = 1.0f;
constexpr int kDepthMaxHandleAttempts = 2;
constexpr float kDepthMotionM = 0.03f;
constexpr float kDepthMotionRad = 0.034906585f;   // 2 degrees
constexpr float kPi = 3.14159265358979323846f;

// Six-layer MID-360-like sampling. The 0 degree layer runs two interleaved
// 48-beam phases (A at -pi, B at -pi + 3.75 deg), the other five layers are
// sampled 24 beams at a time so a full layer takes two batches.
constexpr int kScanLayerCount = 6;
constexpr float kScanElevationRad[kScanLayerCount] = {
    -7.f * kPi / 180.f, 0.f, 10.f * kPi / 180.f,
    22.f * kPi / 180.f, 36.f * kPi / 180.f, 52.f * kPi / 180.f};
constexpr int kAuxLayerCount = kScanLayerCount - 1;
// Aux rings 1..5 skip the horizontal 0 degree layer and keep the pitched set.
constexpr int kAuxElevationIndex[kAuxLayerCount] = {0, 2, 3, 4, 5};
constexpr int kAuxRaysPerBatch = kScanBins / 2;          // 24 of the 48 azimuths
constexpr float kScanPhaseOffset = 3.75f * kPi / 180.f;  // interleaved A/B
constexpr float kScanBatchPeriodSec = 0.200f;
constexpr float kScanBatchTimeoutSec = 0.7f;
constexpr float kAuxBatchTimeoutSec = 2.0f;
constexpr float kScanHeightDefaultM = 1.0f;   // legacy INIs without scan_height_m
constexpr float kScanHeightMinM = 0.05f;
constexpr float kScanHeightMaxM = 5.0f;

// ---- config (GtaRobonix.ini beside the asi) ----
struct Config {
    char host[64] = "127.0.0.1";
    int port = 55900;
    float origin_x = 0.f, origin_y = 0.f, origin_z = 0.f;
    float anchor_heading_deg = 270.f;   // east in GTA, local yaw 0
    float max_walk_mps = 0.8f;
    float lookahead_m = 0.6f;
    float scan_height_m = kScanHeightDefaultM;
    bool ground_relative = true;
    int emit_state_hz = 20;
    int emit_scan_hz = 10;
    int scan_enabled = 1;
    int collision_flags = kDefaultCollisionFlags;
    int depth_enabled = 0;
    bool gpu_depth = false;
    bool gpu_depth_reversed = true;
    int level_camera_on_motion = 0;
    float depth_hz = 0.5f;
    float depth_fov_deg = 70.f;
    float depth_range_min = 0.2f;
    float depth_range_max = 12.0f;
    float depth_timeout_s = 2.0f;
    float depth_forward_m = 0.20f;
    float depth_up_m = 1.0f;
    int log_enabled = 1;
};

Config g_cfg;

// ---- shared state between game thread and net thread ----
CRITICAL_SECTION g_cs;
struct Shared {
    volatile LONG connected;
    // latest inbound command
    bool have_cmd;
    bool have_command_sequence;
    double cmd_lin, cmd_ang;
    uint32_t cmd_ttl_ms;
    uint32_t cmd_seq;
    uint64_t cmd_recv_ms;   // GetTickCount64 at receipt
    bool stop_req;
    int requested_collision_flags = kDefaultCollisionFlags;
    // latest outbound slots
    bool state_dirty;
    bool scan_dirty;
    bool points_dirty;
    bool depth_dirty;
    uint32_t out_state_len;
    char out_state[4096];
    uint32_t out_scan_len;
    char out_scan[8192];
    uint32_t out_points_len;
    char out_points[16384];
    uint32_t out_depth_len;
    char out_depth[kMaxLine];
} g_shared;

volatile LONG g_running = 0;   // net thread keep-alive
volatile LONG g_init_owner = 0;  // one ScriptMain loop per process
uint64_t g_state_seq = 0;
uint64_t g_scan_seq = 0;
uint64_t g_points_seq = 0;
uint64_t g_depth_seq = 0;
int g_collision_flags = kDefaultCollisionFlags;

int collision_trace_options() {
    // Keep the default filters unless the user explicitly selects glass.
    return (g_collision_flags & kGlassCollisionFlag) ? 4 : 7;
}

// ---- logging (game thread only, append) ----
FILE* g_log = nullptr;
char g_session[32];
char g_module_dir[MAX_PATH];

uint64_t now_ms() { return GetTickCount64(); }

void log_init() {
    if (!g_cfg.log_enabled) return;
    char path[MAX_PATH];
    std::snprintf(path, sizeof(path), "%s\\GtaRobonix.log.jsonl", g_module_dir);
    g_log = std::fopen(path, "a");
}

void logf(const char* event, const char* fmt = nullptr, ...) {
    if (!g_log) return;
    double t = now_ms() / 1000.0;
    char detail[512] = "";
    if (fmt) {
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(detail, sizeof(detail), fmt, ap);
        va_end(ap);
    }
    std::fprintf(g_log, "{\"t\":%.3f,\"session\":\"%s\",\"event\":\"%s\",\"detail\":\"%s\"}\n",
                 t, g_session, event, detail);
    std::fflush(g_log);
}

// ---- JSON helpers ----
void json_escape_into(char* out, size_t cap, const char* s) {
    size_t j = 0;
    for (size_t i = 0; s[i] && j + 2 < cap; ++i) {
        char c = s[i];
        if (c == '"' || c == '\\') out[j++] = '\\';
        out[j++] = c;
    }
    out[j] = 0;
}

// Minimal token reader for our own flat bridge->plugin objects.
bool json_get_number(const char* line, const char* key, double* out) {
    char pat[64];
    std::snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char* p = std::strstr(line, pat);
    if (!p) return false;
    p += std::strlen(pat);
    while (*p == ' ') ++p;
    char* end = nullptr;
    double v = std::strtod(p, &end);
    if (end == p) return false;
    *out = v;
    return true;
}
bool json_get_string(const char* line, const char* key, char* out, size_t cap) {
    char pat[64];
    std::snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    const char* p = std::strstr(line, pat);
    if (!p) return false;
    p += std::strlen(pat);
    size_t j = 0;
    while (*p && *p != '"' && j + 1 < cap) out[j++] = *p++;
    out[j] = 0;
    return *p == '"';
}

// ---- geometry / coordinate conversion (single place) ----
// ROS yaw uses the measured GTA forward vector, relative to the map anchor.
struct Pose {
    float ros_x, ros_y, ros_z, ros_yaw;
    float game_x, game_y, game_z, game_yaw;
    float base_z;  // ground reference in GTA world coordinates
};

Pose to_ros_pose(const shv::Vec3& pos, const shv::Vec3& fwd, float heading_deg) {
    Pose p{};
    p.game_x = pos.x; p.game_y = pos.y; p.game_z = pos.z;
    const float anchor_yaw = (90.f + g_cfg.anchor_heading_deg) * kPi / 180.f;
    const float dx = pos.x - g_cfg.origin_x;
    const float dy = pos.y - g_cfg.origin_y;
    p.ros_x =  std::cos(anchor_yaw) * dx + std::sin(anchor_yaw) * dy;
    p.ros_y = -std::sin(anchor_yaw) * dx + std::cos(anchor_yaw) * dy;
    p.base_z = pos.z;
    p.ros_z = pos.z - g_cfg.origin_z;
    // Prefer forward vector for yaw; falls back to heading if degenerate.
    float east = fwd.x, north = fwd.y;
    if (std::fabs(east) + std::fabs(north) > 1e-4f) {
        p.game_yaw = std::atan2(north, east);
    } else {
        p.game_yaw = (90.f + heading_deg) * kPi / 180.f;
    }
    p.ros_yaw = std::remainder(p.game_yaw - anchor_yaw, 2.f * kPi);
    return p;
}

// ---- config load ----
void load_config() {
    char path[MAX_PATH];
    std::snprintf(path, sizeof(path), "%s\\GtaRobonix.ini", g_module_dir);
    FILE* f = std::fopen(path, "r");
    if (!f) return;
    char line[256];
    while (std::fgets(line, sizeof(line), f)) {
        char k[64], v[128];
        if (std::sscanf(line, "%63[^=]=%127s", k, v) == 2) {
            if (!std::strcmp(k, "host")) std::snprintf(g_cfg.host, sizeof(g_cfg.host), "%s", v);
            else if (!std::strcmp(k, "port")) g_cfg.port = std::atoi(v);
            else if (!std::strcmp(k, "origin_x")) g_cfg.origin_x = (float)std::atof(v);
            else if (!std::strcmp(k, "origin_y")) g_cfg.origin_y = (float)std::atof(v);
            else if (!std::strcmp(k, "origin_z")) g_cfg.origin_z = (float)std::atof(v);
            else if (!std::strcmp(k, "anchor_heading_deg")) g_cfg.anchor_heading_deg = (float)std::atof(v);
            else if (!std::strcmp(k, "max_walk_mps")) g_cfg.max_walk_mps = (float)std::atof(v);
            else if (!std::strcmp(k, "lookahead_m")) g_cfg.lookahead_m = (float)std::atof(v);
            else if (!std::strcmp(k, "scan_height_m")) g_cfg.scan_height_m = (float)std::atof(v);
            else if (!std::strcmp(k, "ground_relative")) g_cfg.ground_relative = std::atoi(v) != 0;
            else if (!std::strcmp(k, "emit_state_hz")) g_cfg.emit_state_hz = std::atoi(v);
            else if (!std::strcmp(k, "emit_scan_hz")) g_cfg.emit_scan_hz = std::atoi(v);
            else if (!std::strcmp(k, "collision_flags")) {
                char* end = nullptr;
                const long flags = std::strtol(v, &end, 10);
                if (*end == '\0' && flags > 0 && !(flags & ~kAllowedCollisionFlags))
                    g_cfg.collision_flags = static_cast<int>(flags);
            }
            else if (!std::strcmp(k, "scan_enabled")) g_cfg.scan_enabled = std::atoi(v);
            else if (!std::strcmp(k, "depth_enabled")) g_cfg.depth_enabled = std::atoi(v);
            else if (!std::strcmp(k, "depth_source")) g_cfg.gpu_depth = !std::strcmp(v, "gpu");
            else if (!std::strcmp(k, "gpu_depth_reversed")) g_cfg.gpu_depth_reversed = std::atoi(v) != 0;
            else if (!std::strcmp(k, "level_camera_on_motion")) g_cfg.level_camera_on_motion = std::atoi(v);
            else if (!std::strcmp(k, "depth_hz")) g_cfg.depth_hz = (float)std::atof(v);
            else if (!std::strcmp(k, "depth_fov_deg")) g_cfg.depth_fov_deg = (float)std::atof(v);
            else if (!std::strcmp(k, "depth_range_min")) g_cfg.depth_range_min = (float)std::atof(v);
            else if (!std::strcmp(k, "depth_range_max")) g_cfg.depth_range_max = (float)std::atof(v);
            else if (!std::strcmp(k, "depth_timeout_s")) g_cfg.depth_timeout_s = (float)std::atof(v);
            else if (!std::strcmp(k, "depth_forward_m") || !std::strcmp(k, "camera_forward_m"))
                g_cfg.depth_forward_m = (float)std::atof(v);
            else if (!std::strcmp(k, "depth_up_m") || !std::strcmp(k, "camera_height_m"))
                g_cfg.depth_up_m = (float)std::atof(v);
            else if (!std::strcmp(k, "log_enabled")) g_cfg.log_enabled = std::atoi(v);
        }
    }
    std::fclose(f);
    if (!std::isfinite(g_cfg.scan_height_m) || g_cfg.scan_height_m < kScanHeightMinM
        || g_cfg.scan_height_m > kScanHeightMaxM) {
        g_cfg.scan_height_m = kScanHeightDefaultM;
    }
}

// ---- network thread ----
struct LineAcc { char buf[kMaxLine]; int len; };

void handle_line(const char* line, bool& paired) {
    double v = 0;
    char type[32] = {0};
    char session[32] = {0};
    if (!json_get_number(line, "v", &v) || v != kProtoVersion ||
        !json_get_string(line, "type", type, sizeof(type)) ||
        !json_get_string(line, "session", session, sizeof(session)) ||
        std::strcmp(session, g_session) != 0) {
        return;
    }
    if (std::strcmp(type, "hello_ack") == 0) {
        paired = true;
        logf("hello_ack");
        return;
    }
    if (!paired) return;
    if (std::strcmp(type, "collision_config") == 0) {
        double flags = 0;
        if (!json_get_number(line, "flags", &flags) || !(flags > 0 && flags <= kAllowedCollisionFlags)
            || std::floor(flags) != flags) return;
        const int mask = static_cast<int>(flags);
        if ((mask & ~kAllowedCollisionFlags) != 0) return;
        EnterCriticalSection(&g_cs);
        g_shared.requested_collision_flags = mask;
        LeaveCriticalSection(&g_cs);
        return;
    }
    const bool stop = std::strcmp(type, "stop") == 0;
    if (!stop && std::strcmp(type, "cmd") != 0) return;

    double seq = 0, lin = 0, ang = 0, ttl = 500;
    if (!json_get_number(line, "seq", &seq) || !(seq >= 0 && seq <= UINT32_MAX) ||
        std::floor(seq) != seq) return;
    if (!stop && (!json_get_number(line, "linear", &lin) ||
                  !json_get_number(line, "angular", &ang) ||
                  !json_get_number(line, "ttl_ms", &ttl) ||
                  !(std::fabs(lin) <= 1.0 && std::fabs(ang) <= 1.5) ||
                  !(ttl >= 50 && ttl <= 2000) || std::floor(ttl) != ttl)) {
        logf("cmd_rejected", "bad_fields");
        return;
    }
    const auto sequence = static_cast<uint32_t>(seq);
    EnterCriticalSection(&g_cs);
    const bool accepted = !g_shared.have_command_sequence || sequence > g_shared.cmd_seq;
    if (accepted) {
        g_shared.have_command_sequence = true;
        g_shared.have_cmd = !stop;
        g_shared.stop_req = stop;
        g_shared.cmd_seq = sequence;
        g_shared.cmd_lin = lin;
        g_shared.cmd_ang = ang;
        g_shared.cmd_ttl_ms = static_cast<uint32_t>(ttl);
        g_shared.cmd_recv_ms = now_ms();
    }
    LeaveCriticalSection(&g_cs);
    if (stop && accepted) logf("stop_recv", "seq=%u", sequence);
}

bool recv_commands(SOCKET socket, LineAcc& input, bool& paired) {
    fd_set readable;
    FD_ZERO(&readable); FD_SET(socket, &readable);
    timeval wait{0, 10000};
    const int selected = select(0, &readable, nullptr, nullptr, &wait);
    if (selected <= 0) return selected == 0;
    char chunk[4096];
    const int received = recv(socket, chunk, sizeof(chunk), 0);
    if (received <= 0) return false;
    for (int index = 0; index < received; ++index) {
        if (chunk[index] == '\n') {
            input.buf[input.len] = '\0';
            handle_line(input.buf, paired);
            input.len = 0;
        } else {
            if (input.len + 1 >= kMaxLine || chunk[index] == '\0') return false;
            input.buf[input.len++] = chunk[index];
        }
    }
    return true;
}

bool send_all(SOCKET socket, const char* bytes, int size) {
    while (size > 0) {
        const int sent = send(socket, bytes, size, 0);
        if (sent <= 0) return false;
        bytes += sent;
        size -= sent;
    }
    return true;
}

DWORD WINAPI net_thread_proc(LPVOID) {
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        logf("net_error", "WSAStartup failed");
        return 1;
    }
    while (g_running) {
        SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (s == INVALID_SOCKET) { Sleep(1000); continue; }
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons((u_short)g_cfg.port);
        inet_pton(AF_INET, g_cfg.host, &addr.sin_addr);
        if (connect(s, (sockaddr*)&addr, sizeof(addr)) != 0) {
            closesocket(s);
            Sleep(1000);
            continue;
        }
        logf("net_connected", "%s:%d", g_cfg.host, g_cfg.port);
        InterlockedExchange(&g_shared.connected, 1);
        DWORD socket_timeout = 250;
        setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&socket_timeout),
                   sizeof(socket_timeout));

        // hello
        char hello[512];
        const char* depth_cap = g_cfg.depth_enabled ? ",\"depth\"" : "";
        int hn = std::snprintf(hello, sizeof(hello),
            "{\"v\":%d,\"type\":\"hello\",\"session\":\"%s\",\"role\":\"plugin\","
            "\"game\":\"gta5\",\"exe_version\":\"1.0.3889.0\",\"scan_height_m\":%.3f,"
            "\"caps\":[\"state\",\"scan\",\"points\"%s]}\n",
            kProtoVersion, g_session, g_cfg.scan_height_m, depth_cap);
        LineAcc acc{};
        bool paired = false;
        const bool hello_sent = send_all(s, hello, hn);
        while (hello_sent && g_running && recv_commands(s, acc, paired)) {
            if (!paired) continue;

            EnterCriticalSection(&g_cs);
            bool have_state = g_shared.state_dirty;
            uint32_t slen = g_shared.out_state_len;
            char sbuf[4096];
            if (have_state) std::memcpy(sbuf, g_shared.out_state, sizeof(sbuf));
            g_shared.state_dirty = false;
            bool have_scan = g_shared.scan_dirty;
            uint32_t clen = g_shared.out_scan_len;
            char cbuf[8192];
            if (have_scan) std::memcpy(cbuf, g_shared.out_scan, sizeof(cbuf));
            g_shared.scan_dirty = false;
            bool have_points = g_shared.points_dirty;
            uint32_t plen = g_shared.out_points_len;
            char pbuf[16384];
            if (have_points) std::memcpy(pbuf, g_shared.out_points, sizeof(pbuf));
            g_shared.points_dirty = false;
            bool have_depth = g_shared.depth_dirty;
            uint32_t dlen = g_shared.out_depth_len;
            char dbuf[kMaxLine];
            if (have_depth) std::memcpy(dbuf, g_shared.out_depth, dlen);
            g_shared.depth_dirty = false;
            LeaveCriticalSection(&g_cs);

            if (have_state && !send_all(s, sbuf, slen)) break;
            if (have_scan && !send_all(s, cbuf, clen)) break;
            if (have_points && !send_all(s, pbuf, plen)) break;
            if (have_depth && !send_all(s, dbuf, dlen)) break;
        }
        InterlockedExchange(&g_shared.connected, 0);
        EnterCriticalSection(&g_cs);
        g_shared.have_cmd = false;   // safety: never leave a stale command live
        g_shared.have_command_sequence = false;
        g_shared.stop_req = true;
        g_shared.points_dirty = false;
        g_shared.depth_dirty = false;
        LeaveCriticalSection(&g_cs);
        closesocket(s);
        logf("net_disconnected", nullptr);
        Sleep(500);
    }
    WSACleanup();
    return 0;
}

void publish_state(const Pose& p, bool ready, const char* reason, bool walking, float speed) {
    char buf[4096];
    int n = std::snprintf(buf, sizeof(buf),
        "{\"v\":%d,\"type\":\"state\",\"session\":\"%s\",\"seq\":%llu,\"t_game\":%.3f,"
        "\"pos\":[%.4f,%.4f,%.4f],\"yaw\":%.5f,\"ready\":%s,\"reason\":\"%s\","
        "\"game_pos\":[%.4f,%.4f,%.4f],\"walking\":%s,\"speed\":%.3f,\"collision_flags\":%d,"
        "\"scan_height_m\":%.3f}\n",
        kProtoVersion, g_session, static_cast<unsigned long long>(++g_state_seq),
        now_ms() / 1000.0, p.ros_x, p.ros_y, p.ros_z, p.ros_yaw,
        ready ? "true" : "false", reason, p.game_x, p.game_y, p.game_z,
        walking ? "true" : "false", speed, g_collision_flags, g_cfg.scan_height_m);
    EnterCriticalSection(&g_cs);
    if (n > 0 && (uint32_t)n < sizeof(g_shared.out_state)) {
        std::memcpy(g_shared.out_state, buf, n);
        g_shared.out_state_len = n;
        g_shared.state_dirty = true;
    }
    LeaveCriticalSection(&g_cs);
}

void publish_scan(const float* ranges, float angle_min, float angle_inc, double t_game,
                  int phase, float capture_span_s) {
    char buf[8192];
    int off = std::snprintf(buf, sizeof(buf),
        "{\"v\":%d,\"type\":\"scan\",\"session\":\"%s\",\"seq\":%llu,\"t_game\":%.3f,"
        "\"capture_span_s\":%.3f,\"scan_height_m\":%.3f,\"phase\":\"%c\","
        "\"bins\":%d,\"angle_min\":%.5f,\"angle_max\":%.5f,\"angle_increment\":%.5f,"
        "\"range_min\":%.3f,\"range_max\":%.3f,\"ranges\":[",
        kProtoVersion, g_session, static_cast<unsigned long long>(++g_scan_seq), t_game,
        capture_span_s, g_cfg.scan_height_m, phase ? 'B' : 'A',
        kScanBins, angle_min, angle_min + angle_inc * (kScanBins - 1), angle_inc,
        kScanRangeMin, kScanRangeMax);
    for (int i = 0; i < kScanBins; ++i) {
        if (i) buf[off++] = ',';
        if (std::isinf(ranges[i]))
            off += std::snprintf(buf + off, sizeof(buf) - off, "\"inf\"");
        else
            off += std::snprintf(buf + off, sizeof(buf) - off, "%.3f", ranges[i]);
    }
    off += std::snprintf(buf + off, sizeof(buf) - off, "]}\n");
    EnterCriticalSection(&g_cs);
    if (off > 0 && (uint32_t)off < sizeof(g_shared.out_scan)) {
        std::memcpy(g_shared.out_scan, buf, off);
        g_shared.out_scan_len = off;
        g_shared.scan_dirty = true;
    }
    LeaveCriticalSection(&g_cs);
}

// Hits-only point batch from one auxiliary layer. Coordinates are expressed in
// the gta_laser frame of the fixed capture pose: x/y/z = r*(cos(e)cos(a),
// cos(e)sin(a), sin(e)). Misses and invalid rays never become points.
void publish_points(double t_game, float capture_span_s, int ring, float elevation_deg,
                    const float* xyz, const int* order, int count) {
    char buf[16384];
    int off = std::snprintf(buf, sizeof(buf),
        "{\"v\":%d,\"type\":\"points\",\"session\":\"%s\",\"seq\":%llu,\"t_game\":%.3f,"
        "\"capture_span_s\":%.3f,\"scan_height_m\":%.3f,\"ring\":%d,"
        "\"elevation_deg\":%.2f,\"count\":%d,\"xyz\":[",
        kProtoVersion, g_session, static_cast<unsigned long long>(++g_points_seq), t_game,
        capture_span_s, g_cfg.scan_height_m, ring, elevation_deg, count);
    for (int k = 0; k < count; ++k) {
        const int i = order[k];
        off += std::snprintf(buf + off, sizeof(buf) - off, "%s%.3f,%.3f,%.3f",
                             k ? "," : "", xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]);
        if (off <= 0 || (size_t)off >= sizeof(buf) - 32) break;
    }
    off += std::snprintf(buf + off, sizeof(buf) - off, "]}\n");
    EnterCriticalSection(&g_cs);
    if (off > 0 && (uint32_t)off < sizeof(g_shared.out_points)) {
        std::memcpy(g_shared.out_points, buf, off);
        g_shared.out_points_len = off;
        g_shared.points_dirty = true;
    }
    LeaveCriticalSection(&g_cs);
}

void publish_depth(double t_game, float capture_span_s, float fx, float fy,
                   float cx, float cy, float range_min, float range_max,
                   const float* depth_m) {
    char buf[4096];
    int off = std::snprintf(buf, sizeof(buf),
        "{\"v\":%d,\"type\":\"depth\",\"session\":\"%s\",\"seq\":%llu,\"t_game\":%.3f,"
        "\"capture_span_s\":%.3f,\"width\":%d,\"height\":%d,"
        "\"fx\":%.6f,\"fy\":%.6f,\"cx\":%.3f,\"cy\":%.3f,"
        "\"range_min\":%.3f,\"range_max\":%.3f,\"depth_m\":[",
        kProtoVersion, g_session, static_cast<unsigned long long>(++g_depth_seq), t_game,
        capture_span_s, kDepthWidth, kDepthHeight, fx, fy, cx, cy,
        range_min, range_max);
    for (int i = 0; i < kDepthPixels; ++i) {
        if (i) buf[off++] = ',';
        if (std::isnan(depth_m[i]))
            off += std::snprintf(buf + off, sizeof(buf) - off, "null");
        else
            off += std::snprintf(buf + off, sizeof(buf) - off, "%.3f", depth_m[i]);
    }
    off += std::snprintf(buf + off, sizeof(buf) - off, "]}\n");
    EnterCriticalSection(&g_cs);
    if (off > 0 && (uint32_t)off < sizeof(g_shared.out_depth)) {
        std::memcpy(g_shared.out_depth, buf, off);
        g_shared.out_depth_len = off;
        g_shared.depth_dirty = true;
    }
    LeaveCriticalSection(&g_cs);
}

// ---- scan batches (game thread) ----
// One horizontal batch runs at a time (A/B phases alternate every 200 ms) and
// one auxiliary batch samples 24 beams of one pitch layer at a time (layer
// pairs complete in 400 ms, five layers in ~2 s at the target cadence). Both
// keep a fixed capture pose; the horizontal batch always wins the shared
// shape-test slots. 0.0 marks an unavailable ray and never clears space.
enum BeamState : uint8_t { kBeamPending, kBeamInFlight, kBeamDone, kBeamInvalid };
struct PendingRay { int handle; uint8_t attempt; };

struct ScanBatch {
    bool active = false;
    bool horizontal = false;
    int ring = 0;             // 0 horizontal, 1..5 aux
    int phase = 0;            // horizontal A/B, aux even/odd half
    float elevation = 0.f;
    float az_offset = 0.f;
    float ox = 0.f, oy = 0.f, oz = 0.f, yaw = 0.f;
    double t0 = 0.0;
    uint64_t deadline_ms = 0;
    int count = 0;
    int next = 0;
    int inflight = 0;
    int ignore_entity = 0;
    PendingRay pending[kScanBins];
    uint8_t state[kScanBins];
    float ranges[kScanBins];
    float ped_ranges[kScanBins];
};

ScanBatch g_batches[2];   // 0 horizontal, 1 auxiliary layers
int g_next_horiz_phase = 0;
uint64_t g_next_horiz_ms = 0;
uint64_t g_next_aux_ms = 0;
int g_aux_counter = 0;

// Per-second sampling statistics for the acceptance report.
uint64_t g_stat_h_msgs = 0, g_stat_a_msgs = 0;
uint64_t g_stat_h_rays = 0, g_stat_a_rays = 0;
uint64_t g_stat_hits = 0, g_stat_misses = 0, g_stat_invalid = 0;

// Depth shares the engine's 8 in-flight shape-test slots with the laser.
PendingRay g_depth_pending[kDepthPixels];
uint8_t g_depth_state[kDepthPixels];
float g_depth_m[kDepthPixels];
float g_depth_ray[kDepthPixels][3];   // camera ray with forward component == 1
int g_depth_next = 0;
int g_depth_inflight = 0;
int g_depth_started = 0;
int g_depth_aborting = 0;
int g_depth_slow_frames = 0;
int g_depth_ped = 0;
uint64_t g_last_depth_ms = 0;
uint64_t g_depth_abort_ms = 0;
double g_depth_t0 = 0;
float g_depth_ox = 0.f, g_depth_oy = 0.f, g_depth_oz = 0.f;
float g_depth_fwd_x = 1.f, g_depth_fwd_y = 0.f;
float g_depth_px = 0.f, g_depth_py = 0.f, g_depth_pz = 0.f, g_depth_yaw = 0.f;
float g_depth_fx = 1.f, g_depth_fy = 1.f, g_depth_cx = 0.f, g_depth_cy = 0.f;
float g_depth_range_min = 0.2f, g_depth_range_max = 12.f;
float g_depth_timeout_s = kDepthSweepTimeoutSec;

int scan_inflight_total() {
    return g_batches[0].inflight + g_batches[1].inflight;
}

bool scan_active() {
    return g_batches[0].active || g_batches[1].active;
}

int batch_bin(const ScanBatch& b, int slot) {
    return b.horizontal ? slot : (b.phase + 2 * slot) % kScanBins;
}

void batch_dir(const ScanBatch& b, int slot, float yaw, float d[3]) {
    const int bin = batch_bin(b, slot);
    const float az = -kPi + 2.f * kPi * bin / kScanBins
                    + (b.horizontal ? b.az_offset : 0.f) + yaw;
    const float ce = std::cos(b.elevation);
    d[0] = ce * std::cos(az);
    d[1] = ce * std::sin(az);
    d[2] = std::sin(b.elevation);
}

void sample_visible_pedestrians(const Pose& p, int player_ped, ScanBatch& b) {
    int entities[kPedestrianPoolCapacity];
    const int count = hook_world_get_all_peds(entities, kPedestrianPoolCapacity);
    const float angle_increment = 2.f * kPi / kScanBins;
    const float angle_min = -kPi + b.az_offset;
    for (int i = 0; i < count && i < kPedestrianPoolCapacity; ++i) {
        const int ped = entities[i];
        if (ped == 0 || ped == player_ped) continue;
        const shv::Vec3 pos = shv::GET_ENTITY_COORDS(ped, TRUE);
        const float dx = pos.x - p.game_x;
        const float dy = pos.y - p.game_y;
        const float distance = std::hypot(dx, dy);
        if (!(distance > 0.f && distance <= kScanRangeMax)
            || !(std::fabs(pos.z - p.game_z) <= kPedestrianElevationToleranceM)) continue;

        const float angle = std::remainder(std::atan2(dy, dx) - p.game_yaw, 2.f * kPi);
        int bin = static_cast<int>(std::lround((angle - angle_min) / angle_increment));
        bin %= kScanBins;
        if (bin < 0) bin += kScanBins;
        const float range = std::fmax(kScanRangeMin, distance - kPedestrianRadiusM);
        if (range >= b.ped_ranges[bin] || !shv::IS_PED_HUMAN(ped)
            || shv::IS_ENTITY_DEAD(ped) || shv::IS_PED_RAGDOLL(ped) || !shv::IS_PED_ON_FOOT(ped)
            || !shv::HAS_ENTITY_CLEAR_LOS_TO_ENTITY(player_ped, ped, kPedestrianOccluders)) continue;
        b.ped_ranges[bin] = range;
    }
}

void begin_batch(ScanBatch& b, const Pose& p, bool horizontal, int ring, int phase,
                 int ignore_entity) {
    b.active = true;
    b.horizontal = horizontal;
    b.ring = ring;
    b.phase = phase;
    b.elevation = horizontal ? 0.f : kScanElevationRad[kAuxElevationIndex[ring - 1]];
    b.az_offset = (horizontal && phase != 0) ? kScanPhaseOffset : 0.f;
    b.ox = p.game_x;
    b.oy = p.game_y;
    b.oz = p.base_z + g_cfg.scan_height_m;
    b.yaw = p.game_yaw;
    b.t0 = now_ms() / 1000.0;
    b.deadline_ms = now_ms() + (uint64_t)((horizontal ? kScanBatchTimeoutSec
                                                     : kAuxBatchTimeoutSec) * 1000.f);
    b.count = horizontal ? kScanBins : kAuxRaysPerBatch;
    b.next = 0;
    b.inflight = 0;
    b.ignore_entity = ignore_entity;
    for (int i = 0; i < kScanBins; ++i) {
        b.pending[i] = {0, 0};
        b.state[i] = kBeamPending;
        // 0.0 is below range_min: "invalid/unavailable", distinct from a
        // completed miss (inf) that legitimately clears space.
        b.ranges[i] = 0.f;
        b.ped_ranges[i] = INFINITY;
    }
    // A narrow moving pedestrian can pass between the regular laser rays.
    if (horizontal && (g_collision_flags & kPedestrianCollisionFlag))
        sample_visible_pedestrians(p, ignore_entity, b);
}

void mark_batch_invalid(ScanBatch& b, int slot) {
    b.state[slot] = kBeamInvalid;
    b.ranges[slot] = 0.f;
}

bool emit_batch_ray(ScanBatch& b, int slot) {
    float d[3];
    batch_dir(b, slot, b.yaw, d);
    const int handle = shv::START_SHAPE_TEST_RAY(
        b.ox, b.oy, b.oz,
        b.ox + d[0] * kScanRangeMax, b.oy + d[1] * kScanRangeMax,
        b.oz + d[2] * kScanRangeMax,
        g_collision_flags, b.ignore_entity, collision_trace_options());
    if (handle != 0) {
        b.pending[slot].handle = handle;
        b.state[slot] = kBeamInFlight;
        ++b.inflight;
        return true;
    }
    if (++b.pending[slot].attempt >= kScanMaxHandleAttempts) mark_batch_invalid(b, slot);
    return false;
}

void poll_batch(ScanBatch& b) {
    for (int slot = 0; slot < b.count; ++slot) {
        if (b.state[slot] != kBeamInFlight) continue;
        BOOL hit = FALSE;
        shv::Vec3 end{}, norm{};
        int ent = 0;
        const int r = shv::GET_SHAPE_TEST_RESULT(b.pending[slot].handle, &hit, &end, &norm, &ent);
        if (r == 1) continue;   // pending; the batch deadline below retires it
        --b.inflight;
        b.state[slot] = kBeamDone;
        if (r == 2 && hit) {
            float d[3];
            batch_dir(b, slot, b.yaw, d);
            const float range = (end.x - b.ox) * d[0] + (end.y - b.oy) * d[1]
                              + (end.z - b.oz) * d[2];
            if (std::isfinite(range) && range > 0.f) {
                b.ranges[slot] = range;
                ++g_stat_hits;
            } else {
                mark_batch_invalid(b, slot);
                ++g_stat_invalid;
            }
        } else if (r == 2) {
            b.ranges[slot] = INFINITY;   // completed miss clears space (horizontal only)
            ++g_stat_misses;
        } else if (++b.pending[slot].attempt < kScanMaxHandleAttempts) {
            b.state[slot] = kBeamPending;   // invalid handle: bounded retry
            if (slot < b.next) b.next = slot;
        } else {
            mark_batch_invalid(b, slot);
            ++g_stat_invalid;
        }
    }
}

void fill_batches() {
    int total = scan_inflight_total() + g_depth_inflight;
    ScanBatch& h = g_batches[0];
    ScanBatch& a = g_batches[1];
    int cap_h = h.active ? (a.active ? 7 : kScanMaxInFlight) : 0;
    if (g_depth_started && cap_h > 6) cap_h = 6;
    while (total < kScanMaxInFlight && h.active && h.next < h.count
           && h.inflight < cap_h) {
        const int slot = h.next;
        if (h.state[slot] != kBeamPending) { ++h.next; continue; }
        if (emit_batch_ray(h, slot)) { ++h.next; ++total; }
        else if (h.state[slot] == kBeamInvalid) ++h.next;
        else break;   // transient handle failure: retry this beam next frame
    }
    while (total < kScanMaxInFlight && a.active && a.next < a.count) {
        const int slot = a.next;
        if (a.state[slot] != kBeamPending) { ++a.next; continue; }
        if (emit_batch_ray(a, slot)) { ++a.next; ++total; }
        else if (a.state[slot] == kBeamInvalid) ++a.next;
        else break;
    }
}

void expire_batch(ScanBatch& b) {
    for (int slot = 0; slot < b.count; ++slot) {
        if (b.state[slot] == kBeamPending || b.state[slot] == kBeamInFlight) {
            mark_batch_invalid(b, slot);
            ++g_stat_invalid;
        }
    }
    b.inflight = 0;
    b.next = b.count;
}

void finish_batch(ScanBatch& b) {
    const double finished = now_ms() / 1000.0;
    const float span = (float)(finished - b.t0);
    if (b.horizontal) {
        int invalid = 0, miss = 0, pedestrian_hits = 0;
        for (int i = 0; i < kScanBins; ++i) {
            const bool invalid_ray = b.state[i] == kBeamInvalid;
            const float pedestrian = b.ped_ranges[i];
            if (std::isfinite(pedestrian) && (invalid_ray || pedestrian < b.ranges[i])) {
                b.ranges[i] = pedestrian;
                ++pedestrian_hits;
            } else if (invalid_ray) ++invalid;
            else if (std::isinf(b.ranges[i])) ++miss;
        }
        logf("scan_ring", "phase=%c bins=%d elev_deg=0 span_ms=%.0f invalid=%d miss=%d "
             "pedestrian_hits=%d height_m=%.3f",
             b.phase ? 'B' : 'A', kScanBins, span * 1000.f, invalid, miss,
             pedestrian_hits, g_cfg.scan_height_m);
        publish_scan(b.ranges, -kPi + b.az_offset, 2.f * kPi / kScanBins, b.t0,
                     b.phase, span);
        ++g_stat_h_msgs;
        g_stat_h_rays += (uint64_t)kScanBins;
    } else {
        float xyz[kScanBins * 3];
        int order[kScanBins];
        int hits = 0;
        for (int slot = 0; slot < b.count; ++slot) {
            const float r = b.ranges[slot];
            if (!(std::isfinite(r) && r > 0.f)) continue;
            float d[3];
            // PointCloud2 uses gta_laser coordinates and gets its yaw from TF.
            batch_dir(b, slot, 0.f, d);
            xyz[hits * 3] = r * d[0];
            xyz[hits * 3 + 1] = r * d[1];
            xyz[hits * 3 + 2] = r * d[2];
            order[hits] = hits;
            ++hits;
        }
        logf("lidar_batch", "ring=%d elev_deg=%.1f parity=%d rays=%d hits=%d span_ms=%.0f",
             b.ring, b.elevation * 180.f / kPi, b.phase, b.count, hits, span * 1000.f);
        publish_points(b.t0, span, b.ring, b.elevation * 180.f / kPi, xyz, order, hits);
        ++g_stat_a_msgs;
        g_stat_a_rays += (uint64_t)b.count;
    }
    b.active = false;
}

// Poll, retire expired batches, publish finished ones, and refill free slots.
void step_scan_batches() {
    poll_batch(g_batches[0]);
    poll_batch(g_batches[1]);
    const uint64_t ms = now_ms();
    for (int k = 0; k < 2; ++k) {
        ScanBatch& b = g_batches[k];
        if (b.active && ms > b.deadline_ms) expire_batch(b);
        if (b.active && b.next >= b.count && b.inflight == 0) finish_batch(b);
    }
    fill_batches();
}

// ---- depth sweep (game thread) ----
// A 12x8 camera ray grid captured from one fixed pose. The laser owns up to 6
// of the 8 engine shape-test slots while depth is active; depth itself never
// holds more than 2. A frame is discarded (and its handles drained) if the
// player moves, the game pauses, or the link drops mid-capture.
void start_depth(const Pose& p, int ped) {
    float fov = g_cfg.depth_fov_deg;
    if (!std::isfinite(fov) || fov <= 10.f || fov >= 170.f) fov = 70.f;
    float rmin = g_cfg.depth_range_min;
    float rmax = g_cfg.depth_range_max;
    if (!std::isfinite(rmin) || !std::isfinite(rmax) || !(0.f < rmin && rmin < rmax))
        { rmin = 0.2f; rmax = 12.f; }
    if (rmax > 12.f) rmax = 12.f;
    if (rmin < 0.2f) rmin = 0.2f;
    if (!(rmin < rmax)) { rmin = 0.2f; rmax = 12.f; }
    const float forward = std::isfinite(g_cfg.depth_forward_m) ? g_cfg.depth_forward_m : 0.20f;
    const float up = std::isfinite(g_cfg.depth_up_m) ? g_cfg.depth_up_m : 1.0f;
    g_depth_timeout_s = (std::isfinite(g_cfg.depth_timeout_s) && g_cfg.depth_timeout_s > 0.f)
                        ? g_cfg.depth_timeout_s : kDepthSweepTimeoutSec;

    g_depth_t0 = now_ms() / 1000.0;
    g_depth_px = p.game_x;
    g_depth_py = p.game_y;
    g_depth_pz = p.base_z;
    g_depth_yaw = p.game_yaw;
    g_depth_fwd_x = std::cos(p.game_yaw);
    g_depth_fwd_y = std::sin(p.game_yaw);
    g_depth_ox = p.game_x + g_depth_fwd_x * forward;
    g_depth_oy = p.game_y + g_depth_fwd_y * forward;
    g_depth_oz = p.base_z + up;
    g_depth_fx = kDepthWidth / (2.f * std::tan(fov * kPi / 360.f));
    g_depth_fy = g_depth_fx;
    g_depth_cx = (kDepthWidth - 1.f) * 0.5f;
    g_depth_cy = (kDepthHeight - 1.f) * 0.5f;
    g_depth_range_min = rmin;
    g_depth_range_max = rmax;

    const float right_x = g_depth_fwd_y;
    const float right_y = -g_depth_fwd_x;
    for (int v = 0; v < kDepthHeight; ++v) {
        for (int u = 0; u < kDepthWidth; ++u) {
            const int i = v * kDepthWidth + u;
            const float cam_x = (u - g_depth_cx) / g_depth_fx;
            const float cam_y = (v - g_depth_cy) / g_depth_fy;
            g_depth_ray[i][0] = right_x * cam_x + g_depth_fwd_x;
            g_depth_ray[i][1] = right_y * cam_x + g_depth_fwd_y;
            g_depth_ray[i][2] = -cam_y;
            g_depth_pending[i] = {0, 0};
            g_depth_state[i] = kBeamPending;
            g_depth_m[i] = NAN;
        }
    }
    g_depth_next = 0;
    g_depth_inflight = 0;
    g_depth_aborting = 0;
    g_depth_slow_frames = 0;
    g_depth_ped = ped;
    g_depth_started = 1;
}

void mark_depth_invalid(int i) {
    g_depth_state[i] = kBeamInvalid;
    g_depth_m[i] = NAN;
}

bool emit_depth(int i) {
    const float* r = g_depth_ray[i];
    const int handle = shv::START_SHAPE_TEST_RAY(
        g_depth_ox, g_depth_oy, g_depth_oz,
        g_depth_ox + r[0] * g_depth_range_max,
        g_depth_oy + r[1] * g_depth_range_max,
        g_depth_oz + r[2] * g_depth_range_max,
        g_collision_flags, g_depth_ped, collision_trace_options());
    if (handle != 0) {
        g_depth_pending[i].handle = handle;
        g_depth_state[i] = kBeamInFlight;
        ++g_depth_inflight;
        return true;
    }
    if (++g_depth_pending[i].attempt >= kDepthMaxHandleAttempts) mark_depth_invalid(i);
    return false;
}

void abort_depth(const char* reason) {
    if (!g_depth_started || g_depth_aborting) return;
    g_depth_aborting = 1;
    g_depth_abort_ms = now_ms();
    g_depth_next = kDepthPixels;
    for (int i = 0; i < kDepthPixels; ++i) {
        if (g_depth_state[i] == kBeamPending) mark_depth_invalid(i);
    }
    logf("depth_abort", "reason=%s inflight=%d", reason, g_depth_inflight);
}

// Drain in-flight depth handles without publishing a partial frame.
void drain_depth() {
    const uint64_t now = now_ms();
    for (int i = 0; i < kDepthPixels; ++i) {
        if (g_depth_state[i] != kBeamInFlight) continue;
        BOOL hit = FALSE;
        shv::Vec3 end{}, norm{};
        int ent = 0;
        const int r = shv::GET_SHAPE_TEST_RESULT(g_depth_pending[i].handle, &hit, &end, &norm, &ent);
        if (r == 1) continue;
        --g_depth_inflight;
        g_depth_state[i] = kBeamDone;
    }
    if (g_depth_inflight == 0 || now - g_depth_abort_ms > (uint64_t)(kDepthDrainTimeoutSec * 1000.f)) {
        if (g_depth_inflight != 0)
            logf("depth_drain_timeout", "leaked=%d", g_depth_inflight);
        g_depth_inflight = 0;
        g_depth_started = 0;
        g_depth_aborting = 0;
    }
}

// Returns true when a complete depth frame was published this call.
bool step_depth() {
    if (!g_depth_started) return false;
    if (g_depth_aborting) {
        drain_depth();
        return false;
    }

    const uint64_t now = now_ms();
    const bool timed_out = now / 1000.0 - g_depth_t0 > g_depth_timeout_s;
    for (int i = 0; i < kDepthPixels; ++i) {
        if (g_depth_state[i] != kBeamInFlight) continue;
        BOOL hit = FALSE;
        shv::Vec3 end{}, norm{};
        int ent = 0;
        const int r = shv::GET_SHAPE_TEST_RESULT(g_depth_pending[i].handle, &hit, &end, &norm, &ent);
        if (r == 1) continue;
        --g_depth_inflight;
        g_depth_state[i] = kBeamDone;
        if (r == 2 && hit) {
            const float depth = (end.x - g_depth_ox) * g_depth_fwd_x
                              + (end.y - g_depth_oy) * g_depth_fwd_y;
            if (std::isfinite(depth) && depth >= g_depth_range_min && depth <= g_depth_range_max)
                g_depth_m[i] = depth;   // else over/under range: null like a miss
        } else if (r == 2) {
            g_depth_m[i] = NAN;         // completed miss clears no depth pixel
        } else if (!timed_out && ++g_depth_pending[i].attempt < kDepthMaxHandleAttempts) {
            g_depth_state[i] = kBeamPending;
            if (i < g_depth_next) g_depth_next = i;
        } else {
            mark_depth_invalid(i);
        }
    }

    if (timed_out) {
        abort_depth("timeout");
        return false;
    }

    while (g_depth_inflight < kDepthMaxInFlight
           && scan_inflight_total() + g_depth_inflight < kScanMaxInFlight
           && g_depth_next < kDepthPixels) {
        const int i = g_depth_next;
        if (g_depth_state[i] != kBeamPending) { ++g_depth_next; continue; }
        if (emit_depth(i)) ++g_depth_next;
        else if (g_depth_state[i] == kBeamInvalid) ++g_depth_next;
        else break;
    }

    if (g_depth_next >= kDepthPixels && g_depth_inflight == 0) {
        g_depth_started = 0;
        const float span = std::fmin(g_depth_timeout_s,
                                     (float)(now_ms() / 1000.0 - g_depth_t0));
        int valid = 0, invalid = 0;
        for (int i = 0; i < kDepthPixels; ++i) {
            if (std::isfinite(g_depth_m[i])) ++valid;
            if (g_depth_state[i] == kBeamInvalid) ++invalid;
        }
        logf("depth_frame", "pixels=%d valid=%d invalid=%d span_ms=%.0f",
             kDepthPixels, valid, invalid, span * 1000.f);
        publish_depth(g_depth_t0, span, g_depth_fx, g_depth_fy,
                      g_depth_cx, g_depth_cy,
                      g_depth_range_min, g_depth_range_max, g_depth_m);
        return true;
    }
    return false;
}

// ---- command application ----
constexpr uint64_t kNavigationCameraHoldMs = 300;
float g_target_world_yaw = 0.f;
int g_controlled_ped = 0;
uint64_t g_last_task_ms = 0;
uint64_t g_last_navigation_motion_ms = 0;
bool g_camera_level_confirmed = false;
int g_navigation_camera = 0;

void level_gameplay_camera() {
    if (!g_cfg.level_camera_on_motion) return;
    const bool starting = g_navigation_camera == 0;
    if (starting && !shv::IS_GAMEPLAY_CAM_RENDERING()) return;

    // Follow the gameplay camera's position, yaw and zoom while holding the horizon level.
    const shv::Vec3 position = shv::GET_GAMEPLAY_CAM_COORD();
    const float yaw = shv::GET_GAMEPLAY_CAM_ROT(2).z;
    const float fov = shv::GET_GAMEPLAY_CAM_FOV();
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)
        || !std::isfinite(yaw) || !(fov > 0.f && fov < 180.f)) return;

    if (starting) {
        g_navigation_camera = shv::CREATE_CAM("DEFAULT_SCRIPTED_CAMERA", TRUE);
        if (g_navigation_camera == 0) return;
        logf("navigation_camera_start", "pitch_deg=%.2f", shv::GET_FINAL_RENDERED_CAM_ROT(2).x);
    }
    shv::SET_CAM_COORD(g_navigation_camera, position);
    shv::SET_CAM_ROT(g_navigation_camera, 0.f, 0.f, yaw, 2);
    shv::SET_CAM_FOV(g_navigation_camera, fov);
    if (starting) shv::RENDER_SCRIPT_CAMS(TRUE);
    if (!starting && !g_camera_level_confirmed) {
        const float pitch = shv::GET_FINAL_RENDERED_CAM_ROT(2).x;
        if (std::fabs(pitch) <= 1.f) {
            g_camera_level_confirmed = true;
            logf("navigation_camera_level", "pitch_deg=%.2f", pitch);
        }
    }
}

void release_navigation_camera() {
    logf("navigation_camera_end", "pitch_deg=%.2f leveled=%d",
         shv::GET_FINAL_RENDERED_CAM_ROT(2).x, g_camera_level_confirmed);
    shv::RENDER_SCRIPT_CAMS(FALSE);
    shv::DESTROY_CAM(g_navigation_camera);
    g_navigation_camera = 0;
    g_camera_level_confirmed = false;
}

struct RenderedCamera {
    uint64_t ms;
    float x, y, z;
    float pitch, roll, yaw;
    float fov, near_clip, far_clip;
};

constexpr int kCameraHistory = 12;
RenderedCamera g_rendered_cameras[kCameraHistory]{};
int g_camera_next = 0;
volatile LONG g_gpu_camera_active = 0;

void gpu_depth_tick(uint64_t ms, bool ready) {
    if (!ready || shv::GET_FOLLOW_PED_CAM_VIEW_MODE() != 4) {
        InterlockedExchange(&g_gpu_camera_active, 0);
        for (auto& camera : g_rendered_cameras) camera.ms = 0;
        return;
    }
    InterlockedExchange(&g_gpu_camera_active, 1);
    using ReadDepth = BOOL (*)(gpu_depth::Frame*, uint32_t, uint64_t);
    static ReadDepth read_depth = nullptr;
    if (!read_depth) {
        const auto addon = GetModuleHandleA("GtaRobonixDepth.addon64");
        if (!addon) return;
        read_depth = reinterpret_cast<ReadDepth>(GetProcAddress(addon, "GtaRobonixReadDepth"));
        if (!read_depth) return;
    }

    const auto position = shv::GET_FINAL_RENDERED_CAM_COORD();
    const auto rotation = shv::GET_FINAL_RENDERED_CAM_ROT(2);
    const auto pose = to_ros_pose(position, {}, rotation.z);
    constexpr float radians = kPi / 180.f;
    const float fov = shv::GET_FINAL_RENDERED_CAM_FOV();
    const float near_clip = shv::GET_FINAL_RENDERED_CAM_NEAR_CLIP();
    const float far_clip = shv::GET_FINAL_RENDERED_CAM_FAR_CLIP();
    const auto anchor_yaw = (90.f + g_cfg.anchor_heading_deg) * radians;
    g_rendered_cameras[g_camera_next] = {
        ms, pose.ros_x, pose.ros_y, pose.ros_z, rotation.x * radians, rotation.y * radians,
        std::remainder(rotation.z * radians - anchor_yaw, 2.f * kPi), fov, near_clip, far_clip};
    g_camera_next = (g_camera_next + 1) % kCameraHistory;

    static gpu_depth::Frame frame{};
    if (!read_depth(&frame, sizeof(frame), frame.capture_ms)) return;
    if (frame.capture_ms > ms || ms > frame.capture_ms + 150) return;
    const RenderedCamera* camera = nullptr;
    for (const auto& sample : g_rendered_cameras) {
        if (sample.ms && sample.ms <= frame.capture_ms
            && (!camera || sample.ms > camera->ms)) camera = &sample;
    }
    if (!camera || frame.capture_ms - camera->ms > 50
        || !std::isfinite(camera->x) || !std::isfinite(camera->y) || !std::isfinite(camera->z)
        || !std::isfinite(camera->pitch) || !std::isfinite(camera->roll) || !std::isfinite(camera->yaw)
        || !(camera->fov > 5.f && camera->fov < 150.f)
        || !(camera->near_clip > 0.f && camera->far_clip > camera->near_clip
             && std::isfinite(camera->far_clip))) return;

    constexpr float range_min = 0.2f, range_max = 12.f;
    const float half_tan = std::tan(camera->fov * radians / 2.f);
    const float fy = gpu_depth::kHeight / (2.f * half_tan);
    const float fx = gpu_depth::kWidth * frame.source_height / (2.f * half_tan * frame.source_width);
    static char buf[kMaxLine];
    int off = std::snprintf(buf, sizeof(buf),
        "{\"v\":%d,\"type\":\"depth\",\"session\":\"%s\",\"seq\":%llu,\"t_game\":%.3f,"
        "\"capture_span_s\":0,\"width\":%u,\"height\":%u,"
        "\"fx\":%.6f,\"fy\":%.6f,\"cx\":%.3f,\"cy\":%.3f,\"range_min\":%.3f,\"range_max\":%.3f,"
        "\"rendered_camera\":[%.5f,%.5f,%.5f,%.7f,%.7f,%.7f],\"depth_mm_le_base64\":\"",
        kProtoVersion, g_session, static_cast<unsigned long long>(++g_depth_seq), frame.capture_ms / 1000.,
        gpu_depth::kWidth, gpu_depth::kHeight, fx, fy,
        (gpu_depth::kWidth - 1.f) / 2.f, (gpu_depth::kHeight - 1.f) / 2.f, range_min, range_max,
        camera->x, camera->y, camera->z, camera->pitch, camera->roll, camera->yaw);
    constexpr size_t byte_count = gpu_depth::kPixels * sizeof(uint16_t);
    constexpr size_t encoded_size = 4 * ((byte_count + 2) / 3);
    if (off < 0 || static_cast<size_t>(off) + encoded_size + 4 >= sizeof(buf)) return;

    static uint16_t depth_mm[gpu_depth::kPixels];
    unsigned valid = 0;
    const float near_plane = camera->near_clip, far_plane = camera->far_clip;
    const float clip_ratio = near_plane / far_plane;
    for (uint32_t i = 0; i < gpu_depth::kPixels; ++i) {
        const float raw = frame.pixels[i];
        const float d = g_cfg.gpu_depth_reversed ? raw : 1.f - raw;
        const float metres = near_plane / (d * (1.f - clip_ratio) + clip_ratio);
        if (d > 0.f && d <= 1.f && metres >= range_min && metres <= range_max) {
            depth_mm[i] = static_cast<uint16_t>(std::lround(metres * 1000.f));
            ++valid;
        } else depth_mm[i] = 0;
    }
    if (!valid) return;
    const auto bytes = reinterpret_cast<const uint8_t*>(depth_mm);
    constexpr char base64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (size_t i = 0; i < byte_count; i += 3) {
        unsigned word = bytes[i] << 16;
        if (i + 1 < byte_count) word |= bytes[i + 1] << 8;
        if (i + 2 < byte_count) word |= bytes[i + 2];
        buf[off++] = base64[word >> 18];
        buf[off++] = base64[(word >> 12) & 63];
        buf[off++] = i + 1 < byte_count ? base64[(word >> 6) & 63] : '=';
        buf[off++] = i + 2 < byte_count ? base64[word & 63] : '=';
    }
    buf[off++] = '"';
    buf[off++] = '}';
    buf[off++] = '\n';
    EnterCriticalSection(&g_cs);
    std::memcpy(g_shared.out_depth, buf, off);
    g_shared.out_depth_len = off;
    g_shared.depth_dirty = true;
    LeaveCriticalSection(&g_cs);

    static uint64_t last_log_ms = 0;
    if (ms - last_log_ms >= 1000) {
        last_log_ms = ms;
        logf("gpu_depth", "pixels=%u valid=%u age_ms=%llu pose_age_ms=%llu fov=%.3f near=%.4f far=%.2f center_mm=%u",
             gpu_depth::kPixels, valid, static_cast<unsigned long long>(ms - frame.capture_ms),
             static_cast<unsigned long long>(frame.capture_ms - camera->ms), camera->fov, near_plane, far_plane,
             static_cast<unsigned>(depth_mm[gpu_depth::kPixels / 2 + gpu_depth::kWidth / 2]));
    }
}

void release_input(const char* why) {
    if (g_controlled_ped != 0 && shv::DOES_ENTITY_EXIST(g_controlled_ped)) {
        shv::CLEAR_PED_TASKS_IMMEDIATELY(g_controlled_ped);
        shv::SET_PED_DESIRED_MOVE_BLEND_RATIO(g_controlled_ped, 0.f);
    }
    if (g_controlled_ped != 0) logf("release_input", "%s", why);
    g_controlled_ped = 0;
    g_last_task_ms = 0;
}

void script_main_impl(HMODULE module) {
    // Script Hook can fire plugin_loaded twice for one process. A second loop
    // would rebuild the config and spawn a competing net thread, which the
    // bridge rejects as busy and which flaps `connected` under depth. Only the
    // first invocation owns the process; later ones return immediately.
    if (InterlockedCompareExchange(&g_init_owner, 1, 0) != 0) {
        logf("plugin_duplicate_init", "pid=%u ignored", (unsigned)GetCurrentProcessId());
        return;
    }
    // The socket worker lives for the game process. Pin the module before
    // starting it so a loader reload cannot unmap code still on that thread.
    HMODULE pinned_module = nullptr;
    if (!GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN,
                            reinterpret_cast<LPCSTR>(&g_cfg), &pinned_module)) return;
    InitializeCriticalSection(&g_cs);
    GetModuleFileNameA(module, g_module_dir, MAX_PATH);
    char* slash = std::strrchr(g_module_dir, '\\');
    if (slash) *slash = 0;

    std::snprintf(g_session, sizeof(g_session), "%08x%04x",
                  (unsigned)GetTickCount64(), (unsigned)GetCurrentProcessId());
    load_config();
    g_shared.requested_collision_flags = g_collision_flags = g_cfg.collision_flags;
    log_init();
    logf("collision_config", "flags=%d", g_collision_flags);
    logf("config", "host=%s port=%d scan=%d scan_height_m=%.3f depth=%d level_camera_on_motion=%d",
         g_cfg.host, g_cfg.port, g_cfg.scan_enabled, g_cfg.scan_height_m,
         g_cfg.depth_enabled, g_cfg.level_camera_on_motion);
    logf("plugin_loaded", "session start pid=%u", (unsigned)GetCurrentProcessId());
    int ver = hook_get_game_version();
    logf("game_version", "eGameVersion=%d", ver);

    // Start the socket thread; it retries until the Linux bridge exists.
    g_running = 1;
    HANDLE worker = CreateThread(nullptr, 0, net_thread_proc, nullptr, 0, nullptr);
    if (worker) CloseHandle(worker);
    else logf("net_error", "CreateThread failed");

    uint64_t last_state_ms = 0;
    uint64_t last_tick_log_ms = 0;
    uint64_t last_tick_ms = 0;
    uint64_t ticks = 0;
    bool was_ready = false;
    GroundReference ground;

    for (;;) {
        hook_script_wait(0);
        ++ticks;
        const uint64_t ms = now_ms();
        const bool tick_interrupted = last_tick_ms != 0 && ms - last_tick_ms > 300;
        last_tick_ms = ms;

        int player = shv::PLAYER_ID();
        int ped = shv::PLAYER_PED_ID();

        bool ready = false;
        const char* reason = "unknown";
        if (tick_interrupted) reason = "tick_interrupted";
        else if (shv::NETWORK_IS_SESSION_ACTIVE()) reason = "network_session";
        else if (shv::IS_PAUSE_MENU_ACTIVE()) reason = "paused";
        else if (shv::IS_CUTSCENE_ACTIVE()) reason = "cutscene";
        else if (g_controlled_ped != 0 && g_controlled_ped != ped) reason = "player_changed";
        else if (ped == 0 || !shv::DOES_ENTITY_EXIST(ped)) reason = "no_ped";
        else if (shv::IS_ENTITY_DEAD(ped)) reason = "dead";
        else if (!shv::IS_PLAYER_PLAYING(player)) reason = "not_playing";
        else if (!shv::IS_PLAYER_CONTROL_ON(player)) reason = "no_control";
        else if (shv::IS_PED_IN_ANY_VEHICLE(ped, FALSE)) reason = "in_vehicle";
        else if (!shv::IS_PED_ON_FOOT(ped)) reason = "not_on_foot";
        else if (shv::IS_PED_RAGDOLL(ped)) reason = "ragdoll";
        else { ready = true; reason = "ok"; }

        shv::Vec3 pos{};
        shv::Vec3 fwd{};
        float heading = 0.f, speed = 0.f;
        if (ped != 0) {
            pos = shv::GET_ENTITY_COORDS(ped, TRUE);
            fwd = shv::GET_ENTITY_FORWARD_VECTOR(ped);
            heading = shv::GET_ENTITY_HEADING(ped);
            speed = shv::GET_ENTITY_SPEED(ped);
        }
        Pose p = to_ros_pose(pos, fwd, heading);
        if (g_cfg.ground_relative) {
            if (ready) {
                float road_z = 0.f;
                const bool found = shv::GET_GROUND_Z_FOR_3D_COORD(pos.x, pos.y, pos.z + 0.1f, &road_z);
                const bool measured = ground.update(ped, pos.z, found, road_z);
                if (!was_ready || ms - last_tick_log_ms > 5000)
                    logf("ground", "source=%s entity_z=%.3f base_z=%.3f offset=%.3f",
                         measured ? "native" : (ground.calibrated ? "cached" : "entity"),
                         pos.z, pos.z - ground.offset, ground.offset);
            }
            if (ground.ped == ped) {
                p.base_z = pos.z - ground.offset;
                p.ros_z = p.base_z - g_cfg.origin_z;
            }
        }
        if (ready && !was_ready) {
            logf("player_ready", "position=(%.4f,%.4f,%.4f) yaw=%.5f", p.game_x, p.game_y, p.game_z, p.game_yaw);
        }
        was_ready = ready;

        // Snapshot the inbound command.
        bool have_cmd = false, stop_req = true;
        double lin = 0, ang = 0;
        uint32_t ttl = 500, seq = 0;
        uint64_t recv_ms = 0;
        int requested_collision_flags;
        EnterCriticalSection(&g_cs);
        if (!ready) g_shared.have_cmd = false;
        have_cmd = g_shared.have_cmd;
        stop_req = g_shared.stop_req;
        lin = g_shared.cmd_lin; ang = g_shared.cmd_ang;
        ttl = g_shared.cmd_ttl_ms; seq = g_shared.cmd_seq; recv_ms = g_shared.cmd_recv_ms;
        requested_collision_flags = g_shared.requested_collision_flags;
        LeaveCriticalSection(&g_cs);

        if (requested_collision_flags != g_collision_flags && !scan_active() && !g_depth_started) {
            g_collision_flags = requested_collision_flags;
            logf("collision_config", "flags=%d", g_collision_flags);
        }
        const bool collision_config_pending = requested_collision_flags != g_collision_flags;

        const bool fresh = have_cmd && !stop_req && (now_ms() - recv_ms <= ttl);

        float dt = shv::GET_FRAME_TIME();
        if (!(dt > 0.f) || dt > 0.1f) dt = 0.05f;

        if (ready && fresh && (lin != 0.0 || ang != 0.0)) {
            g_last_navigation_motion_ms = ms;
            level_gameplay_camera();
            const float v = std::fmax(0.f, std::fmin(static_cast<float>(lin), g_cfg.max_walk_mps));
            if (g_controlled_ped == 0) {
                g_controlled_ped = ped;
                g_target_world_yaw = p.game_yaw;
                logf("apply_cmd", "seq=%u lin=%.3f ang=%.3f", seq, lin, ang);
            }
            g_target_world_yaw = std::remainder(g_target_world_yaw + static_cast<float>(ang) * dt, 2.f * kPi);
            if (g_last_task_ms == 0 || ms - g_last_task_ms >= 100) {
                g_last_task_ms = ms;
                const float dx = std::cos(g_target_world_yaw);
                const float dy = std::sin(g_target_world_yaw);
                const float gta_heading = shv::GET_HEADING_FROM_VECTOR_2D(dx, dy);
                if (v > 0.05f) {
                    const float ahead = g_cfg.lookahead_m + v * dt;
                    shv::TASK_GO_STRAIGHT_TO_COORD(ped, pos.x + dx * ahead, pos.y + dy * ahead, pos.z,
                                                   v, 300, gta_heading, 0.15f);
                    shv::SET_PED_DESIRED_MOVE_BLEND_RATIO(ped, 1.f);
                } else {
                    shv::SET_PED_DESIRED_MOVE_BLEND_RATIO(ped, 0.f);
                    shv::TASK_ACHIEVE_HEADING(ped, gta_heading, 300);
                }
            }
        } else {
            if (g_controlled_ped != 0) {
                const char* why = !ready ? reason : (!fresh ? "stale_or_stop" : "zero");
                release_input(why);
            }
            if (g_navigation_camera != 0) {
                // Nav2 can briefly send zero between walking and its final rotation.
                // Keep the view stable across that gap while stopping the ped immediately.
                if (ready && fresh && ms - g_last_navigation_motion_ms < kNavigationCameraHoldMs)
                    level_gameplay_camera();
                else
                    release_navigation_camera();
            }
        }

        // Emit state at configured rate.
        int period = g_cfg.emit_state_hz > 0 ? 1000 / g_cfg.emit_state_hz : 50;
        if (ms - last_state_ms >= (uint64_t)period) {
            last_state_ms = ms;
            publish_state(p, ready, ready ? "ok" : reason,
                          speed > 0.05f, speed);
        }

        // Six-layer scan: horizontal A/B batches every 200 ms, 24-beam
        // auxiliary halves round-robin over the five pitch layers. Horizontal
        // always owns the shape-test slots first; aux runs on the remainder.
        if (g_cfg.scan_enabled && ready) {
            if (!collision_config_pending) {
                if (!g_batches[0].active && ms >= g_next_horiz_ms) {
                    begin_batch(g_batches[0], p, true, 0, g_next_horiz_phase, ped);
                    g_next_horiz_phase ^= 1;
                    g_next_horiz_ms = ms + (uint64_t)(kScanBatchPeriodSec * 1000.f);
                }
                if (!g_batches[1].active && !g_depth_started && ms >= g_next_aux_ms) {
                    const int n = g_aux_counter++;
                    const int ring = 1 + (n / 2) % kAuxLayerCount;
                    begin_batch(g_batches[1], p, false, ring, n % 2, ped);
                    g_next_aux_ms = ms + (uint64_t)(kScanBatchPeriodSec * 1000.f);
                }
            }
            if (scan_active()) step_scan_batches();
        } else {
            for (int k = 0; k < 2; ++k) {
                g_batches[k].active = false;
                g_batches[k].inflight = 0;
            }
        }

        // Per-second lidar throughput and validity.
        static uint64_t last_scan_stat_ms = 0;
        if (last_scan_stat_ms == 0) last_scan_stat_ms = ms;
        if (ms - last_scan_stat_ms >= 1000) {
            logf("lidar_stats", "h_msgs=%llu h_rays=%llu aux_msgs=%llu aux_rays=%llu "
                 "hits=%llu miss=%llu invalid=%llu",
                 (unsigned long long)g_stat_h_msgs, (unsigned long long)g_stat_h_rays,
                 (unsigned long long)g_stat_a_msgs, (unsigned long long)g_stat_a_rays,
                 (unsigned long long)g_stat_hits, (unsigned long long)g_stat_misses,
                 (unsigned long long)g_stat_invalid);
            g_stat_h_msgs = g_stat_a_msgs = g_stat_h_rays = g_stat_a_rays = 0;
            g_stat_hits = g_stat_misses = g_stat_invalid = 0;
            last_scan_stat_ms = ms;
        }

        if (g_cfg.depth_enabled && g_cfg.gpu_depth) {
            gpu_depth_tick(ms, ready && g_shared.connected);
        }
        // The legacy sweep shares shape-test slots with the laser.
        if (g_cfg.depth_enabled && !g_cfg.gpu_depth && ready && g_shared.connected) {
            float hz = g_cfg.depth_hz;
            if (!std::isfinite(hz) || hz <= 0.f) hz = 0.5f;
            if (hz > 2.f) hz = 2.f;
            uint64_t dperiod = (uint64_t)(1000.f / hz);
            if (dperiod < 500) dperiod = 500;
            if (!collision_config_pending && !g_depth_started && ms - g_last_depth_ms >= dperiod) {
                start_depth(p, ped);
                g_last_depth_ms = ms;
            }
        }
        if (g_depth_started) {
            if (dt > 0.05f) ++g_depth_slow_frames;
            else g_depth_slow_frames = 0;
            const char* why = nullptr;
            if (!g_cfg.depth_enabled) why = "disabled";
            else if (!ready) why = reason;
            else if (!g_shared.connected) why = "link_down";
            else if (collision_config_pending) why = "collision_config";
            else if (ped != g_depth_ped) why = "player_changed";
            else if (g_depth_slow_frames >= 3) why = "slow_frame";
            else if (g_batches[0].active && ms / 1000.0 - g_batches[0].t0 > 0.50) why = "laser_backlog";
            else if (std::fabs(p.game_x - g_depth_px) > kDepthMotionM
                     || std::fabs(p.game_y - g_depth_py) > kDepthMotionM
                     || std::fabs(p.base_z - g_depth_pz) > kDepthMotionM
                     || std::fabs(std::remainder(p.game_yaw - g_depth_yaw, 2.f * kPi)) > kDepthMotionRad)
                why = "motion";
            if (why) abort_depth(why);
            step_depth();
        }

        // Heartbeat log every 5s.
        if (ms - last_tick_log_ms > 5000) {
            last_tick_log_ms = ms;
            logf("tick", "ticks=%llu ready=%d reason=%s pos=(%.2f,%.2f) yaw=%.2f",
                 (unsigned long long)ticks, ready ? 1 : 0, reason, p.ros_x, p.ros_y, p.ros_yaw);
        }
    }
}

HMODULE g_hmodule = nullptr;

extern "C" __declspec(dllexport) BOOL GtaRobonixCameraActive() {
    return InterlockedCompareExchange(&g_gpu_camera_active, 0, 0) != 0;
}

void ScriptMain() {
    script_main_impl(g_hmodule);
}

} // namespace

// The loader loads ScriptHookV.dll before our asi, so registration is valid
// here. Keep DllMain minimal: register the script thread only.
extern "C" BOOL WINAPI DllMain(HMODULE module, DWORD reason, LPVOID reserved) {
    if (reason == DLL_PROCESS_ATTACH) {
        DisableThreadLibraryCalls(module);
        g_hmodule = module;
        hook_script_register(module, ScriptMain);
    } else if (reason == DLL_PROCESS_DETACH && reserved == nullptr) {
        InterlockedExchange(&g_running, 0);
        hook_script_unregister(module);
    }
    return TRUE;
}
