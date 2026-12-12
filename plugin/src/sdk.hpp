// Script Hook V import declarations, bound to the official DLL's MSVC-mangled
// export names via the SDK import library (see build.sh). Linking the .lib makes
// GtaRobonix.asi a real dependent of ScriptHookV.dll, so the asi loader's load
// order guarantee applies: ScriptHookV.dll is present before we run.
#pragma once

#include <windows.h>
#include <cstdint>
#include <cstring>

extern "C" __declspec(dllimport) void hook_script_wait(DWORD)
    __asm__("?scriptWait@@YAXK@Z");
extern "C" __declspec(dllimport) void hook_script_register(HMODULE, void (*)())
    __asm__("?scriptRegister@@YAXPEAUHINSTANCE__@@P6AXXZ@Z");
extern "C" __declspec(dllimport) void hook_script_unregister(HMODULE)
    __asm__("?scriptUnregister@@YAXPEAUHINSTANCE__@@@Z");
extern "C" __declspec(dllimport) void hook_native_init(UINT64)
    __asm__("?nativeInit@@YAX_K@Z");
extern "C" __declspec(dllimport) void hook_native_push64(UINT64)
    __asm__("?nativePush64@@YAX_K@Z");
extern "C" __declspec(dllimport) PUINT64 hook_native_call()
    __asm__("?nativeCall@@YAPEA_KXZ");
extern "C" __declspec(dllimport) int hook_get_game_version()
    __asm__("?getGameVersion@@YA?AW4eGameVersion@@XZ");
extern "C" __declspec(dllimport) int hook_world_get_all_peds(int* entities, int capacity)
    __asm__("?worldGetAllPeds@@YAHPEAHH@Z");

namespace shv {

struct Vec3 {
    alignas(8) float x;
    alignas(8) float y;
    alignas(8) float z;
};
static_assert(sizeof(Vec3) == 24, "Script Hook V stores vector components in 8-byte slots");

template <typename T>
static inline void push(T v) {
    UINT64 u = 0;
    static_assert(sizeof(T) <= sizeof(UINT64), "arg too large");
    std::memcpy(&u, &v, sizeof(T));
    hook_native_push64(u);
}

template <typename R, typename... A>
static inline R invoke(UINT64 hash, A... args) {
    hook_native_init(hash);
    (push(args), ...);
    R result;
    std::memcpy(&result, hook_native_call(), sizeof(result));
    return result;
}

template <typename... A>
static inline void invoke_void(UINT64 hash, A... args) {
    hook_native_init(hash);
    (push(args), ...);
    (void)hook_native_call();
}

// ---- natives (hashes from Script Hook V SDK, stable across builds) ----
static inline int   PLAYER_ID()                 { return invoke<int>(0x4F8644AF03D0E0D6); }
static inline int   PLAYER_PED_ID()             { return invoke<int>(0xD80958FC74E988A6); }
static inline BOOL  IS_PLAYER_PLAYING(int p)    { return invoke<BOOL>(0x5E9564D8246B909A, p); }
static inline BOOL  IS_PLAYER_CONTROL_ON(int p) { return invoke<BOOL>(0x49C32D60007AFA47, p); }
static inline BOOL  DOES_ENTITY_EXIST(int e)    { return invoke<BOOL>(0x7239B21A38F536BA, e); }
static inline BOOL  IS_ENTITY_DEAD(int e)       { return invoke<BOOL>(0x5F9532F3B5CC2551, e, FALSE); }
static inline BOOL  IS_PAUSE_MENU_ACTIVE()      { return invoke<BOOL>(0xB0034A223497FFCB); }
static inline BOOL  IS_CUTSCENE_ACTIVE()        { return invoke<BOOL>(0x991251AFC3981F84); }
static inline BOOL  NETWORK_IS_SESSION_ACTIVE() { return invoke<BOOL>(0xD83C2B94E7508980); }
static inline BOOL  IS_PED_IN_ANY_VEHICLE(int p, BOOL atGetIn) { return invoke<BOOL>(0x997ABD671D25CA0B, p, atGetIn); }
static inline BOOL  IS_PED_ON_FOOT(int p)       { return invoke<BOOL>(0x01FEE67DB37F59B2, p); }
static inline BOOL  IS_PED_RAGDOLL(int p)       { return invoke<BOOL>(0x47E4E977581C5B55, p); }
static inline BOOL  IS_PED_HUMAN(int p)         { return invoke<BOOL>(0xB980061DA992779D, p); }
static inline BOOL  HAS_ENTITY_CLEAR_LOS_TO_ENTITY(int from, int to, int flags) {
    return invoke<BOOL>(0xFCDFF7B72D23A1AC, from, to, flags);
}
static inline BOOL  IS_PED_STOPPED(int p)       { return invoke<BOOL>(0x530944F6F4B8A214, p); }
static inline int   GET_GAME_TIMER()            { return invoke<int>(0x9CD27B0045628463); }
static inline float GET_FRAME_TIME()            { return invoke<float>(0x15C40837039FFAF7); }
static inline Vec3  GET_ENTITY_COORDS(int e, BOOL alive) { return invoke<Vec3>(0x3FEF770D40960D5A, e, alive); }
static inline BOOL GET_GROUND_Z_FOR_3D_COORD(float x, float y, float z, float* ground) {
    return invoke<BOOL>(0xC906A7DAB05C8D2B, x, y, z, ground, FALSE, FALSE);
}
static inline float GET_ENTITY_HEADING(int e)   { return invoke<float>(0xE83D4F9BA2A38914, e); }
static inline Vec3  GET_ENTITY_FORWARD_VECTOR(int e) { return invoke<Vec3>(0x0A794A5A57F8DF91, e); }
static inline float GET_ENTITY_SPEED(int e)     { return invoke<float>(0xD5037BA82E12416F, e); }
static inline BOOL  IS_GAMEPLAY_CAM_RENDERING() { return invoke<BOOL>(0x39B5D1B10383F0C8); }
static inline Vec3  GET_GAMEPLAY_CAM_COORD() { return invoke<Vec3>(0x14D6F5678D8F1B37); }
static inline Vec3  GET_GAMEPLAY_CAM_ROT(int order) { return invoke<Vec3>(0x837765A25378F0BB, order); }
static inline float GET_GAMEPLAY_CAM_FOV() { return invoke<float>(0x65019750A0324133); }
static inline int GET_FOLLOW_PED_CAM_VIEW_MODE() { return invoke<int>(0x8D4D46230B2C353A); }
static inline Vec3 GET_FINAL_RENDERED_CAM_COORD() { return invoke<Vec3>(0xA200EB1EE790F448); }
static inline Vec3  GET_FINAL_RENDERED_CAM_ROT(int order) { return invoke<Vec3>(0x5B4E4C817FCC2DFB, order); }
static inline float GET_FINAL_RENDERED_CAM_FOV() { return invoke<float>(0x80EC114669DAEFF4); }
static inline float GET_FINAL_RENDERED_CAM_NEAR_CLIP() { return invoke<float>(0xD0082607100D7193); }
static inline float GET_FINAL_RENDERED_CAM_FAR_CLIP() { return invoke<float>(0xDFC8CBC606FDB0FC); }
static inline int CREATE_CAM(const char* name, BOOL active) {
    return invoke<int>(0xC3981DCE61D9E13F, name, active);
}
static inline void SET_CAM_COORD(int cam, const Vec3& pos) {
    invoke_void(0x4D41783FB745E42E, cam, pos.x, pos.y, pos.z);
}
static inline void SET_CAM_ROT(int cam, float pitch, float roll, float yaw, int order) {
    invoke_void(0x85973643155D0B07, cam, pitch, roll, yaw, order);
}
static inline void SET_CAM_FOV(int cam, float fov) { invoke_void(0xB13C14F66A00D047, cam, fov); }
static inline void RENDER_SCRIPT_CAMS(BOOL enable) {
    // End the script view before destroying its camera. An eased return can
    // render an intermediate follow view while GTA restores first person.
    invoke_void(0x07E5B515DB0636FC, enable, enable, enable ? 150 : 0, FALSE, FALSE, 0);
}
static inline void DESTROY_CAM(int cam) { invoke_void(0x865908C81A2C22E9, cam, FALSE); }
static inline float GET_HEADING_FROM_VECTOR_2D(float x, float y) {
    return invoke<float>(0x2FFB6B224F4B2926, x, y);
}

static inline void TASK_GO_STRAIGHT_TO_COORD(int ped, float x, float y, float z,
        float speed, int timeout, float heading, float slide) {
    invoke_void(0xD76B57B44F1E6F8B, ped, x, y, z, speed, timeout, heading, slide);
}
static inline void TASK_ACHIEVE_HEADING(int ped, float heading, int timeout) {
    invoke_void(0x93B93A37987F1F3D, ped, heading, timeout);
}
static inline void CLEAR_PED_TASKS_IMMEDIATELY(int ped) {
    invoke_void(0xAAA34F8A7CB32098, ped);
}
static inline void SET_PED_DESIRED_MOVE_BLEND_RATIO(int ped, float ratio) {
    invoke_void(0x1E982AC8716912C5, ped, ratio);
}

// Async shape-test ray. Returns a handle; resolve with GET_SHAPE_TEST_RESULT on
// a later tick. Result: 0 invalid, 1 pending, 2 complete.
static inline int START_SHAPE_TEST_RAY(float x1, float y1, float z1,
        float x2, float y2, float z2, int flags, int ignoreEntity, int p8) {
    return invoke<int>(0x377906D8A31E5586, x1, y1, z1, x2, y2, z2, flags, ignoreEntity, p8);
}
static inline int GET_SHAPE_TEST_RESULT(int handle, BOOL* hit, Vec3* end,
        Vec3* normal, int* entityHit) {
    return invoke<int>(0x3D87450E15D98694, handle, hit, end, normal, entityHit);
}

} // namespace shv
