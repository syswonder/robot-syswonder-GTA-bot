#include <d3d11.h>
#include <reshade.hpp>
#include <cstring>

#include "frame.hpp"

namespace {
using reshade::api::effect_runtime;

constexpr char kEffect[] = "GtaRobonixDepth.fx";
constexpr char kProbeFlag[] = "GtaRobonixDepth\\probe";
constexpr char kProbeTemp[] = "GtaRobonixDepth\\frame.tmp";
constexpr char kProbeFrame[] = "GtaRobonixDepth\\frame.raw";
constexpr uint64_t kIntervalMs = 100;

effect_runtime* capture_runtime = nullptr;
ID3D11Texture2D* staging = nullptr;
bool pending = false;
bool probe = false;
gpu_depth::Frame readback{};
gpu_depth::Frame latest{};
SRWLOCK latest_lock = SRWLOCK_INIT;

void release_runtime(effect_runtime* runtime) {
    if (runtime != capture_runtime) return;
    if (staging) staging->Release();
    staging = nullptr;
    capture_runtime = nullptr;
    pending = false;
    AcquireSRWLockExclusive(&latest_lock);
    latest.capture_ms = 0;
    ReleaseSRWLockExclusive(&latest_lock);
}

void publish_readback() {
    if (TryAcquireSRWLockExclusive(&latest_lock)) {
        latest = readback;
        ReleaseSRWLockExclusive(&latest_lock);
    }
    if (!probe) return;
    HANDLE file = CreateFileA(kProbeTemp, GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS,
                              FILE_ATTRIBUTE_NORMAL, nullptr);
    if (file == INVALID_HANDLE_VALUE) return;
    DWORD written = 0;
    const BOOL ok = WriteFile(file, &readback, sizeof(readback), &written, nullptr);
    CloseHandle(file);
    if (ok && written == sizeof(readback)) MoveFileExA(kProbeTemp, kProbeFrame, MOVEFILE_REPLACE_EXISTING);
}

ID3D11Texture2D* bind_texture(reshade::api::resource_view binding, D3D11_TEXTURE2D_DESC& desc) {
    if (!binding.handle) return nullptr;
    ID3D11Resource* resource = nullptr;
    reinterpret_cast<ID3D11View*>(binding.handle)->GetResource(&resource);
    if (!resource) return nullptr;
    D3D11_RESOURCE_DIMENSION dimension{};
    resource->GetType(&dimension);
    if (dimension != D3D11_RESOURCE_DIMENSION_TEXTURE2D) {
        resource->Release();
        return nullptr;
    }
    auto texture = static_cast<ID3D11Texture2D*>(resource);
    texture->GetDesc(&desc);
    return texture;
}

void capture(effect_runtime* runtime, reshade::api::command_list* list,
             reshade::api::resource_view, reshade::api::resource_view) {
    const auto device = runtime->get_device();
    if (device->get_api() != reshade::api::device_api::d3d11) return;
    if (capture_runtime && runtime != capture_runtime) return;

    using CameraActive = BOOL (*)();
    static CameraActive camera_active = nullptr;
    if (!camera_active) {
        const HMODULE game_plugin = GetModuleHandleA("GtaRobonix.asi");
        if (!game_plugin) return;
        camera_active = reinterpret_cast<CameraActive>(GetProcAddress(game_plugin, "GtaRobonixCameraActive"));
        if (!camera_active) return;
    }

    const auto context = reinterpret_cast<ID3D11DeviceContext*>(list->get_native());
    if (pending) {
        D3D11_MAPPED_SUBRESOURCE mapped{};
        const HRESULT result = context->Map(staging, 0, D3D11_MAP_READ,
                                            D3D11_MAP_FLAG_DO_NOT_WAIT, &mapped);
        if (result == DXGI_ERROR_WAS_STILL_DRAWING) return;
        pending = false;
        if (SUCCEEDED(result)) {
            for (uint32_t row = 0; row < gpu_depth::kHeight; ++row) {
                std::memcpy(readback.pixels + row * gpu_depth::kWidth,
                            static_cast<const char*>(mapped.pData) + row * mapped.RowPitch,
                            gpu_depth::kWidth * sizeof(float));
            }
            context->Unmap(staging, 0);
            if (camera_active()) publish_readback();
        }
    }
    if (!camera_active()) return;
    const uint64_t capture_ms = GetTickCount64();
    if (capture_ms - readback.capture_ms < kIntervalMs) return;

    reshade::api::resource_view depth_view{}, output_view{};
    // Use output parameters across the MSVC ReShade / MinGW add-on boundary.
    // MSVC returns even an eight-byte struct from a virtual method via a hidden pointer.
    runtime->enumerate_texture_variables(kEffect, [&](effect_runtime* effect,
                                                       reshade::api::effect_texture_variable variable) {
        char name[48]{};
        effect->get_texture_variable_name(variable, name);
        if (!std::strcmp(name, "WorldDepth")) effect->get_texture_binding(variable, &depth_view, nullptr);
        if (!std::strcmp(name, "DepthOutput")) effect->get_texture_binding(variable, &output_view, nullptr);
    });
    if (!depth_view.handle || !output_view.handle) return;

    D3D11_TEXTURE2D_DESC depth_desc{};
    const auto depth = bind_texture(depth_view, depth_desc);
    if (!depth) return;
    depth->Release();
    uint32_t width = 0, height = 0;
    runtime->get_screenshot_width_and_height(&width, &height);
    if (width < 640 || height < 400 || depth_desc.Width != width || depth_desc.Height != height) return;
    D3D11_TEXTURE2D_DESC desc{};
    const auto output = bind_texture(output_view, desc);
    if (!output) return;
    if (!staging) {
        if (desc.Width != gpu_depth::kWidth || desc.Height != gpu_depth::kHeight
            || desc.Format != DXGI_FORMAT_R32_FLOAT || desc.SampleDesc.Count != 1) {
            output->Release();
            return;
        }
        desc.Usage = D3D11_USAGE_STAGING;
        desc.BindFlags = 0;
        desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        desc.MiscFlags = 0;
        const auto d3d_device = reinterpret_cast<ID3D11Device*>(device->get_native());
        if (FAILED(d3d_device->CreateTexture2D(&desc, nullptr, &staging))) {
            output->Release();
            return;
        }
        capture_runtime = runtime;
        probe = GetFileAttributesA(kProbeFlag) != INVALID_FILE_ATTRIBUTES;
        reshade::log::message(reshade::log::level::info, "Robonix: reading world depth at 320x200");
    }
    readback.capture_ms = capture_ms;
    readback.source_width = width;
    readback.source_height = height;
    context->CopyResource(staging, output);
    output->Release();
    pending = true;
}
}

extern "C" __declspec(dllexport) const char* NAME = "Robonix GPU Depth";
extern "C" __declspec(dllexport) const char* DESCRIPTION = "Reads the GTA V story camera's world depth.";

extern "C" __declspec(dllexport) BOOL GtaRobonixReadDepth(
        gpu_depth::Frame* out, uint32_t size, uint64_t previous_ms) {
    if (!out || size != sizeof(*out) || !TryAcquireSRWLockShared(&latest_lock)) return FALSE;
    const bool fresh = latest.capture_ms > previous_ms;
    if (fresh) *out = latest;
    ReleaseSRWLockShared(&latest_lock);
    return fresh ? TRUE : FALSE;
}

extern "C" __declspec(dllexport) bool AddonInit(HMODULE module, HMODULE reshade_module) {
    if (!reshade::register_addon(module, reshade_module)) return false;
    reshade::register_event<reshade::addon_event::reshade_finish_effects>(capture);
    reshade::register_event<reshade::addon_event::destroy_effect_runtime>(release_runtime);
    return true;
}

extern "C" __declspec(dllexport) void AddonUninit(HMODULE module, HMODULE) {
    reshade::unregister_addon(module);
}
