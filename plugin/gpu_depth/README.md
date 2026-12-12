# GTA V GPU 深度相机

后台 GTA V Legacy 剧情模式使用 ReShade 的 Generic Depth 选择 D3D11 世界深度缓冲。着色器将它按点采样缩至 320 × 200，采集器以最高 10 Hz 异步读回。ASI 关联采集时间与游戏主相机的位姿和裁剪面，将深度转换为毫米后送入原有本地桥接。Robonix 发布 `32FC1` 米制深度、相机内参和对应时间的光学坐标系。

升级时请一起更新 ASI、ADDON64、FX 和 Python 桥。前两者通过帧结构大小检查 ABI，着色器输出尺寸也必须一致。320 × 200 的毫米数据经 Base64 编码后为 170,668 个字符，桥接单行上限为 192 KiB。新版桥也接受旧的 160 × 100 帧。INI 的 `depth_hz` 仅用于射线深度，GPU 采集间隔由 `capture.cpp` 控制。

## 构建与启用

1. 获取 [ReShade 6.7.3 的 SDK 源码](https://github.com/crosire/reshade/tree/v6.7.3)和 [ReShade 6.7.3 Add-on 安装包](https://reshade.me/downloads/ReShade_Setup_6.7.3_Addon.exe)。安装包附带 ZIP，可以用 Python 的 `zipfile` 提取 `ReShade64.dll`。
2. 在项目根目录运行 `./plugin/build.sh` 和 `bash plugin/gpu_depth/build.sh "$RESHADE_SOURCE_DIR"`。
3. GTA 退出后备份游戏目录的 `GtaRobonix.asi`、`GtaRobonix.ini` 和已有的 ReShade 文件。安装新版 ASI。将 `ReShade64.dll` 作为游戏目录的 `d3d11.dll`，将这里的 `reshade.ini` 作为 `ReShade.ini`。在游戏目录的 `GtaRobonixDepth/` 放入 `plugin/build/GtaRobonixDepth.addon64`、`GtaRobonixDepth.fx` 和 `preset.ini`。
4. 游戏端 `GtaRobonix.ini` 设置 `depth_enabled=1`、`depth_source=gpu`。Outdoor manifest 中的 primitive 使用 `depth_enabled: true` 和 `depth_source: gpu`。重启后台 GTA 和室外栈，在剧情模式切到第一人称，确保画面来自用于导航的相机。
5. 用 `/gta/camera/depth` 查看 320 × 200 的 `32FC1` 帧。用 `/gta/camera/camera_info` 和 `/tf` 核对对应的时间戳与相机位姿。局部地图可在 `http://127.0.0.1:8092` 查看。

两个端的 `depth_source` 都可以设回 `ray`，恢复原有射线深度相机。若要同时移除图形采集，退出 GTA 后将新增的 `d3d11.dll`、`ReShade.ini` 和 `GtaRobonixDepth/` 移到备份目录，再恢复部署前的文件。
