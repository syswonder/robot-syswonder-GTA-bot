# GTA V Legacy × Robonix

`robonix.robot.syswonder.gta_bot` 将 GTA V Legacy 剧情角色接入 Robonix，提供步行控制、里程计、模拟激光雷达和游戏窗口 RGB 图像。室外配置还提供 GPU 深度、模拟 RTK 和滚动地图。运动默认关闭，录制无需启用运动。

这是非官方社区项目，仅用于离线剧情模式。仓库不包含游戏、Steam、Script Hook V 或 ReShade 的安装包。请准备自己的 GTA V Legacy 副本和匹配版本的依赖。当前清单沿用各本地包未授予开源许可的状态。

## 配置依赖

- 使用已加载的 ROS 2 环境，或将 `GTA_ROS_SETUP` 指向对应的 `setup.bash`。Debian 系列系统也可通过已安装的 ROS 工作区包发现环境。
- 安装检查和部署脚本从 Steam 库发现游戏。可用 `GAME_DIR` 指定含 `GTA5.exe` 的安装目录，或用 `STEAM_APPS` 指定 Steam 应用库。构建时提供 `SDK` 和可执行的 `zig`（也可用 `ZIG` 指定），首次部署还需提供 `SHV_BIN`。
- 室外服务需要 `GTA_SERVICES_DIR` 下有 `service-local-mapping-rbnx`、`service-navigation-rbnx` 和 `service-campus-nav-rbnx` 三个工作副本。也可将它们放入仓库忽略的 `services/`。用 `./scripts/gta-outdoor up` 启动，脚本会在用户状态目录生成运行清单和示例路网副本。用 `GTA_MAP_DIR` 选择已有路网目录。
- 多显卡设备可通过 `GTA_RENDER_NODE` 指定可读写的 DRM 渲染节点。

## 选择部署

| 部署清单 | ROS_DOMAIN_ID | 用途 |
| --- | --- | --- |
| [根清单](robonix_manifest.yaml) | 72 | 社区目录入口，游戏桥、RGB、地图服务和基于实时扫描的 Nav2 短程导航 |
| [室外清单](outdoor/robonix_manifest.yaml) | 73 | 室外导航，启动前配置 `GTA_SERVICES_DIR` |

两个部署共用游戏桥端口 55900，请一次只运行一个。Linux 主机需要 Robonix CLI、uv、ROS 2 Lyrical、Fast DDS 和对应的 Nav2 容器环境。游戏端使用 Steam、Proton 和本仓库的 ASI 插件。请先按[项目说明](PROJECT_OVERVIEW.md)核对安装路径、插件和图形设备。RGB 采集另需 Xvnc、tmux、xauth、xwininfo、xprop 和 ImageMagick 的 `import`。

从仓库根目录启动社区配置。准备好游戏和后台显示依赖后，可以让 Robonix 同时请求 Steam 启动 GTA。请先正常退出其他显示器上运行的 Steam。

```bash
GTA_LAUNCH_GAME=1 rbnx boot -f robonix_manifest.yaml --no-update-check
```

保持这个终端运行。另开终端用 `./scripts/gta-offscreen status` 查看窗口，必要时运行 `./scripts/gta-viewer`，在游戏中选择故事模式。Robonix 服务进入 ACTIVE 时，Steam 可能还在加载。相机开始出帧后，仍需等待剧情角色可控才能导航。

若已启动游戏或只需要机器人服务，省略开关即可。

```bash
rbnx boot -f robonix_manifest.yaml --no-update-check
```

室外配置使用 `./scripts/gta-outdoor up`，也支持上述开关。若要分开启动游戏，在另一终端执行以下命令。

```bash
./scripts/gta-offscreen launch
./scripts/gta-offscreen status
```

Robonix 停止时保留独立的游戏和 Steam 进程。通过游戏菜单退出游戏后，根清单使用 `rbnx shutdown -f robonix_manifest.yaml`，室外清单使用 `./scripts/gta-outdoor down`。仅运行桥的模拟后端不会生成游戏图像。

根清单下，Nav2 用实时雷达构建跟随角色的 24×24 米全局代价地图和 3×3 米局部代价地图。目标需在当前窗口内。地图服务提供 `map → gta_odom` 变换，`/gta/map` 默认发布的 8×6 米房间只用于模拟验证。长距离街区导航请使用室外清单。

在游戏和其他 GTA 部署均已退出时，可运行 `./scripts/gta-e2e run` 验证模拟导航。脚本启动模拟后端和根清单，检查四个组件，向 Nav2 发送目标并校验终点误差。

## 用 rbnx-api-monitor 录制 RGB

需要带有 `tools/record_gta_rgb.py` 的 Monitor 工作副本、rosbag2 和 MCAP 存储插件。将 `RBNX_API_MONITOR_DIR` 设为 Monitor 仓库根目录。加上 `--video` 需要 rosbag2_py、NumPy 和带 mp4v 编码器的 OpenCV。

```bash
# 根清单
ROS_DOMAIN_ID=72 ./scripts/gta-record-rgb --duration 60 --video

# 室外配置，默认域为 73
./scripts/gta-record-rgb --duration 60 --video
```

省略 `--duration` 可用 Ctrl-C 结束。Monitor 将原始 MCAP 写入 `records/gta/<时间戳>/topics/`，可选预览写入同级 `rgb.mp4`。用 `--run <新目录>` 自定义路径。命令行独立控制此录制，Monitor 网页的 API 录制开关不控制相机。

`gta_rgb` 在有订阅者时校验独立显示器 `:52` 上的游戏窗口和进程，按约 5 Hz 发布 `/gta/camera/rgb`，消息为 `sensor_msgs/msg/Image`、`rgb8`、`gta_game_view`，等比缩小至最多 640×400。图像包含游戏界面，与 GPU 深度没有逐帧同步或像素标定。满尺寸原始数据约 230 MB/分钟。MP4 按固定 5 fps 播放，分析实际时序请使用 MCAP 的图像时间戳。

录制为空时先确认游戏窗口可见、ROS 域一致，并在加载 ROS 环境后运行 `ROS_DOMAIN_ID=73 ros2 topic hz /gta/camera/rgb`（根清单改用 72）。只有发布者注册成功时也可能尚未出帧。
