# GTA V Legacy × Robonix

游戏插件读取角色位姿、生成传感器数据，并通过回环连接接收导航命令。室外部署使用[示例路网](outdoor/maps/gta_neighborhood.json)和实时滚动代价图。

## 四层导航架构

当前室外运行链路使用矢量路网和实时滚动代价图，全局路由不依赖 RTAB-Map 的静态 `/map`。

| 层级 | GTA 实现 |
| --- | --- |
| 全局地图与路由 | `service-campus-nav-rbnx` 的 WebUI 在 `127.0.0.1:8093`。地图 JSON 保存 `nodes / edges / areas / pois`。A* 沿路网规划，依次选取前瞻子目标，用 `T_campus_odom` 投影到局部里程计系，再交给 Nav2。阻塞时可临时封边并重规划。 |
| 全局定位 | 当前由 `campus_nav` 内嵌 RTK 融合维护 SE(2) 变换 `T_campus_odom`。GTA Primitive 发布 `/gta/gnss/rtk_fix` 和 `/gta/gnss/rtk_status`。用当前游戏位姿生成模拟固定解，离开可控状态或数据失效时报无定位。当前主要验证接口和变换，模拟 RTK 与里程计使用同一游戏位姿来源。 |
| 局部地图 | `service-local-mapping-rbnx` 的 WebUI 在 `127.0.0.1:8092`。融合 LiDAR、深度和 TF，在 `gta_odom` 中维护 2.5D 滚动表面与障碍代价。内部窗口 28 m，发布 24 m，分辨率 0.10 m，观测半径 12 m，衰减时间常数 2.5 s，台阶阈值 0.18 m。输出 `/robonix/local_mapping/cost_grid`、`/robonix/local_mapping/occupancy` 等话题。 |
| 局部导航与运动 | `service-navigation-rbnx` 在 `gta_odom` 中运行全局与局部两个滚动 Nav2 costmap，均使用 `LocalMapLayer` 消费上述实时代价图。它处理局部避障与到点，将 `Twist` 发到 `/gta/cmd_vel`。Primitive 检查运动使能和游戏就绪条件，再经桥下发给 ASI。 |

测绘时在 8093 开始录制，手动沿街区路线行走，在要巡检的位置添加 POI，然后停止并保存。录制的是 RTK 路径及拓扑连接。局部障碍在运行时感知。局部短目标可以直接从 8092 下发。巡检脚本按给定 POI 依次等待到点，正常结束或取消时关闭运动。

## 代码与协议入口

| 位置 | 用途 |
| --- | --- |
| [plugin/src/main.cpp](plugin/src/main.cpp)、[plugin/src/sdk.hpp](plugin/src/sdk.hpp) | 游戏线程读取角色坐标、发射碰撞射线、生成模拟深度、控制步行和导航相机。网络线程通过 JSON Lines 收发消息，游戏 native 调用留在游戏线程。 |
| [bridge/protocol.py](bridge/protocol.py)、[bridge/bridge_core.py](bridge/bridge_core.py) | TCP 回环 `127.0.0.1:55900`、握手会话、帧校验、速度/停止命令和碰撞类别配置。游戏状态回报生效掩码，网页据此确认。 |
| [gta_primitive/driver.py](gta_primitive/driver.py) | 注册 Atlas 能力，转换罗盘航向与 ROS 坐标，发布 `/gta/odom`、`/gta/scan`、`/gta/camera/depth`、`/gta/camera/camera_info`、TF、RTK。实现 `/gta/arm`、`/gta/disarm`、`/gta/motion_status`、`/gta/collision_status` 与 `/gta/collision_config`。 |
| [outdoor/nav2_params.yaml](outdoor/nav2_params.yaml)、[outdoor/navigate_to_pose.xml](outdoor/navigate_to_pose.xml) | 现用 Nav2 滚动窗口、避障、速度与行为树配置。 |
| [scripts/gta-offscreen](scripts/gta-offscreen)、[scripts/gta-viewer](scripts/gta-viewer)、[scripts/gta-viewer.c](scripts/gta-viewer.c) | 后台虚拟屏幕、Steam 游戏启动和可选 SDL Wayland 查看器。 |
| [scripts/gta-outdoor](scripts/gta-outdoor)、[scripts/gta_patrol.py](scripts/gta_patrol.py) | 启停室外栈、运动使能和 POI 巡检。 |

局部地图的传感器接收与 TF 集成在 `service-local-mapping-rbnx/src/local_mapping_rbnx/node.py`，占用与高度融合在同目录 `grid.py`，网页和 HTTP 接口在 `static/index.html` 与 `webui.py`。全局导航与局部导航源码分别在相邻的 `service-campus-nav-rbnx` 和 `service-navigation-rbnx`。

### GTA 传感器和控制约定

- 默认 `ground_relative=1` 时，插件查询角色脚下的路面高度并以此设置底盘 Z，LiDAR 从底盘上方 0.60 m 发射，量程 0.2–12 m。日志 `ground` 标明测量值、缓存偏移或未标定的角色原点。设为 `0` 可恢复以角色原点为基准的模式。RTK 仍使用角色原始坐标。
- 水平扫描每帧 48 束，四相交错覆盖 192 个方位。`emit_scan_hz` 限制水平批次启动频率，实际频率取决于游戏帧率和射线耗时。每帧的 192 格中，未采样和失效方向用 0 表示，只有完成的空回波用 `inf` 清除路径。行人补充回波按 1.875° 量化。五个倾斜层只发布命中点，−7° 层占一半辅助批次。
- GPU 深度从第一人称主相机读取 320 × 200 的世界深度图，按米发布 `32FC1`，同时提供 CameraInfo 和采集时刻的 `gta_camera_optical_frame` 变换。`depth_source=ray` 可恢复 12 × 8 射线深度模式。
- 位姿链是 `gta_odom → gta_base_link`。ROS 宿主使用 Lyrical、系统时钟和 Fast DDS。插件在可控、步行的剧情状态接受新鲜非零速度，收到显式停步、过期命令、断线或游戏不可控时释放角色控制。运动使能随就绪状态变化撤销。
- 8092 顶部可以启用或关闭运动。右侧碰撞检测卡片可以勾选并应用世界几何、物体、车辆、行人、倒地角色、植被、玻璃、拾取物。启动掩码由 INI 的十进制 `collision_flags` 设置，默认 `23`（世界、物体、车辆和行人），作用于 LiDAR 和射线深度模式，选择在当前插件会话内有效。GPU 深度来自主相机的可见几何。行人补充回波只并入 LiDAR。
- 导航脚本相机在接管运动后把画面俯仰调到水平，到点交还给 GTA。已有的一次第一人称到点录屏未观察到释放时的第三人称闪帧，镜头刚接管时仍可能短暂露出角色边缘。

## 构建与验证

游戏端只用于 GTA V Legacy 离线故事模式。设置 `SDK` 指向匹配版本的 Script Hook V SDK，使用 `./plugin/build.sh` 构建 ASI。GPU 深度组件见[部署说明](plugin/gpu_depth/README.md)。退出游戏后，先用 `./scripts/gta-stage --outdoor-update` 预览已有 GPU 部署的变更。确认版本匹配后可加 `--apply`。恢复时使用 `./scripts/gta-rollback --manifest "$STAGE_MANIFEST" --apply`，其中 `STAGE_MANIFEST` 指向对应的部署记录。

使用 `python3 bridge/selftest.py` 检查桥协议。准备好室外服务后，运行 `python3 scripts/lidar3d_check.py` 和 `python3 scripts/outdoor_perception_check.py` 验证传感器和局部地图。实机启动和录制方法见[使用说明](README.md)。


## RGB 录制验证

在故事模式下，室内、出门和街边三次测试分别采集了 71、146 和 116 帧，平均约 5 Hz。MCAP 与 MP4 帧数一致。录制时长包含话题发现时间，分析帧间隔时使用图像头时间戳。

## 障碍物排查

1. **确认启动版本和类别。** 检查 ASI SHA、插件 `session` 和 `/api/collision` 的 `flags`、`pending_flags`。用 `23` 复现默认室外模式，`17` 仅保留世界与物体，`21` 额外开启行人，或停用运动后在有可见行人的固定站位短时用 `4` 做隔离，完成后还原进入测试前的掩码。掩码在 GTA 重启后重新回到默认。
2. **区分引擎空回波与桥接问题。** 把同一时刻截图与 `scan_ring` 日志、原始 `/gta/scan` 对齐。日志出现 `pedestrian_hits>0` 后，检查对应 `LaserScan.ranges` 是否为 0.2–12 m 的有限值。若行人窗内确实可见但持续为 0，优先检查候选的距离、高度差、`IS_PED_ON_FOOT`、视线遮挡和原生碰撞标志。记录行人距离、角色坐标和朝向。
3. **区分回波与地图融合。** 在相同 ROS 时刻用 `gta_odom → gta_laser` 把有限距离投影到 XY，再按代价图的 `origin`、`resolution` 和索引检查同一位置。关注 `frames_dropped_tf`、`lidar_hits`、高度过滤、观测半径、同格自由射线更新、障碍衰减与格点稀疏，逐项定位首次不一致的地方。近束角度量化会使点的位置偏离行人中心，有必要同时查看邻格。动态行人走动时，一次聚合计数增长不足以证明持续跟踪。
4. **区分地图与 WebUI/Nav2。** 若 `/robonix/local_mapping/cost_grid` 已出现预期代价，检查 8092 显示层、显示的窗口和 Nav2 的 `LocalMapLayer`。建议的验收是可见行人产生实际回波、对应格进入代价图、切掉行人后补充回波消失、遮挡场景无误报，再记录运动中 CPU/扫描频率。录屏或日志仅保留复现所需部分。
