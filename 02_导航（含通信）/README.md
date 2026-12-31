# 当前入口：固定 / 动态云台，实时建图与自主探索

新测试步骤见 [实时建图与自主探索测试](docs/实时建图与自主探索测试-20261121.md)，安装数据填写方式见 [雷达安装测量表](docs/雷达安装测量表-20261121.md)。
动态云台（雷达随云台转动）与航点导航说明见 [动态云台与航点导航](docs/动态云台与航点导航-20261214.md)。

```bash
bash scripts/run_live_exploration.sh build
bash scripts/run_live_exploration.sh mapping rviz:=true
```

`mapping` 不打开底盘 USB。自动探索使用 `navigation PORT`。2026-12-20 已按用户确认填写并启用 `local/live_mounting.yaml`：本车雷达只随云台 yaw 轴转动（`fixed_gimbal: false`、`gimbal.lidar_follows_pitch: false`），`yaw_pivot_m: [0,0,0]`、`lidar_translation_m: [-0.032,0.139,0.382]`、`lidar_rotation_rpy_rad: [-0.7853981634,0,0]`，`configured/gimbal.configured` 已置 true。编码器零位是上电锚点，上电时应保持云台朝正前方。

动态模式（`fixed_gimbal: false`）下，本车雷达只随云台 yaw 轴转动（`gimbal.lidar_follows_pitch: false`，pitch 时雷达不动）；同时保留 `lidar_follows_pitch: true` 的 yaw+pitch 兼容模式。`gimbal_tf_bridge` 发布关节 TF，`lio_frames` 用关节角计算动态外参，`motion_gate` 和底盘通信节点要求云台状态与所用关节反馈有效。Yaw-only 时底盘通信节点以 `require_pitch_joint:=false` 只要求 yaw 有效位+`CALIBRATED`，这与 yaw+pitch 模式不同。

航点功能：`/waypoint_manager/record_waypoint` 记录当前位姿到 CSV，`/waypoint_manager/start_waypoint_through` 通过 Nav2 `NavigateThroughPoses` 连续执行；RViz 中可用 `waypoint_editor` 的 Waypoint Editor 面板编辑/启动 CSV 航点（服务 `/start_waypoint_editor_through`）。终点接近由 `goal_approach_controller` 做差速朝向贴合，不横移。

高速导航配置：启动时传 `nav_profile:=high_speed` 切换到 MPPI + SmacPlanner2D 配置（默认线速度 0.30 m/s、角速度 0.50 rad/s，可用 `max_linear_speed:=` / `max_angular_speed:=` 调整）；默认 `standard` 配置保持不变。

旧 `measured_mounting.yaml` 的水平安装、20 cm 高度已不适用，已撤销其确认状态。

2026-12-20 为导航新增了云台 C 板的真实 yaw 编码器反馈（`05_云台` 中 `chassis_link`/`gimbal` 改动，`NAV_JOINT_CALIBRATED=1`），**本轮到实车实测导航前必须重新编译并烧录云台板固件**，输出仍为 `_flash/Gimbal_USB_CAN1.elf/.hex`。底盘 C 板未改动。固件归属：云台在 `05_云台/`，底盘在 `04_底盘电控（含通信）/chassis_driver/basic_framework/`。

## PolarBear 实车静态地图导航（`pb_real_nav`，无 `motion_gate`）

2026-12-31 在小电脑上实车验证的 `pb_real_nav` 配置已整理进仓库，家目录原文件保持不变：

| 家目录文件 | 仓库位置 |
| --- | --- |
| `~/pb_nav_start.sh` | `scripts/pb_nav_start.sh` |
| `~/pb_real_nav.launch.py` | `scripts/pb_real_nav.launch.py` |
| `~/pb_real_nav2.yaml` | `local/pb_real_nav2.yaml` |
| `~/pb_real_nav.rviz` | `local/pb_real_nav.rviz` |
| `~/pb_relocalize.sh` | `scripts/pb_relocalize.sh` |
| `~/auto_relocalize.py` | `scripts/auto_relocalize.py` |
| `~/nav_stop.sh` | `scripts/nav_stop.sh` |

```bash
# 在 02_导航（含通信） 下执行；启动后 5 s 打开 RViz，15 s 后自动重定位
bash scripts/pb_nav_start.sh
bash scripts/nav_stop.sh
```

- 启动脚本通过 `scripts/local_env.sh` 定位仓库和 `~/.cache/rm_sentry_nav` 运行缓存，不再写死家目录里的脚本路径。
- 静态地图固定为 `local/maps/20261229_192928`，安装参数为 `local/live_mounting.yaml`，Nav2/地形参数读取 `local/pb_real_nav2.yaml`（MPPI `Omni`、`CostCritic.cost_weight: 18.0`、`min_obstacle_intensity: 0.12`、`decayTime: 3.0`、`clearDyObs: false`）。
- 底盘通信默认 `max_linear_speed: 1.0`、`max_angular_speed: 2.8`、`sp_proxy_enabled: False`；`enabled` 初始为 `false`，需要显式调用根命名空间服务 `/set_enabled` 使能，并在结束时调用 `/set_enabled`（`data: false`）关闭使能。
- 2026-12-31 实车验证：仓库入口的自动重定位得到 `score=0.506 / inliers=73.3%`（`(0.513, 0.353, 243.0°)`），与地图墙体对齐；短距离 `NavigateToPose` 目标实测 `SUCCEEDED`，导航路径约 `0.59 m`，地图位移 `0.609 m`（里程计位移 `0.605 m`），终点误差 `0.013 m`，期间底盘 `feedback_status=75`、`fault_mask=0`、`stop_recovery_count=0`。注意 `goal_checker.xy_goal_tolerance=0.20 m`，控制器在剩余约 `0.17 m` 时即判定到达并撤掉指令，车体随后靠惯性滑行；终点精度受速度与地面摩擦影响，需要精确停位时应收紧该容差。
- 自动重定位结果写入 `/tmp/auto_relocalize.log`，对齐叠加图写入 `/tmp/auto_relocalize_verify.png`。
- 此入口会直接启动雷达、Nav2 和底盘通信节点，**不要与 `scripts/run_live_exploration.sh navigation ...` 同时运行**（都会占用 Mid-360 与云台/底盘串口）。
