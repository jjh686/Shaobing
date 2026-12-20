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
