# 当前入口：固定 / 动态云台，实时建图与自主探索

新测试步骤见 [实时建图与自主探索测试](docs/实时建图与自主探索测试-20261121.md)，安装数据填写方式见 [雷达安装测量表](docs/雷达安装测量表-20261121.md)。
动态云台（雷达随云台转动）与航点导航说明见 [动态云台与航点导航](docs/动态云台与航点导航-20261214.md)。路线驱动的右侧盲区云台扫描见 [导航路线盲区云台扫描](docs/导航路线盲区云台扫描-20270101.md)。
看板逐点发送 `NavigateToPose` 与动态避障接线见 [看板逐点导航与动态避障](docs/看板逐点导航与动态避障-20270101.md)。

```bash
bash scripts/run_live_exploration.sh build
bash scripts/run_live_exploration.sh mapping rviz:=true
```

`mapping` 不打开底盘 USB。自动探索使用 `navigation PORT`。2026-12-20 已按用户确认填写并启用 `local/live_mounting.yaml`：本车雷达只随云台 yaw 轴转动（`fixed_gimbal: false`、`gimbal.lidar_follows_pitch: false`），`yaw_pivot_m: [0,0,0]`、`lidar_translation_m: [-0.032,0.139,0.382]`、`lidar_rotation_rpy_rad: [-0.7853981634,0,0]`，`configured/gimbal.configured` 已置 true。编码器零位是上电锚点，上电时应保持云台朝正前方。

动态模式（`fixed_gimbal: false`）下，本车雷达只随云台 yaw 轴转动（`gimbal.lidar_follows_pitch: false`，pitch 时雷达不动）；同时保留 `lidar_follows_pitch: true` 的 yaw+pitch 兼容模式。`gimbal_tf_bridge` 发布关节 TF，`lio_frames` 用关节角计算动态外参，`motion_gate` 和底盘通信节点要求云台状态与所用关节反馈有效。Yaw-only 时底盘通信节点以 `require_pitch_joint:=false` 只要求 yaw 有效位+`CALIBRATED`，这与 yaw+pitch 模式不同。

旧的探索/航点入口：`/waypoint_manager/record_waypoint` 记录当前位姿到 CSV，`/waypoint_manager/start_waypoint_through` 通过 Nav2 `NavigateThroughPoses` 连续执行；RViz 中可用 `waypoint_editor` 的 Waypoint Editor 面板编辑/启动 CSV 航点（服务 `/start_waypoint_editor_through`）。终点接近由 `goal_approach_controller` 做差速朝向贴合，不横移。**这不是下面 `pb_real_nav` 看板的路线执行方式**：看板现在逐点发送单目标，不再一次提交整条 `NavigateThroughPoses`。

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
- 底盘通信默认 `max_linear_speed: 1.0`、`max_angular_speed: 2.8`、`sp_proxy_enabled: True`（只发布 SP 虚拟串口，不代表自动驾驶/云台被接管）；`enabled` 初始为 `false`，需要显式调用节点服务 `/set_enabled` 使能，并在结束时调用 `/set_enabled`（`data: false`）关闭使能。`/chassis_comm` 是诊断里的节点全名，不是服务命名空间；可用 `ros2 service list | grep -E '/(set_enabled|chassis_comm)'` 核对。
- 2026-12-31 实车验证：仓库入口的自动重定位得到 `score=0.506 / inliers=73.3%`（`(0.513, 0.353, 243.0°)`），与地图墙体对齐；短距离 `NavigateToPose` 目标实测 `SUCCEEDED`，导航路径约 `0.59 m`，地图位移 `0.609 m`（里程计位移 `0.605 m`），终点误差 `0.013 m`，期间底盘 `feedback_status=75`、`fault_mask=0`、`stop_recovery_count=0`。注意 `goal_checker.xy_goal_tolerance=0.20 m`，控制器在剩余约 `0.17 m` 时即判定到达并撤掉指令，车体随后靠惯性滑行；终点精度受速度与地面摩擦影响，需要精确停位时应收紧该容差。
- 自动重定位结果写入 `/tmp/auto_relocalize.log`，对齐叠加图写入 `/tmp/auto_relocalize_verify.png`。
- 2027-01-01 定位防漂移加固：`auto_relocalize.py` 不再只看软得分，而是对最强 8 个候选按“近墙内点率 - 平均距离 + 占据一致率 - 未知区域”重新细化排序；`quality < 0.30`、`inliers < 40%`、`mean > 0.45 m`、`occupied < 20%` 或与不同位姿次优解的 `quality margin < 0.02` 时只保存叠加图并打印 `REJECTED_INITIALPOSE`，不发布 `/initialpose`。`small_gicp_relocalization` 现在先等待有效初值才运行，并把 `max_dist_sq` 收紧到 `0.25`、迭代上限提到 30；每次更新检查对应率（≥50%）、15 cm 内点率（≥35%）、最近邻中位误差（≤0.195 m）和单步变化（≤0.40 m、≤5°），不满足就保留上次有效 `map→odom`，日志打印 `GICP ACCEPTED/REJECTED` 的具体指标。原地实车验证：自动定位得到 `(0.413, 0.103, 222.3°)`、`quality=0.524 / inliers=53.7% / mean=0.370 m / margin=0.051`，首次 GICP 修正 `0.323 m / 1.20°` 后进入稳定状态，连续日志为 `corr=99.9% / near15≈98.7% / median≈0.076 m`，后续步长仅约 `0.001–0.003 m / ≤0.05°`，连续 6 s 无拒绝；静止采样 `map→base_footprint` 约在 `x=0.413–0.424 m, y=0.062–0.069 m, yaw=222.3–222.6°` 内小幅抖动。
- 此入口会直接启动雷达、Nav2 和底盘通信节点，**不要与 `scripts/run_live_exploration.sh navigation ...` 同时运行**（都会占用 Mid-360 与云台/底盘串口）。

### 手动选点让 Nav2 规划并执行（单目标）

适用于上面的 `pb_real_nav` 静态地图导航。操作员手动在 RViz 地图上选目标位置和朝向；全局路径由 Nav2 规划器生成，控制器跟随，行为树会在目标进行中按当前代价地图持续重规划，不运行默认的倒车恢复。看板默认只读，不能在页面上点目标；请使用 RViz 的 **Nav2 Goal** 工具，或通过代码向 `navigate_to_pose` 动作发送目标。若要预先选好几个点、再一键逐点执行，请看下面的[看板内手动选点（逐点导航）](#看板内手动选点逐点导航)。

1. 在 `02_导航（含通信）` 目录启动 `bash scripts/pb_nav_start.sh`，等待自动重定位完成；确认 RViz 中地图、当前位姿和 TF 正常，场地无人无物、遥控急停可用。
2. 确认底盘 READY/STOP 握手和云台状态正常后，单独执行使能；返回 `success: true` 才会接受新的速度指令：

   ```bash
   ros2 service call /set_enabled std_srvs/srv/SetBool "{data: true}"
   ```

3. 在 RViz 工具栏选择 **Nav2 Goal**，在地图中点击目标位置，按住并拖动箭头设定目标朝向，松开后等待规划。绿色 `/plan` 出现后车辆会执行；独立看板可同时观察位姿、轨迹和代价地图。
4. 到达目标后 Nav2 自动停止。正常结束或需要立即停住时先关闭底盘使能，再按需停止导航：

   ```bash
   ros2 service call /set_enabled std_srvs/srv/SetBool "{data: false}"
   bash scripts/nav_stop.sh
   ```

注意：

- 仓库的 `local/pb_real_nav.rviz` 原来使用 `rviz_default_plugins/SetGoal` 发布 `/goal_pose`，但本启动的 Nav2 没有节点订阅该话题；该工具不能可靠触发导航。现已改为 `nav2_rviz_plugins/GoalTool`（发送 `navigate_to_pose` 动作），并加入 `Navigation 2` 面板。ROS 2 侧需安装 `ros2-<发行版>-nav2-rviz-plugins`（apt 包名通常为 `ros-humble-nav2-rviz-plugins` 或 `ros-jazzy-nav2-rviz-plugins`）；若工具栏看不到 `Nav2 Goal`，先确认该包已 source。
- 单目标导航每次只接受一个目标；重新选点会替换当前目标。`pb_real_nav` 没有启动旧的 `waypoint_editor`；如果要先在手动航点路线上点好几个点，用下面看板的 `--allow-goals`：看板为每个点逐次发送单目标 `NavigateToPose`，当前点成功后才发下一个。不要同时用 RViz 单目标工具和看板争抢同一个导航动作。
- 本入口没有 `motion_gate`，依赖底盘通信的握手、看门狗和命令超时保护；软件禁能不是硬件急停，实验中必须保留独立急停手段。首次测试建议低速、空旷场地，并有人看护。

## 独立实时导航看板（`nav_dashboard`）

不依赖 RViz/Foxglove 的独立 2D 俯视实时看板，用于在机器人自己的桌面上直接看到“机器人正在怎么走、代价和路径是什么”。**默认完全只读**：只订阅 `/map`、全局/局部代价地图、`/plan`、`/navigate_to_pose/_action/status` 和 TF，不创建任何发布者，不发送目标、速度或 `/set_enabled`，也不启动/停止导航，因此可与 `pb_nav_start.sh` 同时运行，无需改导航配置。

![独立导航看板 DEMO 合成预览（非实车证据）](docs/nav_dashboard_demo.png)

```bash
# 以下命令均在 02_导航（含通信） 目录下执行

# 终端 1：照常启动实车静态地图导航（含自动重定位 + RViz，RViz 可以关掉）
bash scripts/pb_nav_start.sh

# 终端 2：机器人桌面会话的终端中打开独立看板（与终端 1 同一用户）
bash scripts/nav_dashboard.sh

# 可选：换窗口尺寸或全屏；按 Q / Esc 退出
bash scripts/nav_dashboard.sh --geometry 1600x900 --fullscreen

# 可选：显式开启“地图点选 + 多航点逐点发送”（写入 opt-in，见下文）
bash scripts/nav_dashboard.sh --allow-goals

# 动作名默认 /navigate_to_pose，状态话题默认 /navigate_to_pose/_action/status；
# 只有实际动作名/状态话题不同才需要同时覆盖这两个参数。
bash scripts/nav_dashboard.sh --allow-goals \
  --goal-action /navigate_to_pose \
  --action-status-topic /navigate_to_pose/_action/status

# 可选：显式写明真实 ROS 模式。不加也默认是真实 ROS 模式；
# `--ros` 与 `--demo` 只能二选一。
bash scripts/nav_dashboard.sh --ros --allow-goals
```

### 看板内手动选点（逐点导航）

加 `--allow-goals` 才开启手动航点编辑；不加时看板仍然只读，点击地图不会选点。写入模式只多做两件事：在地图上维护本地手动航点列表，以及在明确确认后创建**单点** `NavigateToPose` 动作客户端，依次发送每个目标。

![看板内手动航点 DEMO 预览（5 个航点，非实车证据）](docs/nav_dashboard_manual_route_demo.png)

- **仍然不创建话题发布者，不调用 `/set_enabled`，不发送速度，不启动/停止导航**。看板不替你使能底盘；真实执行前仍要按上面的单目标章节启动导航、等待自动重定位、确认位姿和场地安全，再单独使能底盘。
- **逐点发送且失败即停**：每个点使用单目标动作 `/navigate_to_pose`，收到明确的 `SUCCEEDED` 后才提交下一个；`REJECTED`、`ABORTED`、未知结果、发送/响应异常或取消都会终止剩余航点，**不自动重试当前点、不跳过下一点、不盲退**。状态消息会显示第几点、失败原因及已到达进度。
- **取消与急停不同**。点击“取消任务”会阻止后续点发送，并在当前动作被受理后向 Nav2 请求取消；它不保证车辆立即停住。需要立即停车时优先按硬件急停和上面的底盘禁能流程处理。底盘禁能前不要指望关看板会停车。
- **发送前会检查**：静态地图已就绪、动作服务器已就绪、位姿新鲜、路线非空、展开后的目标数不超过 50、没有本看板任务在忙；真实模式还检查没有其他正在执行的 `NavigateToPose` 单目标（避免与 RViz 抢动作）。忙碌、任务发送中或等待位姿时按钮锁定/状态会明确提示原因。
- **路线展开**：相邻手动点默认加密到约 `0.9 m`（`DEFAULT_WAYPOINT_SPACING_M`，相邻手动点最多 50 个，加密后也受 50 点上限约束）；中间目标朝向沿下一段路线，最终点朝向保持发送时的当前车体 yaw。超过目标上限会拒绝发送并提示。

操作步骤：

1. 按上面启动 `pb_nav_start.sh` 并等待自动重定位完成，确认地图、当前位姿正常、场地无人无物且硬件急停可用。
2. 需要实车执行时，确认底盘握手机制正常后**单独**调用 `/set_enabled`（`data: true`）；看板不做这一步。
3. 启动 `bash scripts/nav_dashboard.sh --allow-goals`。真实模式看板底部会显示“写入已开启”；若是 `--demo --allow-goals` 则明确显示“DEMO 写入预览”，只模拟界面，不会连接 ROS 或驱动车辆。
4. 在静态地图内**左键单击**加航点；可连续点多个点（最多 50 个，相邻点至少 0.15 m）。航点用粉色编号圆点和连线显示，编号旁的小箭头指向下一航点；最后一点的朝向沿用当前车体 yaw。点在地图外、等待 `/map` 或没有新鲜 TF 时不会加入，并会在下方状态行提示原因。
5. 用“撤销上一步”、右键或 `Ctrl+Z` 撤回最后一个航点，用“清空航点”清空整条路线。确认路线方向和避障间距后，点击 **“发送 N 个航点”**，在确认框中核实展开后的目标数量/终点、**终点朝向保持当前 yaw**、“底盘已另行使能、场地清空、急停可用”。看板按约 0.9 m 目标间距逐点发送，不会自动重置使能、发速度或盲退。
6. 发送后任务处于提交/执行/取消中时路线锁定，不能继续加点；状态行显示 DEMO 模拟或真实 Nav2 反馈，包括第几点、当前点进度及失败原因。完成后路线仍留在画面上供复盘，可清空后重新规划。

**动态障碍与行为树**：`scripts/pb_real_nav.launch.py` 显式把 `/bt_navigator` 的 `default_nav_to_pose_bt_xml` 指向本仓库 `src/rm_live_nav/config/navigate.xml`：`ComputePathToPose` 以 1 Hz 按当前代价地图重规划，再交 `FollowPath`，没有默认树的 `BackUp`/恢复动作。`local/pb_real_nav2.yaml` 的局部/全局代价地图插件仍包含 `static_layer`、`intensity_voxel_layer`、`inflation_layer`；`/terrain_map`、`/terrain_map_ext` 的实时障碍、膨胀和清除由地形/代价地图链负责。静态地图只是墙体先验，不能把动态障碍写死进地图。**旧的 `--through-action` 仅作兼容参数映射到单点动作名，执行语义始终是逐点，不再是整路线 `NavigateThroughPoses`。** 若动态障碍堵死所有可行路线或控制器中止，逐点任务以失败结束并等待人工处理，不自动倒车。

**真实 ROS 链路说明（重要）**：本次改动已在离线单元测试（含假 ROS ActionClient 逐点/失败/取消状态机）和 DEMO 看板做了验证；真实 `NavigateToPose` 动作链路、取消与新行为树的动态避障效果**尚未在本次实车/ROS 环境验证**，不能拿 DEMO 画面当实车运行证据。启动前先确认 `ros2 action list | grep navigate_to_pose` 可用、`ros2 param get /bt_navigator default_nav_to_pose_bt_xml` 指向仓库的 `navigate.xml`，再按 [看板逐点导航与动态避障](docs/看板逐点导航与动态避障-20270101.md) 的步骤用空场地、低速、有人看护调试。动作服务器未就绪时看板会禁用发送并给出提示，不会退回发布 `/goal_pose`。

看板显示内容（与 `local/pb_real_nav2.yaml` 默认话题一致）：

- **静态地图** `/map`（OccupancyGrid，latched `transient_local`）：浅灰空闲、深色墙体/障碍、深蓝未知；自动适配地图边界。
- **全局代价地图** `/global_costmap/costmap`（琥珀色）与**局部代价地图** `/local_costmap/costmap`（绯红色）。局部代价在 `odom` 系，看板用 TF `map←odom` 变换后叠加，不按地图原点硬画。
- **全局路径** `/plan`（亮绿），**目标点**（黄色准星圈）。
- **实际位置与轨迹**：TF `map←base_footprint` 的机器人三角（带航向）和青色历史轨迹。轨迹会跳过重定位/回放造成的位姿跳变；点击右上角 **“清除行动轨迹”** 或按 `C` 可清空累计轨迹并保留当前位姿。该按钮只初始化看板上的轨迹显示，不调用 ROS 服务、不重置机器人定位、不影响 Nav2 目标或底盘使能。
- **状态栏**：位姿 X/Y/YAW、线速度、角速度、距目标距离、路径长度/点数/更新次数、各图层数据新鲜度、`NavigateToPose` 动作状态（执行中/已到达/已中止等）。数据过期时对应数值显示 `—`，不会把旧数据显示成实时。
- 左上角徽章：真实数据且位姿+地图都在线才显示 `LIVE 实时数据`；只连上位姿但还没地图时显示 `LIVE · 等待 /map`；否则 `等待实时数据`。无地图不猜位置。

操作：滚轮或 `+`/`-` 缩放，左键拖动平移，`F` 重新适配地图，鼠标点击 **“清除行动轨迹”** 或按 `C` 清实际轨迹，`Q`/`Esc` 退出。开启 `--allow-goals` 后，左键轻点（不拖动）才是加航点；拖动仍然只平移地图。

**同一次运行的证据数据**：真实模式（非 `--demo`）自动以 10 Hz 把屏幕同一份快照写入 `local/dashboard_logs/nav_YYYYMMDD_HHMMSS.csv`，列包含墙钟时间、ROS 时间戳、X/Y/YAW、线/角速度、目标与路径长度、距目标距离、规划更新次数和动作状态。录实车展示时，同一次运行录制“车在场地中移动”的视频 + 本看板屏幕 + 该 CSV（和/或 rosbag），画面里的数值与 CSV 都来自同一时刻的 TF/地图/规划数据，而不是事后摆拍或 DEMO 数据。`--no-csv` 可关闭记录，`--csv-dir DIR` 可换导出目录。演示预览数据不写 CSV。

**仅用于界面预览的 DEMO 模式**（合成场地/路径/移动，橙色徽章明确写“DEMO 合成预览 · 非实车”，绝不能当作实车运行证据或与实车视频拼用）：

```bash
# 在 02_导航（含通信） 下；没有 ROS 的 Windows/Linux 开发机也可直接跑
python3 tools/nav_live_dashboard.py --demo
# 或经启动脚本（会先 source 导航环境）
bash scripts/nav_dashboard.sh --demo

# DEMO 手动航点写入预览（只模拟点选、发送、取消，不向 ROS 发任何指令）
python3 tools/nav_live_dashboard.py --demo --allow-goals
```

常见问题：

- 报 `缺少图形/数组依赖` 或 `No module named tkinter`：`sudo apt install python3-tk python3-numpy`。请在小电脑的 Ubuntu 桌面终端运行；纯 SSH 无 `DISPLAY` 时 Tk 无法开窗。
- 看板一直“等待实时数据”：确认 `pb_nav_start.sh` 或 `pb_real_nav.launch.py` 已启动、TF 在更新，并且看板与导航节点的 `ROS_DOMAIN_ID` 一致。看板不会替你启动导航；自动重定位仍由 `pb_nav_start.sh` 的 15 s 流程负责（`/tmp/auto_relocalize.log`、`/tmp/auto_relocalize_verify.png`）。
- 话题名不同（例如改了 `pb_real_nav2.yaml` 或跑了别的 launch）：`--map-topic`、`--global-costmap-topic`、`--local-costmap-topic`、`--plan-topic`、`--action-status-topic`、`--fixed-frame`、`--base-frame` 可按实际配置覆盖。
- `--allow-goals` 后“发送 N 个航点”一直灰色或提示动作服务器未就绪：先确认 `pb_real_nav` 已启动并暴露 `/navigate_to_pose`（或 `--goal-action` 指定的单点动作名）；还要求 `/map` 和新鲜 TF `map←base_footprint`，并在没有执行中的 `NavigateToPose` 单目标时才能发送。点击不加点则检查是否处于 DEMO/写入已开启、是否在地图范围内、相邻点是否过近或任务正在执行；提示目标数超过 50 时缩小路线或减少手点。
- 离线自测：`python3 tools/test_nav_dashboard.py`（不需要 ROS/显示器，覆盖坐标变换、代价叠色、TF 变换、状态与 CSV、DEMO 数据源、手动航点模型、逐点动作状态机与假 `ActionClient` 取消/失败不续发、路线展开、启动入口与动态代价地图配置断言）。真实 ROS 话题/TF、硬件与真实动态障碍绕行仍需按上面在实车或同配置的 ROS 环境确认。
