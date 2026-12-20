# 底盘通信协议提案 V1

日期：2026-11-08。配套源码为本包 `protocol.h/.c`。这是一份需要 PC 与电控同时采用的新载荷定义，复用北极熊的分帧和 CRC 思路；既有北极熊、SP、Seasky 固件均不能直接接收本提案。

## 坐标和单位

只发送底盘车体系速度：x 向前、y 向左、z 向上；vx/vy 为 m/s，wz 为 rad/s，逆时针为正。上位机和电控均不自动叠加小陀螺速度。输入已经包含旋转时原样限幅发送，避免重复加 π 或被底层模式覆写。电控需完成校准后的内部单位、符号和轮速换算。

## 固定帧结构

命令和反馈均固定 34 字节。所有多字节数均小端；float 为 IEEE754 binary32，源码显式编解码，不通过 packed struct 内存直接复制。

| 帧偏移 | 长度 | 命令 0x20 | 反馈 0x21 |
| --- | --- | --- | --- |
| 0 | 1 | SOF=0x5A | 同左 |
| 1 | 1 | len=28，含 uptime 的4字节 | 同左 |
| 2 | 1 | ID=0x20 | ID=0x21 |
| 3 | 1 | 前3字节 CRC8 | 同左 |
| 4 | 4 | PC 单调运行时间 ms，允许 uint32 回绕 | 底盘 MCU 运行时间 ms |
| 8 | 1 | version=1 | 同左 |
| 9 | 1 | route=1直连、2经云台CAN | 原路由 |
| 10 | 2 | sequence | 底盘最后接受的命令 sequence |
| 12 | 2 | ttl_ms | status 位掩码 |
| 14 | 2 | flags，只有 bit0 ENABLE 可用 | fault_mask，0表示无故障 |
| 16 | 4 | 非零 session | 最后接受的 session；未ACK前可为0 |
| 20 | 4 | vx | 实测 vx |
| 24 | 4 | vy | 实测 vy |
| 28 | 4 | wz | 实测 wz |
| 32 | 2 | 前32字节 CRC16，低字节先 | 同左 |

CRC8 初值 FF，反射多项式 8C（对应原多项式31），无末尾异或；CRC16 初值 FFFF，反射多项式8408，无末尾异或。CRC16覆盖 SOF、len、ID、CRC8、uptime 和载荷。它与旧 Seasky 的 A001 CRC16 不同。

## 命令与序号

- STOP：flags=0，ttl=0，vx/vy/wz 必须全部为0。
- 速度命令：flags=1，ttl 在20～250ms；其余 flags 位必须为0。接收方按本机收包时间计时，不把两个设备的 uptime 当成同步时钟。
- session 在上位机每次连接时生成；STOP用于建立会话。尚未完成STOP或超时/安全状态丢失后，速度帧不能直接恢复运动。
- 同 session 的有效新序号满足 uint16 差值 1～32767，允许65535→0。重复、倒序速度帧不刷新TTL。
- 合法旧STOP始终取消运动，但同 session 的重复/倒序STOP不会倒退基线或解除锁；只有前向新STOP或新session STOP建立基线。
- MCU原始速度载荷硬限为 |vx|/|vy|≤20、|wz|≤100；PC正常配置更低。超过范围、非有限值、坏长度、版本或保留位均拒绝。

序号/session用于处理常见重复和重连，不是身份认证。跨 MCU 重启的历史整段消息不能仅靠主机随机 session 完全区分；实际使能必须仍由电控的本地控制权、安全状态和输入队列管理决定。

## 反馈状态

| status bit | 宏 | 含义 |
| --- | --- | --- |
| 0 | READY | 底盘本地硬件、导航模式、标定与控制权已允许 |
| 1 | ACTIVE | MCU当前实际接受速度控制 |
| 2 | ESTOP | 急停有效 |
| 3 | MEASURED | 本帧包含新鲜实际测得的速度 |
| 4 | TIMEOUT | 命令TTL已过期，需要新STOP |
| 5 | MANUAL | 本地人工控制优先 |
| 6 | ACK_VALID | 已接受过命令，可解释session/sequence |

bit7～15保留为0。READY不能由云台网关或PC代填；ACK只由底盘真正接受命令后生成。无实测速度时清MEASURED、速度填0，不能把命令回显成测量。目前旧底盘的 EstimateSpeed 未完成，因此接入初期 measured_valid 应保持false。

## 控制时序

```text
连接并清接收缓存 → STOP心跳 → 底盘真实READY与STOP ACK
                    ↓
              显式启用服务
                    ↓
           启用后收到新的 cmd_vel
                    ↓
          三轴限幅 → 有限TTL速度帧
                    ↓
     命令过期 / 急停 / 人工接管 / 反馈丢失
                    ↓
        STOP / 本地失能与零速度输出
```

PC默认不打开硬件，且未使能。发送频率50Hz，cmd_vel超时200ms，反馈超时300ms；TTL按该条 cmd_vel 的剩余有效时间递减，不因重复发送而固定续期。缺反馈、反馈 MCU uptime 停滞、故障或重新连接后，上位机禁用，重新启用后仍需新 cmd_vel。ACK必须落在本机完整发送记录中，不能接受未来序号。

PC不把STOP插进半帧。尚未写出的失效速度帧撤销；已部分写出的失效/延迟速度帧关闭链路，由 MCU 独立TTL失能。OS、USB/CAN队列和任务调度仍有延迟，以上不是硬实时制动距离承诺。实际电机停止/制动需由电控实现并实测。

## CAN与SP

route=2 的经典 CAN 通信采用标准帧（11-bit ID，1 Mbps，DLC=8，小端字节序，CRC16 `nc_crc` 校验），收发分别由 `05_云台/modules/nav_conversion/` 与 `04_底盘电控（含通信）/modules/chassis_comm/protocol/` 中的 `nav_can.h/.c` 和 `remote_can.h` 实现，每条消息拆为 3 帧有序组（`nc_group_t`）：

- **导航命令（云台 → 底盘）**：标准 ID `0x330~0x332`（`NC_COMMAND_BASE=0x330`），组重组超时 `10 ms`（`NC_GROUP_MS`），发送截止 `8 ms`（`NC_TX_MS`），最大 TTL `150 ms`（`NC_MAX_TTL_MS`）；云台保持原始 `session`/`sequence`/`TTL`。
- **底盘反馈（底盘 → 云台）**：标准 ID `0x338~0x33A`（`NC_FEEDBACK_BASE=0x338`），云台原样透传给上位机。
- **遥控器 SBUS 转发（云台 → 底盘）**：标准 ID `0x340~0x342`（`RC_CAN_BASE=0x340`），超时 `100 ms`（`RC_CAN_TIMEOUT_MS`）。
- **云台 Yaw 反馈旁听**：底盘 CAN2 FIFO1 旁听 GM6020 反馈帧 `0x205`（`CHASSIS_YAW_GM6020_RX_ID`）用于底盘跟随/航向对齐，导航与遥控帧隔离在 FIFO0。

SP 29B命令、43B反馈维持原格式。PC的可选PTY和云台的完整帧分流器各只有一个传输所有者；底盘和SP帧整帧调度，不按字节交织。SP许可仍由原云台状态机管理，不受底盘使能服务代替。


## 云台真实关节反馈0x22（本轮新增）

USB上增加46字节反馈，route=2，与SP43B和底盘34B帧整帧分流。它由云台生成，仅确认云台本地收到PC命令；不代表底盘接受或READY。

| 偏移 | 类型 | 含义 |
| --- | --- | --- |
| 0..3 | u8×4 | SOF5A、len40、ID22、前3字节CRC8 |
| 4 | u32 | 云台发送时刻uptime_ms |
| 8..9 | u8×2 | version1、route2 |
| 10 | u16 | 回显最近合法PC命令sequence |
| 12 | u16 | status：yaw有效1、pitch有效2、标定确认4、故障8；其余保留 |
| 14 | u16 | sample_age_ms，等于uptime_ms减sample_ms，模32位 |
| 16 | u32 | 回显PC session |
| 20 | u32 | 两轴中较旧的真实采样时刻sample_ms |
| 24 | u32 | 云台本地完整收到被回显PC命令的时刻command_received_ms |
| 28、32 | f32×2 | 相对底盘yaw、相对yaw轴的pitch，rad |
| 36、40 | f32×2 | 真实编码器对应角速度，rad/s |
| 44 | u16 | 前44字节CRC16，小端 |

PC 只发布“当前模式所需关节的 VALID 位 + CALIBRATED 位都有效且 FAULT 未置位”的关节状态：yaw+pitch 模式要求低 3 位（yaw/pitch/标定）全部有效；yaw-only 模式（`require_pitch_joint=false`）只要求 `RM_GIMBAL_YAW_VALID|RM_GIMBAL_CALIBRATED`，此时云台板不置 `RM_GIMBAL_PITCH_VALID`，pitch 数值与角速度填 0。固定编码器零位与正方向独立标定；上电启动角和IMU绝对yaw不能代替关节零位。

PC验证回显seq/session对应最近实际完整发送的命令，再以PC发送/接收与MCU接收/发送四时间戳估算时钟偏移，拒绝采样不推进、倒序和异常时延。映射是软件时钟估计，受1ms MCU时钟量化、链路非对称和调度影响，不等于硬件同步。
