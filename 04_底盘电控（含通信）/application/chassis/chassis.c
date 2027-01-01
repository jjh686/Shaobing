/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "chassis_comm_port.h"
#include "chassis_comm_config.h"
#include "robot_def.h"
#include "power_control.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长
/* 云台系加速度斜坡: 在 cos/sin 坐标旋转之前限速, 既保留起步防挠胎/松杆快刹手感,
 * 又避免小陀螺高速自旋时把正弦轮速削成滞后三角波导致前进方向偏斜。
 * 换算: 全向轮 OMNI_KX/KY ≈ 0.707, OMNI_KW ≈ 4.023 -> 等效轮速斜坡仍为 26000 / 45000 aps/s */
#define VT_ACCEL_SLEW_APS_PER_S 26000.0f
#define VT_DECEL_SLEW_APS_PER_S 45000.0f
#define VX_ACCEL_SLEW_PER_S         34000.0f /* 前后平移加速斜坡 (≈1.89 m/s², 压在光面瓷砖静摩擦圈内防打滑, 6m仅慢0.18s) */
#define VY_ACCEL_SLEW_PER_S         32000.0f /* 左右横移加速斜坡 (兼顾1m换道爆发力与瓷砖抓地防打滑) */
#define VX_DECEL_SLEW_PER_S         75000.0f /* 前后制动斜坡 (防全向轮抱死打滑, 配合全程电刹停得更短更直) */
#define VY_DECEL_SLEW_PER_S         64000.0f /* 左右制动斜坡 (按 OMNI_KX/OMNI_KY 归一化, 防止横移急停甩头) */
#define CHASSIS_BRAKE_STOP_APS        300.0f /* ref=0 时主动电刹至实测轮速 < 300 aps (~0.025m/s) 才停机, 消除断电溜车 */
#define WZ_ACCEL_SLEW_PER_S         6500.0f /* 小陀螺旋转加速斜坡 (≈26000 aps/s 轮速) */
#define WZ_DECEL_SLEW_PER_S        11200.0f /* 小陀螺旋转减速斜坡 (≈45000 aps/s 轮速) */
/* 跟随云台为位置闭环, 复用小陀螺慢斜坡会引入 0.6~0.8s 滞后并导致追齐过冲甩尾;
 * 独立使用快斜坡兼顾毛刺滤波与入弯紧跟/出弯不甩尾 */
#define WZ_FOLLOW_ACCEL_SLEW_PER_S 30000.0f
#define WZ_FOLLOW_DECEL_SLEW_PER_S 50000.0f
/* 跟随云台急转时高速平移按需让路 (仅在主动打左摇杆转弯及其出弯尾段生效, 纯四向平移不误砍速) */
#define FOLLOW_YIELD_WZ_START        500.0f /* 主动转弯 |wz| 低于此不限平移 */
#define FOLLOW_YIELD_WZ_FULL        1800.0f /* 主动转弯 |wz| 达到此时收至 V_CAP_FULL */
#define FOLLOW_YIELD_ERR_START         4.5f /* 主动转弯 |offset_angle| 低于此不限平移 (deg) */
#define FOLLOW_YIELD_ERR_FULL         16.0f /* 主动转弯 |offset_angle| 达到此时收至 V_CAP_FULL (deg) */
#define FOLLOW_YIELD_RATE_START       15.0f /* 主动转弯 |d(offset)/dt| 低于此不触发甩尾让路 (deg/s) */
#define FOLLOW_YIELD_RATE_FULL        55.0f /* 主动转弯 |d(offset)/dt| 达到此时平移让路保刹停力矩 (deg/s) */
#define FOLLOW_TURN_HOLD_S            0.45f /* 松开左摇杆后保持弯道防甩尾让路窗口 (s) */
#define FOLLOW_TRANS_YIELD_ERR_START   3.5f /* 纯平移防滑让路阈值: 平时 |off|<2° 零干预, >3.5° 温和收油助打滑轮重新咬地 */
#define FOLLOW_TRANS_YIELD_ERR_FULL   12.0f /* 纯平移安全满限速偏角 (deg) */
#define FOLLOW_YIELD_RELEASE_PER_S     2.0f /* 出弯让路释放速率 (1.0->0 约 0.50s, 等车尾锁正再弹射出弯) */
#define FOLLOW_YIELD_V_MAX         43500.0f /* 满杆直行平移上限 (匹配 65.0*660=42900) */
#define FOLLOW_YIELD_V_CAP_FULL    16500.0f /* 满杆急转弯速 (~0.90 m/s, 最小转弯直径 ~0.87m 紧贴 1m 桩距) */
/* 全向轮弯道向心内切补偿: 主动打杆转弯时叠加小幅弯心侧 vy, 抵消离心侧滑外漂 (松杆即归零) */
#define FOLLOW_CORNER_WZ_REF        2400.0f /* 满杆前馈归一化基准 */
#define FOLLOW_CORNER_INWARD_GAIN      0.12f /* 满杆向弯心内切比例 (~6.8° 咬弯角, 约 0.11~0.19 m/s) */
#define FOLLOW_CORNER_INWARD_MAX    3500.0f /* 向心内切上限 (~0.19 m/s), 防止过激内拉 */
/* 跟随云台阻尼微分 (主动转弯用 PD 锁尾, 纯四向平移加紧死区 + 抗饱和积分 + 起步右偏前馈实现零静差直行) */
#define FOLLOW_MOVE_KP               125.0f /* 主动转弯跟随比例增益 */
#define FOLLOW_MOVE_KD                20.0f /* 主动转弯阻尼微分 cmd_wz / (deg/s) */
#define FOLLOW_TRANS_DEADBAND_DEG      0.2f /* 纯平移锁头死区 (deg) */
#define FOLLOW_TRANS_KP              165.0f /* 纯平移锁头比例增益 */
#define FOLLOW_TRANS_KI               25.0f /* 纯平移锁头积分增益 cmd_wz / (deg*s), 温和消静差防积爆 */
#define FOLLOW_TRANS_KD               22.0f /* 纯平移阻尼微分 cmd_wz / (deg/s) */
#define FOLLOW_TRANS_I_MAX           140.0f /* 纯平移积分上限 (cmd_wz), 仅微调稳态静差防过冲残留 */
#define FOLLOW_TRANS_I_ERR_MAX         2.5f /* 偏角 >=2.5° 暂停并衰减积分, 杜绝打滑瞬态积爆导致稳态卡偏 */
#define FOLLOW_TRANS_WZ_MAX          900.0f /* 纯平移锁头 wz 上限 (≈52°/s, |off|<20° 生效), 防止打滑把单轮砸进 40k 死循环 */
#define FOLLOW_VX_RIGHT_BIAS_GAIN   0.0060f /* 前进起步/巡航右偏前馈 (仅 vx>0 生效, 倒车为 0 防往右推头触发左偏) */
#define FOLLOW_VX_RIGHT_BIAS_MAX     280.0f /* 抗右偏前馈上限 (cmd_wz) */
#define FOLLOW_MOVE_D_TAU_S          0.022f /* 微分一阶低通时间常数 22ms (截止 ~7.2Hz) */
#define FOLLOW_MOVE_D_MAX           2400.0f /* 微分项上限, 充分利用 250W 出弯刹停余量 */
#define VT_MAX_APS              42000.0f /* 单轮最大目标转速 (7000 RPM), 超限时四轮等比例缩放防歪向 */
/* 控制环周期, 必须与 robot_task.h 里 StartROBOTTASK 的 osDelay 一致 */
#if defined(CHASSIS_BOARD) && !defined(ONE_BOARD)
#define CHASSIS_LOOP_PERIOD_S 0.002f // 底盘板 500Hz
#else
#define CHASSIS_LOOP_PERIOD_S 0.005f // 单板/云台板 200Hz
#endif


/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD
#if CHASSIS_COMM_USE_INS
#include "ins_task.h"
attitude_t *Chassis_IMU_data;
#endif
#endif
#ifdef ONE_BOARD

static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

static PIDInstance buffer_PID;             // 用于底盘的缓冲能量PID
static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static SuperCapInstance *cap;                                       // 超级电容
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;                      // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb;                  // 底盘速度解算后的临时输出,待进行限幅

static float vt_cmd_lf, vt_cmd_rf, vt_cmd_lb, vt_cmd_rb;  // 最终下发的四轮目标值
static float vx_cmd_slew, vy_cmd_slew, wz_cmd_slew;       // 云台系斜坡后的速度指令

/* ---------------- 调试镜像变量 ----------------
 * 仅为方便调试器/波形观察而存在, 不参与任何控制逻辑.
 * 电机实例在堆上, 路径形如 chassis.c::motor_lf->measure.speed_aps 又长又不便输入,
 * 因此每周期把关心的量复制到这几个全局标量里, 之后直接看 dbg_* 即可.
 * 单位: ref/spd 均为转子度/秒(aps), 与 pid_ref / speed_aps 完全一致.
 * 正式比赛若要清理, 删掉本段与 ChassisTask 末尾的同步语句即可.
 */
volatile float dbg_ref_lf, dbg_spd_lf;                    // 左前 目标/实际
volatile float dbg_ref_rf, dbg_spd_rf;                    // 右前 目标/实际
volatile float dbg_ref_lb, dbg_spd_lb;                    // 左后 目标/实际
volatile float dbg_ref_rb, dbg_spd_rb;                    // 右后 目标/实际
volatile float dbg_out_lf;                                // 左前 速度环输出(电流设定值)

/* 底盘实际速度(m/s, deg/s), 由 EstimateSpeed 逆解算得到 */
volatile float dbg_real_vx, dbg_real_vy, dbg_real_wz;

void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 2.6f,
                .Ki = 1.5f,
                .Kd = 0,
                .IntegralLimit = 3500,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 设置为开环，电机设定值由下面的功率控制设定，不走普通的pid
            .close_loop_type = SPEED_LOOP,
        },
        .motor_type = M3508,
    };
    //  @todo: 当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.
    //使用功率控制的电机需要使用PowerControlInit()函数初始化,因为电机的控制方式不同
    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lf = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_rf = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lb = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_rb = PowerControlInit(&chassis_motor_config);
    DJIMotorStop(motor_lf); DJIMotorStop(motor_rf);
    DJIMotorStop(motor_lb); DJIMotorStop(motor_rb);

    referee_data = UITaskInit(&huart6, &ui_data); // 裁判系统初始化,会同时初始化UI

/* Buffer环暂未测试，逻辑是计算期望buffer与实际buffer的差值，转换为冗余的功率，todo：输入给功率控制部分，待完善 */
    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 0.1f,
        .Ki = 0,
        .Kd = 0,
        .IntegralLimit = 1000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = 1000,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf); // 缓冲能量PID初始化
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302, // 超级电容默认接收id
            .rx_id = 0x301, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
#if CHASSIS_COMM_USE_INS
    Chassis_IMU_data = INS_Init();
#endif
    ChassisCommPortInit();
#endif

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
}

#if defined(CHASSIS_MECANUM)
#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,正运动学解算
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */
static void MecanumCalculate()
{
    vt_lf = -chassis_vx - chassis_vy - wz_cmd_slew * LF_CENTER;
    vt_rf = -chassis_vx + chassis_vy - wz_cmd_slew * RF_CENTER;
    vt_lb = chassis_vx - chassis_vy - wz_cmd_slew * LB_CENTER;
    vt_rb = chassis_vx + chassis_vy - wz_cmd_slew * RB_CENTER;
}

#else /* ---------------- CHASSIS_OMNI: 四轮X型全向轮 ---------------- */

/* 轮轴指向底盘中心, 驱动方向为切向
 * a=半轴距 b=半轮距 r0=轮心到旋转中心距离
 * 350/300 时: OMNI_KX=0.6508  OMNI_KY=0.7593  OMNI_KW=4.023
 */
#define OMNI_A  (WHEEL_BASE / 2.0f)
#define OMNI_B  (TRACK_WIDTH / 2.0f)
#define OMNI_R0 (sqrtf(OMNI_A * OMNI_A + OMNI_B * OMNI_B))
#define OMNI_KX (OMNI_B / OMNI_R0)
#define OMNI_KY (OMNI_A / OMNI_R0)
#define OMNI_KW (OMNI_R0 * DEGREE_2_RAD)

/* ---------------- 单轮增益与机械对称配平 ----------------
 * 四轮增益保持 1.000f 以确保旋转项 w 严格 1:1 对称、不恶化起步锁头;
 * 实拍左前(LF)/右后(RB)轮组距X轴比RF/LB更靠外, 在光滑地砖上造成前进微右偏/倒车微左偏:
 * 1) 稳态配平 CHASSIS_VX_TO_VY_TRIM = -0.072f (-0.06 略欠, -0.085 略过, 取精确中点零偏);
 * 2) 加速瞬态侧向配平 CHASSIS_AX_TO_VY_TRIM 关闭 (0.0f): 实测 -0.045 造成起步 2 倍轮速差,
 *    在光面瓷砖上触发 RF/LB 突破静摩擦空转 (-95°/s 打滑), 关闭后配合 34k 斜坡防滑直出;
 * 后续若拆改机械实现四轮镜像对称, 将 CHASSIS_VX_TO_VY_TRIM 改回 0.0f 即可.
 */
#define LF_COMP                  1.000f   // 左前
#define RF_COMP                  1.000f   // 右前
#define LB_COMP                  1.000f   // 左后
#define RB_COMP                  1.000f   // 右后
#define CHASSIS_VX_TO_VY_TRIM  (-0.072f)  // 匀速直行配平: 前进左补 / 倒车右补
#define CHASSIS_AX_TO_VY_TRIM   (0.0f)    // 起步加速瞬态侧向配平关闭 (防破坏光面抓地对称性)
#define CHASSIS_AX_VY_TRIM_TAU_S 0.040f   // 加速度一阶低通时间常数 40ms
#define CHASSIS_AX_VY_TRIM_MAX  2200.0f   // 起步瞬态配平上限 (cmd_vy)
#define CHASSIS_AX_VY_RATIO_MAX  0.18f    // 起步瞬态配平不超过当前 |vx| 的 18%, 防静止抽动

/**
 * @brief 四轮X型全向轮正运动学
 *        期望: vx>0 → [+ - + -] ; vy>0 → [+ + - -] ; wz>0 → [+ + + +]
 */
static void OmniCalculate()
{
    static float prev_vx_slew = 0.0f;
    static float vx_ax_filt   = 0.0f;
    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE ||
        chassis_cmd_recv.chassis_mode == CHASSIS_ROTATE)
    {
        prev_vx_slew = vx_cmd_slew;
        vx_ax_filt   = 0.0f;
    }
    const float raw_ax = (vx_cmd_slew - prev_vx_slew) / CHASSIS_LOOP_PERIOD_S;
    prev_vx_slew = vx_cmd_slew;
    const float alpha = CHASSIS_LOOP_PERIOD_S / (CHASSIS_AX_VY_TRIM_TAU_S + CHASSIS_LOOP_PERIOD_S);
    vx_ax_filt += alpha * (raw_ax - vx_ax_filt);

    float vy_acc_trim = 0.0f;
    if (chassis_cmd_recv.chassis_mode != CHASSIS_ROTATE &&
        (vx_cmd_slew * vx_ax_filt) > 0.0f)
    {
        vy_acc_trim = CHASSIS_AX_TO_VY_TRIM * vx_ax_filt;
        float lim = CHASSIS_AX_VY_RATIO_MAX * fabsf(vx_cmd_slew);
        if (lim > CHASSIS_AX_VY_TRIM_MAX) lim = CHASSIS_AX_VY_TRIM_MAX;
        if (vy_acc_trim >  lim) vy_acc_trim =  lim;
        if (vy_acc_trim < -lim) vy_acc_trim = -lim;
    }

    const float w = wz_cmd_slew * OMNI_KW;
    const float vy_comp = chassis_vy + CHASSIS_VX_TO_VY_TRIM * chassis_vx + vy_acc_trim;

    vt_lf = ( OMNI_KX * chassis_vx + OMNI_KY * vy_comp + w) * LF_COMP;
    vt_rf = (-OMNI_KX * chassis_vx + OMNI_KY * vy_comp + w) * RF_COMP;
    vt_lb = ( OMNI_KX * chassis_vx - OMNI_KY * vy_comp + w) * LB_COMP;
    vt_rb = (-OMNI_KX * chassis_vx - OMNI_KY * vy_comp + w) * RB_COMP;
}

#endif /* CHASSIS_OMNI */

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 功率限制待添加
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.chassis_power_buffer;

        /* ===== 急停/零力模式: 直接停, 严禁后面的逻辑重新使能 ===== */
    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {
        DJIMotorSetRef(motor_lf, 0.0f);
        DJIMotorSetRef(motor_rf, 0.0f);
        DJIMotorSetRef(motor_lb, 0.0f);
        DJIMotorSetRef(motor_rb, 0.0f);

        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);

        /* 斜坡状态清零, 避免恢复瞬间冲一下 */
        vx_cmd_slew = 0.0f;
        vy_cmd_slew = 0.0f;
        wz_cmd_slew = 0.0f;
        vt_cmd_lf = 0.0f;
        vt_cmd_rf = 0.0f;
        vt_cmd_lb = 0.0f;
        vt_cmd_rb = 0.0f;
        return;
    }

    /* 加减速斜坡已在旋转映射前的云台系完成; 此处仅做四轮等比例物理转速限幅,
     * 避免极端平移+自旋叠加时单轮饱和导致行进方向畸变 */
    float max_vt = fabsf(vt_lf);
    if (fabsf(vt_rf) > max_vt) max_vt = fabsf(vt_rf);
    if (fabsf(vt_lb) > max_vt) max_vt = fabsf(vt_lb);
    if (fabsf(vt_rb) > max_vt) max_vt = fabsf(vt_rb);
    if (max_vt > VT_MAX_APS)
    {
        const float scale = VT_MAX_APS / max_vt;
        vt_cmd_lf = vt_lf * scale;
        vt_cmd_rf = vt_rf * scale;
        vt_cmd_lb = vt_lb * scale;
        vt_cmd_rb = vt_rb * scale;
    }
    else
    {
        vt_cmd_lf = vt_lf;
        vt_cmd_rf = vt_rf;
        vt_cmd_lb = vt_lb;
        vt_cmd_rb = vt_rb;
    }

    /* 参考值为 0 时清积分防反冲, 但仅在实测轮速已刹停(<300 aps)后才停机, 消除高速断电溜车 */
    if (fabsf(vt_cmd_lf) < 1.0f) {
        motor_lf->motor_controller.speed_PID.Iout = 0.0f;
        if (fabsf(motor_lf->measure.speed_aps) < CHASSIS_BRAKE_STOP_APS) DJIMotorStop(motor_lf);
        else                                                              DJIMotorEnable(motor_lf);
    } else { DJIMotorEnable(motor_lf); }
    if (fabsf(vt_cmd_rf) < 1.0f) {
        motor_rf->motor_controller.speed_PID.Iout = 0.0f;
        if (fabsf(motor_rf->measure.speed_aps) < CHASSIS_BRAKE_STOP_APS) DJIMotorStop(motor_rf);
        else                                                              DJIMotorEnable(motor_rf);
    } else { DJIMotorEnable(motor_rf); }
    if (fabsf(vt_cmd_lb) < 1.0f) {
        motor_lb->motor_controller.speed_PID.Iout = 0.0f;
        if (fabsf(motor_lb->measure.speed_aps) < CHASSIS_BRAKE_STOP_APS) DJIMotorStop(motor_lb);
        else                                                              DJIMotorEnable(motor_lb);
    } else { DJIMotorEnable(motor_lb); }
    if (fabsf(vt_cmd_rb) < 1.0f) {
        motor_rb->motor_controller.speed_PID.Iout = 0.0f;
        if (fabsf(motor_rb->measure.speed_aps) < CHASSIS_BRAKE_STOP_APS) DJIMotorStop(motor_rb);
        else                                                              DJIMotorEnable(motor_rb);
    } else { DJIMotorEnable(motor_rb); }
    
    // 完成功率限制后进行电机参考输入设定
    DJIMotorSetRef(motor_lf, vt_cmd_lf);
    DJIMotorSetRef(motor_rf, vt_cmd_rf);
    DJIMotorSetRef(motor_lb, vt_cmd_lb);
    DJIMotorSetRef(motor_rb, vt_cmd_rb);
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
#if defined(CHASSIS_OMNI)
    const float lf = motor_lf->measure.speed_aps;
    const float rf = motor_rf->measure.speed_aps;
    const float lb = motor_lb->measure.speed_aps;
    const float rb = motor_rb->measure.speed_aps;

    /* 与 OmniCalculate 严格对应的伪逆 (单位: 转子 aps) */
    const float vx_aps = ( lf - rf + lb - rb) * (1.0f / (4.0f * OMNI_KX));
    const float vy_aps = ( lf + rf - lb - rb) * (1.0f / (4.0f * OMNI_KY));
    const float wz_aps = ( lf + rf + lb + rb) * (1.0f / (4.0f * OMNI_KW));

    /* aps → m/s: /6→rpm转子, /减速比→rpm轮, ×2πR/60→m/s */
    const float aps_2_mps = PI2 * (RADIUS_WHEEL / 1000.0f) /
                            (RPM_2_ANGLE_PER_SEC * REDUCTION_RATIO_WHEEL * 60.0f);

    chassis_feedback_data.real_vx = vx_aps * aps_2_mps;
    chassis_feedback_data.real_vy = vy_aps * aps_2_mps;
    /* wz 不能复用伪单位 wz_aps, 直接用平均轮速换算: ω = v_wheel / r0 */
    chassis_feedback_data.real_wz = (lf + rf + lb + rb) * 0.25f * aps_2_mps /
                                    (OMNI_R0 / 1000.0f) * RAD_2_DEGREE;
#else
    // 麦轮逆解待补
#endif
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    // 后续增加没收到消息的处理(双板的情况)
    // 获取新的控制信息
#if defined(ONE_BOARD)
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#elif defined(CHASSIS_BOARD)
    const int comm_motors_online = motor_lf->feed_cnt && motor_rf->feed_cnt &&
        motor_lb->feed_cnt && motor_rb->feed_cnt &&
        DaemonIsOnline(motor_lf->daemon) && DaemonIsOnline(motor_rf->daemon) &&
        DaemonIsOnline(motor_lb->daemon) && DaemonIsOnline(motor_rb->daemon);
    ChassisCommPortCommand(&chassis_cmd_recv, comm_motors_online);
#endif

    /* 姿态指令: 真正发 0x0120 的 UITask 在本板, 所以在这里转给 referee 模块 */
    if (chassis_cmd_recv.posture_cmd >= 1 && chassis_cmd_recv.posture_cmd <= 6)
        SentrySetPosture(chassis_cmd_recv.posture_cmd);


#if defined(CHASSIS_TEST_FORWARD)
    // 台架测试: 强制固定速度前进, 覆盖遥控器/离线保护的命令
    chassis_cmd_recv.vx = 0;
    chassis_cmd_recv.vy = 0;
    chassis_cmd_recv.wz = 0;
    chassis_cmd_recv.offset_angle = 0;
    chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW; // 避免落到 ZERO_FORCE 分支停电机
#endif

    // 未接裁判系统时 chassis_power_limit 为 0, 兜底给 250W (电池直连分电板不限功率测试档; 接入裁判系统后自动按裁判限额走)
    float power_limit = referee_data->GameRobotState.chassis_power_limit;
    SetPowerLimit(power_limit > 1.0f ? power_limit : 250.0f);

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
    }
    else
    { // 正常工作
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 根据控制模式设定旋转速度
    static uint8_t follow_active = 0u;
    static uint8_t follow_d_init = 0u;
    static float   follow_prev_err = 0.0f;
    static float   follow_d_err_filt = 0.0f; /* 一阶低通后的 d(offset_angle)/dt (deg/s) */
    static float   follow_yield_t = 0.0f;    /* 急转/出弯平移让路包络 [0, 1] */
    static float   follow_i_term = 0.0f;     /* 纯平移跟随积分项 (消除直行/横移静差与轮系偏阻) */
    static float   follow_turn_hold_s = 0.0f;/* 主动转弯后保持弯道防漂移让路的时间窗口 (s) */
    float follow_ff_wz = 0.0f;               /* 本周期 Yaw 摇杆前馈, 防弯中反馈抵消导致误加速 */
    if (chassis_cmd_recv.chassis_mode != CHASSIS_FOLLOW_GIMBAL_YAW)
    {
        follow_active = 0u;
        follow_d_init = 0u;
        follow_d_err_filt = 0.0f;
        follow_yield_t = 0.0f;
        follow_i_term = 0.0f;
        follow_turn_hold_s = 0.0f;
    }

    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW: // 底盘维持全向机动,wz由cmd层决定(手动为0,自动导航为vision_recv_data->wz)
        // chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台(纯平移紧锁+积分+抗右偏前馈, 主动转弯用PD阻尼+弯道让路, 静止滞回防抖)
    {
        const float max_wz  = 4000.0f; /* 实测 1°/s ≈ 18.15 cmd_wz -> 上限约 220°/s, 覆盖满杆 158°/s 云台 */
        const float ff_wz   = chassis_cmd_recv.wz; /* 来自 Yaw 摇杆的 85% 速度前馈, 松杆为 0 */
        follow_ff_wz = ff_wz;
        float err     = chassis_cmd_recv.offset_angle;
        float abs_err = fabsf(err);
        if (!follow_d_init)
        {
            follow_prev_err = err;
            follow_d_err_filt = 0.0f;
            follow_d_init = 1u;
        }
        else
        {
            float derr = err - follow_prev_err;
            if (derr >  180.0f) derr -= 360.0f;
            if (derr < -180.0f) derr += 360.0f;
            const float raw_rate = derr / CHASSIS_LOOP_PERIOD_S;
            const float alpha = CHASSIS_LOOP_PERIOD_S / (FOLLOW_MOVE_D_TAU_S + CHASSIS_LOOP_PERIOD_S);
            follow_d_err_filt += alpha * (raw_rate - follow_d_err_filt);
            follow_prev_err = err;
        }
        const int moving      = (fabsf(chassis_cmd_recv.vx) > 100.0f) || (fabsf(chassis_cmd_recv.vy) > 100.0f) ||
                                (fabsf(vx_cmd_slew) > 100.0f)         || (fabsf(vy_cmd_slew) > 100.0f);
        const int yaw_turning = (fabsf(ff_wz) > 10.0f);
        if (yaw_turning)
        {
            follow_turn_hold_s = FOLLOW_TURN_HOLD_S;
        }
        else if (follow_turn_hold_s > 0.0f)
        {
            follow_turn_hold_s -= CHASSIS_LOOP_PERIOD_S;
            if (follow_turn_hold_s < 0.0f) follow_turn_hold_s = 0.0f;
        }
        if (moving || yaw_turning)
        {
            /* 移动或正在拨动云台 Yaw 杆:
             * 纯平移(!yaw_turning 且已过出弯尾段)用紧死区+高Kp+抗饱和I+起步抗右偏前馈实现零静差直行;
             * 主动转弯及出弯尾段保留原 Run 9 弯道 PD 参数并衰减积分, 防止弯道过冲 */
            follow_active = 0u;
            const int   pure_trans    = (!yaw_turning && follow_turn_hold_s <= 0.0f);
            const float move_deadband = pure_trans ? FOLLOW_TRANS_DEADBAND_DEG : 0.5f;
            const float move_kp       = pure_trans ? FOLLOW_TRANS_KP : FOLLOW_MOVE_KP;
            const float move_kd       = pure_trans ? FOLLOW_TRANS_KD : FOLLOW_MOVE_KD;
            float p_term = 0.0f;
            if (abs_err > move_deadband)
            {
                float wz_mag = move_kp * (abs_err - move_deadband);
                p_term = (err > 0.0f) ? wz_mag : -wz_mag;
            }
            if (pure_trans)
            {
                const float cmd_dvx = chassis_cmd_recv.vx - vx_cmd_slew;
                const float cmd_dvy = chassis_cmd_recv.vy - vy_cmd_slew;
                const int decel_or_switch = ((vx_cmd_slew * cmd_dvx + vy_cmd_slew * cmd_dvy) < -1.0e6f);
                if (decel_or_switch)
                {
                    /* 急刹或 90° 换向时快速衰减旧方向积分 (≈0.15s 归零), 防止上一段偏置污染下一段 */
                    follow_i_term *= 0.96f;
                    if (fabsf(follow_i_term) < 1.0f) follow_i_term = 0.0f;
                }
                else if (abs_err > move_deadband && abs_err < FOLLOW_TRANS_I_ERR_MAX)
                {
                    follow_i_term += FOLLOW_TRANS_KI * err * CHASSIS_LOOP_PERIOD_S;
                    if (follow_i_term >  FOLLOW_TRANS_I_MAX) follow_i_term =  FOLLOW_TRANS_I_MAX;
                    if (follow_i_term < -FOLLOW_TRANS_I_MAX) follow_i_term = -FOLLOW_TRANS_I_MAX;
                }
                else if (abs_err >= FOLLOW_TRANS_I_ERR_MAX)
                {
                    /* 打滑/瞬态偏角 >=2.5° 快速衰减积分, 杜绝回正后残留积分把稳态顶偏 */
                    follow_i_term *= 0.94f;
                    if (fabsf(follow_i_term) < 1.0f) follow_i_term = 0.0f;
                }
            }
            else
            {
                follow_i_term *= 0.90f;
                if (fabsf(follow_i_term) < 1.0f) follow_i_term = 0.0f;
            }
            float d_term = move_kd * follow_d_err_filt;
            if (d_term >  FOLLOW_MOVE_D_MAX) d_term =  FOLLOW_MOVE_D_MAX;
            if (d_term < -FOLLOW_MOVE_D_MAX) d_term = -FOLLOW_MOVE_D_MAX;
            float bias_wz = 0.0f;
            if (pure_trans && vx_cmd_slew > 0.0f)
            {
                bias_wz = -FOLLOW_VX_RIGHT_BIAS_GAIN * vx_cmd_slew;
                if (bias_wz < -FOLLOW_VX_RIGHT_BIAS_MAX) bias_wz = -FOLLOW_VX_RIGHT_BIAS_MAX;
            }
            float fb_wz = CHASSIS_COMM_WZ_SIGN * (p_term + follow_i_term + d_term);
            float total_wz = ff_wz + bias_wz + fb_wz;
            const float wz_lim = (pure_trans && abs_err < 20.0f && FOLLOW_TRANS_WZ_MAX < max_wz)
                                     ? FOLLOW_TRANS_WZ_MAX
                                     : max_wz;
            if (total_wz >  wz_lim) total_wz =  wz_lim;
            if (total_wz < -wz_lim) total_wz = -wz_lim;
            chassis_cmd_recv.wz = total_wz;
        }
        else
        {
            /* 原地松杆静止: 积分清零 + 滞回死区 + 最小起步转速, 防死区边缘蹭轮抖动 */
            follow_i_term = 0.0f;
            const float enter_deg = 3.0f;   /* 偏角超过 ±3.0° 启动跟随 */
            const float exit_deg  = 1.2f;   /* 追进 ±1.2° 立即停转并关闭四轮 */
            const float kp        = 90.0f;  /* 90 × 10° = 900 -> 约 50°/s 干脆归正 */
            const float min_wz    = 160.0f; /* 约 9°/s 保底转速, 顺滑克服地面静摩擦进入停转区 */
            if (!follow_active)
            {
                if (abs_err > enter_deg)
                    follow_active = 1u;
            }
            else if (abs_err <= exit_deg)
            {
                follow_active = 0u;
            }

            if (!follow_active)
            {
                chassis_cmd_recv.wz = 0.0f;
            }
            else
            {
                float wz_mag = kp * abs_err;
                if (wz_mag < min_wz) wz_mag = min_wz;
                if (wz_mag > max_wz) wz_mag = max_wz;
                /* offset_angle > 0 表示云台偏左(CCW), 需底盘左转(CCW)追上; CHASSIS_COMM_WZ_SIGN(-1) 映射 CCW -> 负 wz */
                chassis_cmd_recv.wz = CHASSIS_COMM_WZ_SIGN * ((err > 0.0f) ? wz_mag : -wz_mag);
            }
        }
        break;
    }
    case CHASSIS_ROTATE: // 自旋, 幅值随 LD 倍率变化, 方向来自命令符号
    {
        /* 满倍率 3000 aps; 最低保 200 防止自旋过慢观察不到 */
        float amp = 3000.0f * ((float)chassis_cmd_recv.chassis_speed_buff * 0.01f);
        if (amp < 400.0f) amp = 400.0f;
        chassis_cmd_recv.wz = (chassis_cmd_recv.wz < 0.0f) ? -amp : amp;
        break;
    }
    default:
        break;
    }

    /* 云台系速度矢量斜坡限加速度 (旋转投影之前执行, 小陀螺稳态直行时零削波、零相位滞后) */
    if (chassis_cmd_recv.chassis_mode != CHASSIS_ZERO_FORCE)
    {
        float vx_target = chassis_cmd_recv.vx;
        float vy_target = chassis_cmd_recv.vy;

        /* 跟随云台急转/出弯刹停时, 高速平移快压慢放让路; 纯四向平移不因正常锁头纠偏误砍速 */
        if (chassis_cmd_recv.chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW)
        {
            const float abs_err = fabsf(chassis_cmd_recv.offset_angle);
            float t_req = 0.0f;
            if (follow_turn_hold_s > 0.0f)
            {
                const float abs_cmd_wz = fabsf(chassis_cmd_recv.wz);
                const float abs_ff_wz  = fabsf(follow_ff_wz);
                const float abs_wz     = (abs_cmd_wz > abs_ff_wz) ? abs_cmd_wz : abs_ff_wz;
                const float abs_rate   = fabsf(follow_d_err_filt);
                const float t_wz   = (abs_wz   - FOLLOW_YIELD_WZ_START)   / (FOLLOW_YIELD_WZ_FULL   - FOLLOW_YIELD_WZ_START);
                const float t_err  = (abs_err  - FOLLOW_YIELD_ERR_START)  / (FOLLOW_YIELD_ERR_FULL  - FOLLOW_YIELD_ERR_START);
                const float t_rate = (abs_rate - FOLLOW_YIELD_RATE_START) / (FOLLOW_YIELD_RATE_FULL - FOLLOW_YIELD_RATE_START);
                t_req = (t_wz > t_err) ? t_wz : t_err;
                if (t_rate > t_req) t_req = t_rate;
            }
            else
            {
                t_req = (abs_err - FOLLOW_TRANS_YIELD_ERR_START) /
                        (FOLLOW_TRANS_YIELD_ERR_FULL - FOLLOW_TRANS_YIELD_ERR_START);
            }
            if (t_req < 0.0f) t_req = 0.0f;
            if (t_req > 1.0f) t_req = 1.0f;

            /* 入弯/起甩立刻压速(快攻), 出弯回正后 0.50s 平缓释放 */
            if (t_req > follow_yield_t)
            {
                follow_yield_t = t_req;
            }
            else
            {
                const float rel_step = FOLLOW_YIELD_RELEASE_PER_S * CHASSIS_LOOP_PERIOD_S;
                follow_yield_t -= rel_step;
                if (follow_yield_t < t_req)
                    follow_yield_t = t_req;
            }

            if (follow_yield_t > 0.0f)
            {
                const float v_cap = FOLLOW_YIELD_V_MAX - follow_yield_t * (FOLLOW_YIELD_V_MAX - FOLLOW_YIELD_V_CAP_FULL);
                const float v_mag = sqrtf(vx_target * vx_target + vy_target * vy_target);
                if (v_mag > v_cap && v_mag > 1e-6f)
                {
                    const float scale = v_cap / v_mag;
                    vx_target *= scale;
                    vy_target *= scale;
                }
            }

            /* 全向轮弯道向心内切补偿: 主动打杆转弯时向弯心叠加小幅 vy 抵消离心外漂, 松杆即归零 */
            if (fabsf(follow_ff_wz) > 10.0f && fabsf(vx_cmd_slew) > 3000.0f)
            {
                float wz_norm = follow_ff_wz / FOLLOW_CORNER_WZ_REF;
                if (wz_norm >  1.0f) wz_norm =  1.0f;
                if (wz_norm < -1.0f) wz_norm = -1.0f;
                float vy_inward = FOLLOW_CORNER_INWARD_GAIN * vx_cmd_slew * wz_norm;
                if (vy_inward >  FOLLOW_CORNER_INWARD_MAX) vy_inward =  FOLLOW_CORNER_INWARD_MAX;
                if (vy_inward < -FOLLOW_CORNER_INWARD_MAX) vy_inward = -FOLLOW_CORNER_INWARD_MAX;
                vy_target += vy_inward;
            }
        }

        /* 1) 平移 (vx, vy) 椭圆限幅二维矢量同步斜坡: 前后/左右轮缘抓地一致, 斜向加减速仍严格走直线 */
        const float dvx = vx_target - vx_cmd_slew;
        const float dvy = vy_target - vy_cmd_slew;
        const float v_dot = vx_cmd_slew * dvx + vy_cmd_slew * dvy;
        const float ax_step = ((v_dot < 0.0f) ? VX_DECEL_SLEW_PER_S : VX_ACCEL_SLEW_PER_S) * CHASSIS_LOOP_PERIOD_S;
        const float ay_step = ((v_dot < 0.0f) ? VY_DECEL_SLEW_PER_S : VY_ACCEL_SLEW_PER_S) * CHASSIS_LOOP_PERIOD_S;
        const float nx = dvx / ax_step;
        const float ny = dvy / ay_step;
        const float n_dist = sqrtf(nx * nx + ny * ny);
        if (n_dist > 1.0f)
        {
            const float s = 1.0f / n_dist;
            vx_cmd_slew += dvx * s;
            vy_cmd_slew += dvy * s;
        }
        else
        {
            vx_cmd_slew = vx_target;
            vy_cmd_slew = vy_target;
        }

        /* 2) 旋转 wz 一维斜坡 (跟随闭环用快斜坡消滞后/防过冲, 小陀螺保持柔和启停) */
        const float wz_accel = (chassis_cmd_recv.chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW)
                                   ? WZ_FOLLOW_ACCEL_SLEW_PER_S : WZ_ACCEL_SLEW_PER_S;
        const float wz_decel = (chassis_cmd_recv.chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW)
                                   ? WZ_FOLLOW_DECEL_SLEW_PER_S : WZ_DECEL_SLEW_PER_S;
        const float dwz = chassis_cmd_recv.wz - wz_cmd_slew;
        const float w_step = ((wz_cmd_slew * dwz < 0.0f) ? wz_decel : wz_accel) * CHASSIS_LOOP_PERIOD_S;
        if (fabsf(dwz) > w_step)
            wz_cmd_slew += (dwz > 0.0f) ? w_step : -w_step;
        else
            wz_cmd_slew = chassis_cmd_recv.wz;
    }

    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    static float sin_theta, cos_theta;
    /* CHASSIS_COMM_VY_SIGN(-1) 表示底盘 vy 右为正, 将云台系(vx前, vy右)旋到底盘系需用 -offset_angle */
    float theta = CHASSIS_COMM_VY_SIGN * chassis_cmd_recv.offset_angle * DEGREE_2_RAD;
    cos_theta = arm_cos_f32(theta);
    sin_theta = arm_sin_f32(theta);
    chassis_vx = vx_cmd_slew * cos_theta - vy_cmd_slew * sin_theta;
    chassis_vy = vx_cmd_slew * sin_theta + vy_cmd_slew * cos_theta;

    // 根据控制模式进行正运动学解算,计算底盘输出
    #if defined(CHASSIS_OMNI)
        OmniCalculate();
    #else
        MecanumCalculate();
    #endif

    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // 同步调试镜像变量(不影响控制, 供波形观察)
    dbg_ref_lf = motor_lf->motor_controller.pid_ref;
    dbg_spd_lf = motor_lf->measure.speed_aps;
    dbg_out_lf = motor_lf->motor_controller.speed_PID.Output;
    dbg_ref_rf = motor_rf->motor_controller.pid_ref;
    dbg_spd_rf = motor_rf->measure.speed_aps;
    dbg_ref_lb = motor_lb->motor_controller.pid_ref;
    dbg_spd_lb = motor_lb->measure.speed_aps;
    dbg_ref_rb = motor_rb->motor_controller.pid_ref;
    dbg_spd_rb = motor_rb->measure.speed_aps;
    dbg_real_vx = chassis_feedback_data.real_vx;
    dbg_real_vy = chassis_feedback_data.real_vy;
    dbg_real_wz = chassis_feedback_data.real_wz;

    /* 打包 2027 裁判系统状态, 回传给 cmd (单板走 pubsub, 双板走 CAN) */
    {
        uint8_t my_id  = referee_data->GameRobotState.robot_id;
        uint8_t enemy  = (my_id == 0) ? COLOR_NONE : ((my_id > 100) ? COLOR_RED : COLOR_BLUE);
        uint8_t prog   = referee_data->GameState.game_progress & 0x0F;
        uint8_t outc   = (referee_data->SentryInfo.sentry_info_2 >> 0) & 0x01;
        uint8_t supply = (referee_data->RFIDdata.rfid_status >> 0) & 0x01;
        uint8_t zones  = (referee_data->RFIDdata.rfid_status >> 11) & 0x07;
        uint8_t center = (referee_data->EventData.event_data_2 >> 26) & 0x03;
        uint8_t post   = (referee_data->SentryInfo.sentry_info_2 >> 12) & 0x03;

        chassis_feedback_data.game_progress = prog;
        chassis_feedback_data.enemy_color   = enemy;
        chassis_feedback_data.vision_flag   = ((uint16_t)enemy  << 0)  |
                                              ((uint16_t)prog   << 2)  |
                                              ((uint16_t)outc   << 6)  |
                                              ((uint16_t)supply << 7)  |
                                              ((uint16_t)zones  << 8)  |
                                              ((uint16_t)center << 11) |
                                              ((uint16_t)post   << 13);
        chassis_feedback_data.current_hp    = referee_data->GameRobotState.current_HP;
        chassis_feedback_data.remain_ammo   = referee_data->AllowanceData.projectile_allowance_17mm;
        chassis_feedback_data.map_target_x  = referee_data->MapData.target_position_x;
        chassis_feedback_data.map_target_y  = referee_data->MapData.target_position_y;

        uint16_t lim  = referee_data->GameRobotState.shooter_barrel_heat_limit;
        uint16_t heat = referee_data->PowerHeatData.shooter_17mm_barrel_heat;
        chassis_feedback_data.heat_remain = (lim == 0) ? 0xFFFF
                                          : ((lim > heat) ? (lim - heat) : 0);
    }

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    ChassisCommPortFeedback(&chassis_feedback_data, comm_motors_online);
#endif // CHASSIS_BOARD
}