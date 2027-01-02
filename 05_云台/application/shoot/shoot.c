#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "general_def.h"
#include <math.h>

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r, *loader; // 摩擦轮与拨盘电机

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;         // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 回传给cmd的发射状态

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;

/* ---------------- 拨盘卡弹检测 (漏桶计时 + 三级渐进退弹 + 换向宽限) ----------------
 * 判定用「speed 低 + Output 高 + 漏桶累计 160ms」, 防止单帧弹性抖动清零计时导致久堵不退
 */
#define LOADER_STALL_SPEED      2200.0f     /* aps, 低于此且高出力视为堵转 */
#define LOADER_STALL_OUT        7500.0f     /* 电流指令, 高于此视为硬顶(匹配 9A 限流, 防止顶坡大推力误判卡弹) */
#define LOADER_MAX_CURRENT_OUT  9000.0f     /* 拨盘最大电流指令(9A, C610 满量程 ±10000 = ±10A) */
#define LOADER_SPEED_INTEGRAL_LIMIT 4500.0f /* 速度环积分上限(4.5A, 应对梯形齿高点阻力) */
#define LOADER_HOLD_CURRENT_OUT 3500.0f     /* 单发停位防回滑保持电流上限(3.5A, 低于堵转阈值且不发热) */
#define LOADER_STALL_MS         160.0f      /* 漏桶累计多久判定卡弹 */
#define LOADER_STALL_DECAY_RATE 3.0f        /* 正常转动时漏桶衰减倍率(按 dt_ms 缩放, 原 5ms 周期减 15ms = 3x) */
#define LOADER_REV_STALL_SPEED  1000.0f     /* 反转过程中低于此且高出力视为反卡 */
#define LOADER_REV_STALL_MS     120.0f      /* 反转反卡超此时间提前结束反转 */
#define LOADER_GRACE_MS         100.0f      /* 反转切回正转的换向宽限期(防倒转过零误判) */
#define LOADER_REVERSE_SPEED  (-6000.0f)    /* 手动反转 / 一级退弹速度 aps */
#define LOADER_RETRY_MAX        5           /* 连续退弹次数上限 */
#define LOADER_OK_RESET_MS      400.0f      /* 正常转满 400ms 归还配额 */
#define LOADER_COOLDOWN_MS      1000.0f     /* 初始冷却时长 */
#define LOADER_COOLDOWN_MAX     4000.0f     /* 冷却时长上限(指数退避) */
#define LOADER_STALL_TOTAL_MAX  3000.0f     /* 累计堵转 3s 强制停机(C610 无温度反馈) */

typedef enum
{
    LOADER_NORMAL = 0,      /* 正常 */
    LOADER_REVERSING,       /* 反转退弹中 */
    LOADER_COOLDOWN,        /* 冷却中, 期满自动重试 */
} loader_state_e;

static loader_state_e loader_state       = LOADER_NORMAL;
static float loader_stall_ms             = 0.0f; /* 漏桶累计堵转时长 ms */
static float loader_rev_stall_ms         = 0.0f; /* 反转过程防反卡累计时长 ms */
static float loader_reverse_end          = 0.0f;
static float loader_reverse_speed        = LOADER_REVERSE_SPEED;
static float loader_grace_end            = 0.0f; /* 换向宽限截止时刻 ms */
static float loader_cooldown_end         = 0.0f;
static float loader_ok_ms                = 0.0f;
static float loader_stall_total_ms       = 0.0f;
static uint8_t loader_retry_cnt          = 0;
static float loader_cooldown_ms          = LOADER_COOLDOWN_MS;
static uint16_t loader_jam_count         = 0;

/* ---------------- 精准单发步进状态机 (10格拨盘 = 1296° 电机转子角/发) ----------------
 * 复用已调稳的 SPEED_LOOP + LoaderJamHandler 卡弹保护：
 * - 每次触发锁定整整 1 格行程(1296°)，高速干脆推出(~120ms)并平滑停在下一格，绝不半推卡口；
 * - 连续射击期间保持相位累加，多发零累计漂移；打完强制冷却等待摩擦轮满速回稳与下一发准星重检。
 */
#define LOADER_SINGLE_BULLET_ROTOR_DEG  (360.0f * REDUCTION_RATIO_LOADER / (float)NUM_PER_CIRCLE) /* 10格: 1296.0° */
#define LOADER_SINGLE_MAX_SPEED         19000.0f /* aps, 首发/单发干脆顶过天鹅颈高点(~70ms/发, 最小化旋转靶触发延迟) */
#define LOADER_SINGLE_CONT_SPEED        14000.0f /* aps, 持续开火无缝连射巡航转速(≈10.8发/秒, 不停顿供弹且保护 25000 摩擦轮不吃速) */
#define LOADER_SINGLE_MIN_SPEED         6500.0f  /* aps, 收尾保持足够推力顶过梯形齿高点(远高于 2200 堵转阈值) */
#define LOADER_SINGLE_KP                120.0f   /* 仅在单发收尾距离终点 ~158° 内减速, 持续连射时不减速无缝接下一格 */
#define LOADER_SINGLE_TOL_DEG           40.0f    /* 到位/无缝接格死区(转子 40° = 输出轴 1.1°) */
#define LOADER_SINGLE_CANCEL_MAX_DEG    480.0f   /* 连射停火早撤阈值(转子 480° ≈ 37% 格，含制动滑行 <47% 格，弹未过天鹅颈高点直接取消不强补尾弹) */
#define LOADER_SINGLE_TIMEOUT_MS        350.0f   /* 单格推弹保护超时 ms */
#define LOADER_SINGLE_PHASE_MAX_ERR_DEG 720.0f   /* 相位锚点与实际偏差超此时重新对齐当前角度(兼容早撤后 <600° 保留精准齿位相位) */
#define LOADER_SINGLE_HOLD_DEADBAND_DEG 15.0f    /* 停位防回滑死区(转子 15° = 输出轴 0.42°) */
#define LOADER_SINGLE_HOLD_KP           20.0f    /* 防弹柱重力回滑比例增益 */
#define LOADER_SINGLE_HOLD_MAX_SPEED    1500.0f  /* 防回滑最大微调速度 aps */
#define LOADER_SINGLE_HOLD_MAX_MS       1000.0f  /* 连续顶住防回滑超时后重新对齐锚点, 防止长期堵顶 */

static uint8_t loader_single_active       = 0;
static uint8_t loader_single_phase_valid  = 0;
static float   loader_single_target_angle = 0.0f;
static float   loader_single_hold_anchor  = 0.0f;
static float   loader_single_start_ms     = 0.0f;
static float   loader_single_cooldown_end = 0.0f;
static float   loader_single_hold_ms      = 0.0f;
static uint8_t loader_single_hold_active  = 0;
static uint8_t loader_single_chain_cnt    = 0; /* 0=首发(19000 aps快踢), >0=无缝连射巡航(14000 aps) */

/* 摩擦轮转速到位互锁(带滞回):
 * 起射要求左右实测均达到目标 85% 以上确保初速; 已起射后允许连发瞬时掉速至 72% 才停拨盘,
 * 避免高射频吃速在 85% 临界点反复跳 1->0->1 导致"连发几发停一下"的射频不均。 */
#define FRIC_READY_ON_RATIO     0.85f
#define FRIC_READY_OFF_RATIO    0.72f
#define FRIC_READY_MIN_TARGET   2000.0f     /* 有效摩擦轮目标下限 aps, 防止 0 目标误判到位 */
static uint8_t fric_ready                = 0;

/* 摩擦轮起步卡弹检测 -> 拨盘先退约1.1颗弹 + 双摩擦轮 8000 脉冲反转吐弹 (仅起步受阻时触发, 最多 1 次) */
#define FRIC_NORMAL_MAXOUT         8000.0f  /* 常规摩擦轮速度环输出上限 (~9.8A) */
#define FRIC_START_JAM_REF        3000.0f   /* 斜坡达到此转速后开始判起步卡弹 aps */
#define FRIC_START_JAM_SPEED      1000.0f   /* 低于此转速视为起步受阻 aps */
#define FRIC_START_JAM_OUT        6000.0f   /* 速度环输出高于此视为高出力堵转 */
#define FRIC_START_JAM_MS          100.0f   /* 连续受阻多久触发脱困 ms */
#define FRIC_START_UNJAM_SPEED   (-5000.0f) /* 拨盘退弹速度 aps (-5000 * 0.38s 扣加速约 -1800deg ≈ 1.1发) */
#define FRIC_START_LOADER_LEAD_MS  220.0f   /* 拨盘先退弹腾空间时长 ms, 到点后叠加摩擦轮反转 */
#define FRIC_START_UNJAM_MS        380.0f   /* 拨盘退约1.1颗弹总时长 ms */
#define FRIC_START_UNJAM_REV_MS    100.0f   /* 拨盘退弹反卡提前结束阈值 ms */
#define FRIC_UNJAM_PULSE_SPEED   (-6000.0f) /* 摩擦轮脉冲反转目标转速 aps */
#define FRIC_UNJAM_PULSE_MAXOUT   8000.0f   /* 摩擦轮脉冲反转/助推电流上限 (~9.8A, 直通 C620) */
#define FRIC_UNJAM_PULSE_MS        200.0f   /* 摩擦轮脉冲反转时长 ms (220~420ms) */
#define FRIC_UNJAM_BOOST_SPEED   10000.0f   /* 阶段3 正向助推起速目标 aps (冲过 0~2000 aps 复卡区) */
#define FRIC_UNJAM_BOOST_MS        250.0f   /* 阶段3 正向助推时长 ms (420~670ms) */

typedef enum
{
    FRIC_UNJAM_IDLE = 0,     /* 常规 / 监测起步卡弹 */
    FRIC_UNJAM_LOADER_BACK,  /* 阶段1 (0~220ms): 摩擦轮归0, 拨盘先退弹腾空间 */
    FRIC_UNJAM_FRIC_REV,     /* 阶段2 (220~420ms): 双摩擦轮 8000 脉冲反转吐弹 (拨盘到380ms停) */
    FRIC_UNJAM_FRIC_BOOST,   /* 阶段3 (420~670ms): 双摩擦轮 8000 正向助推冲过低速区 */
} fric_unjam_state_e;

static fric_unjam_state_e fric_start_unjam_state = FRIC_UNJAM_IDLE;
static uint8_t fric_start_unjam_done             = 0;
static uint8_t fric_start_loader_done            = 0;
static float   fric_start_jam_ms                 = 0.0f;
static float   fric_start_unjam_end              = 0.0f;
static float   fric_start_unjam_rev_ms           = 0.0f;
static float   fric_start_fric_rev_at            = 0.0f;
static float   fric_start_fric_rev_end           = 0.0f;
static float   fric_start_fric_boost_end         = 0.0f;

static void ShootFricSetPulseMode(uint8_t enable)
{
    const float max_out = enable ? FRIC_UNJAM_PULSE_MAXOUT : FRIC_NORMAL_MAXOUT;
    const Closeloop_Type_e loop_type = enable ? SPEED_LOOP : (SPEED_LOOP | CURRENT_LOOP);
    if (friction_l)
    {
        friction_l->motor_controller.speed_PID.MaxOut = max_out;
        friction_l->motor_settings.close_loop_type    = loop_type;
        DJIMotorRequestSpeedReset(friction_l, 0);
    }
    if (friction_r)
    {
        friction_r->motor_controller.speed_PID.MaxOut = max_out;
        friction_r->motor_settings.close_loop_type    = loop_type;
        DJIMotorRequestSpeedReset(friction_r, 0);
    }
}

static void ShootLoaderSetMaxOut(float max_out)
{
    if (!loader) return;
    const float i_lim = (max_out < LOADER_SPEED_INTEGRAL_LIMIT) ? max_out : LOADER_SPEED_INTEGRAL_LIMIT;
    loader->motor_controller.speed_PID.MaxOut        = max_out;
    loader->motor_controller.speed_PID.IntegralLimit = i_lim;
}

/* 调试开关: 1=忽略遥控让拨盘恒速转, 0=正常遥控控制 */
#define LOADER_DEBUG_RUN     0
float loader_debug_speed = 3240.0f;

/* 适配 05_云台 的 dji_motor 故障锁存机制:
 * 仅在收到真实 CAN 反馈后使能, 断电复电后自动停机清故障再使能, 避免未接电机时永久锁死 */
static void ShootMotorEnable(DJIMotorInstance *m)
{
    if (!m) return;
    if (m->fault_latched)
    {
        DJIMotorStop(m);
        (void)DJIMotorClearFault(m);
    }
    if (!m->fault_latched && m->feedback_seen)
        DJIMotorEnable(m);
}

static void ShootUpdateFeedback(void)
{
    shoot_feedback_data.loader_state     = (uint8_t)loader_state;
    shoot_feedback_data.loader_retry_cnt = loader_retry_cnt;
    shoot_feedback_data.loader_jam_count = loader_jam_count;
    if (loader)
    {
        shoot_feedback_data.loader_output = (int16_t)loader->motor_controller.speed_PID.Output;
        shoot_feedback_data.loader_speed  = (int16_t)loader->measure.speed_aps;
    }
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}

void ShootInit()
{
    // 左摩擦轮 (云台 CAN2, ID 1, 对齐 basic_framework 实测参数)
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 5.0f,
                .Ki = 0.3f,
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 4000,
                .MaxOut = 8000,         // ~9.8A (C620 满量程 ±16384 = ±20A)
            },
            .current_PID = {
                .Kp = 0.7f,             // 保持 <1.0 避免 1ms CAN 反馈延迟引发 500Hz 震荡
                .Ki = 50.0f,            // PIDCalculate 乘 dt(0.001s), 50.0 对应 ~30ms 平滑追满 8000
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 8000,  // 与 MaxOut 一致, 允许稳态跟踪满 8000
                .MaxOut = 8000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 2;
    friction_l = DJIMotorInit(&friction_config);

    // 右摩擦轮 (云台 CAN2, ID 2, 反向)
    friction_config.can_init_config.tx_id = 1;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机 (物理接底盘 CAN2, 经滑环与云台 CAN1 共总线, ID 3 -> 0x200发 / 0x203收)
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0,
                .Ki = 0,
                .Kd = 0,
                .MaxOut = 200,
            },
            .speed_PID = {
                .Kp = 5.0f,             // 提高速度环刚度, 顶过梯形齿高点时不掉力
                .Ki = 8.0f,             // 1kHz(dt=0.001s)下提供真实抗阻力积分补力(原 0.3 几乎为 0)
                .Kd = 0,
                .Improve = PID_Integral_Limit | PID_OutputFilter,
                .IntegralLimit = LOADER_SPEED_INTEGRAL_LIMIT,  // 允许最高 4.5A 积分顶力, 应对弹柱高点阻力
                .MaxOut = LOADER_MAX_CURRENT_OUT, // 9A (C610 满量程 ±10000 = ±10A)
                .Output_LPF_RC = 0.003f,// 3ms 轻量滤波, 直通 C610 硬件 FOC 电流环无滞后且不抖动
            },
            .current_PID = {
                .Kp = 0.7f,
                .Ki = 50.0f,
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = LOADER_MAX_CURRENT_OUT,
                .MaxOut = LOADER_MAX_CURRENT_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP, // C610 内置 20kHz 硬件电流环, 去掉冗余软件电流环消除 ~40ms 起步滞后
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M2006
    };
    loader = DJIMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/**
 * @brief 拨盘卡弹检测与退弹处理
 * @return 1 = 正在退弹/冷却/强制停机(调用方跳过本轮发射), 0 = 正常
 */
static uint8_t LoaderJamHandler(void)
{
    if (!loader || !loader->feedback_seen)
        return 0;

    static float last_now = 0.0f;
    const float now = DWT_GetTimeline_ms();
    float dt_ms = (last_now > 0.0f) ? (now - last_now) : 2.0f;
    if (dt_ms <= 0.0f || dt_ms > 20.0f)
        dt_ms = 2.0f;
    last_now = now;

    /* ========== 冷却中: 期满自动恢复 ========== */
    if (loader_state == LOADER_COOLDOWN)
    {
        DJIMotorSetRef(loader, 0.0f);
        if (now < loader_cooldown_end)
            return 1;

        loader_state       = LOADER_NORMAL;
        loader_retry_cnt   = 0;
        loader_ok_ms       = 0.0f;
        loader_stall_ms    = 0.0f;
        loader_rev_stall_ms = 0.0f;
        loader_cooldown_ms = LOADER_COOLDOWN_MS;
        loader_grace_end   = now + LOADER_GRACE_MS;
        DJIMotorRequestSpeedReset(loader, 0);
        LOGINFO("[SHOOT] loader cooldown done, resume");
        return 0;
    }

    /* ========== 退弹中 (含反转防反卡保护) ========== */
    if (loader_state == LOADER_REVERSING)
    {
        const uint8_t rev_stalling =
            (fabsf(loader->measure.speed_aps) < LOADER_REV_STALL_SPEED) &&
            (fabsf(loader->motor_controller.speed_PID.Output) >= LOADER_STALL_OUT);
        if (rev_stalling)
        {
            loader_rev_stall_ms += dt_ms;
        }
        else
        {
            loader_rev_stall_ms -= 3.0f * dt_ms;
            if (loader_rev_stall_ms < 0.0f)
                loader_rev_stall_ms = 0.0f;
        }

        if (now < loader_reverse_end && loader_rev_stall_ms < LOADER_REV_STALL_MS)
        {
            ShootMotorEnable(loader);
            ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, loader_reverse_speed);
            return 1;
        }

        loader_state        = LOADER_NORMAL;
        loader_stall_ms     = 0.0f;
        loader_rev_stall_ms = 0.0f;
        loader_grace_end    = now + LOADER_GRACE_MS;
        DJIMotorRequestSpeedReset(loader, 0);
        return 0;
    }

    /* 反转切回正转后的宽限期: 等待速度从负值拉回正值, 避免过零误判 */
    if (now < loader_grace_end)
    {
        loader_stall_ms = 0.0f;
        return 0;
    }

    /* ========== 正常态: 漏桶式卡弹检测 ========== */
    const uint8_t stalling =
        (fabsf(loader->measure.speed_aps) < LOADER_STALL_SPEED) &&
        (fabsf(loader->motor_controller.speed_PID.Output) >= LOADER_STALL_OUT);

    if (!stalling)
    {
        if (loader_stall_ms > 0.0f)
        {
            loader_stall_ms -= LOADER_STALL_DECAY_RATE * dt_ms;
            if (loader_stall_ms < 0.0f)
                loader_stall_ms = 0.0f;
        }

        if (fabsf(loader->measure.speed_aps) >= LOADER_STALL_SPEED)
        {
            if (loader_stall_total_ms > 0.0f)
            {
                loader_stall_total_ms -= dt_ms;
                if (loader_stall_total_ms < 0.0f)
                    loader_stall_total_ms = 0.0f;
            }

            if (loader_stall_ms == 0.0f)
            {
                loader_ok_ms += dt_ms;
                if (loader_ok_ms >= LOADER_OK_RESET_MS)
                {
                    loader_retry_cnt   = 0;
                    loader_ok_ms       = 0.0f;
                    loader_cooldown_ms = LOADER_COOLDOWN_MS;
                }
            }
        }
        return 0;
    }

    /* 漏桶累计堵转时长, 过滤瞬时挤压同时不被单帧弹性回弹清零 */
    loader_ok_ms = 0.0f;
    loader_stall_ms += dt_ms;
    if (loader_stall_ms < LOADER_STALL_MS)
        return 0;

    /* ========== 确认卡弹 ========== */
    const float stall_duration = loader_stall_ms;
    loader_stall_ms = 0.0f;
    loader_retry_cnt++;
    loader_jam_count++;

    loader_stall_total_ms += stall_duration;
    if (loader_stall_total_ms > LOADER_STALL_TOTAL_MAX)
    {
        LOGERROR("[SHOOT] loader stall total %dms, FORCE STOP", (int)loader_stall_total_ms);
        DJIMotorSetRef(loader, 0.0f);
        DJIMotorRequestSpeedReset(loader, 0);
        DJIMotorStop(loader);
        loader_state          = LOADER_COOLDOWN;
        loader_cooldown_end   = now + 5000.0f;
        loader_stall_total_ms = 0.0f;
        return 1;
    }

    if (loader_retry_cnt > LOADER_RETRY_MAX)
    {
        loader_state        = LOADER_COOLDOWN;
        loader_cooldown_end = now + loader_cooldown_ms;
        loader_retry_cnt    = 0;

        loader_cooldown_ms *= 2.0f;
        if (loader_cooldown_ms > LOADER_COOLDOWN_MAX)
            loader_cooldown_ms = LOADER_COOLDOWN_MAX;

        DJIMotorSetRef(loader, 0.0f);
        DJIMotorRequestSpeedReset(loader, 0);
        LOGWARNING("[SHOOT] loader cooldown %dms", (int)loader_cooldown_ms);
        return 1;
    }

    /* ========== 三级渐进式反转退弹 ========== */
    float rev_ms;
    if (loader_retry_cnt == 1)
    {
        loader_reverse_speed = -6000.0f;
        rev_ms               = 160.0f;
    }
    else if (loader_retry_cnt == 2)
    {
        loader_reverse_speed = -8000.0f;
        rev_ms               = 240.0f;
    }
    else
    {
        loader_reverse_speed = -9000.0f;
        rev_ms               = 350.0f;
    }

    loader_state        = LOADER_REVERSING;
    loader_reverse_end  = now + rev_ms;
    loader_rev_stall_ms = 0.0f;
    DJIMotorRequestSpeedReset(loader, 0);
    ShootMotorEnable(loader);
    ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
    DJIMotorOuterLoop(loader, SPEED_LOOP);
    DJIMotorSetRef(loader, loader_reverse_speed);
    LOGWARNING("[SHOOT] loader jam #%d, reversing (%d/%d, %d aps x %d ms)",
               (int)loader_jam_count, (int)loader_retry_cnt, LOADER_RETRY_MAX,
               (int)loader_reverse_speed, (int)rev_ms);
    return 1;
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    static float   fric_ref_ramp = 0.0f;
    static float   last_shoot_now = 0.0f;
    const float    FRIC_RAMP_RATE_APS_MS = 30.0f; /* 30000 aps/s (= 30 aps/ms, 20000档 0.67s / 40000档 1.33s 起满, 与任务周期无关) */
    const float    now = DWT_GetTimeline_ms();
    float          dt_ms = (last_shoot_now > 0.0f) ? (now - last_shoot_now) : 2.0f;
    if (dt_ms <= 0.0f || dt_ms > 20.0f)
        dt_ms = 2.0f;
    last_shoot_now = now;

    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    /* 紧急停止优先于卡弹退弹, 确保急停档绝对不转并重置斜坡 */
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        if (fric_start_unjam_state == FRIC_UNJAM_FRIC_REV ||
            fric_start_unjam_state == FRIC_UNJAM_FRIC_BOOST)
            ShootFricSetPulseMode(0);
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
        ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
        DJIMotorSetRef(friction_l, 0.0f);
        DJIMotorSetRef(friction_r, 0.0f);
        DJIMotorSetRef(loader, 0.0f);
        loader_state            = LOADER_NORMAL;
        loader_stall_ms         = 0.0f;
        loader_rev_stall_ms     = 0.0f;
        loader_grace_end        = 0.0f;
        loader_single_active       = 0;
        loader_single_phase_valid  = 0;
        loader_single_cooldown_end = 0.0f;
        loader_single_hold_ms      = 0.0f;
        loader_single_hold_active  = 0;
        loader_single_chain_cnt    = 0;
        fric_ref_ramp           = 0.0f;
        fric_ready              = 0;
        fric_start_unjam_state  = FRIC_UNJAM_IDLE;
        fric_start_unjam_done   = 0;
        fric_start_loader_done  = 0;
        fric_start_jam_ms       = 0.0f;
        fric_start_unjam_rev_ms = 0.0f;
        ShootUpdateFeedback();
        return;
    }

#if LOADER_DEBUG_RUN
    ShootMotorEnable(loader);
    DJIMotorOuterLoop(loader, SPEED_LOOP);
    DJIMotorSetRef(loader, loader_debug_speed);
    ShootUpdateFeedback();
    return;
#endif

    ShootMotorEnable(friction_l);
    ShootMotorEnable(friction_r);

    /* 射击挡位关闭(未开摩擦轮且非手动反转)时, 拨盘必须硬件级断力清积分(与急停等价),
     * 严禁高 Ki 残余积分或卡弹状态在关火后继续推动拨弹盘出弹。 */
    if (shoot_cmd_recv.friction_mode != FRICTION_ON)
    {
        if (fric_start_unjam_state == FRIC_UNJAM_FRIC_REV ||
            fric_start_unjam_state == FRIC_UNJAM_FRIC_BOOST)
            ShootFricSetPulseMode(0);
        fric_start_unjam_state  = FRIC_UNJAM_IDLE;
        fric_start_unjam_done   = 0;
        fric_start_loader_done  = 0;
        fric_start_jam_ms       = 0.0f;
        fric_start_unjam_rev_ms = 0.0f;
        loader_single_active       = 0;
        loader_single_phase_valid  = 0;
        loader_single_cooldown_end = 0.0f;
        loader_single_hold_ms      = 0.0f;
        loader_single_hold_active  = 0;
        loader_single_chain_cnt    = 0;
        ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
        if (shoot_cmd_recv.load_mode != LOAD_REVERSE)
        {
            loader_state        = LOADER_NORMAL;
            loader_stall_ms     = 0.0f;
            loader_rev_stall_ms = 0.0f;
            loader_grace_end    = 0.0f;
            DJIMotorStop(loader);
            DJIMotorSetRef(loader, 0.0f);
            DJIMotorRequestSpeedReset(loader, 0);
        }
    }

    if (fric_start_unjam_state == FRIC_UNJAM_IDLE &&
        (shoot_cmd_recv.friction_mode == FRICTION_ON || shoot_cmd_recv.load_mode == LOAD_REVERSE) &&
        LoaderJamHandler())
    {
        loader_single_active       = 0;
        loader_single_phase_valid  = 0;
        loader_single_cooldown_end = 0.0f;
        loader_single_hold_ms      = 0.0f;
        loader_single_hold_active  = 0;
        loader_single_chain_cnt    = 0;
        ShootUpdateFeedback();
        return;
    }

    /* ===== 起步脱困流程: 0~150ms 拨盘先退半颗弹, 150~350ms 双摩擦轮 8000 脉冲反转吐弹 ===== */
    if (fric_start_unjam_state != FRIC_UNJAM_IDLE)
    {
        fric_ready = 0;
        ShootMotorEnable(loader);
        ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);

        /* 拨盘退半颗弹 (0~200ms, 带 100ms 反卡提前停) */
        if (!fric_start_loader_done)
        {
            const uint8_t rev_stalling =
                loader && loader->feedback_seen &&
                (fabsf(loader->measure.speed_aps) < LOADER_REV_STALL_SPEED) &&
                (fabsf(loader->motor_controller.speed_PID.Output) >= LOADER_STALL_OUT);
            if (rev_stalling)
                fric_start_unjam_rev_ms += dt_ms;
            else
                fric_start_unjam_rev_ms = 0.0f;

            if (now < fric_start_unjam_end && fric_start_unjam_rev_ms < FRIC_START_UNJAM_REV_MS)
            {
                DJIMotorOuterLoop(loader, SPEED_LOOP);
                DJIMotorSetRef(loader, FRIC_START_UNJAM_SPEED);
            }
            else
            {
                fric_start_loader_done  = 1;
                fric_start_unjam_rev_ms = 0.0f;
                DJIMotorRequestSpeedReset(loader, 0);
                DJIMotorOuterLoop(loader, SPEED_LOOP);
                DJIMotorSetRef(loader, 0.0f);
            }
        }
        else
        {
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0.0f);
        }

        /* 摩擦轮三阶段控制 */
        if (fric_start_unjam_state == FRIC_UNJAM_LOADER_BACK)
        {
            if (now < fric_start_fric_rev_at)
            {
                DJIMotorSetRef(friction_l, 0.0f);
                DJIMotorSetRef(friction_r, 0.0f);
            }
            else
            {
                fric_start_unjam_state = FRIC_UNJAM_FRIC_REV;
                ShootFricSetPulseMode(1);
                DJIMotorSetRef(friction_l, FRIC_UNJAM_PULSE_SPEED);
                DJIMotorSetRef(friction_r, FRIC_UNJAM_PULSE_SPEED);
            }
        }
        else if (fric_start_unjam_state == FRIC_UNJAM_FRIC_REV)
        {
            if (now < fric_start_fric_rev_end)
            {
                DJIMotorSetRef(friction_l, FRIC_UNJAM_PULSE_SPEED);
                DJIMotorSetRef(friction_r, FRIC_UNJAM_PULSE_SPEED);
            }
            else
            {
                fric_start_unjam_state = FRIC_UNJAM_FRIC_BOOST;
                DJIMotorRequestSpeedReset(friction_l, 0);
                DJIMotorRequestSpeedReset(friction_r, 0);
                DJIMotorSetRef(friction_l, FRIC_UNJAM_BOOST_SPEED);
                DJIMotorSetRef(friction_r, FRIC_UNJAM_BOOST_SPEED);
            }
        }
        else /* FRIC_UNJAM_FRIC_BOOST */
        {
            if (now < fric_start_fric_boost_end)
            {
                DJIMotorSetRef(friction_l, FRIC_UNJAM_BOOST_SPEED);
                DJIMotorSetRef(friction_r, FRIC_UNJAM_BOOST_SPEED);
            }
            else
            {
                const float cur_l = friction_l ? fabsf(friction_l->measure.speed_aps) : 0.0f;
                const float cur_r = friction_r ? fabsf(friction_r->measure.speed_aps) : 0.0f;
                float cur_min = (cur_l < cur_r) ? cur_l : cur_r;
                if (cur_min > FRIC_UNJAM_BOOST_SPEED)
                    cur_min = FRIC_UNJAM_BOOST_SPEED;
                ShootFricSetPulseMode(0);
                fric_ref_ramp          = cur_min;
                DJIMotorSetRef(friction_l, fric_ref_ramp);
                DJIMotorSetRef(friction_r, fric_ref_ramp);
                fric_start_unjam_state = FRIC_UNJAM_IDLE;
                loader_stall_ms        = 0.0f;
                loader_grace_end       = now + LOADER_GRACE_MS;
                DJIMotorRequestSpeedReset(loader, 0);
                DJIMotorOuterLoop(loader, SPEED_LOOP);
                DJIMotorSetRef(loader, 0.0f);
            }
        }

        ShootUpdateFeedback();
        return;
    }

    /* ===== 1. 摩擦轮分档设速 + 软启动/减速斜坡 (最高档下调至 25000 aps) ===== */
    float fric_target = 0.0f;
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            fric_target = 15000.0f;
            break;
        case SMALL_AMU_18:
            fric_target = 20000.0f;
            break;
        case SMALL_AMU_30:
            fric_target = 25000.0f;
            break;
        default:
            fric_target = 2000.0f;
            break;
        }
    }

    const float fric_ramp_step = FRIC_RAMP_RATE_APS_MS * dt_ms;
    if (fric_ref_ramp < fric_target)
    {
        fric_ref_ramp += fric_ramp_step;
        if (fric_ref_ramp > fric_target)
            fric_ref_ramp = fric_target;
    }
    else if (fric_ref_ramp > fric_target)
    {
        fric_ref_ramp -= fric_ramp_step;
        if (fric_ref_ramp < fric_target)
            fric_ref_ramp = fric_target;
    }

    DJIMotorSetRef(friction_l, fric_ref_ramp);
    DJIMotorSetRef(friction_r, fric_ref_ramp);

    /* 转速到位互锁(施密特滞回): 起射 >=85%, 连发维持 >=72%, 消除压弹瞬时掉速打断拨盘 */
    const uint8_t fric_hw_ok = (shoot_cmd_recv.friction_mode == FRICTION_ON) &&
                               (fric_target >= FRIC_READY_MIN_TARGET) &&
                               friction_l && friction_r &&
                               friction_l->feedback_seen && friction_r->feedback_seen &&
                               !friction_l->fault_latched && !friction_r->fault_latched;
    if (!fric_hw_ok)
    {
        fric_ready = 0;
    }
    else
    {
        const float ratio = fric_ready ? FRIC_READY_OFF_RATIO : FRIC_READY_ON_RATIO;
        const float fric_ready_thresh = fric_target * ratio;
        fric_ready = (fabsf(friction_l->measure.speed_aps) >= fric_ready_thresh) &&
                     (fabsf(friction_r->measure.speed_aps) >= fric_ready_thresh);
    }

    /* 起步卡弹检测: 仅在摩擦轮开启起速受阻时触发一次脱困, 无弹正常起步不触发 */
    if (fric_ready)
    {
        fric_start_unjam_done = 1;
        fric_start_jam_ms     = 0.0f;
    }
    else if (shoot_cmd_recv.friction_mode == FRICTION_ON &&
             !fric_start_unjam_done &&
             fric_ref_ramp >= FRIC_START_JAM_REF &&
             friction_l && friction_r &&
             friction_l->feedback_seen && friction_r->feedback_seen)
    {
        const uint8_t l_stuck =
            (fabsf(friction_l->measure.speed_aps) < FRIC_START_JAM_SPEED) &&
            (fabsf(friction_l->motor_controller.speed_PID.Output) >= FRIC_START_JAM_OUT);
        const uint8_t r_stuck =
            (fabsf(friction_r->measure.speed_aps) < FRIC_START_JAM_SPEED) &&
            (fabsf(friction_r->motor_controller.speed_PID.Output) >= FRIC_START_JAM_OUT);
        if (l_stuck || r_stuck)
        {
            fric_start_jam_ms += dt_ms;
            if (fric_start_jam_ms >= FRIC_START_JAM_MS)
            {
                fric_start_unjam_done   = 1;
                fric_start_unjam_state  = FRIC_UNJAM_LOADER_BACK;
                fric_start_loader_done  = 0;
                fric_start_jam_ms       = 0.0f;
                fric_start_unjam_rev_ms = 0.0f;
                fric_start_unjam_end      = now + FRIC_START_UNJAM_MS;
                fric_start_fric_rev_at    = now + FRIC_START_LOADER_LEAD_MS;
                fric_start_fric_rev_end   = now + FRIC_START_LOADER_LEAD_MS + FRIC_UNJAM_PULSE_MS;
                fric_start_fric_boost_end = fric_start_fric_rev_end + FRIC_UNJAM_BOOST_MS;
                fric_ref_ramp             = 0.0f;
                DJIMotorRequestSpeedReset(loader, 0);
                DJIMotorRequestSpeedReset(friction_l, 0);
                DJIMotorRequestSpeedReset(friction_r, 0);
                DJIMotorSetRef(friction_l, 0.0f);
                DJIMotorSetRef(friction_r, 0.0f);
                ShootMotorEnable(loader);
                ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
                DJIMotorOuterLoop(loader, SPEED_LOOP);
                DJIMotorSetRef(loader, FRIC_START_UNJAM_SPEED);
                LOGWARNING("[SHOOT] fric start jam, loader back + fric rev 8000");
                ShootUpdateFeedback();
                return;
            }
        }
        else
        {
            fric_start_jam_ms = 0.0f;
        }
    }

    /* ===== 2. 拨盘控制 ===== */
    /* 非单发/停火模式或摩擦轮未就绪时，清除单发步进态与相位锚点 */
    if (!fric_ready ||
        (shoot_cmd_recv.load_mode != LOAD_1_BULLET && shoot_cmd_recv.load_mode != LOAD_STOP))
    {
        loader_single_active      = 0;
        loader_single_phase_valid = 0;
        loader_single_hold_ms     = 0.0f;
        loader_single_hold_active = 0;
        loader_single_chain_cnt   = 0;
    }

    /* 单发/无缝连射触发: 空闲、冷却期满且摩擦轮满速就绪时锁定整整 1 格(1296°)行程 */
    if (shoot_cmd_recv.load_mode == LOAD_1_BULLET && fric_ready &&
        loader && loader->feedback_seen &&
        !loader_single_active && now >= loader_single_cooldown_end)
    {
        const float cur_angle = loader->measure.total_angle;
        if (!loader_single_phase_valid ||
            fabsf(loader_single_target_angle - cur_angle) > LOADER_SINGLE_PHASE_MAX_ERR_DEG)
        {
            loader_single_target_angle = cur_angle;
        }
        loader_single_target_angle += LOADER_SINGLE_BULLET_ROTOR_DEG;
        loader_single_phase_valid   = 1;
        loader_single_active        = 1;
        loader_single_start_ms      = now;
        loader_single_hold_ms       = 0.0f;
        loader_single_hold_active   = 0;
        loader_single_chain_cnt     = 0;
    }

    if (loader_single_active)
    {
        /* 方案1+2 无缝连射 + 尾弹早撤/高速原子收尾:
         * - 持续收到 LOAD_1_BULLET: 走到格尾不刹车不减速，直接无缝追加 +1296° 连续供弹(~10.8发/秒);
         * - 连射途中(chain_cnt > 0)撤回 LOAD_STOP:
         *   * 若本格刚走 <= 480°(弹未过天鹅颈高点): 立刻早撤主动刹停并回退 1 格相位锚点，杜绝“为了凑行程甩枪打空”的尾弹;
         *   * 若本格已过 480°(rem < 816°): 全速 19000 aps 在 <=47ms 内干脆收尾，落入切板前 63ms 护航窗口内命中。
         * - 首发单点(chain_cnt == 0): 始终完整原子走完 1 格，保证点射/窄窗不吞弹。 */
        const float rem = loader_single_target_angle - loader->measure.total_angle;
        const float prog = LOADER_SINGLE_BULLET_ROTOR_DEG - rem;
        const uint8_t timed_out = ((now - loader_single_start_ms) >= LOADER_SINGLE_TIMEOUT_MS);
        const uint8_t reached   = (rem <= LOADER_SINGLE_TOL_DEG);
        const uint8_t cont_fire = (shoot_cmd_recv.load_mode == LOAD_1_BULLET) && fric_ready && !timed_out;
        const uint8_t early_cancel =
            (!cont_fire) && (!reached) && (!timed_out) &&
            (loader_single_chain_cnt > 0u) &&
            (prog <= LOADER_SINGLE_CANCEL_MAX_DEG);
        ShootMotorEnable(loader);
        ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
        DJIMotorOuterLoop(loader, SPEED_LOOP);

        if (reached && cont_fire)
        {
            /* 持续开火: 不刹车、不清积分、无冷却，直接无缝衔接下一格 */
            loader_single_target_angle += LOADER_SINGLE_BULLET_ROTOR_DEG;
            loader_single_start_ms      = now;
            if (loader_single_chain_cnt < 255u)
                loader_single_chain_cnt++;
            DJIMotorSetRef(loader, LOADER_SINGLE_CONT_SPEED);
        }
        else if (early_cancel)
        {
            /* 连射尾弹早撤: 未过天鹅颈高点直接取消这一格，回退 1 格锚点保持齿位零漂移，不加冷却立刻备战下一板 */
            loader_single_target_angle -= LOADER_SINGLE_BULLET_ROTOR_DEG;
            loader_single_active        = 0;
            loader_single_cooldown_end  = now;
            loader_single_hold_ms       = 0.0f;
            loader_single_hold_active   = 0;
            loader_single_chain_cnt     = 0;
            loader_single_hold_anchor   = loader->measure.total_angle;
            DJIMotorSetRef(loader, 0.0f);
            DJIMotorRequestSpeedReset(loader, 0);
        }
        else if (reached || timed_out)
        {
            loader_single_active       = 0;
            loader_single_cooldown_end = now + VISION_FIRE_SINGLE_COOLDOWN_MS;
            loader_single_hold_ms      = 0.0f;
            loader_single_hold_active  = 0;
            loader_single_chain_cnt    = 0;
            /* 防回滑基准严格锁定在停下时的实测角，绝不把未走完的死区残差(<=40°)在停火后往前补推 */
            loader_single_hold_anchor  = loader->measure.total_angle;
            if (timed_out)
                loader_single_phase_valid = 0;
            DJIMotorSetRef(loader, 0.0f);
            DJIMotorRequestSpeedReset(loader, 0);
        }
        else if (cont_fire)
        {
            /* 持续开火中不提前减速: 首发 19000 aps 干脆起推, 连射段 14000 aps 丝滑巡航 */
            const float spd = (loader_single_chain_cnt == 0u) ? LOADER_SINGLE_MAX_SPEED : LOADER_SINGLE_CONT_SPEED;
            DJIMotorSetRef(loader, spd);
        }
        else
        {
            /* 停火收尾: 原子走完当前整格并按比例平滑刹停在下一格位 */
            float spd = rem * LOADER_SINGLE_KP;
            if (spd > LOADER_SINGLE_MAX_SPEED) spd = LOADER_SINGLE_MAX_SPEED;
            if (spd < LOADER_SINGLE_MIN_SPEED) spd = LOADER_SINGLE_MIN_SPEED;
            DJIMotorSetRef(loader, spd);
        }
    }
    else
    {
        switch (shoot_cmd_recv.load_mode)
        {
        case LOAD_STOP:
        case LOAD_1_BULLET: /* 视觉单发冷却/待发时仅在真实倒滑(>15°)才轻力防回滑; 其余停火场景一律硬件断力零电流 */
            if (fric_ready && loader_single_phase_valid && loader && loader->feedback_seen)
            {
                const float hold_err = loader_single_hold_anchor - loader->measure.total_angle;
                if (hold_err > LOADER_SINGLE_HOLD_DEADBAND_DEG &&
                    hold_err < LOADER_SINGLE_PHASE_MAX_ERR_DEG)
                {
                    loader_single_hold_ms += dt_ms;
                    if (loader_single_hold_ms >= LOADER_SINGLE_HOLD_MAX_MS)
                    {
                        loader_single_hold_anchor = loader->measure.total_angle;
                        loader_single_hold_ms     = 0.0f;
                        loader_single_hold_active = 0;
                        DJIMotorStop(loader);
                        ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
                        DJIMotorSetRef(loader, 0.0f);
                        DJIMotorRequestSpeedReset(loader, 0);
                    }
                    else
                    {
                        float hold_spd = (hold_err - LOADER_SINGLE_HOLD_DEADBAND_DEG) * LOADER_SINGLE_HOLD_KP;
                        if (hold_spd > LOADER_SINGLE_HOLD_MAX_SPEED)
                            hold_spd = LOADER_SINGLE_HOLD_MAX_SPEED;
                        loader_single_hold_active = 1;
                        ShootMotorEnable(loader);
                        ShootLoaderSetMaxOut(LOADER_HOLD_CURRENT_OUT);
                        DJIMotorOuterLoop(loader, SPEED_LOOP);
                        DJIMotorSetRef(loader, hold_spd);
                    }
                }
                else
                {
                    loader_single_hold_ms = 0.0f;
                    if (loader_single_hold_active)
                    {
                        loader_single_hold_active = 0;
                        DJIMotorRequestSpeedReset(loader, 0);
                    }
                    ShootMotorEnable(loader);
                    ShootLoaderSetMaxOut(LOADER_HOLD_CURRENT_OUT);
                    DJIMotorOuterLoop(loader, SPEED_LOOP);
                    DJIMotorSetRef(loader, 0.0f);
                }
            }
            else
            {
                loader_single_hold_ms     = 0.0f;
                loader_single_hold_active = 0;
                DJIMotorStop(loader);
                ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
                DJIMotorSetRef(loader, 0.0f);
                DJIMotorRequestSpeedReset(loader, 0);
            }
            break;
        case LOAD_3_BULLET:
            ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
            if (!fric_ready)
            {
                DJIMotorStop(loader);
                DJIMotorSetRef(loader, 0.0f);
                DJIMotorRequestSpeedReset(loader, 0);
                break;
            }
            ShootMotorEnable(loader);
            DJIMotorOuterLoop(loader, ANGLE_LOOP);
            DJIMotorSetRef(loader, loader->measure.total_angle + 3 * ONE_BULLET_DELTA_ANGLE);
            hibernate_time = DWT_GetTimeline_ms();
            dead_time = 300;
            break;
        case LOAD_BURSTFIRE:
            ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
            if (!fric_ready)
            {
                DJIMotorStop(loader);
                DJIMotorSetRef(loader, 0.0f);
                DJIMotorRequestSpeedReset(loader, 0);
                break;
            }
            ShootMotorEnable(loader);
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
            break;
        case LOAD_REVERSE:
            ShootMotorEnable(loader);
            ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, LOADER_REVERSE_SPEED);
            loader_retry_cnt = 0;
            break;
        default:
            DJIMotorStop(loader);
            ShootLoaderSetMaxOut(LOADER_MAX_CURRENT_OUT);
            DJIMotorSetRef(loader, 0.0f);
            DJIMotorRequestSpeedReset(loader, 0);
            break;
        }
    }

    (void)hibernate_time;
    (void)dead_time;
    ShootUpdateFeedback();
}
