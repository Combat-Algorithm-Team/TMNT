#include "stdio.h"

#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "robot_test.h"
#include "comm.h"
#include "bmi088.h"
#include "referee_UI.h"

#include "DMmotor.h"
#include "math.h"
#include "arm_math.h"
#include "bsp_dwt.h"

#define SEARCH_MOTOR_OFFLINE_TIMEOUT_MS 10.0f

static INS_Instance *gimbal_IMU_data; // 云台IMU数据
DJIMotorInstance *yaw_motor;
DMMotorInstance *pitch_motor, *big_yaw_motor, *roll_motor;
extern comm_cmd_t comm_cmd_data;
extern comm_upload_t comm_upload_data;

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
float base_yaw_vel_feedforward = 0;
float pitch_tor_feedforward = 0;
float pitch_tor_feedforward_ori = 0;
float pitch_vel_feedforward = 0;
float yaw_vel_feedforward = 0;
float yaw_tor_feedforward = 0;
float roll_tor_feedfoeward = 0;
extern  NUC_cmd_t NUC_cmd;
extern chassis_speed_measure_t speed_measure;

#ifdef GIMBAL_BOARD
#include "yaw_aim.h"
#include "pitch_aim.h"

extern uint64_t last_time_stamp; // robot_cmd.c 已采纳的视觉帧时间戳
volatile float g_yaw_aim_k_angle_nm_rad = YAW_AIM_K_ANGLE_DEFAULT;
volatile float g_yaw_aim_k_rate_nms_rad = YAW_AIM_K_RATE_DEFAULT;
volatile float g_yaw_aim_current_to_accel_gain = YAW_AIM_CURRENT_TO_ACCEL_DEFAULT;
volatile uint8_t g_yaw_aim_ff_enable = 1u;
volatile uint32_t g_yaw_aim_mode;
volatile YawAimOutput g_yaw_aim_out;
volatile int16_t g_yaw_aim_real_current; // 电机反馈计数，非安培
static YawAimRef small_yaw_ref;

// 自瞄增益；
volatile float g_pitch_aim_kp = 50.0f;  // N·m/rad
volatile float g_pitch_aim_kd = 1.4f;   // N·m·s/rad
volatile float g_pitch_aim_ka = 0.020f; // kg·m²
volatile float g_pitch_aim_gc = 1.04f;  // N·m
volatile float g_pitch_aim_gs = 0.50f;  // N·m
volatile uint8_t g_pitch_aim_mode; // 0 原控制器，1 自瞄，2 输入异常、零力矩
static PitchAimRef pitch_ref;

Motor_PID_Para_s yaw_PID_para[2] =
{
    {//0:MOTOR_FEED
        .angle_PID = {
            .Kp             = 20,//12, // 0.24, // 0.31, // 0.45
            .Ki             = 0.0f,
            .Kd             = 0,//0.02,//0.01,
            .DeadBand       = 0.0f,
            .Improve        = PID_Trapezoid_Intergral | PID_Integral_Limit ,//| PID_Derivative_On_Measurement,
            .IntegralLimit  = 20, 
            .MaxOut         = 50,
        },
        .speed_PID = {
            .Kp            = 100,//6000,//10000, //11000,
            .Ki            = 0,    // 0
            .Kd            = 0,//5, // 30
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit ,//| PID_Derivative_On_Measurement | PID_OutputFilter,
            .IntegralLimit = 3000,
            .MaxOut        = 10000, // 20000
        }
    },
    {//1:OTHER_FEED
        .angle_PID = {
            .Kp             = 2,//12, // 0.24, // 0.31, // 0.45
            .Ki             = 0.0f,
            .Kd             = 0,//0.02,//0.01,
            .DeadBand       = 0.0f,
            .Improve        = PID_Trapezoid_Intergral | PID_Integral_Limit ,//| PID_Derivative_On_Measurement,
            .IntegralLimit  = 20, 
            .MaxOut         = 1000,
        },
        .speed_PID = {
            .Kp            = 500,//6000,//10000, //11000,
            .Ki            = 0,    // 0
            .Kd            = 0,//5, // 30
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit ,//| PID_Derivative_On_Measurement | PID_OutputFilter,
            .IntegralLimit = 3000,
            .MaxOut        = 10000, // 20000
        }
    }
};

Motor_PID_Para_s pitch_PID_para[2] =
{
    {//0:MOTOR_FEED
        .angle_PID = {
            .Kp            = 50,
            .Ki            = 0,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 3,
            .MaxOut        = 10,
        },
        .speed_PID = {
            .Kp            = 1,
            .Ki            = 0,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 1,
            .MaxOut        = 3,
        }
    },
    {//1:OTHER_FEED
        .angle_PID = {
            .Kp            = 50,
            .Ki            = 0,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 3,
            .MaxOut        = 100,
        },
        .speed_PID = {
            .Kp            = 1,
            .Ki            = 0,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 1,
            .MaxOut        = 3,
        }
    }
};

Motor_PID_Para_s roll_PID_para[2] =
{
    {//0:MOTOR_FEED
        .angle_PID = {
            .Kp            = 4,
            .Ki            = 0.5,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 1,
            .MaxOut        = 1,
        },
        .speed_PID = {
            .Kp            = 15,
            .Ki            = 10,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 1,
            .MaxOut        = 15,
        }
    },
    {//1:OTHER_FEED
        .angle_PID = {
            .Kp            = 15,
            .Ki            = 0.0,
            .Kd            = 0.01,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 0.5,
            .MaxOut        = 0,
        },
        .speed_PID = {
            .Kp            = 25,
            .Ki            = 0,
            .Kd            = 0.03,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 0.5,
            .MaxOut        = 0,
        }
    }
};

static void Iout_reset()
{
    yaw_motor->motor_controller.angle_PID.Iout      = 0;
    yaw_motor->motor_controller.speed_PID.Iout      = 0;
    pitch_motor->motor_controller.angle_PID.Iout    = 0;
    pitch_motor->motor_controller.speed_PID.Iout    = 0;
    roll_motor->motor_controller.angle_PID.Iout     = 0;
    roll_motor->motor_controller.speed_PID.Iout     = 0;
}

static void PID_para_set(Feedback_Source_e feed_type)
{
    yaw_motor->motor_controller.angle_PID.Kp            = yaw_PID_para[feed_type].angle_PID.Kp;
    yaw_motor->motor_controller.angle_PID.Ki            = yaw_PID_para[feed_type].angle_PID.Ki;
    yaw_motor->motor_controller.angle_PID.Kd            = yaw_PID_para[feed_type].angle_PID.Kd;
    yaw_motor->motor_controller.angle_PID.MaxOut        = yaw_PID_para[feed_type].angle_PID.MaxOut;
    yaw_motor->motor_controller.angle_PID.DeadBand      = yaw_PID_para[feed_type].angle_PID.DeadBand;
    yaw_motor->motor_controller.angle_PID.Improve       = yaw_PID_para[feed_type].angle_PID.Improve;
    yaw_motor->motor_controller.angle_PID.IntegralLimit = yaw_PID_para[feed_type].angle_PID.IntegralLimit;

    yaw_motor->motor_controller.speed_PID.Kp            = yaw_PID_para[feed_type].speed_PID.Kp;
    yaw_motor->motor_controller.speed_PID.Ki            = yaw_PID_para[feed_type].speed_PID.Ki;
    yaw_motor->motor_controller.speed_PID.Kd            = yaw_PID_para[feed_type].speed_PID.Kd;
    yaw_motor->motor_controller.speed_PID.MaxOut        = yaw_PID_para[feed_type].speed_PID.MaxOut;
    yaw_motor->motor_controller.speed_PID.DeadBand      = yaw_PID_para[feed_type].speed_PID.DeadBand;
    yaw_motor->motor_controller.speed_PID.Improve       = yaw_PID_para[feed_type].speed_PID.Improve;
    yaw_motor->motor_controller.speed_PID.IntegralLimit = yaw_PID_para[feed_type].speed_PID.IntegralLimit;

    pitch_motor->motor_controller.angle_PID.Kp            = pitch_PID_para[feed_type].angle_PID.Kp;
    pitch_motor->motor_controller.angle_PID.Ki            = pitch_PID_para[feed_type].angle_PID.Ki;
    pitch_motor->motor_controller.angle_PID.Kd            = pitch_PID_para[feed_type].angle_PID.Kd;
    pitch_motor->motor_controller.angle_PID.MaxOut        = pitch_PID_para[feed_type].angle_PID.MaxOut;
    pitch_motor->motor_controller.angle_PID.DeadBand      = pitch_PID_para[feed_type].angle_PID.DeadBand;
    pitch_motor->motor_controller.angle_PID.Improve       = pitch_PID_para[feed_type].angle_PID.Improve;
    pitch_motor->motor_controller.angle_PID.IntegralLimit = pitch_PID_para[feed_type].angle_PID.IntegralLimit;

    pitch_motor->motor_controller.speed_PID.Kp            = pitch_PID_para[feed_type].speed_PID.Kp;
    pitch_motor->motor_controller.speed_PID.Ki            = pitch_PID_para[feed_type].speed_PID.Ki;
    pitch_motor->motor_controller.speed_PID.Kd            = pitch_PID_para[feed_type].speed_PID.Kd;
    pitch_motor->motor_controller.speed_PID.MaxOut        = pitch_PID_para[feed_type].speed_PID.MaxOut;
    pitch_motor->motor_controller.speed_PID.DeadBand      = pitch_PID_para[feed_type].speed_PID.DeadBand;
    pitch_motor->motor_controller.speed_PID.Improve       = pitch_PID_para[feed_type].speed_PID.Improve;
    pitch_motor->motor_controller.speed_PID.IntegralLimit = pitch_PID_para[feed_type].speed_PID.IntegralLimit;
    pitch_motor->motor_settings.feedforward_flag =
        (feed_type == MOTOR_FEED) ? FEEDFORWARD_NONE : CURRENT_FEEDFORWARD;

    roll_motor->motor_controller.angle_PID.Kp            = roll_PID_para[MOTOR_FEED].angle_PID.Kp;
    roll_motor->motor_controller.angle_PID.Ki            = roll_PID_para[MOTOR_FEED].angle_PID.Ki;
    roll_motor->motor_controller.angle_PID.Kd            = roll_PID_para[MOTOR_FEED].angle_PID.Kd;
    roll_motor->motor_controller.angle_PID.MaxOut        = roll_PID_para[MOTOR_FEED].angle_PID.MaxOut;
    roll_motor->motor_controller.angle_PID.DeadBand      = roll_PID_para[MOTOR_FEED].angle_PID.DeadBand;
    roll_motor->motor_controller.angle_PID.Improve       = roll_PID_para[MOTOR_FEED].angle_PID.Improve;
    roll_motor->motor_controller.angle_PID.IntegralLimit = roll_PID_para[MOTOR_FEED].angle_PID.IntegralLimit;

    roll_motor->motor_controller.speed_PID.Kp            = roll_PID_para[MOTOR_FEED].speed_PID.Kp;
    roll_motor->motor_controller.speed_PID.Ki            = roll_PID_para[MOTOR_FEED].speed_PID.Ki;
    roll_motor->motor_controller.speed_PID.Kd            = roll_PID_para[MOTOR_FEED].speed_PID.Kd;
    roll_motor->motor_controller.speed_PID.MaxOut        = roll_PID_para[MOTOR_FEED].speed_PID.MaxOut;
    roll_motor->motor_controller.speed_PID.DeadBand      = roll_PID_para[MOTOR_FEED].speed_PID.DeadBand;
    roll_motor->motor_controller.speed_PID.Improve       = roll_PID_para[MOTOR_FEED].speed_PID.Improve;
    roll_motor->motor_controller.speed_PID.IntegralLimit = roll_PID_para[MOTOR_FEED].speed_PID.IntegralLimit;
}

static void UpdateRollOk(gimbal_mode_e mode, const DMMotorInstance *motor)
{
    gimbal_feedback_data.roll_ok =
        (mode == GIMBAL_HOLE && motor->measure.total_pos > ROLL_OK_THRESHOLD_RAD);
}

static float UpdateRollTorFeedforward()
{
    // up 为重力矩零位，向下偏转 90° 时前馈为 +3 N·m。
    return 2.0f * sinf(ROLL_UP - roll_motor->measure.total_pos);
}

// 沿用原 CMD 的接管判据和角度。USB 先到下一帧时，不把新前馈拼到旧角度上。
static YawAimRef ReadAimCommand(PitchAimRef *pitch)
{
    static uint64_t last_stamp;
    static uint32_t vision_ms, cmd_ms;
    static uint8_t seen;
    const uint32_t now = HAL_GetTick();
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (SubGetMessage(gimbal_sub, &gimbal_cmd_recv)) cmd_ms = now;
    YawAimRef ref = {.angle_deg = gimbal_cmd_recv.yaw, .stamp_ms = cmd_ms};
    *pitch = (PitchAimRef){.angle_rad = gimbal_cmd_recv.pitch, .stamp_ms = cmd_ms};
    if (NUC_cmd.time_stamp != last_stamp) {
        last_stamp = NUC_cmd.time_stamp;
        vision_ms = now;
        seen = 1;
    }
    if (now - vision_ms > 100u) seen = 0;
    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE &&
        gimbal_cmd_recv.control_type == NUC_CONTROL) {
        ref.source = YAW_VISION;
        if (!seen || !NUC_cmd.shoot) {
            ref.stale = 1;
        } else if (NUC_cmd.time_stamp != last_time_stamp) {
            // 最多沿用上一组完整参考 5 ms，不刷新它的时间戳。
            if (small_yaw_ref.source == YAW_VISION) ref = small_yaw_ref;
            else ref.stale = 1;
            if (NUC_cmd.scanMode == 1 && pitch_ref.active && now - pitch_ref.stamp_ms <= 5u)
                *pitch = pitch_ref;
        } else {
            ref.rate_rad_s = -NUC_cmd.yaw_vel;
            ref.accel_rad_s2 = NUC_cmd.yaw_acc;
            if (NUC_cmd.scanMode == 1) {
                // USB 解码时仅 pitch 已取反；两个导数在这里统一到 IMU 正方向。
                pitch->rate_rad_s = -NUC_cmd.pitch_vel;
                pitch->accel_rad_s2 = -NUC_cmd.pitch_acc;
                pitch->active = 1;
            }
        }
    }
    __set_PRIMASK(mask);
    return ref;
}

static void PublishAimCommand(YawAimRef ref, PitchAimRef pitch)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    small_yaw_ref = ref;
    pitch_ref = pitch;
    // 非自瞄时仍由云台任务给原 PID 设置角度。退出自瞄的首帧由电机任务交接。
    if (ref.source == YAW_LEGACY && yaw_motor->motor_settings.outer_loop_type == ANGLE_LOOP &&
        yaw_motor->stop_flag == MOTOR_ENABLED)
        DJIMotorSetRef(yaw_motor, ref.angle_deg);
    __set_PRIMASK(mask);
}

// 只有电机任务写 Pitch 的外环类型和 pid_ref，避免切换时混用弧度与力矩。
void PitchMotorTick(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const PitchAimRef ref = pitch_ref;
    Motor_Control_Setting_s *setting = &pitch_motor->motor_settings;
    if (pitch_motor->stop_flag == MOTOR_STOP || !ref.active || HAL_GetTick() - ref.stamp_ms > 5u) {
        __set_PRIMASK(mask);
        setting->outer_loop_type = ANGLE_LOOP;
        DMMotorSetRef(pitch_motor, ref.angle_rad);
        g_pitch_aim_mode = 0;
        return;
    }

    const float angle = gimbal_IMU_data->output.INS_angle[INS_PITCH_ADDRESS_OFFSET];
    const float rate = gimbal_IMU_data->INS_data.INS_gyro[INS_PITCH_ADDRESS_OFFSET];
    const float pos = pitch_motor->measure.pos;
    const uint32_t cycles = DWT->CYCCNT;
    const int healthy = pitch_motor->measure.state == 1 &&
        pitch_motor->motor_can_instance->rx_len == 8 &&
        cycles - pitch_motor->feed_cnt <= SystemCoreClock / 100u &&
        cycles - gimbal_IMU_data->BMI088->bias_dwt_cnt <= SystemCoreClock / 200u;
    __set_PRIMASK(mask);

    const PitchAimGains k = {
        .kp = g_pitch_aim_kp, .kd = g_pitch_aim_kd, .ka = g_pitch_aim_ka,
        .gc = g_pitch_aim_gc, .gs = g_pitch_aim_gs,
    };
    const float torque = healthy && CANBusIsHealthy(pitch_motor->motor_can_instance->can_handle)
        ? PitchAimTorque(ref, k, angle, rate, pos, PITCH_DOWN_POS, PITCH_UP_POS) : NAN;
    // OPEN_LOOP 只旁路驱动的串级环和旧重力项，保留驱动停机及离线检查。
    const int valid = isfinite(torque);
    setting->outer_loop_type = OPEN_LOOP;
    pitch_motor->motor_controller.angle_PID.Err = valid ? ref.angle_rad - angle : NAN;
    DMMotorSetRef(pitch_motor, valid ? torque : 0.0f);
    g_pitch_aim_mode = valid ? 1 : 2;
}

// 同一电机任务切换外环和设定值，避免把电流指令当作角度交给串级 PID。
void SmallYawMotorTick(void)
{
    static YawAimState state;
    static uint32_t last_cycles;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const YawAimRef ref = small_yaw_ref;
    if (ref.source != YAW_VISION || yaw_motor->stop_flag == MOTOR_STOP) {
        if (yaw_motor->motor_settings.outer_loop_type == OPEN_LOOP) {
            DJIMotorSetRef(yaw_motor, ref.angle_deg);
            DJIMotorOuterLoop(yaw_motor, ANGLE_LOOP);
            yaw_motor->motor_settings.mpc_type = MPC_SPEED_PARALLEL;
            yaw_motor->motor_settings.feedforward_flag = CURRENT_FEEDFORWARD;
            state = (YawAimState){0};
            g_yaw_aim_out = (YawAimOutput){0};
            g_yaw_aim_mode = YAW_LEGACY;
            g_yaw_aim_real_current = 0;
        }
        __set_PRIMASK(mask);
        return;
    }
    const float yaw = gimbal_IMU_data->output.INS_angle_deg[INS_YAW_ADDRESS_OFFSET];
    const float rate = gimbal_IMU_data->INS_data.INS_gyro[INS_YAW_ADDRESS_OFFSET];
    const uint32_t imu_stamp = gimbal_IMU_data->BMI088->bias_dwt_cnt;
    const uint8_t dlc = yaw_motor->motor_can_instance->rx_len;
    const float feedback_ms = yaw_motor->last_feedback_ms;
    g_yaw_aim_real_current = yaw_motor->measure.real_current;
    const uint32_t cycles = DWT->CYCCNT;
    __set_PRIMASK(mask);
    const float dt = state.source == YAW_VISION ?
        (float)(cycles - last_cycles) / SystemCoreClock : 0.001f;
    last_cycles = cycles;
    const YawAimGains gains = {
        .k_angle_nm_rad = g_yaw_aim_k_angle_nm_rad,
        .k_rate_nms_rad = g_yaw_aim_k_rate_nms_rad,
        .current_to_accel_gain = g_yaw_aim_current_to_accel_gain,
        .ff_enable = g_yaw_aim_ff_enable,
    };
    const int healthy = dlc == 8 && cycles - imu_stamp <= SystemCoreClock / 200u &&
        feedback_ms > 0.0f && DWT_GetTimeline_ms() - feedback_ms <= SEARCH_MOTOR_OFFLINE_TIMEOUT_MS;
    const YawAimOutput out = YawAimStep(&state, ref, gains, yaw, rate, dt, HAL_GetTick(), healthy);
    // 小 Yaw 自瞄直接输出受限电流，不叠加旧并联速度环和旧前馈。
    DJIMotorOuterLoop(yaw_motor, OPEN_LOOP);
    yaw_motor->motor_settings.mpc_type = SELF_PID;
    yaw_motor->motor_settings.feedforward_flag = FEEDFORWARD_NONE;
    yaw_motor->motor_controller.angle_PID.Err = (out.flags & YAW_INVALID) ? NAN : out.error_deg;
    DJIMotorSetRef(yaw_motor, out.command);
    g_yaw_aim_out = out;
    g_yaw_aim_mode = YAW_VISION;
}

#endif

#ifdef CHASSIS_BOARD
#define BIG_YAW_HOLE_ALIGN_TOLERANCE_RAD (5.0f * DEGREE_2_RAD)
#define BIG_YAW_HOLE_ALIGN_CYCLES        500U

// 大 Yaw 始终使用电机反馈，OTHER_FEED 仅作为普通和搜索模式的参数索引。
Motor_PID_Para_s big_yaw_PID_para[2] =
{
    {//0:MOTOR_FEED
        .angle_PID = {
            .Kp            = 8,
            .Ki            = 2,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 3,
            .MaxOut        = 30,
        },
        .speed_PID = {
            .Kp            = 1,
            .Ki            = 0,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 0,
            .MaxOut        = 10,
        },
    },
    {//1:OTHER_FEED
        .angle_PID = {
            .Kp            = 5,
            .Ki            = 0,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 3,
            .MaxOut        = 30,
        },
        .speed_PID = {
            .Kp            = 1.1,
            .Ki            = 0,
            .Kd            = 0,
            .DeadBand      = 0,
            .Improve       = PID_Trapezoid_Intergral | PID_Integral_Limit,
            .IntegralLimit = 0,
            .MaxOut        = 10,
        },
    },
};

static void Iout_reset()
{
    big_yaw_motor->motor_controller.angle_PID.Iout = 0;
    big_yaw_motor->motor_controller.speed_PID.Iout = 0;
}

static void PID_para_set(Feedback_Source_e feed_type)
{
    big_yaw_motor->motor_controller.angle_PID.Kp            = big_yaw_PID_para[feed_type].angle_PID.Kp;
    big_yaw_motor->motor_controller.angle_PID.Ki            = big_yaw_PID_para[feed_type].angle_PID.Ki;
    big_yaw_motor->motor_controller.angle_PID.Kd            = big_yaw_PID_para[feed_type].angle_PID.Kd;
    big_yaw_motor->motor_controller.angle_PID.MaxOut        = big_yaw_PID_para[feed_type].angle_PID.MaxOut;
    big_yaw_motor->motor_controller.angle_PID.DeadBand      = big_yaw_PID_para[feed_type].angle_PID.DeadBand;
    big_yaw_motor->motor_controller.angle_PID.Improve       = big_yaw_PID_para[feed_type].angle_PID.Improve;
    big_yaw_motor->motor_controller.angle_PID.IntegralLimit = big_yaw_PID_para[feed_type].angle_PID.IntegralLimit;

    big_yaw_motor->motor_controller.speed_PID.Kp            = big_yaw_PID_para[feed_type].speed_PID.Kp;
    big_yaw_motor->motor_controller.speed_PID.Ki            = big_yaw_PID_para[feed_type].speed_PID.Ki;
    big_yaw_motor->motor_controller.speed_PID.Kd            = big_yaw_PID_para[feed_type].speed_PID.Kd;
    big_yaw_motor->motor_controller.speed_PID.MaxOut        = big_yaw_PID_para[feed_type].speed_PID.MaxOut;
    big_yaw_motor->motor_controller.speed_PID.DeadBand      = big_yaw_PID_para[feed_type].speed_PID.DeadBand;
    big_yaw_motor->motor_controller.speed_PID.Improve       = big_yaw_PID_para[feed_type].speed_PID.Improve;
    big_yaw_motor->motor_controller.speed_PID.IntegralLimit = big_yaw_PID_para[feed_type].speed_PID.IntegralLimit;
}

static uint8_t SearchMotorIsOnline(const DMMotorInstance *motor)
{
    float now_ms;

    if (motor == NULL || motor->last_feedback_ms <= 0.0f) {
        return 0;
    }

    now_ms = DWT_GetTimeline_ms();
    return (now_ms - motor->last_feedback_ms) <= SEARCH_MOTOR_OFFLINE_TIMEOUT_MS;
}

static void UpdateHoleOk(gimbal_mode_e mode, const DMMotorInstance *motor)
{
    static uint16_t hole_align_cycles;

    // 上板在过洞预备阶段仍发送 GIMBAL_GYRO_MODE。
    if (mode == GIMBAL_GYRO_MODE &&
        fabsf(remainderf(motor->measure.total_pos - BIG_YAW_CHASSIS_ALIGN_POS, PI2)) <= BIG_YAW_HOLE_ALIGN_TOLERANCE_RAD) {
        if (hole_align_cycles < BIG_YAW_HOLE_ALIGN_CYCLES) {
            ++hole_align_cycles;
        }
    } else {
        hole_align_cycles = 0;
    }
    comm_upload_data.HOLE_OK = (hole_align_cycles == BIG_YAW_HOLE_ALIGN_CYCLES);
}

#endif

void GimbalInit()
{
#ifdef GIMBAL_BOARD
    BMI088_Init_Config_s config = {
        .acc_int_config  = {.GPIOx = GPIOC, .GPIO_Pin = GPIO_PIN_4},
        .gyro_int_config = {.GPIOx = GPIOC, .GPIO_Pin = GPIO_PIN_5},
        .heat_pid_config = {
            .Kp            = 0.32f,
            .Ki            = 0.0004f,
            .Kd            = 0,
            .Improve       = PID_IMPROVE_NONE,
            .IntegralLimit = 0.90f,
            .MaxOut        = 0.95f,
        },
        .heat_pwm_config = {
            .htim      = &htim10,
            .channel   = TIM_CHANNEL_1,
            .dutyratio = 0,
            .period    = 5000 - 1,
        },
        .spi_acc_config = {
            .GPIOx      = GPIOA,
            .cs_pin     = GPIO_PIN_4,
            .spi_handle = &hspi1,
        },
        .spi_gyro_config = {
            .GPIOx      = GPIOB,
            .cs_pin     = GPIO_PIN_0,
            .spi_handle = &hspi1,
        },
        .cali_mode = BMI088_LOAD_PRE_CALI_MODE,
        .work_mode = BMI088_BLOCK_PERIODIC_MODE,

    };
    gimbal_IMU_data = INS_Init(BMI088Register(&config)); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    //YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id      = 1,
        },
        .controller_param_init_config = {
            .angle_PID = yaw_PID_para[OTHER_FEED].angle_PID,
            .speed_PID = yaw_PID_para[OTHER_FEED].speed_PID,
            .mpc_speed_PID = {
                .Kp            = 5000,
                .Ki            = 0,
                .Kd            = 0,
                .MaxOut        = 10000,
            },
            .other_angle_feedback_ptr   = &gimbal_IMU_data->output.INS_angle_deg[INS_YAW_ADDRESS_OFFSET], // yaw反馈角度值
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr   = &gimbal_IMU_data->INS_data.INS_gyro[INS_YAW_ADDRESS_OFFSET],
            .mpc_speed_ref_ptr          = &yaw_vel_feedforward,
            .current_feedforward_ptr    = &yaw_tor_feedforward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type       = ANGLE_LOOP,
            .close_loop_type       = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag    = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag      = CURRENT_FEEDFORWARD,
            .mpc_type              = MPC_SPEED_PARALLEL,
        },
        .motor_type = GM6020};
    yaw_motor   = DJIMotorInit(&yaw_config);

    Motor_Init_Config_s pitch_motor_config = {//DM4310
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x02,
            .rx_id = 0x12,
        },
        .motor_type = DM_Motor,
        .controller_param_init_config ={
            .angle_PID = pitch_PID_para[OTHER_FEED].angle_PID,
            .speed_PID = pitch_PID_para[OTHER_FEED].speed_PID,
            .mpc_speed_PID = {
                .Kp = 0.0f,
                .Ki = 0,
                .Kd = 0,
                .MaxOut = 0,
            },
             .other_angle_feedback_ptr = &gimbal_IMU_data->output.INS_angle[INS_PITCH_ADDRESS_OFFSET], // pitch反馈弧度制
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &gimbal_IMU_data->INS_data.INS_gyro[INS_PITCH_ADDRESS_OFFSET],
            // .speed_feedforward_ptr = &pitch_vel_feedforward,
            .current_feedforward_ptr = &pitch_tor_feedforward,
            .mpc_speed_ref_ptr = &pitch_vel_feedforward,

        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type       = ANGLE_LOOP,
            .close_loop_type       = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag    = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .feedforward_flag      = CURRENT_FEEDFORWARD,
            .mpc_type              = SELF_PID,
            .feedforward_flag      = CURRENT_FEEDFORWARD,
            // .mpc_type              = MPC_SPEED_PARALLEL,
            .control_range = {
                .P_max = 12.5,
                .V_max = 30,
                .T_max = 10,
            },
        },
    };
    pitch_motor = DMMotorInit(&pitch_motor_config);

    Motor_Init_Config_s roll_motor_config = {//DM4340
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x01,
            .rx_id = 0x11,
        },
        .motor_type = DM_Motor,
        .controller_param_init_config = {
            .angle_PID = roll_PID_para[MOTOR_FEED].angle_PID,
            .speed_PID = roll_PID_para[MOTOR_FEED].speed_PID,
            .current_feedforward_ptr = &roll_tor_feedfoeward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type       = ANGLE_LOOP,
            .close_loop_type       = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag    = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .feedforward_flag      = CURRENT_FEEDFORWARD,
            .mpc_type              = SELF_PID,
            .control_range = {
                .P_max = 12.5,
                .V_max = 10,
                .T_max = 28,
            },
        },
    };
    roll_motor = DMMotorInit(&roll_motor_config);
#endif
#ifdef CHASSIS_BOARD
    Motor_Init_Config_s big_yaw_motor_config = {//DM6006
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x01,
            .rx_id = 0x11,
        },
        .motor_type = DM_Motor,
        .controller_param_init_config ={
            .angle_PID = big_yaw_PID_para[OTHER_FEED].angle_PID,
            .speed_PID = big_yaw_PID_para[OTHER_FEED].speed_PID,
            .speed_feedforward_ptr = &base_yaw_vel_feedforward,
        },
        .controller_setting_init_config ={
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type       = ANGLE_LOOP,
            .close_loop_type       = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag    = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = SPEED_FEEDFORWARD,
            .control_range = {
                .P_max = 12.5663704,
                .V_max = 45,
                .T_max = 12,
            },
            
        },
    };
    big_yaw_motor = DMMotorInit(&big_yaw_motor_config);
#endif
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}
float pitch_target,big_yaw_target;
float big_yaw_kp = 5;
float big_yaw_fetch_angle;
int32_t big_yaw_fetch_angle_single;
// base_yaw_tilt_s base_yaw_tilt;
uint8_t last_NUC_detect = 0;
gimbal_mode_e last_gimbal_mode = GIMBAL_ZERO_FORCE;


/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // if (yaw_motor == NULL || pitch_motor == NULL || big_yaw_motor == NULL) {
    //     return;
    // }

    // 获取云台控制数据
    // 后续增加未收到数据的处理
#ifdef GIMBAL_BOARD
    PitchAimRef pitch;
    YawAimRef yaw_ref = ReadAimCommand(&pitch);
    pitch_tor_feedforward_ori = 1.0f * cosf(gimbal_IMU_data->output.INS_angle[INS_PITCH_ADDRESS_OFFSET]);
    roll_tor_feedfoeward = UpdateRollTorFeedforward();
    if(gimbal_cmd_recv.control_type == NUC_CONTROL)
    {
        pitch_vel_feedforward   = NUC_cmd.pitch_vel;
        pitch_tor_feedforward   = pitch_tor_feedforward_ori;
        pitch_motor->motor_controller.mpc_speed_PID.MaxOut = 0;
    }
    else
    {
        pitch_vel_feedforward   = 0;
        pitch_tor_feedforward   = pitch_tor_feedforward_ori;
        pitch_motor->motor_controller.mpc_speed_PID.MaxOut = 0;
        yaw_vel_feedforward     = 0;
        yaw_tor_feedforward     = 0;
        yaw_motor->motor_controller.mpc_speed_PID.MaxOut = 0;
    }
    if(NUC_cmd.shoot != 0 && last_NUC_detect == 0)
    {
        yaw_motor->motor_controller.angle_PID.Iout = 0;
        yaw_motor->motor_controller.speed_PID.Iout = 0;
    }
    switch (gimbal_cmd_recv.gimbal_mode) {
        // 停止
        case GIMBAL_ZERO_FORCE:
            DJIMotorStop(yaw_motor);
            DMMotorStop(pitch_motor);
            DMMotorStop(roll_motor);
            yaw_motor->motor_controller.angle_PID.Iout      = 0;
            pitch_motor->motor_controller.angle_PID.Iout    = 0;
            pitch_motor->motor_controller.speed_PID.Iout    = 0;
            break;
        //使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
        case GIMBAL_GYRO_MODE:
        case GIMBAL_SEARCH_MODE:
            if(last_gimbal_mode != gimbal_cmd_recv.gimbal_mode)
            {
                Iout_reset();
                PID_para_set(OTHER_FEED);
            }
            DJIMotorEnable(yaw_motor);
            DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);

            DMMotorEnable1(pitch_motor);
            DMMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DMMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);

            DMMotorEnable1(roll_motor);
            DMMotorChangeFeed(roll_motor, ANGLE_LOOP, MOTOR_FEED);
            DMMotorChangeFeed(roll_motor, SPEED_LOOP, MOTOR_FEED);
            DMMotorSetRef(roll_motor, gimbal_cmd_recv.roll);

            // DJIMotorStop(yaw_motor);
            // DMMotorStop(pitch_motor);
            // DMMotorStop(roll_motor);
            break;
        case GIMBAL_HOLE:
            if(last_gimbal_mode != GIMBAL_HOLE)
            {
                Iout_reset();
                PID_para_set(MOTOR_FEED);
            }
            DJIMotorEnable(yaw_motor);
            DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, MOTOR_FEED);
            DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, MOTOR_FEED);
            yaw_ref.angle_deg = YAW_BIG_YAW_ALIGN_ECD * ECD_ANGLE_COEF_DJI +
                                360.0f * roundf((yaw_motor->measure.total_angle -
                                                YAW_BIG_YAW_ALIGN_ECD * ECD_ANGLE_COEF_DJI) / 360.0f);
            
            DMMotorEnable1(pitch_motor);
            DMMotorChangeFeed(pitch_motor, ANGLE_LOOP, MOTOR_FEED);
            DMMotorChangeFeed(pitch_motor, SPEED_LOOP, MOTOR_FEED);
            pitch.angle_rad = roll_motor->measure.pos < ROLL_PRE ? PITCH_DOWN_POS : PITCH_HORIZON_POS;

            DMMotorEnable1(roll_motor);
            DMMotorChangeFeed(roll_motor, ANGLE_LOOP, MOTOR_FEED);
            DMMotorChangeFeed(roll_motor, SPEED_LOOP, MOTOR_FEED);
            DMMotorSetRef(roll_motor, gimbal_cmd_recv.roll);
            // DJIMotorStop(yaw_motor);
            // DMMotorStop(pitch_motor);
            // DMMotorStop(roll_motor);
            break;
        default:
            break;
    }
    PublishAimCommand(yaw_ref, pitch);
    last_NUC_detect = NUC_cmd.shoot;
    if(yaw_motor->dt < 0.1) gimbal_feedback_data.gimbal_online = 1;
    else gimbal_feedback_data.gimbal_online = 0;
    gimbal_feedback_data.gimbal_imu_data              = gimbal_IMU_data;
    gimbal_feedback_data.pitch_motor_pos              = pitch_motor->measure.pos;
    gimbal_feedback_data.yaw_ecd                      = yaw_motor->measure.ecd;
    UpdateRollOk(gimbal_cmd_recv.gimbal_mode, roll_motor);
#endif

#ifdef CHASSIS_BOARD
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    UpdateHoleOk(gimbal_cmd_recv.gimbal_mode, big_yaw_motor);

    if(last_gimbal_mode != GIMBAL_SEARCH_MODE && gimbal_cmd_recv.gimbal_mode == GIMBAL_SEARCH_MODE)
        big_yaw_target = big_yaw_motor->measure.total_pos;
    if(gimbal_cmd_recv.gimbal_mode == GIMBAL_SEARCH_MODE)
    {
        if (SearchMotorIsOnline(big_yaw_motor)) {
            big_yaw_target -= 2.0f * 0.001f;
            big_yaw_target -= speed_measure.real_wz * 0.001f;
        }
        big_yaw_kp = 10.0f;
    }
    else
    {
        big_yaw_target = big_yaw_motor->measure.total_pos - comm_cmd_data.yaw_diff;
        big_yaw_kp = 7.0f + (fabsf(comm_cmd_data.yaw_diff) > PI / 3.0f ? PI / 3.0f : fabsf(comm_cmd_data.yaw_diff)) / (PI / 3.0f) * 3.0f;
    }

    base_yaw_vel_feedforward = -speed_measure.real_wz;
    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode) {
        // 停止
        case GIMBAL_ZERO_FORCE:
            DMMotorStop(big_yaw_motor);
            big_yaw_motor->motor_controller.angle_PID.Iout  = 0;
            break;
        //使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
        case GIMBAL_GYRO_MODE:
        case GIMBAL_SEARCH_MODE:
            if(last_gimbal_mode != gimbal_cmd_recv.gimbal_mode)
            {
                Iout_reset();
                PID_para_set(OTHER_FEED);
                big_yaw_motor->motor_settings.feedforward_flag = SPEED_FEEDFORWARD;
            }
            DMMotorEnable1(big_yaw_motor);
            // DMMotorStop(big_yaw_motor);
            big_yaw_motor->motor_controller.angle_PID.Kp = big_yaw_kp;
            big_yaw_motor->motor_controller.pid_ref = big_yaw_target;
            break;
        case GIMBAL_HOLE:
            if(last_gimbal_mode != GIMBAL_HOLE)
            {
                const float pos = big_yaw_motor->measure.total_pos;
                Iout_reset();
                PID_para_set(MOTOR_FEED);
                big_yaw_motor->motor_settings.feedforward_flag = FEEDFORWARD_NONE;
                // 进入过洞时锁定最近一圈的等效对齐位置。
                DMMotorSetRef(big_yaw_motor, pos - remainderf(pos - BIG_YAW_CHASSIS_ALIGN_POS, PI2));
            }
            DMMotorEnable1(big_yaw_motor);
            // DMMotorStop(big_yaw_motor);
            break;
        default:
            break;
    }
    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    // ...
    
    // 设置反馈数据,主要是imu和yaw的ecd
    
    big_yaw_fetch_angle = big_yaw_motor->measure.pos * RAD_2_DEGREE;
    big_yaw_fetch_angle_single = ((int32_t)big_yaw_fetch_angle + 180) % 360;
    if(big_yaw_fetch_angle_single < 0) big_yaw_fetch_angle_single += 360;
    gimbal_feedback_data.yaw_motor_single_round_angle = (uint16_t)big_yaw_fetch_angle_single; // 推送消息
    
    // gimbal_feedback_data.base_yaw_tilt                = GetBaseYawTilt();
#endif
    last_gimbal_mode = gimbal_cmd_recv.gimbal_mode;
    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
