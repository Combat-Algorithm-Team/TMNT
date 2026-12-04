#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "DMmotor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "tool.h"
#include "referee_UI.h"

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r, *loader; // 拨盘电机
extern DMMotorInstance *pitch_motor;
static ramp_t fric_on_ramp;
static ramp_t fric_off_ramp;

static Publisher_t *shoot_pub;
static Subscriber_t *shoot_sub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;         // 来自cmd的发射控制信息
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;


extern referee_info_t referee_info;           // 裁判系统数据

float d_watch;
uint8_t infraredSensor = 0,lastInfraredSensor = 0;
void ShootInit()
{
    #ifdef GIMBAL_BOARD
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp            = 1,
                .Ki            = 0,
                .Kd            = 0,
                .Improve       = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut        = 20000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type    = SPEED_LOOP,
            .close_loop_type    = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id                               = 1; // 左摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag   = MOTOR_DIRECTION_NORMAL;

    friction_l                                                          = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id                               = 3; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag   = MOTOR_DIRECTION_REVERSE;
    friction_r                                                          = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = 
    {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id      = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp     = 120,//50, // 11
                .Ki     = 0,
                .Kd     = 3,
                .Improve       = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 150000, // 200,
            },
            .speed_PID = {
                .Kp            = 1, // 10
                .Ki            = 0, // 1
                .Kd            = 0,
                .Improve       = PID_Integral_Limit,
                .IntegralLimit = 3000,
                .MaxOut        = 10000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, 
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type    = ANGLE_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type    = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M2006 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);

    shoot_cmd_recv.shoot_mode = SHOOT_ON; // 初始化后摩擦轮进入准备模式,也可将右拨杆拨至上一次来手动开启

    
    ramp_init(&fric_on_ramp, 300);

    // if (friction_l != NULL) {
    //     DJIMotorStop(friction_l);
    // }
    // if (friction_r != NULL) {
    //     DJIMotorStop(friction_r);
    // }
    // if (loader != NULL) {
    //     DJIMotorStop(loader);
    // }

    lastInfraredSensor = HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_11);
    #endif
    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

float Block_Time;        // 堵转时间
float Reverse_Time;      // 反转时间
float current_record[6]; // 第五个为最近的射速 第六个为平均射速
float Block_Status;      // 拨弹盘状态
/**
 * @brief 堵转，弹速检测
 *
 */
static void Load_Reverse()
{
    // 获取拨弹盘转速
    current_record[0] = current_record[1];
    current_record[1] = current_record[2];
    current_record[2] = current_record[3];
    current_record[3] = current_record[4];
    current_record[4] = loader->measure.real_current; // 第五个为最近的拨弹盘電流
    current_record[5] = (current_record[0] + current_record[1] + current_record[2] + current_record[3] + current_record[4]) / 5.0;

    if (current_record[5] > 7000) {//9900
        Block_Time++;
    }
    else
        Block_Time = 0;

    // 反转
    if (Reverse_Time >= 1) {
        shoot_cmd_recv.load_mode = LOAD_REVERSE;
        Reverse_Time++;

        // 反转时间
        if (Reverse_Time >= 300) {
            Reverse_Time = 0;
            Block_Time   = 0;
        }
    }

    // 电流较大恢复正转
    if (loader->measure.real_current < -2000) {
        Reverse_Time = 0;
        Block_Time   = 0;
    }

    else {
        // 堵转时间5*发射任务周期（5ms）= 25ms
        if (Block_Time > 200) {
            Reverse_Time = 1;
        }
    }
}

int heat_control    = 0; // 热量控制
float local_heat    = 0;  // 本地热量
int One_bullet_heat = SHOOT_ONE_BULLET_HEAT; // 打一发消耗热量
int32_t shoot_count;      // 已发弹量
// 热量控制算法
static void Shoot_Fric_data_process(void)
{
    /*----------------------------------变量常量------------------------------------------*/
    static bool bullet_waiting_confirm = false;                         // 等待比较器确认
    float data                         = friction_l->measure.speed_aps; // 获取摩擦轮转速
    static uint16_t data_histroy[MAX_HISTROY];                          // 做循环队列
    static uint8_t head = 0, rear = 0;                                  // 队列下标
    float moving_average[2];                                            // 移动平均滤波
    uint8_t data_num;                                                   // 循环队列元素个数
    float derivative;                                                   // 微分
    /*-----------------------------------逻辑控制-----------------------------------------*/
    data = abs(data);
    /*入队*/
    data_histroy[head] = data;
    head++;
    head %= MAX_HISTROY;
    /*判断队列数据量*/
    data_num = (head - rear + MAX_HISTROY) % MAX_HISTROY;
    if (data_num >= Fliter_windowSize + 1) // 队列数据量满足要求
    {
        moving_average[0] = 0;
        moving_average[1] = 0;
        /*同时计算两个滤波*/
        for (uint8_t i = rear, j = rear + 1, index = rear; index < rear + Fliter_windowSize; i++, j++, index++) {
            i %= MAX_HISTROY;
            j %= MAX_HISTROY;
            moving_average[0] += data_histroy[i];
            moving_average[1] += data_histroy[j];
        }
        moving_average[0] /= Fliter_windowSize;
        moving_average[1] /= Fliter_windowSize;
        /*滤波求导*/
        derivative = moving_average[1] - moving_average[0];
        d_watch    = derivative;
        /*导数比较*/
        if (derivative < -200) {
            bullet_waiting_confirm = true;
        } else if (derivative > 30) {
            if (bullet_waiting_confirm == true) {
                local_heat += One_bullet_heat; // 确认打出
                shoot_count++;
                bullet_waiting_confirm = false;
            }
        }
        rear++;
        rear %= MAX_HISTROY;
    }
}

static int one_bullet;
// static ramp_t fric_on_ramp;
// static ramp_t fric_off_ramp;
float fric_speed = 0; // 摩擦轮转速参考值
uint32_t shoot_heat_count[2];
static float target_fric_speed = 37000;
loader_mode_e last_load_mode = LOAD_STOP;
loader_state_e loader_state = LOAD_UNINIT;
float loader_initial_offset = 0;
float loader_pitch_offset = 0;
float loader_offset = 1700;
int32_t load_count = 0;
float cool_down_time = 0;
float load_time_ms = 0;

static void BulletSpeedStabilizer()
{
    static float last_bullet_speed = 0.0f;
    static float current_target_fric_speed = 37000.0f;

    float bullet_speed = referee_info.ShootData.initial_speed;


    target_fric_speed = current_target_fric_speed;

    if (bullet_speed <= 10.0f || bullet_speed == last_bullet_speed) {
        return;
    }

    last_bullet_speed = bullet_speed;

    if (bullet_speed > 24.0f) {
        current_target_fric_speed -= 10.0f;
    } else if (bullet_speed < 20.0f) {
        current_target_fric_speed += 10.0f;
    }

    if (current_target_fric_speed > 39000.0f) {
        current_target_fric_speed = 39000.0f;
    } else if (current_target_fric_speed < 35000.0f) {
        current_target_fric_speed = 35000.0f;
    }

    target_fric_speed = current_target_fric_speed;
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    // if (friction_l == NULL || friction_r == NULL || loader == NULL) {
    //     return;
    // }

    static float shoot_speed;
#ifdef GIMBAL_BOARD
    infraredSensor = HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_11);

    if(loader_state == LOAD_UNINIT && loader->measure.ecd != 0) //确认已连接到拨盘
    {
        loader_initial_offset = loader->measure.total_angle;
        load_count = 0;
        loader_state = LOAD_REINIT;
    }
    if(loader_state == LOAD_REINIT && infraredSensor && !lastInfraredSensor)
    {
        loader_initial_offset = loader->measure.total_angle;
        load_count = 0;
        loader_state = LOAD_INFRARED_INIT;
    }
    lastInfraredSensor = infraredSensor;
    loader_pitch_offset = 0;//pitch motor related

    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF) {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
    } else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        DJIMotorEnable(loader);
    }
    cool_down_time = 1000 / shoot_cmd_recv.shoot_rate;
    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使用(以及英雄的射击大部分处于单发)
    if (hibernate_time + dead_time > DWT_GetTimeline_ms())
        return;

    Load_Reverse();
    
    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (shoot_cmd_recv.load_mode) {
        // 停止拨盘
        case LOAD_STOP:
            // DJIMotorSetRef(loader, 0); // 同时设定参考值为0,这样停止的速度最快
            DJIMotorSetRef(loader, load_count * LOADER_ANGLE_PER_BULLET + loader_initial_offset + loader_offset + loader_pitch_offset);
            shoot_heat_count[0] = shoot_count;
            shoot_heat_count[1] = shoot_heat_count[0];
            one_bullet          = 0;
            break;
        // 激活能量机关
        case LOAD_1_BULLET:
            hibernate_time      = DWT_GetTimeline_ms(); // 记录触发指令的时间
            dead_time           = 150;
            shoot_heat_count[1] = shoot_count;
            if(last_load_mode == LOAD_STOP)
            {
                if(((load_count-1) * LOADER_ANGLE_PER_BULLET + loader_initial_offset + loader_offset + loader_pitch_offset
                - loader->measure.total_angle)<0)
                    load_count++ ;
            }
            DJIMotorSetRef(loader, load_count * LOADER_ANGLE_PER_BULLET + loader_initial_offset + loader_offset + loader_pitch_offset);
            break;
        // 连发模式
        case LOAD_BURSTFIRE:
            if((DWT_GetTimeline_ms() - load_time_ms) > cool_down_time)
            {
                if(((load_count-1) * LOADER_ANGLE_PER_BULLET + loader_initial_offset + loader_offset + loader_pitch_offset
                - loader->measure.total_angle)<0)
                    load_count++ ;
                load_time_ms = DWT_GetTimeline_ms();
            }
            DJIMotorSetRef(loader, load_count * LOADER_ANGLE_PER_BULLET + loader_initial_offset + loader_offset + loader_pitch_offset);
            break;
        case LOAD_REVERSE:
            DJIMotorSetRef(loader,loader->measure.total_angle - LOADER_ANGLE_PER_BULLET );
            break;
        default:
            while (1); // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }
    last_load_mode = shoot_cmd_recv.load_mode;
    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    BulletSpeedStabilizer();
    if (shoot_cmd_recv.friction_mode == FRICTION_ON) {
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        fric_speed = (shoot_speed + (target_fric_speed - shoot_speed) * ramp_calc(&fric_on_ramp));
        ramp_init(&fric_off_ramp, 300);
    } else if (shoot_cmd_recv.friction_mode == FRICTION_OFF) {
        fric_speed = (shoot_speed + (0 - shoot_speed) * ramp_calc(&fric_off_ramp));
        // ramp_init(&fric_on_ramp, 300);
    }

    DJIMotorSetRef(friction_l, fric_speed);
    DJIMotorSetRef(friction_r, fric_speed);
    shoot_speed = fric_speed;

    // 反馈数据
    memcpy(&shoot_feedback_data.shooter_local_heat, &local_heat, sizeof(float));
    memcpy(&shoot_feedback_data.shooter_heat_control, &heat_control, sizeof(int));
#endif
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}
volatile static uint32_t cool_cnt = 0;
/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM14 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    /* USER CODE BEGIN Callback 0 */

    /* USER CODE END Callback 0 */
    if (htim->Instance == TIM14) {
        HAL_IncTick();
    }
    /* USER CODE BEGIN Callback 1 */
    if (htim->Instance == TIM6) {
#ifdef GIMBAL_BOARD
        /*-------------------------------------------热量控制部分---------------------------------------------*/
        cool_cnt++;
        local_heat -= (shoot_cmd_recv.shooter_heat_cooling_rate / 1000.0f); // 1000Hz冷却
        if (local_heat < 0) {
            local_heat = 0;
        }
        if (shoot_cmd_recv.shooter_referee_heat - shoot_cmd_recv.shooter_cooling_limit >= 15) // 裁判系统判断已经超了热量
        {
            local_heat = shoot_cmd_recv.shooter_referee_heat;
        }
        if (friction_l != NULL) {
            Shoot_Fric_data_process();
        }
#endif
    }
    /* USER CODE END Callback 1 */
}
