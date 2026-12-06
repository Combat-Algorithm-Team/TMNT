#ifndef DMmotor_H
#define DMmotor_H

#include "stdint.h"
#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "daemon.h"
#define MIT_mode 0x000
#define DM_MOTOR_MX_CNT 4 // 最多允许4个DM电机使用多电机指令,挂载在一条总线上
// #define P_MIN -12.5f
// #define P_MAX 12.5f
// #define V_MIN -30.0f
// #define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
// #define T_MIN -10.0f
// #define T_MAX 10.0f

typedef struct 
{
	uint8_t mode;
	float pos_set;
	float vel_set;
	float tor_set;
	float kp_set;
	float kd_set;
}motor_ctrl_t;
typedef struct 
{
	int id;
	int state;
	int p_int;
	int v_int;
	int t_int;
	int kp_int;
	int kd_int;
	float pos;
	float vel;
	float tor;
	float Kp;
	float Kd;
	float Tmos;
	float Tcoil;
	float last_pos;
	int total_round;
	float total_pos;
}motor_fbpara_t;



typedef struct
{
    Motor_Type_e motor_type;        // 电机类型
    Motor_Control_Setting_s motor_settings; // 电机设置
    Motor_Controller_s motor_controller;    // 电机控制器
    CANInstance *motor_can_instance; // 电机CAN实例
   	motor_ctrl_t ctrl;
	motor_ctrl_t cmd;
    motor_fbpara_t measure;            // 电机测量值
   	Motor_Working_Type_e stop_flag; // 启停标志
    DaemonInstance *daemon;
    uint32_t feed_cnt;
    float dt;
    float last_feedback_ms;
    float next_probe_ms;
    uint8_t offline_log_flag;
    uint32_t probe_send_count;
    uint8_t position_limit_enabled;
    float position_min;
    float position_max;
} DMMotorInstance;

// 电机回传信息结构体

/**
 * @brief 初始化DM电机
 *
 * @param config 电机配置
 * @return DMMotorInstance* 返回实例指针
 */
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);
void DMMotorControl();
void DMMotorSetRef(DMMotorInstance *motor, float ref);

/**
 * @brief 切换DM电机角度环或速度环的反馈来源
 *
 * @param motor 要切换反馈数据来源的电机
 * @param loop 要切换的控制闭环,仅支持ANGLE_LOOP或SPEED_LOOP
 * @param type 目标反馈来源,MOTOR_FEED或OTHER_FEED
 * @note 使用OTHER_FEED前,需在初始化时设置对应的外部反馈数据指针
 */
void DMMotorChangeFeed(DMMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type);

/**
 * @brief 设置电机位置软限位，达到限位后仅禁止继续向外输出力矩
 *
 * @param motor 电机实例
 * @param min_position 最小位置，单位rad
 * @param max_position 最大位置，单位rad
 */
void DMMotorSetPositionLimit(DMMotorInstance *motor, float min_position, float max_position);

void DMMotorEnableMode(DMMotorInstance *motor);
void DMMotorSetTorque(DMMotorInstance *motor, float torque); // 设置力矩
void DMMotorStop(DMMotorInstance *motor);
void DMMotorEnable1(DMMotorInstance *motor);
void DMMotorSetPos(DMMotorInstance *motor, float pos, float vel);
#endif // DMmotor_H
