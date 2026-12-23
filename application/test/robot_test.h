/**
 * @file robot_TEST.c
 * @author Smoaflie
 * @version 0.1
 * @date 2024-01-07
 * @introduce 调试用
 * 因为原封装的变量都使用了static修饰，故采用指针传入的方式进行按需调试
 * 
 * Copyright (c) 2023 by Alliance-EC, All Rights Reserved.
 *
 */
#include "main.h"
#include "stdbool.h"
#include "arm_math.h"
#include "referee_protocol.h"
#ifndef TEST_H
#define TEST_H


// void TEST_Init();
// void TEST_Task();
//DMA发送配置
#define DMA_Stream_NUC_TX DMA2_Stream7
#define DMA_Stream_NUC_RX DMA2_Stream2


#define NUC_TX_BUFF_SIZE  SEND_DATA_SIZE
#define SEND_DATA_SIZE    sizeof(vision_send_t)
#define RECEIVE_DATA_SIZE sizeof(vision_receive_t)
#define NAVIGATION_RECEIVE_DATA_SIZE sizeof(navigation_receive_t)
#define REFEREE_SEND_DATA_SIZE sizeof(referee_send_t)

#define FRAME_HEADER    0X5A
#define FRAME_END		0X55

#define SENTRY_REFEREE_CMD_ID      0x0120
#define SENTRY_REFEREE_RECEIVER_ID 0x8080
#define SENTRY_REFEREE_DATA_LEN    (Interactive_Data_LEN_Head + sizeof(sentry_cmd_t))

// #define NUC_RX_BUFF_SIZE 7+RECEIVE_DATA_SIZE  //NUC通信缓存大小
#define NUC_RX_BUFF_SIZE RECEIVE_DATA_SIZE
#define NUC_TX_BUFF_SIZE SEND_DATA_SIZE

typedef enum
{
	TERRAIN_NORMAL,
	TERRAIN_FORTRESS,	//堡垒
	TERRAIN_BUMP,		//起伏路段
}terrain_state_e;

typedef struct 
{
    /* data */
    float vx;
    float vy;
    float wz;
	float pitch;
	float pitch_vel;
	float pitch_acc;
	float yaw;
	float yaw_vel;
	float yaw_acc;
	int shoot;
	int16_t delay;
	uint64_t time_stamp;
	uint64_t navi_time_stamp;
	uint8_t scanMode;// 0 空闲，1 自瞄，2 小符，3 大符
	uint8_t rotateMode;
	uint8_t sentry_status;
	terrain_state_e terrain_state;
	uint8_t roll_status; // 0 直立，1 放倒
}NUC_cmd_t;

#pragma pack(1) // 压缩结构体,取消字节对齐

typedef struct
{
	uint8_t head;
	uint8_t cmdid;
	float DWT_stamp;

	uint8_t mode; // 视觉模式，0 空闲，1 自瞄，2 小符，3 大符
	float quat[4];
	float pitch;
	float pitch_gyro;
	float yaw;
	float yaw_gyro;
	float Yaw_diff;
	float bullet_speed;
	uint16_t load_count;

	uint8_t roll_status; // 0 直立，1 放倒，2 过渡或未确认到位
	uint8_t reserve[11];
	uint8_t end;
	uint16_t check_sum;
}vision_send_t;

typedef struct
{
	uint8_t head;
	uint8_t cmd_id;
	uint64_t time_stamp;
	uint8_t fireadvise;//0：未识别到 1：识别到、不开火 2：开火
	float pitch;
	float pitch_vel;
	float pitch_acc;
	float yaw;
	float yaw_vel;
	float yaw_acc;
	uint8_t reserve[26];
	uint16_t check_sum;
	uint8_t end;
}vision_receive_t;

typedef struct
{
	uint8_t head;
	uint8_t cmd_id;
	uint64_t time_stamp;
	uint8_t chassis_status;	//底盘状态：小陀螺转速
	uint8_t sentry_status;	//姿态信息 1：进攻姿态 2：防御姿态 3：移动姿态
	uint8_t scanmode; // 0 空闲，1 自瞄，2 小符，3 大符
	float vx;
	float vy;
	uint8_t roll_status; // 0 直立，1 放倒
	uint8_t fortress_mode;
	uint8_t bump_mode;
	uint8_t reserve[37];
	uint16_t check_sum;
	uint8_t end;
}navigation_receive_t;

typedef struct
{
	uint8_t head;
	uint8_t cmdid; // 0x04：裁判数据帧
	float DWT_stamp;

	uint16_t referee_cmdid; // 偏移6：原始裁判cmdid，小端
	uint8_t data[40]; // 偏移8：原始数据段，0x020B完整40字节，其余尾部补零

	uint8_t reserve[13];
	uint8_t end;
	uint16_t check_sum; // 前62字节累加和，小端
}referee_send_t;
#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)


void NUC_Send_Data();
// void data_transition(void);
void NUC_init(void);
// void daemon_NUC();
void NUC_offline();
// void Decision_Tree();
void USB_Decode(uint16_t len);
#endif
