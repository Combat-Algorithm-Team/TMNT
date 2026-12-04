#ifndef COMM_H
#define COMM_H

#include <stdint.h>

#include "usart.h"
#include "robot_def.h"
#include "referee_protocol.h"

#define COMM_UART_HANDLE    (&huart1)
#define COMM_RX_BUF_SIZE    64
#define COMM_TX_BUF_SIZE    64
#define COMM_WATCHDOG_TIMEOUT_MS 100U
#define COMM_HEADER         0xB7

#define COMM_CMD_SIZE       sizeof(comm_cmd_t)
#define COMM_UPDATA_SIZE    sizeof(comm_upload_t)
#define REFEREE_CMD_SIZE    sizeof(referee_cmd_t)

typedef void (*CommRxCallback_t)(const uint8_t *buf);

typedef struct
{
    USARTInstance *uart;
    uint8_t rx_buf[COMM_RX_BUF_SIZE];
    uint8_t tx_buf[COMM_TX_BUF_SIZE];
    uint8_t rx_updated;
    uint8_t online;
    uint32_t last_feed_ms;
    CommRxCallback_t rx_cb;
} CommInstance_t;

#pragma pack(1) // 压缩结构体,取消字节对齐
typedef struct
{
    uint8_t head;
    float vx;
    float vy;
    float wz;
    uint8_t chassis_mode;
    int8_t chassis_rotate_speed;
    uint8_t gimbal_mode;
    float yaw_diff;
    uint8_t navi_stamp;
    uint8_t sentry_status;
    uint8_t rune_request;
    uint8_t terrain_state;
    uint8_t revive_suppression;
    uint8_t reserve[2];
    float debug_1;
    uint8_t referee_cmd[32];
    uint8_t crc8;
} comm_cmd_t;

typedef struct
{
    uint8_t head;
    float real_vx;
    float real_vy;
    float bullet_speed;
    uint16_t shooter_heat_cooling_rate;
    uint16_t shooter_referee_heat;
    uint16_t shooter_cooling_limit;
    float cap_voltage;
    uint8_t HOLE_OK;
    uint8_t reserve[3];
    float debug_1;
    // uint8_t reserve[8];
    uint8_t referee_upload[32]; // 前2字节为小端cmdid，随后为数据段，尾部补零
    uint8_t crc8;
} comm_upload_t;

// 0x020B上行数据段：去除原协议中的4个float保留字段。
typedef struct
{
    float heavyengineer_x;
    float heavyengineer_y;
    float standard_3_x;
    float standard_3_y;
    float standard_4_x;
    float standard_4_y;
} referee_upload_ground_position_t;

typedef struct
{
    uint8_t cmdid;
    // uint8_t ally_power_rune_active; 
    uint8_t reserve[31];
}referee_cmd_t;

typedef struct
{
    uint16_t projectile_allowance_17mm_exchanged;
    uint8_t projectile_exchange_count;
    uint8_t hp_exchange_count;
    uint8_t free_revive_availible;
    uint8_t immediate_revive_available;
    uint16_t immediate_revive_gold_cost;
    uint8_t disengage_state;
    uint16_t projectile_allowance_17mm_exchange_remaining;
    uint8_t current_state;
    uint8_t ally_power_rune_state;
}sentry_feedback_t;

typedef struct
{
	xFrameHeader FrameHeader;
	uint16_t CmdID;
	ext_student_interactive_header_data_t datahead;
	sentry_cmd_t data;
	uint16_t frametail;
}sentry_referee_send_t;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

void CommInit(void);
uint8_t CommSendDMA(const uint8_t *data, uint16_t len);
const uint8_t *CommGetRxBuffer(void);
uint8_t CommHasNewData(void);
void CommClearRxFlag(void);
void CommSetRxCallback(CommRxCallback_t cb);
uint8_t CommIsOnline(void);
void CommRestartRx(void);
void CommSend(void);

#endif
