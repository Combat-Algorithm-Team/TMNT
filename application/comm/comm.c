#include "comm.h"

#include <string.h>
#include "message_center.h"
#include "rm_referee.h"
#include "bsp_dwt.h"
#include "bsp_usart.h"
#include "dji_motor.h"
#include "crc_ref.h"
#include "DMmotor.h"
#include "robot_test.h"

#define COMM_OFFLINE_HANDLE_INTERVAL_MS 100U

static Subscriber_t *chassis_monitor_sub;                   // 用于订阅底盘控制命令
static Subscriber_t *gimbal_monitor_sub;                  // cmd控制消息订阅者
static Subscriber_t *shoot_monitor_sub;

static Chassis_Ctrl_Cmd_s chassis_cmd_monitor;         // 底盘接收到的控制命令
static Gimbal_Ctrl_Cmd_s gimbal_cmd_monitor;         // 来自cmd的控制信息
static Shoot_Ctrl_Cmd_s shoot_cmd_monitor;         // 来自cmd的发射控制信息

comm_cmd_t comm_cmd_data = {};
comm_upload_t comm_upload_data = {};
static referee_cmd_t referee_cmd = {};
sentry_referee_send_t Sentry_Referee_Send = {};
static uint8_t Sentry_Energy_Confirm = 0;
sentry_feedback_t Sentry_Feedback = {};

extern referee_info_t referee_info;           // 裁判系统数据
extern DJIMotorInstance *yaw_motor;
extern chassis_speed_measure_t speed_measure;
extern DMMotorInstance *big_yaw_motor;
extern NUC_cmd_t NUC_cmd;
extern navigation_receive_t Navigation_Receive;
static CommInstance_t comm_instance;
static uint32_t comm_last_offline_handle_ms;
static uint64_t last_navi_time_stamp;
static uint8_t comm_send_divider;

static void CommRestartRxInternal(void);
static void CommHandleOffline(CommInstance_t *comm);
static void CommFeedWatchdogInternal(void);
#if defined(GIMBAL_BOARD)
static void CommRecieve(const uint8_t *buf)
{
    if (buf[0] == COMM_HEADER && Verify_CRC8_Check_Sum((uint8_t *)buf, COMM_UPDATA_SIZE))
    {
        memcpy(&comm_upload_data, buf, COMM_UPDATA_SIZE);
        referee_info.ShootData.initial_speed                        = comm_upload_data.bullet_speed;
        referee_info.GameRobotStatus.shooter_barrel_cooling_value   = comm_upload_data.shooter_heat_cooling_rate;
        referee_info.PowerHeatData.shooter_17mm_barrel_heat         = comm_upload_data.shooter_referee_heat;
        referee_info.GameRobotStatus.shooter_barrel_heat_limit      = comm_upload_data.shooter_cooling_limit;
        uint16_t cmdid = (uint16_t)comm_upload_data.referee_upload[0]
                       | ((uint16_t)comm_upload_data.referee_upload[1] << 8);
        const uint8_t *data = comm_upload_data.referee_upload + LEN_CMDID;
        switch (cmdid)
        {
            case ID_game_state:
                memcpy(&referee_info.GameState, data, LEN_game_state);
                break;
            case ID_game_result:
                memcpy(&referee_info.GameResult, data, LEN_game_result);
                break;
            case ID_game_robot_survivors:
                memcpy(&referee_info.GameRobotHP, data, LEN_game_robot_HP);
                break;
            case ID_event_data:
                memcpy(&referee_info.EventData, data, LEN_event_data);
                break;
            case ID_Referee_Warning:
                memcpy(&referee_info.RefereeWarning, data, LEN_referee_warning_t);
                break;
            case ID_Dart_Info:
                memcpy(&referee_info.DartInfo, data, LEN_dart_info_t);
                break;
            case ID_game_robot_state:
                memcpy(&referee_info.GameRobotStatus, data, LEN_game_robot_state);
                referee_info.referee_id.Robot_ID = referee_info.GameRobotStatus.robot_id;
                break;
            case ID_power_heat_data:
                memcpy(&referee_info.PowerHeatData, data, LEN_power_heat_data);
                break;
            case ID_game_robot_pos:
                memcpy(&referee_info.GameRobotPos, data, LEN_game_robot_pos);
                break;
            case ID_buff_musk:
                memcpy(&referee_info.BuffMusk, data, LEN_buff_musk);
                break;
            case ID_robot_hurt:
                memcpy(&referee_info.RobotHurt, data, LEN_robot_hurt);
                break;
            case ID_shoot_data:
                memcpy(&referee_info.ShootData, data, LEN_shoot_data);
                break;
            case ID_projectile_allowance:
                memcpy(&referee_info.ProjectileAllowance, data, LEN_projectile_allowance);
                break;
            case ID_Rfid_Status:
                memcpy(&referee_info.Rfid_Status, data, LEN_rfid_status);
                break;
            case ID_Ground_Robot_Position:
            {
                referee_upload_ground_position_t position;
                memcpy(&position, data, sizeof(position));
                referee_info.GroundRobotPosition.heavyengineer_x = position.heavyengineer_x;
                referee_info.GroundRobotPosition.heavyengineer_y = position.heavyengineer_y;
                referee_info.GroundRobotPosition.reserved_1 = 0.0f;
                referee_info.GroundRobotPosition.reserved_2 = 0.0f;
                referee_info.GroundRobotPosition.standard_3_x = position.standard_3_x;
                referee_info.GroundRobotPosition.standard_3_y = position.standard_3_y;
                referee_info.GroundRobotPosition.standard_4_x = position.standard_4_x;
                referee_info.GroundRobotPosition.standard_4_y = position.standard_4_y;
                referee_info.GroundRobotPosition.reserved_3 = 0.0f;
                referee_info.GroundRobotPosition.reserved_4 = 0.0f;
                break;
            }
            case ID_Sentry_Info:
                memcpy(&referee_info.SentryInfo, data, LEN_sentry_info);
                break;
            case ID_Map_Command:
                memcpy(&referee_info.MapCommand, data, LEN_map_command);
                break;
            default:
                break;
        }
    }
}

void CommSend(void)
{
    if (++comm_send_divider < 5U)
    {
        return;
    }
    comm_send_divider = 0U;

    SubGetMessage(chassis_monitor_sub, &chassis_cmd_monitor);
    SubGetMessage(gimbal_monitor_sub, &gimbal_cmd_monitor);
    SubGetMessage(shoot_monitor_sub, &shoot_cmd_monitor);
    
    comm_cmd_data.head = COMM_HEADER;
    comm_cmd_data.vx = chassis_cmd_monitor.vx;
    comm_cmd_data.vy = chassis_cmd_monitor.vy;
    comm_cmd_data.wz = chassis_cmd_monitor.wz;
    comm_cmd_data.chassis_mode = chassis_cmd_monitor.chassis_mode;
    comm_cmd_data.chassis_rotate_speed = chassis_cmd_monitor.chassis_rotate_speed;
    comm_cmd_data.gimbal_mode = gimbal_cmd_monitor.gimbal_mode;
    comm_cmd_data.yaw_diff = (float)(yaw_motor->measure.ecd - YAW_BIG_YAW_ALIGN_ECD) * 2 * PI / 8192;
    comm_cmd_data.sentry_status = NUC_cmd.sentry_status;
    if(NUC_cmd.scanMode == 2 || NUC_cmd.scanMode == 3)
        comm_cmd_data.rune_request = 1;
    else
        comm_cmd_data.rune_request = 0;
    comm_cmd_data.terrain_state = NUC_cmd.terrain_state;
    if(chassis_cmd_monitor.control_type == NUC_CONTROL)
    {
        if(last_navi_time_stamp != NUC_cmd.navi_time_stamp)
        {
            comm_cmd_data.navi_stamp++;
            if(comm_cmd_data.navi_stamp == 64)
                comm_cmd_data.navi_stamp = 1;
        }
    }
    else
    {
        comm_cmd_data.navi_stamp = 0;
    }
    last_navi_time_stamp = NUC_cmd.navi_time_stamp;
    referee_cmd.cmdid = 0x01;
    comm_cmd_data.revive_suppression = Navigation_Receive.bump_mode;
    memcpy(comm_cmd_data.referee_cmd, &referee_cmd, REFEREE_CMD_SIZE);
    Append_CRC8_Check_Sum((uint8_t *)&comm_cmd_data, COMM_CMD_SIZE);
    CommSendDMA((const uint8_t *)&comm_cmd_data, COMM_CMD_SIZE);
}
#endif

#if defined(CHASSIS_BOARD)
#define SENTRY_PROJECTILE_EXCHANGE_CD_TICKS 2000U
#define SENTRY_HP_EXCHANGE_CD_TICKS         2000U

static uint16_t sentry_projectile_exchange_cd_ticks;
static uint16_t sentry_hp_exchange_cd_ticks;

static void SentryRefereeDecode(void);

static void SentryRefereeSend()
{
	static uint8_t sentry_referee_seq = 0;
	uint16_t sender_id;
	uint16_t remaining_gold_coin;
	uint16_t immediate_revive_gold_cost;
	uint32_t sentry_cmd = 0;

    SentryRefereeDecode();

	sender_id = referee_info.referee_id.Robot_ID;
	if(sender_id == 0) sender_id = referee_info.GameRobotStatus.robot_id;
    remaining_gold_coin = referee_info.ProjectileAllowance.remaining_gold_coin;
    immediate_revive_gold_cost = Sentry_Feedback.immediate_revive_gold_cost;

    sentry_cmd |= ((uint32_t)(Sentry_Feedback.projectile_allowance_17mm_exchanged & 0x07FFu)) << 2;
    sentry_cmd |= ((uint32_t)(Sentry_Feedback.projectile_exchange_count & 0x0Fu)) << 13;
    sentry_cmd |= ((uint32_t)(Sentry_Feedback.hp_exchange_count & 0x0Fu)) << 17;
	sentry_cmd |= ((uint32_t)(comm_cmd_data.sentry_status & 0x07)) << 21;
	// if(Sentry_Energy_Confirm != 0) sentry_cmd |= (1u << 24);

    if(referee_info.GameRobotStatus.current_HP == 0)
    {
        if((comm_cmd_data.revive_suppression != 1U) && (Sentry_Feedback.free_revive_availible != 0))
        {
            sentry_cmd |= 0x00000001u;
        }
        else if((Sentry_Feedback.immediate_revive_available != 0)
             && (remaining_gold_coin >= (uint16_t)(immediate_revive_gold_cost + 500U)))
        {
            sentry_cmd |= (1u << 1);
        }
    }
    else if((Sentry_Feedback.disengage_state != 0U)
         && (referee_info.GameRobotStatus.current_HP < 250U)
         && (remaining_gold_coin > 800U)
         && (sentry_hp_exchange_cd_ticks == 0U)
         && (Sentry_Feedback.hp_exchange_count < 15U))
    {
        sentry_cmd &= ~((uint32_t)0x0Fu << 17);
        sentry_cmd |= ((uint32_t)((Sentry_Feedback.hp_exchange_count + 1U) & 0x0Fu)) << 17;
        sentry_hp_exchange_cd_ticks = SENTRY_HP_EXCHANGE_CD_TICKS;
    }
    else if((Sentry_Feedback.disengage_state != 0U)
         && (referee_info.ProjectileAllowance.projectile_allowance_17mm < 100U)
         && (remaining_gold_coin >= 700U)
         && (sentry_projectile_exchange_cd_ticks == 0U)
         && (Sentry_Feedback.projectile_exchange_count < 15U))
    {
        sentry_cmd &= ~((uint32_t)0x0Fu << 13);
        sentry_cmd |= ((uint32_t)((Sentry_Feedback.projectile_exchange_count + 1U) & 0x0Fu)) << 13;
        sentry_projectile_exchange_cd_ticks = SENTRY_PROJECTILE_EXCHANGE_CD_TICKS;
    }

	Sentry_Referee_Send.FrameHeader.SOF = REFEREE_SOF;
	Sentry_Referee_Send.FrameHeader.data_length = SENTRY_REFEREE_DATA_LEN;
	Sentry_Referee_Send.FrameHeader.seq = sentry_referee_seq;
	Append_CRC8_Check_Sum((uint8_t *)&Sentry_Referee_Send.FrameHeader, LEN_HEADER);

	Sentry_Referee_Send.CmdID = ID_student_interactive;
	Sentry_Referee_Send.datahead.data_cmd_id = SENTRY_REFEREE_CMD_ID;
	Sentry_Referee_Send.datahead.sender_id = sender_id;
	Sentry_Referee_Send.datahead.receiver_id = SENTRY_REFEREE_RECEIVER_ID;
	Sentry_Referee_Send.data.sentry_cmd = sentry_cmd;

	Append_CRC16_Check_Sum((uint8_t *)&Sentry_Referee_Send, sizeof(Sentry_Referee_Send));
	RefereeSend((uint8_t *)&Sentry_Referee_Send, sizeof(Sentry_Referee_Send));

	sentry_referee_seq++;
}

static void SentryRefereeDecode(void)
{
    uint32_t sentry_info = referee_info.SentryInfo.sentry_info;
    uint16_t sentry_info_2 = referee_info.SentryInfo.sentry_info_2;

    Sentry_Feedback.projectile_allowance_17mm_exchanged = (uint16_t)(sentry_info & 0x07FFu);
    Sentry_Feedback.projectile_exchange_count = (uint8_t)((sentry_info >> 11) & 0x0Fu);
    Sentry_Feedback.hp_exchange_count = (uint8_t)((sentry_info >> 15) & 0x0Fu);
    Sentry_Feedback.free_revive_availible = (uint8_t)((sentry_info >> 19) & 0x01u);
    Sentry_Feedback.immediate_revive_available = (uint8_t)((sentry_info >> 20) & 0x01u);
    Sentry_Feedback.immediate_revive_gold_cost = (uint16_t)((sentry_info >> 21) & 0x03FFu);
    Sentry_Feedback.disengage_state = (uint8_t)(sentry_info_2 & 0x01u);
    Sentry_Feedback.projectile_allowance_17mm_exchange_remaining = (uint16_t)((sentry_info_2 >> 1) & 0x07FFu);
    Sentry_Feedback.current_state = (uint8_t)((sentry_info_2 >> 12) & 0x03u);
    Sentry_Feedback.ally_power_rune_state = (uint8_t)((sentry_info_2 >> 14) & 0x01u);
}

static void CommRecieve(const uint8_t *buf)
{
    if(buf[0] == COMM_HEADER && Verify_CRC8_Check_Sum((uint8_t *)buf,COMM_CMD_SIZE))
    {
        memcpy(&comm_cmd_data, buf, COMM_CMD_SIZE);
        if(comm_cmd_data.rune_request)
            Sentry_Energy_Confirm = 1;
        else
            Sentry_Energy_Confirm = 0;
        switch(comm_cmd_data.referee_cmd[0])
        {
            case 0x01:
                memcpy(&referee_cmd, comm_cmd_data.referee_cmd, REFEREE_CMD_SIZE);
                break;
            default:
                break;
        }
        SentryRefereeSend();
    }
}
uint8_t commSendCount = 0;
void CommSend(void)
{
    static const uint16_t referee_upload_cmdids[] = {
        ID_game_state,
        ID_game_result,
        ID_game_robot_survivors,
        ID_event_data,
        ID_Referee_Warning,
        ID_Dart_Info,
        ID_game_robot_state,
        ID_power_heat_data,
        ID_game_robot_pos,
        ID_buff_musk,
        ID_robot_hurt,
        ID_shoot_data,
        ID_projectile_allowance,
        ID_Rfid_Status,
        ID_Ground_Robot_Position,
        ID_Sentry_Info,
        ID_Map_Command,
    };

    SentryRefereeDecode();

    if (++comm_send_divider < 5U)
    {
        return;
    }
    comm_send_divider = 0U;
    if(sentry_projectile_exchange_cd_ticks > 0U)
        sentry_projectile_exchange_cd_ticks--;
    if(sentry_hp_exchange_cd_ticks > 0U)
        sentry_hp_exchange_cd_ticks--;

    SubGetMessage(chassis_monitor_sub, &chassis_cmd_monitor);
    SubGetMessage(gimbal_monitor_sub, &gimbal_cmd_monitor);
    SubGetMessage(shoot_monitor_sub, &shoot_cmd_monitor);

    comm_upload_data.head = COMM_HEADER;
    comm_upload_data.real_vx = 0.0f;
    comm_upload_data.real_vy = 0.0f;
    comm_upload_data.bullet_speed = shoot_cmd_monitor.bullet_speed;
    comm_upload_data.shooter_heat_cooling_rate = shoot_cmd_monitor.shooter_heat_cooling_rate;
    comm_upload_data.shooter_referee_heat = shoot_cmd_monitor.shooter_referee_heat;
    comm_upload_data.shooter_cooling_limit = shoot_cmd_monitor.shooter_cooling_limit;
    comm_upload_data.cap_voltage = 0.0f;
    // comm_upload_data.debug_1 = speed_measure.real_wz;
    // comm_upload_data.debug_2 = big_yaw_motor->measure.vel;

    uint16_t cmdid = referee_upload_cmdids[commSendCount];
    uint8_t *data = comm_upload_data.referee_upload + LEN_CMDID;
    memset(comm_upload_data.referee_upload, 0, sizeof(comm_upload_data.referee_upload));
    comm_upload_data.referee_upload[0] = (uint8_t)cmdid;
    comm_upload_data.referee_upload[1] = (uint8_t)(cmdid >> 8);
    switch (cmdid)
    {
        case ID_game_state:
            memcpy(data, &referee_info.GameState, LEN_game_state);
            break;
        case ID_game_result:
            memcpy(data, &referee_info.GameResult, LEN_game_result);
            break;
        case ID_game_robot_survivors:
            memcpy(data, &referee_info.GameRobotHP, LEN_game_robot_HP);
            break;
        case ID_event_data:
            memcpy(data, &referee_info.EventData, LEN_event_data);
            break;
        case ID_Referee_Warning:
            memcpy(data, &referee_info.RefereeWarning, LEN_referee_warning_t);
            break;
        case ID_Dart_Info:
            memcpy(data, &referee_info.DartInfo, LEN_dart_info_t);
            break;
        case ID_game_robot_state:
            memcpy(data, &referee_info.GameRobotStatus, LEN_game_robot_state);
            break;
        case ID_power_heat_data:
            memcpy(data, &referee_info.PowerHeatData, LEN_power_heat_data);
            break;
        case ID_game_robot_pos:
            memcpy(data, &referee_info.GameRobotPos, LEN_game_robot_pos);
            break;
        case ID_buff_musk:
            memcpy(data, &referee_info.BuffMusk, LEN_buff_musk);
            break;
        case ID_robot_hurt:
            memcpy(data, &referee_info.RobotHurt, LEN_robot_hurt);
            break;
        case ID_shoot_data:
            memcpy(data, &referee_info.ShootData, LEN_shoot_data);
            break;
        case ID_projectile_allowance:
            memcpy(data, &referee_info.ProjectileAllowance, LEN_projectile_allowance);
            break;
        case ID_Rfid_Status:
            memcpy(data, &referee_info.Rfid_Status, LEN_rfid_status);
            break;
        case ID_Ground_Robot_Position:
        {
            referee_upload_ground_position_t position = {
                .heavyengineer_x = referee_info.GroundRobotPosition.heavyengineer_x,
                .heavyengineer_y = referee_info.GroundRobotPosition.heavyengineer_y,
                .standard_3_x = referee_info.GroundRobotPosition.standard_3_x,
                .standard_3_y = referee_info.GroundRobotPosition.standard_3_y,
                .standard_4_x = referee_info.GroundRobotPosition.standard_4_x,
                .standard_4_y = referee_info.GroundRobotPosition.standard_4_y,
            };
            memcpy(data, &position, sizeof(position));
            break;
        }
        case ID_Sentry_Info:
            memcpy(data, &referee_info.SentryInfo, LEN_sentry_info);
            break;
        case ID_Map_Command:
            memcpy(data, &referee_info.MapCommand, LEN_map_command);
            break;
        default:
            break;
    }
    Append_CRC8_Check_Sum((uint8_t *)&comm_upload_data, COMM_UPDATA_SIZE);
    if (CommSendDMA((const uint8_t *)&comm_upload_data, COMM_UPDATA_SIZE))
    {
        commSendCount++;
        if (commSendCount >= sizeof(referee_upload_cmdids) / sizeof(referee_upload_cmdids[0]))
            commSendCount = 0;
    }
}
#endif

static uint32_t CommGetTimelineMs(void)
{
    return (uint32_t)DWT_GetTimeline_ms();
}

static void CommUartRxCallback(void)
{

    if (comm_instance.uart == NULL) {
        return;
    }

    memcpy(comm_instance.rx_buf, comm_instance.uart->recv_buff, sizeof(comm_instance.rx_buf));
    comm_instance.rx_updated = 1;
    CommFeedWatchdogInternal();

    if (comm_instance.rx_cb != NULL) {
        comm_instance.rx_cb(comm_instance.rx_buf);
    }
}

static void CommRestartRxInternal(void)
{
    if (comm_instance.uart != NULL) {
        USARTServiceInit(comm_instance.uart);
    }
}

static void CommHandleOffline(CommInstance_t *comm)
{
    comm_last_offline_handle_ms = CommGetTimelineMs();

    memset(comm->rx_buf, 0, sizeof(comm->rx_buf));
    comm->rx_updated = 0;
    comm->online = 0;

    if (comm->uart != NULL) {
        USARTServiceInit(comm->uart);
    }
}

void CommInit(void)
{
    USART_Init_Config_s uart_config;

    if (comm_instance.uart != NULL) {
        return;
    }

    memset(&comm_instance, 0, sizeof(comm_instance));
    memset(&uart_config, 0, sizeof(uart_config));

    uart_config.recv_buff_size = COMM_RX_BUF_SIZE;
    uart_config.usart_handle = COMM_UART_HANDLE;
    uart_config.module_callback = CommUartRxCallback;
    comm_instance.uart = USARTRegister(&uart_config);
    comm_instance.rx_cb = CommRecieve;

    chassis_monitor_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    gimbal_monitor_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    shoot_monitor_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));

    CommFeedWatchdogInternal();
}

uint8_t CommSendDMA(const uint8_t *data, uint16_t len)
{
    if (comm_instance.uart == NULL || data == NULL) {
        return 0;
    }

    if (len == 0 || len > COMM_TX_BUF_SIZE) {
        return 0;
    }

    if (COMM_UART_HANDLE->gState != HAL_UART_STATE_READY) {
        return 0;
    }

    memcpy(comm_instance.tx_buf, data, len);
    USARTSend(comm_instance.uart, comm_instance.tx_buf, len, USART_TRANSFER_DMA);
    return 1;
}

const uint8_t *CommGetRxBuffer(void)
{
    return comm_instance.rx_buf;
}

uint8_t CommHasNewData(void)
{
    return comm_instance.rx_updated;
}

void CommClearRxFlag(void)
{
    comm_instance.rx_updated = 0;
}

void CommSetRxCallback(CommRxCallback_t cb)
{
    comm_instance.rx_cb = cb;
}

static void CommFeedWatchdogInternal(void)
{
    comm_instance.last_feed_ms = CommGetTimelineMs();
    comm_instance.online = 1;
}

uint8_t CommIsOnline(void)
{
    uint32_t now_ms;

    if (comm_instance.uart == NULL) {
        return 0;
    }

    now_ms = CommGetTimelineMs();

    if (!comm_instance.online) {
        if ((now_ms - comm_last_offline_handle_ms) >= COMM_OFFLINE_HANDLE_INTERVAL_MS) {
            CommHandleOffline(&comm_instance);
        }
        return 0;
    }

    if ((now_ms - comm_instance.last_feed_ms) > COMM_WATCHDOG_TIMEOUT_MS) {
        CommHandleOffline(&comm_instance);
        return 0;
    }

    return 1;
}

void CommRestartRx(void)
{
    CommRestartRxInternal();
}
