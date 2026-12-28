#include "robot_test.h"
#include "message_center.h"
#include "bsp_usart.h"
#include "ins_task.h"
#include "robot_def.h"
#include "shoot.h"
#include "dji_motor.h"
#include "DMmotor.h"
#include <math.h>
#include "rm_referee.h"
#include "general_def.h"
#include "SolveTrajectory.h"
#include "crc16.h"
#include "crc_ref.h"
NUC_cmd_t NUC_cmd;
extern UART_HandleTypeDef huart1;
extern DJIMotorInstance *yaw_motor;
Chassis_Ctrl_Cmd_s chassis_nuc_send; 
extern referee_info_t referee_info;           // 裁判系统数据
//static 
USARTInstance *NUC_recv;
// static void NUC_Data_Decode(short *buff);

uint8_t NUC_tx_buff[NUC_TX_BUFF_SIZE]={0};
uint8_t NUC_rx_buff[NUC_RX_BUFF_SIZE]={0};
uint8_t *USB_rx_buff;
float current_vx_t,current_vy_t;
int16_t current_wz,current_vx,current_vy;
uint16_t current_pitch,current_yaw;
float beta=0.04,theta=1;
int yaw_temp=0;
// uint8_t NUC_rx_buff[2][NUC_RX_BUFF_SIZE];

uint8_t Flag_Stop=1; //失能标志位

uint8_t Check_Sum_8(uint8_t* Data ,uint8_t Count);
uint16_t Check_Sum_16(uint8_t* Data ,uint8_t Count);
void EularAngleToQuaternion(float Y, float P, float R, float *q);
float GetYawDiff(void);
static uint8_t GetRollStatus(void);
// static Publisher_t* NUC_pub;
extern INS_Instance *INS;
USART_Init_Config_s NUC_Init_Config;
uint16_t daemon_reload=1000; //允许的串口离线时间
vision_send_t Vision_Send = {};
referee_send_t Referee_Send = {};
vision_receive_t Vision_Receive = {};
navigation_receive_t Navigation_Receive = {};

float vision_pitch = 0; //输出控制量 pitch绝对角度 弧度
float vision_yaw = 0;   //输出控制量 yaw绝对角度 弧度
float quat_tran[4];
extern int32_t load_count;
USB_Init_Config_s USB_conf = {.rx_cbk = USB_Decode};
extern uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];
extern DJIMotorInstance *yaw_motor;
extern DMMotorInstance *pitch_motor;
extern DMMotorInstance *roll_motor;

void NUC_offline()   //离线处理
{																																																					

            NUC_cmd.vx = 0;
            NUC_cmd.vy = 0;
            NUC_cmd.wz = 0;
            NUC_cmd.pitch = 0;
            NUC_cmd.shoot = 0;
            NUC_cmd.yaw = 0;
			// HAL_UART_Init(&huart1);
			// __HAL_UART_DISABLE_IT(&huart1,UART_IT_RXNE);

            // HAL_UART_Receive_IT(&huart1,NUC_rx_buff,NUC_RX_BUFF_SIZE);
			
}

static void FireControl()
{
	float total_err;
	float yaw_err,pitch_err;
	yaw_err = yaw_motor->motor_controller.angle_PID.Err * DEGREE_2_RAD;
	pitch_err = pitch_motor->motor_controller.angle_PID.Err;
	total_err = yaw_err * yaw_err + pitch_err * pitch_err;
	if(Vision_Receive.fireadvise == 2)
	{
		if(total_err < 0.0001f)
			NUC_cmd.shoot = 2;

	}
	else
	{
		NUC_cmd.shoot = Vision_Receive.fireadvise;
	}
	
}

void USB_Decode(uint16_t len)
{
    (void)len;
	// if(NUC_rx_buff[0]==0xFF&&NUC_rx_buff[31]==0x0D)
	// {
	// 	NUC_cmd.delay=1000;
	// }
	switch(UserRxBufferFS[1])
	{
		case 0x01:
			memcpy(&Vision_Receive, UserRxBufferFS, sizeof(Vision_Receive));
			if(Vision_Receive.head == FRAME_HEADER && Vision_Receive.end == FRAME_END && Vision_Receive.check_sum == Check_Sum_16(&Vision_Receive.head,sizeof(vision_receive_t)-3))
			{
				NUC_cmd.time_stamp 	= Vision_Receive.time_stamp;
				vision_pitch 		= -Vision_Receive.pitch;
				vision_yaw 			= RAD_2_DEGREE * Vision_Receive.yaw;
				NUC_cmd.pitch 		= vision_pitch;
				NUC_cmd.yaw 		= vision_yaw;
				FireControl();
				// NUC_cmd.shoot 		= Vision_Receive.fireadvise;
				NUC_cmd.pitch_vel 	= Vision_Receive.pitch_vel;
				NUC_cmd.pitch_acc 	= Vision_Receive.pitch_acc;
				NUC_cmd.yaw_vel 	= -Vision_Receive.yaw_vel;
				NUC_cmd.yaw_acc 	= Vision_Receive.yaw_acc;
			}
			break;
		case 0x02:
			memcpy(&Navigation_Receive, UserRxBufferFS, sizeof(Navigation_Receive));
			if(Navigation_Receive.head == FRAME_HEADER && Navigation_Receive.end == FRAME_END && Navigation_Receive.check_sum == Check_Sum_16(&Navigation_Receive.head,sizeof(navigation_receive_t)-3))
			{
				NUC_cmd.navi_time_stamp	= Navigation_Receive.time_stamp;
				NUC_cmd.vx 				= -Navigation_Receive.vy;
				NUC_cmd.vy 				= Navigation_Receive.vx;
				NUC_cmd.roll_status		= Navigation_Receive.roll_status;
				NUC_cmd.scanMode		= Navigation_Receive.scanmode;
				NUC_cmd.rotateMode		= Navigation_Receive.chassis_status;
				NUC_cmd.sentry_status	= Navigation_Receive.sentry_status;
				// if(Navigation_Receive.fortress_mode && Navigation_Receive.bump_mode)
				// {
				// 	NUC_cmd.vx = 0;
				// 	NUC_cmd.vy = 0;
				// 	NUC_cmd.terrain_state = TERRAIN_NORMAL;
				// }
				// else
				// {
				// 	if(Navigation_Receive.fortress_mode)
				// 		NUC_cmd.terrain_state = TERRAIN_FORTRESS;
				// 	else if(Navigation_Receive.bump_mode)
				// 	{
				// 		NUC_cmd.terrain_state 	= TERRAIN_BUMP;
				// 		NUC_cmd.rotateMode		= 50;
				// 		NUC_cmd.sentry_status	= 3;
				// 	}
				// 	else
				// 		NUC_cmd.terrain_state = TERRAIN_NORMAL;
				// }

				switch(Navigation_Receive.fortress_mode)
				{
					case 1:
						NUC_cmd.terrain_state = TERRAIN_FORTRESS;
						break;
					case 2:
						NUC_cmd.terrain_state 	= TERRAIN_BUMP;
						NUC_cmd.rotateMode		= 0;
						NUC_cmd.sentry_status	= 3;
						break;
					default:
						NUC_cmd.terrain_state = TERRAIN_NORMAL;
						break;
				}
			}
			break;
		default:
			break;
	}
	
	return;
}
uint8_t NUC_send_count = 0;

void NUC_init(void)
{
	// HAL_UART_Receive_IT(&huart1,NUC_rx_buff,NUC_RX_BUFF_SIZE);
	NUC_cmd.delay = 200;
	NUC_cmd.scanMode = 1; // 首帧有效导航指令到达前默认请求自瞄，之后以导航为准。
	USB_rx_buff = USBInit(USB_conf);

	Vision_Send.head 		= FRAME_HEADER;
	Vision_Send.cmdid 		= 0x01;
	Vision_Send.end 		= FRAME_END;

	Referee_Send.head 		= FRAME_HEADER;
	Referee_Send.cmdid 		= 0x04;
	Referee_Send.end 		= FRAME_END;
	Navigation_Receive.scanmode = 1;
}

/**
 *@Function:	NUC_Send_Data()
 *@Description:	NUC数据发送
 *@Param:       形参
 *@Return:	  	返回值
 */

void NUC_Send_Data(){
	static const uint16_t referee_send_cmdids[] = {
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
	static uint8_t referee_send_count = 0;

	Vision_Send.DWT_stamp 		= DWT_GetTimeline_ms();
	Vision_Send.mode = NUC_cmd.scanMode;
	EularAngleToQuaternion(INS->output.INS_angle[2], -INS->output.INS_angle[1], INS->output.INS_angle[0],quat_tran);
	memcpy(Vision_Send.quat,quat_tran,16);
	Vision_Send.pitch 			= INS->output.INS_angle[1];
	Vision_Send.pitch_gyro		= -INS->INS_data.INS_gyro[1];
	Vision_Send.yaw 			= INS->output.INS_angle[2];
	Vision_Send.yaw_gyro		= INS->INS_data.INS_gyro[2];
	Vision_Send.Yaw_diff 		= GetYawDiff();
	Vision_Send.bullet_speed 	= referee_info.ShootData.initial_speed;
	Vision_Send.load_count		= load_count;
	Vision_Send.roll_status		= GetRollStatus();
	Vision_Send.check_sum 		= Check_Sum_16(&Vision_Send.head,sizeof(vision_send_t)-2);
	
	if (NUC_send_count == 0)
	{
		memcpy(NUC_tx_buff, &Vision_Send, sizeof(Vision_Send));
	}
	else
	{
		Referee_Send.DWT_stamp = DWT_GetTimeline_ms();
		Referee_Send.referee_cmdid = referee_send_cmdids[referee_send_count];
		memset(Referee_Send.data, 0, sizeof(Referee_Send.data));
		memset(Referee_Send.reserve, 0, sizeof(Referee_Send.reserve));
		switch (Referee_Send.referee_cmdid)
		{
			case ID_game_state:
				memcpy(Referee_Send.data, &referee_info.GameState, LEN_game_state);
				break;
			case ID_game_result:
				memcpy(Referee_Send.data, &referee_info.GameResult, LEN_game_result);
				break;
			case ID_game_robot_survivors:
				memcpy(Referee_Send.data, &referee_info.GameRobotHP, LEN_game_robot_HP);
				break;
			case ID_event_data:
				memcpy(Referee_Send.data, &referee_info.EventData, LEN_event_data);
				break;
			case ID_Referee_Warning:
				memcpy(Referee_Send.data, &referee_info.RefereeWarning, LEN_referee_warning_t);
				break;
			case ID_Dart_Info:
				memcpy(Referee_Send.data, &referee_info.DartInfo, LEN_dart_info_t);
				break;
			case ID_game_robot_state:
				memcpy(Referee_Send.data, &referee_info.GameRobotStatus, LEN_game_robot_state);
				break;
			case ID_power_heat_data:
				memcpy(Referee_Send.data, &referee_info.PowerHeatData, LEN_power_heat_data);
				break;
			case ID_game_robot_pos:
				memcpy(Referee_Send.data, &referee_info.GameRobotPos, LEN_game_robot_pos);
				break;
			case ID_buff_musk:
				memcpy(Referee_Send.data, &referee_info.BuffMusk, LEN_buff_musk);
				break;
			case ID_robot_hurt:
				memcpy(Referee_Send.data, &referee_info.RobotHurt, LEN_robot_hurt);
				break;
			case ID_shoot_data:
				memcpy(Referee_Send.data, &referee_info.ShootData, LEN_shoot_data);
				break;
			case ID_projectile_allowance:
				memcpy(Referee_Send.data, &referee_info.ProjectileAllowance, LEN_projectile_allowance);
				break;
			case ID_Rfid_Status:
				memcpy(Referee_Send.data, &referee_info.Rfid_Status, LEN_rfid_status);
				break;
			case ID_Ground_Robot_Position:
				memcpy(Referee_Send.data, &referee_info.GroundRobotPosition, LEN_ground_robot_position);
				break;
			case ID_Sentry_Info:
				memcpy(Referee_Send.data, &referee_info.SentryInfo, LEN_sentry_info);
				break;
			case ID_Map_Command:
				memcpy(Referee_Send.data, &referee_info.MapCommand, LEN_map_command);
				break;
			default:
				break;
		}
		Referee_Send.check_sum = Check_Sum_16(&Referee_Send.head, sizeof(referee_send_t) - 2);
		memcpy(NUC_tx_buff, &Referee_Send, sizeof(Referee_Send));
		referee_send_count++;
		if (referee_send_count >= sizeof(referee_send_cmdids) / sizeof(referee_send_cmdids[0]))
			referee_send_count = 0;
	}
	USBTransmit(NUC_tx_buff, sizeof(NUC_tx_buff));
	NUC_send_count++;
	if(NUC_send_count > 1) NUC_send_count = 0;
}

uint8_t Check_Sum_8(uint8_t* Data ,uint8_t Count)
{
	uint8_t check_sum=0;
	for(uint8_t i = 0; i < Count; i++)
		check_sum += Data[i];
	return check_sum;
}

uint16_t Check_Sum_16(uint8_t* Data ,uint8_t Count)
{
	uint16_t check_sum=0;
	for(uint8_t i = 0; i < Count; i++)
		check_sum += Data[i];
	return check_sum;
}

static uint8_t GetRollStatus(void)
{
    const float tolerance = 0.05236f; // 约 3°，仅用于上行到位判断
    float pos = roll_motor->measure.total_pos;

    if(fabsf(pos - ROLL_UP) <= tolerance)
        return 0;
    if(fabsf(pos - ROLL_DOWN) <= tolerance)
        return 1;
    return 2;
}

float GetYawDiff(void)
{
	return (float)(yaw_motor->measure.ecd - YAW_BIG_YAW_ALIGN_ECD) * -2 * PI / 8192;
}

void EularAngleToQuaternion(float Y, float P, float R, float *q)
{
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;
    // Y /= 57.295779513f;
    // P /= 57.295779513f;
    // R /= 57.295779513f;
    cosPitch = arm_cos_f32(P / 2);
    cosYaw   = arm_cos_f32(Y / 2);
    cosRoll  = arm_cos_f32(R / 2);
    sinPitch = arm_sin_f32(P / 2);
    sinYaw   = arm_sin_f32(Y / 2);
    sinRoll  = arm_sin_f32(R / 2);
q[0] = cosYaw * cosPitch * cosRoll + sinYaw * sinPitch * sinRoll;
q[1] = cosYaw * cosPitch * sinRoll - sinYaw * sinPitch * cosRoll;
q[2] = cosYaw * sinPitch * cosRoll + sinYaw * cosPitch * sinRoll;
q[3] = sinYaw * cosPitch * cosRoll - cosYaw * sinPitch * sinRoll;
}
