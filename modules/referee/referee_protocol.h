/**
 * @file referee_protocol.h
 * @author kidneygood (you@domain.com)
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */

#ifndef referee_protocol_H
#define referee_protocol_H

#include "stdint.h"

/****************************宏定义部分****************************/

#define REFEREE_SOF          0xA5 // 起始字节,协议固定为0xA5
#define Robot_Red            0
#define Robot_Blue           1
#define Communicate_Data_LEN 5 // 本机自定义交互数据长度，协议允许的内容段上限为112字节

#pragma pack(1)

/****************************通信协议格式****************************/

/* 通信协议格式偏移，枚举类型,代替#define声明 */
typedef enum {
    FRAME_HEADER_Offset = 0,
    CMD_ID_Offset       = 5,
    DATA_Offset         = 7,
} JudgeFrameOffset_e;

/* 通信协议长度 */
typedef enum {
    LEN_HEADER = 5, // 帧头长
    LEN_CMDID  = 2, // 命令码长度
    LEN_TAIL   = 2, // 帧尾CRC16

    LEN_CRC8 = 4, // 帧头CRC8校验长度=帧头+数据长+包序号
} JudgeFrameLength_e;

/****************************帧头****************************/
/****************************帧头****************************/

/* 帧头偏移 */
typedef enum {
    SOF         = 0, // 起始位
    DATA_LENGTH = 1, // 帧内数据长度,根据这个来获取数据长度
    SEQ         = 3, // 包序号
    CRC8        = 4  // CRC8
} FrameHeaderOffset_e;

/* 帧头定义 */
typedef struct
{
    uint8_t SOF;
    uint16_t data_length;
    uint8_t seq;
    uint8_t CRC8;
} xFrameHeader;

/****************************cmd_id命令码说明****************************/
/****************************cmd_id命令码说明****************************/

/* 命令码ID,用来判断接收的是什么数据 */
typedef enum {
    ID_game_state                = 0x0001, // 比赛状态数据
    ID_game_result               = 0x0002, // 比赛结果数据
    ID_game_robot_survivors      = 0x0003, // 比赛机器人血量数据
    ID_event_data                = 0x0101, // 场地事件数据
    ID_Referee_Warning           = 0x0104, // 裁判警告数据
    ID_Dart_Info                 = 0x0105, // 飞镖发射相关数据
    ID_game_robot_state          = 0x0201, // 机器人状态数据
    ID_power_heat_data           = 0x0202, // 实时功率热量数据
    ID_game_robot_pos            = 0x0203, // 机器人位置数据
    ID_buff_musk                 = 0x0204, // 机器人增益数据
    ID_robot_hurt                = 0x0206, // 伤害状态数据
    ID_shoot_data                = 0x0207, // 实时射击数据
    ID_projectile_allowance      = 0x0208, // 允许发弹量数据
    ID_Rfid_Status               = 0x0209,
    ID_Ddart_Client_Cmd          = 0x020A,
    ID_Ground_Robot_Position     = 0x020B,
    ID_Radar_Mark_Data           = 0x020C,
    ID_Sentry_Info               = 0x020D,
    ID_Radar_Info                = 0x020E,
    ID_student_interactive       = 0x0301,// 机器人间交互数据
    ID_Map_Command               = 0x0303,
    ID_Map_Robot_Data            = 0x0305,
    ID_Map_Data                  = 0x0307,
    ID_Custom_Info               = 0x0308
} CmdID_e;

/* RoboMaster 2027 通信协议 V1.0.0（20261029）常规链路数据段长度及本机自定义数据长度 */
typedef enum {
    LEN_game_state               = 11,                      // 0x0001
    LEN_game_result              = 1,                       // 0x0002
    LEN_game_robot_HP            = 24,                      // 0x0003
    LEN_event_data               = 8,                       // 0x0101
    LEN_referee_warning_t        = 3,                       // 0x0104
    LEN_dart_info_t              = 3,                       // 0x0105
    LEN_game_robot_state         = 17,                      // 0x0201
    LEN_power_heat_data          = 14,                      // 0x0202
    LEN_game_robot_pos           = 12,                      // 0x0203
    LEN_buff_musk                = 7,                       // 0x0204
    LEN_robot_hurt               = 7,                       // 0x0206
    LEN_shoot_data               = 7,                       // 0x0207
    LEN_projectile_allowance     = 8,                       // 0x0208
    LEN_rfid_status              = 6,                       // 0x0209
    LEN_dart_client_cmd          = 6,                       // 0x020A
    LEN_ground_robot_position    = 40,                      // 0x020B
    LEN_radar_mark_data          = 2,                       // 0x020C
    LEN_sentry_info              = 14,                      // 0x020D
    LEN_radar_info               = 8,                       // 0x020E
    LEN_receive_data             = 6 + Communicate_Data_LEN,// 0x0301本机自定义载荷长度
    LEN_map_command              =12,                       // 0x0303
    LEN_map_robot_data           =48,                       // 0x0305
    LEN_map_data                 =105,                      // 0x0307
    LEN_custom_info              =34,                       // 0x0308
    


} JudgeDataLength_e;

/****************************接收数据的详细说明****************************/
/****************************接收数据的详细说明****************************/

/* ID: 0x0001  Byte:  11    比赛状态数据 */
typedef struct
{
    uint8_t game_type : 4;      // 比赛类型
    uint8_t game_progress : 4;  // 当前比赛阶段
    uint16_t stage_remain_time; // 当前阶段剩余时间
    uint64_t SyncTimeStamp;     // UNIX时间，当机器人正确连接到裁判系统的NTP服务器后生效
} game_status_t;

/* ID: 0x0002  Byte:  1    比赛结果数据 */
/*
    0：平局
    1：红方胜利
    2：蓝方胜利
*/
typedef struct
{
    uint8_t winner;
} game_result_t;

/* ID: 0x0003  Byte:  24    比赛机器人血量数据 */
typedef struct
{
    uint16_t ally_1_robot_HP;
    uint16_t reserved;
    uint16_t ally_3_robot_HP;
    uint16_t ally_4_robot_HP;
    int16_t damage_difference;
    uint16_t ally_7_robot_HP;
    uint16_t outpost_R_HP; // R前哨血量，与己方阵营无关
    uint16_t ally_base_HP;
    uint16_t outpost_B_HP;
    uint16_t enemy_base_HP;
    uint16_t ally_control_degree;
    uint16_t enemy_control_degree;
} game_robot_HP_t;

/* ID: 0x0101  Byte:  8    场地事件数据 */
typedef struct
{
    uint32_t event_data;
    uint32_t event_data_2;
} event_data_t;

/* ID: 0x0104  Byte:  3    裁判警告数据 */
typedef struct 
{ 
  uint8_t level; 
  uint8_t offending_robot_id; 
  uint8_t count; 
} referee_warning_t;

/* ID: 0x0105  Byte:  3    飞镖发射相关数据 */
typedef struct
{
 uint8_t dart_remaining_time;
 uint16_t dart_info;
} dart_info_t;

/* ID: 0X0201  Byte: 17    机器人状态数据 */
typedef struct
{
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_HP;
    uint16_t maximum_HP;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit; 
    uint16_t chassis_power_limit; // 底盘功率限制
    float bullet_speed_limit; // 射击初速度上限，单位：m/s
    uint8_t power_management_gimbal_output : 1;
    uint8_t power_management_chassis_output : 1;
    uint8_t power_management_shooter_output : 1;
} robot_status_t;

/* ID: 0X0202  Byte: 14    实时功率热量数据 */
typedef struct
{
    uint16_t reserved_1;
    uint16_t reserved_2;
    float reserved_3; // 保留位
    uint16_t buffer_energy; // 缓冲能量，单位：J
    uint16_t shooter_17mm_barrel_heat;   // 17mm枪口热量
    uint16_t shooter_42mm_barrel_heat; // 42mm枪口热量
} power_heat_data_t;

/* ID: 0x0203  Byte: 12    机器人位置数据 */
typedef struct
{
    float x;     // 本机器人位置x坐标，单位：m
    float y;     // 本机器人位置y坐标，单位：m
    float angle; // 本机器人测速模块的朝向，单位：度。正北为0度
} robot_pos_t;

/* ID: 0x0204  Byte:  7    机器人增益数据 */
typedef struct
{
    uint8_t recovery_buff;      // 回血增益
    uint16_t cooling_buff;       // 射击热量冷却增益，值为x表示每秒额外冷却x
    uint8_t defence_buff;       // 防御增益
    uint8_t vulnerability_buff; // 负防御增益
    uint16_t attack_buff;   // 攻击增益
} buff_t;

/* ID: 0x0206  Byte:  7    伤害状态数据 */
typedef struct
{
    uint8_t armor_id : 4;
    uint8_t HP_deduction_reason : 4; // 血量变化类型
    uint16_t hit_sequence; // 命中事件序号
    int16_t hit_position_x; // 命中位置x坐标，单位：mm
    int16_t hit_position_y; // 命中位置y坐标，单位：mm
} hurt_data_t;

/* ID: 0x0207  Byte:  7    实时射击数据 */
typedef struct
{
    uint8_t bullet_type;
    uint8_t shooter_number;
    uint8_t launching_frequency;
    float initial_speed;
} shoot_data_t;

/* ID: 0x0208 Byte : 8   允许发弹量 */
typedef struct
{
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint16_t remaining_gold_coin;
    uint16_t projectile_allowance_fortress;
} projectile_allowance_t;

/* ID: 0x0209 Byte : 6   机器人RFID模块状态 */
typedef struct 
{ 
  uint32_t rfid_status;
  uint16_t rfid_status_2;
}rfid_status_t;

/* ID: 0x020A Byte : 6   飞镖选手端指令数据 */
typedef struct 
{ 
  uint8_t dart_launch_opening_status;  
  uint8_t reserved;  
  uint16_t target_change_time;  
  uint16_t latest_launch_cmd_time; 
}dart_client_cmd_t;

/* ID: 0x020B Byte : 40   地面机器人位置数据 */
typedef struct 
{ 
  float heavyengineer_x;
  float heavyengineer_y;
  float reserved_1;
  float reserved_2;
  float standard_3_x;  
  float standard_3_y;  
  float standard_4_x;  
  float standard_4_y;  
  float reserved_3;
  float reserved_4;
}ground_robot_position_t;

/* ID: 0x020C Byte : 2   雷达标记进度数据 */
typedef struct 
{ 
  uint16_t mark_progress;
}radar_mark_data_t;

/* ID: 0x020D Byte : 14   哨兵自主决策信息同步 */
typedef struct 
{  
  uint32_t sentry_info; 
  uint16_t sentry_info_2; // bit12-13：姿态，bit14：能量机关可激活，bit15：强化姿态
  uint64_t sentry_info_3; // 各姿态弱化前及强化姿态剩余时长，每项8位，单位：秒
} sentry_info_t;

/* ID: 0x020E Byte : 8   雷达自主决策信息同步 */
typedef struct 
{ 
  uint8_t radar_info; 
  uint8_t radar_info_2;
  uint16_t fortify_center_x; // 加固区域圆心x坐标，单位：mm
  uint16_t fortify_center_y; // 加固区域圆心y坐标，单位：mm
  uint16_t fortify_radius; // 加固区域半径，单位：mm
} radar_info_t;

/* ID: 0x0301 子ID：0x0120 Byte : 4    哨兵自主决策指令 */
typedef struct 
{ 
 uint32_t sentry_cmd; // bit21-23：姿态指令（1~6），bit24：确认激活能量机关
} sentry_cmd_t;

/* ID: 0x0301 子ID：0x0121 Byte : 13   雷达自主决策指令 */
typedef struct
{
  uint8_t radar_cmd;
  uint8_t password_cmd;
  uint8_t password_1;
  uint8_t password_2;
  uint8_t password_3;
  uint8_t password_4;
  uint8_t password_5;
  uint8_t password_6;
  uint8_t armor_fortify_cmd;
  uint16_t fortify_center_x;
  uint16_t fortify_center_y;
} radar_cmd_t;

/* ID: 0x0303 Byte : 12   选手端小地图交互数据 */
typedef struct 
{ 
float target_position_x; 
float target_position_y; 
uint8_t cmd_keyboard; 
uint8_t target_robot_id; 
uint16_t cmd_source; 
}map_command_t;

/* ID: 0x0305 Byte : 48   选手端小地图接收雷达数据 */
typedef struct 
{  
  uint16_t opponent_heavyengineer_position_x;
  uint16_t opponent_heavyengineer_position_y;
  uint16_t reserved_1;
  uint16_t reserved_2;
  uint16_t opponent_infantry_3_position_x;
  uint16_t opponent_infantry_3_position_y;
  uint16_t opponent_infantry_4_position_x;
  uint16_t opponent_infantry_4_position_y;
  uint16_t reserved_3;
  uint16_t reserved_4;
  uint16_t opponent_sentry_position_x;
  uint16_t opponent_sentry_position_y;
  uint16_t ally_heavy_position_x;
  uint16_t ally_heavy_position_y;
  uint16_t reserved_5;
  uint16_t reserved_6;
  uint16_t ally_infantry_3_position_x;
  uint16_t ally_infantry_3_position_y;
  uint16_t ally_infantry_4_position_x;
  uint16_t ally_infantry_4_position_y;
  uint16_t reserved_7;
  uint16_t reserved_8;
  uint16_t ally_sentry_position_x;
  uint16_t ally_sentry_position_y;
} map_robot_data_t;

/* ID: 0x0307 Byte : 105   选手端小地图接收哨兵数据 */
typedef struct 
{ 
uint8_t intention; 
uint16_t start_position_x; 
uint16_t start_position_y; 
int8_t delta_x[49]; 
int8_t delta_y[49]; 
uint16_t sender_id; 
}map_data_t;

/* ID: 0x0308 Byte : 34   选手端小地图接收机器人数据 */
typedef struct 
{  
uint16_t sender_id; 
uint16_t receiver_id; 
uint8_t user_data[30]; 
} custom_info_t;



/****************************机器人交互数据****************************/
/****************************机器人交互数据****************************/
/* 机器人交互数据内容段最大为112字节，含帧头、命令码、交互头和CRC16的整帧最大127字节 */
/* 交互数据头结构 */
typedef struct
{
    uint16_t data_cmd_id; // 整个0x0301命令上行频率最大为30Hz，多个内容ID共享带宽
    uint16_t sender_id;
    uint16_t receiver_id;
} ext_student_interactive_header_data_t;

/* 机器人id */
typedef enum {
    // 红方机器人ID
    RobotID_RHeavyEngineer = 1, // 红方重装机器人
    RobotID_RReserved  = 2,
    RobotID_RStandard1 = 3,
    RobotID_RStandard2 = 4,
    RobotID_RStandard3 = 5,
    RobotID_RAerial    = 6,
    RobotID_RSentry    = 7,
    RobotID_RRadar     = 9,
    // 蓝方机器人ID
    RobotID_BHeavyEngineer = 101, // 蓝方重装机器人
    RobotID_BReserved  = 102,
    RobotID_BStandard1 = 103,
    RobotID_BStandard2 = 104,
    RobotID_BStandard3 = 105,
    RobotID_BAerial    = 106,
    RobotID_BSentry    = 107,
    RobotID_BRadar     = 109,
} Robot_ID_e;

/* 交互数据ID */
typedef enum {
    UI_Data_ID_Del      = 0x100,
    UI_Data_ID_Draw1    = 0x101,
    UI_Data_ID_Draw2    = 0x102,
    UI_Data_ID_Draw5    = 0x103,
    UI_Data_ID_Draw7    = 0x104,
    UI_Data_ID_DrawChar = 0x110,

    /* 自定义交互数据部分 */
    Communicate_Data_ID = 0x0200,

} Interactive_Data_ID_e;
/* 交互数据长度 */
typedef enum {
    Interactive_Data_LEN_Head = 6,
    UI_Operate_LEN_Del        = 2,
    UI_Operate_LEN_PerDraw    = 15,
    UI_Operate_LEN_DrawChar   = 15 + 30,

    /* 自定义交互数据部分 */
    // Communicate_Data_LEN = 5,

} Interactive_Data_Length_e;

/****************************自定义交互数据****************************/
/*
    学生机器人间通信 cmd_id 0x0301，内容 ID:0x0200~0x02FF
    自定义交互数据 机器人间通信：0x0301。
    发送频率：上限 30Hz
*/
// 自定义交互数据协议，可更改，更改后需要修改最上方宏定义数据长度的值
typedef struct
{
    uint8_t user_data[Communicate_Data_LEN]; // 数据段,n需要小于113
} robot_interactive_data_t;

// 机器人交互信息_发送
typedef struct
{
    xFrameHeader FrameHeader;
    uint16_t CmdID;
    ext_student_interactive_header_data_t datahead;
    robot_interactive_data_t Data; // 数据段
    uint16_t frametail;
} Communicate_SendData_t;
// 机器人交互信息_接收
typedef struct
{
    uint16_t data_cmd_id;
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[Communicate_Data_LEN]; // 本机约定的自定义内容段
} robot_interaction_data_t;

/****************************UI交互数据****************************/

/* 图形数据 */
typedef struct
{
    uint8_t graphic_name[3];
    uint32_t operate_tpye : 3;
    uint32_t graphic_tpye : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t start_angle : 9;
    uint32_t end_angle : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t radius : 10;
    uint32_t end_x : 11;
    uint32_t end_y : 11;
} Graph_Data_t;

typedef struct
{
    Graph_Data_t Graph_Control;
    char show_Data[30];
} String_Data_t; // 打印字符串数据

/* 删除操作 */
typedef enum {
    UI_Data_Del_NoOperate = 0,
    UI_Data_Del_Layer     = 1,
    UI_Data_Del_ALL       = 2, // 删除全部图层，后面的参数已经不重要了。
} UI_Delete_Operate_e;

/* 图形配置参数__图形操作 */
typedef enum {
    UI_Graph_ADD    = 1,
    UI_Graph_Change = 2,
    UI_Graph_Del    = 3,
} UI_Graph_Operate_e;

/* 图形配置参数__图形类型 */
typedef enum {
    UI_Graph_Line      = 0, // 直线
    UI_Graph_Rectangle = 1, // 矩形
    UI_Graph_Circle    = 2, // 整圆
    UI_Graph_Ellipse   = 3, // 椭圆
    UI_Graph_Arc       = 4, // 圆弧
    UI_Graph_Float     = 5, // 浮点型
    UI_Graph_Int       = 6, // 整形
    UI_Graph_Char      = 7, // 字符型

} UI_Graph_Type_e;

/* 图形配置参数__图形颜色 */
typedef enum {
    UI_Color_Main         = 0, // 红蓝主色
    UI_Color_Yellow       = 1,
    UI_Color_Green        = 2,
    UI_Color_Orange       = 3,
    UI_Color_Purplish_red = 4, // 紫红色
    UI_Color_Pink         = 5,
    UI_Color_Cyan         = 6, // 青色
    UI_Color_Black        = 7,
    UI_Color_White        = 8,

} UI_Graph_Color_e;

#pragma pack()

#endif
