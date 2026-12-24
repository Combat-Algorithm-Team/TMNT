#include "remote_control.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

#define REMOTE_CONTROL_FRAME_SIZE 32 // 遥控器接收的buffer大小
#define RC_RESTART_INTERVAL_COUNT 100 // DaemonTask 1kHz, 100 count = 10Hz restart

// 遥控器数据
// static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
volatile static WFLY_ctrl_t WFLY_ctrl[2];
volatile static int16_t WFLY_raw[16];
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
DaemonInstance *rc_daemon_instance;

/**
 * @brief 矫正遥控器摇杆的值,超过660或者小于-660的值都认为是无效值,置0
 *
 */
// static void RectifyRCjoystick()
// {
//     for (uint8_t i = 0; i < 5; ++i)
//         if (abs(*(&rc_ctrl[TEMP].rc.rocker_l_ + i)) > 660)
//             *(&rc_ctrl[TEMP].rc.rocker_l_ + i) = 0;
// }
/**
 * @brief 将减去偏置的通道值映射为遥控器控制数据和开关状态
 */
static void WFLY_mapping()
{
    memcpy(&WFLY_ctrl[LAST], &WFLY_ctrl[TEMP], sizeof(WFLY_ctrl_t));

    WFLY_ctrl[TEMP].rocker_r_ = WFLY_raw[0];
    WFLY_ctrl[TEMP].rocker_r1 = WFLY_raw[1];
    WFLY_ctrl[TEMP].rocker_l1 = WFLY_raw[2];
    WFLY_ctrl[TEMP].rocker_l_ = WFLY_raw[3];
    WFLY_ctrl[TEMP].switch_SA = WFLY_raw[4];
    WFLY_ctrl[TEMP].switch_SB = WFLY_raw[5];
    WFLY_ctrl[TEMP].switch_SC = WFLY_raw[6];
    WFLY_ctrl[TEMP].switch_SD = WFLY_raw[7];
    WFLY_ctrl[TEMP].switch_SE = WFLY_raw[8];
    WFLY_ctrl[TEMP].switch_SF = WFLY_raw[9];
    WFLY_ctrl[TEMP].switch_SG = WFLY_raw[10];
    WFLY_ctrl[TEMP].switch_SH = WFLY_raw[11];
    WFLY_ctrl[TEMP].dial_lf = WFLY_raw[12];
    WFLY_ctrl[TEMP].dial_rf = WFLY_raw[13];
    WFLY_ctrl[TEMP].dial_lb = WFLY_raw[14];
    WFLY_ctrl[TEMP].dial_rb = WFLY_raw[15];

    if(WFLY_ctrl[TEMP].switch_SA == 0) WFLY_ctrl[TEMP].state_SA = SWITCH_MIDDLE;
    else WFLY_ctrl[TEMP].state_SA = WFLY_ctrl[TEMP].switch_SA > 0 ? SWITCH_DOWN : SWITCH_UP;
    if(WFLY_ctrl[TEMP].switch_SB == 0) WFLY_ctrl[TEMP].state_SB = SWITCH_MIDDLE;
    else WFLY_ctrl[TEMP].state_SB = WFLY_ctrl[TEMP].switch_SB > 0 ? SWITCH_DOWN : SWITCH_UP;
    if(WFLY_ctrl[TEMP].switch_SC == 0) WFLY_ctrl[TEMP].state_SC = SWITCH_MIDDLE;
    else WFLY_ctrl[TEMP].state_SC = WFLY_ctrl[TEMP].switch_SC > 0 ? SWITCH_DOWN : SWITCH_UP;
    if(WFLY_ctrl[TEMP].switch_SD == 0) WFLY_ctrl[TEMP].state_SD = SWITCH_MIDDLE;
    else WFLY_ctrl[TEMP].state_SD = WFLY_ctrl[TEMP].switch_SD > 0 ? SWITCH_DOWN : SWITCH_UP;
    if(WFLY_ctrl[TEMP].switch_SE == 0) WFLY_ctrl[TEMP].state_SE = SWITCH_MIDDLE;
    else WFLY_ctrl[TEMP].state_SE = WFLY_ctrl[TEMP].switch_SE > 0 ? SWITCH_DOWN : SWITCH_UP;
    WFLY_ctrl[TEMP].state_SF = WFLY_ctrl[TEMP].switch_SF >= 0 ? SWITCH_DOWN : SWITCH_UP;
    if(WFLY_ctrl[TEMP].switch_SG == 0) WFLY_ctrl[TEMP].state_SG = SWITCH_MIDDLE;
    else WFLY_ctrl[TEMP].state_SG = WFLY_ctrl[TEMP].switch_SG > 0 ? SWITCH_DOWN : SWITCH_UP;
    WFLY_ctrl[TEMP].state_SH = WFLY_ctrl[TEMP].switch_SH >= 0 ? SWITCH_DOWN : SWITCH_UP;
}
/**
 * @brief 解包16通道SBUS数据并减去偏置
 *
 * @param sbus_buf 接收buffer
 * @return 1:转换成功,0:帧头错误
 */
static uint8_t sbus_to_rc(const uint8_t *sbus_buf)
{
    // 摇杆,直接解算时减去偏置
    // rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;                              //!< Channel 0
    // rc_ctrl[TEMP].rc.rocker_r1 = (((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 1
    // rc_ctrl[TEMP].rc.rocker_l_ = (((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET; //!< Channel 2
    // rc_ctrl[TEMP].rc.rocker_l1 = (((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 3
    // rc_ctrl[TEMP].rc.dial = ((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07FF) - RC_CH_VALUE_OFFSET;                                 // 左侧拨轮
    // RectifyRCjoystick();
    // // 开关,0左1右
    // rc_ctrl[TEMP].rc.switch_right = ((v[5] >> 4) & 0x0003);     //!< Switch right
    // rc_ctrl[TEMP].rc.switch_left = ((sbus_buf[5] >> 4) & 0x000C) >> 2; //!< Switch left

    // // 鼠标解析
    // rc_ctrl[TEMP].mouse.x = (sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    // rc_ctrl[TEMP].mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    // rc_ctrl[TEMP].mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    // rc_ctrl[TEMP].mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    // //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    // *(uint16_t *)&rc_ctrl[TEMP].key[KEY_PRESS] = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    // if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl) // ctrl键按下
    //     rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
    // else
    //     memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    // if (rc_ctrl[TEMP].key[KEY_PRESS].shift) // shift键按下
    //     rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
    // else
    //     memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    // uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,                   // 当前按键是否按下
    //     key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
    //     key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
    //     key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,      //  当前shift组合键是否按下
    //     key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
    //     key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    // for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    // {
    //     if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
    //         continue;
    //     // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
    //     if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
    //         rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
    //     // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
    //     if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
    //         rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
    //     // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
    //     if ((key_with_shift & j) && !(key_last_with_shift & j))
    //         rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    // }
    if(sbus_buf[0] == 0x0F)
    {
        WFLY_raw[0]  = (int16_t)((sbus_buf[1]         | (sbus_buf[2] << 8))                          & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[1]  = (int16_t)(((sbus_buf[2] >> 3)  | (sbus_buf[3] << 5))                          & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[2]  = (int16_t)(((sbus_buf[3] >> 6)  | (sbus_buf[4] << 2)  | (sbus_buf[5] << 10))    & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[3]  = (int16_t)(((sbus_buf[5] >> 1)  | (sbus_buf[6] << 7))                          & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[4]  = (int16_t)(((sbus_buf[6] >> 4)  | (sbus_buf[7] << 4))                          & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[5]  = (int16_t)(((sbus_buf[7] >> 7)  | (sbus_buf[8] << 1)  | (sbus_buf[9] << 9))     & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[6]  = (int16_t)(((sbus_buf[9] >> 2)  | (sbus_buf[10] << 6))                         & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[7]  = (int16_t)(((sbus_buf[10] >> 5) | (sbus_buf[11] << 3))                         & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[8]  = (int16_t)((sbus_buf[12]        | (sbus_buf[13] << 8))                         & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[9]  = (int16_t)(((sbus_buf[13] >> 3) | (sbus_buf[14] << 5))                         & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[10] = (int16_t)(((sbus_buf[14] >> 6) | (sbus_buf[15] << 2) | (sbus_buf[16] << 10))   & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[11] = (int16_t)(((sbus_buf[16] >> 1) | (sbus_buf[17] << 7))                         & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[12] = (int16_t)(((sbus_buf[17] >> 4) | (sbus_buf[18] << 4))                         & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[13] = (int16_t)(((sbus_buf[18] >> 7) | (sbus_buf[19] << 1) | (sbus_buf[20] << 9))    & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[14] = (int16_t)(((sbus_buf[20] >> 2) | (sbus_buf[21] << 6))                         & 0x07FF) - RC_CH_VALUE_OFFSET;
        WFLY_raw[15] = (int16_t)(((sbus_buf[21] >> 5) | (sbus_buf[22] << 3))                         & 0x07FF) - RC_CH_VALUE_OFFSET;
        return 1;
    }
    // memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断
    return 0;
}

/**
 * @brief 对sbus_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void RemoteControlRxCallback()
{
    if (sbus_to_rc(rc_usart_instance->recv_buff)) {
        WFLY_mapping();
        DaemonReload(rc_daemon_instance); // 帧头错误时不延续上一条遥控指令
    }
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
void RCLostCallback(void *id)
{
    static uint16_t restart_count = 0;

    memset(WFLY_ctrl, 0, sizeof(WFLY_ctrl)); // 清空遥控器数据

    if (++restart_count < RC_RESTART_INTERVAL_COUNT)
        return;

    restart_count = 0;
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote control lost");
}

WFLY_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 100, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);
    memset(WFLY_ctrl, 0, sizeof(WFLY_ctrl));
    rc_init_flag = 1;
    return WFLY_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    // rc_daemon_instance->temp_count--;
    // if(rc_daemon_instance->temp_count <= 0){
    //     rc_daemon_instance->temp_count = 0;
    // }
    if (rc_init_flag)
        return DaemonIsOnline(rc_daemon_instance);
    return 0;
}
