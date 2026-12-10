#ifndef __CAN_FD_CUSTOM_H__
#define __CAN_FD_CUSTOM_H__

/**
 * 自定义 CAN-FD 协议常量，与 motor_controller_gui/protocol/constants.py 对齐。
 */

#include <stdint.h>
#include "comm_protocol.h"

#define CAN_FD_BROADCAST_ID     0x00u
#define CAN_FD_IAP_ID           0x7FFu

#define CAN_FD_PID_FORMAT       4096.0f  ///< V2 PID / MIT 刚度阻尼：运行值 = raw / CAN_FD_PID_FORMAT
#define CAN_FD_POS_SCALE        128.0f  ///< 位置 Q7：1 LSB = 1/128 rad

/** 0xAB 应答电角：int32 大端，1 LSB = 1e-6 rad */
#define CAN_FD_ALIGN_ANGLE_SCALE  1000000.0f
#define CAN_FD_ALIGN_REPLY_LEN    62u
#define CAN_FD_ALIGN_FLAG_OK      (1u << 0)  ///< align_ok
#define CAN_FD_ALIGN_FLAG_FLIPPED (1u << 1)  ///< 本次翻转了 direction
#define CAN_FD_ALIGN_FLAG_ENGAGED (1u << 2)  ///< 转子已吸合
#define CAN_FD_ALIGN_FLAG_DONE    (1u << 3)  ///< electrical_align_done

#define IDENT_CMD_CONTROL 0xC0u
#define IDENT_CMD_STATUS  0xC1u
#define IDENT_CMD_APPLY   0xC2u

#define CAN_FD_REPORT_HZ_DEFAULT  1000u ///< 默认上报频率 1000Hz
#define CAN_FD_REPORT_HZ_MAX      1000u ///< 最大上报频率 1000Hz

/** 0xB9~0xBB：v5=9×float+8×u16（含 current_sense / encoder） */
#define CAN_FD_DEBUG_PAYLOAD_LEN     62u
#define CAN_FD_DEBUG_PAYLOAD_VERSION 5u
/* Speed-loop synchronized snapshot; v5 layout plus float32 BE at bytes 58..61. */
#define CAN_FD_DEBUG_SPEED_PAYLOAD_VERSION 6u

typedef enum
{
  CAN_FD_CMD_SYNC = 0x00,
  CAN_FD_CMD_TAR_POS = 0x01,
  CAN_FD_CMD_TAR_VEL = 0x02,
  CAN_FD_CMD_TAR_CURR = 0x03,
  CAN_FD_CMD_TAR_POS_VEL = 0x12,
  CAN_FD_CMD_TAR_POS_CURR = 0x13,
  CAN_FD_CMD_TAR_VEL_CURR = 0x23,
  CAN_FD_CMD_TAR_POS_VEL_CURR = 0x30,

  CAN_FD_CMD_FAULT_RESET = 0x39,
  CAN_FD_CMD_ENABLE = 0x40,
  CAN_FD_CMD_CONTROL_MODE = 0x41,
  CAN_FD_CMD_SET_POS_PID = 0x42,
  CAN_FD_CMD_SET_VEL_PID = 0x43,
  CAN_FD_CMD_SET_CUR_PID = 0x44,
  CAN_FD_CMD_SET_STIFF_DAMP = 0x45,
  CAN_FD_CMD_SET_PROTECT = 0x46,
  CAN_FD_CMD_GET_POS_PID = 0x47,
  CAN_FD_CMD_GET_VEL_PID = 0x48,
  CAN_FD_CMD_GET_CUR_PID = 0x49,
  CAN_FD_CMD_GET_STIFF_DAMP = 0x4A,
  CAN_FD_CMD_GET_PROTECT = 0x4B,
  CAN_FD_CMD_SET_NODE_ID = 0x4C,
  CAN_FD_CMD_SAVE_PARAMS = 0x4D,
  CAN_FD_CMD_RESET_TO_FACTORY = 0x4E,
  CAN_FD_CMD_CLEAR_FAULT = 0x4F,
  CAN_FD_CMD_SET_ORIGIN = 0x50,
  CAN_FD_CMD_GET_MOTOR_TYPE = 0x52,
  CAN_FD_CMD_GET_MOTOR_PARAM = 0x53,
  CAN_FD_CMD_RESET_PID_TO_FACTORY = 0x54,
  
  CAN_FD_CMD_DEBUG_CONFIG = 0xB8,     ///< 调试流配置（单播）
  CAN_FD_CMD_DEBUG_CURRENT = 0xB9,    ///< 调试推送：电流环快照
  CAN_FD_CMD_DEBUG_SPEED = 0xBA,      ///< 调试推送：速度环快照
  CAN_FD_CMD_DEBUG_POSITION = 0xBB,   ///< 调试推送：位置环快照
  CAN_FD_CMD_SET_REPORT_RATE = 0x7F,  ///< 设置周期上报频率
  CAN_FD_CMD_COMMAND_ACK = 0x7E,      ///< 单播分发完成确认（非 IAP）

/** 0x53 应答：电机本体只读参数（大端） */
#define CAN_FD_MOTOR_PARAM_REPLY_LEN  16u
#define CAN_FD_MOTOR_PARAM_FLAG_ALIGN_DONE  (1u << 0)
  
  CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE = 0xAB,   ///< 电角度校准命令
  CAN_FD_CMD_GET_SPEED_LIMITS = 0xB5,       ///< 获取速度限制命令
  CAN_FD_CMD_SET_CURRENT_SOFT_SPEED = 0xB6, ///< 设置当前软速度命令
  CAN_FD_CMD_VERIFY_ELECTRICAL = 0xB1,      ///< 验证电气命令
  CAN_FD_CMD_VERIFY_SAMPLE = 0xB2,          ///< 验证采样命令
  CAN_FD_CMD_MCU_TEMP_CALIB = 0xAC,         ///< MCU温度校准命令

  CAN_FD_CMD_KTH71_CAL_START = 0xAD,        ///< KTH71校准启动命令
  CAN_FD_CMD_KTH71_CAL_STATUS = 0xAE,       ///< KTH71校准状态命令
  CAN_FD_CMD_KTH71_CAL_STOP = 0xAF,         ///< KTH71校准停止命令
  CAN_FD_CMD_KTH71_CAL_TRIGGER = 0xB0,      ///< KTH71校准触发命令

  CAN_FD_CMD_IAP_ENTER = 0xF8,              ///< IAP进入命令
  CAN_FD_CMD_IAP_START = 0xF9,              ///< IAP启动命令
  CAN_FD_CMD_IAP_DATA = 0xFA,               ///< IAP数据命令
  CAN_FD_CMD_IAP_END = 0xFB,                ///< IAP结束命令
  CAN_FD_CMD_IAP_STATUS = 0xFC,             ///< IAP状态命令
  CAN_FD_CMD_IAP_FW_VERSION = 0xFD,         ///< IAP固件版本命令
  CAN_FD_CMD_IAP_VERIFY = 0xFE,             ///< IAP验证命令
  CAN_FD_CMD_IAP_RESET = 0xFF,              ///< IAP重置命令

  CAN_FD_CMD_PERIOD_REPORT = 0x00,          ///< 周期上报命令
} can_fd_cmd_t;

/** 获取自定义 CAN-FD 协议插件（绑定 AT32 CAN 传输层）。 */
const comm_protocol_ops_t *can_fd_custom_protocol_ops(void);

#endif /* __CAN_FD_CUSTOM_H__ */
