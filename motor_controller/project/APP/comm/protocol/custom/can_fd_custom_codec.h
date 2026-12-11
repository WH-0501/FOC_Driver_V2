#ifndef __CAN_FD_CUSTOM_CODEC_H__
#define __CAN_FD_CUSTOM_CODEC_H__

#include <stdint.h>
#include <stdbool.h>
#include "error_types.h"
#include "datatypes.h"

uint16_t can_fd_codec_read_u16_be(const uint8_t *p);
int16_t can_fd_codec_read_i16_be(const uint8_t *p);

void can_fd_codec_write_u16_be(uint8_t *p, uint16_t v);
void can_fd_codec_write_i16_be(uint8_t *p, int16_t v);

float can_fd_codec_q12_to_float(uint16_t raw);
uint16_t can_fd_codec_float_to_q12(float v);

float can_fd_codec_pos_q7_to_rad(int16_t raw);
int16_t can_fd_codec_rad_to_pos_q7(float rad);

float can_fd_codec_vel_q7_rpm_to_rad_s(int16_t raw);
int16_t can_fd_codec_rad_s_to_vel_q7_rpm(float rad_s);

/* PID settings: 6-byte Q12 gains, A1 01, four float32 BE values:
 * limit, i_limit, ramp, d_filter. Legacy gains-only writes retain these fields. */
void can_fd_codec_pack_pid_settings(const pid_param_t *pid, uint8_t out[24]);
bool can_fd_codec_unpack_pid_settings(const uint8_t *in, uint8_t len, pid_param_t *pid);
void can_fd_codec_pack_pid(float kp, float ki, float kd, uint8_t out[6]);
void can_fd_codec_unpack_pid(const uint8_t in[6], float *kp, float *ki, float *kd);

void can_fd_codec_pack_protect(const motor_limits_t *lim, uint8_t out[6]);
void can_fd_codec_unpack_protect(const uint8_t in[6], motor_limits_t *lim);

/**
 * 周期上报 error 字节：BIT7=0 保护子码，BIT7=1 IAP 子码（IAP 场景由其它帧携带）。
 * V2 在 V1 子码 0x00~0x0F 基础上扩展 0x10~；多 fault 位时按优先级取主因（方案 A）。
 */
#define CAN_FD_ERR_IAP_FLAG       0x80u
#define CAN_FD_ERR_PROTECT(sub)   ((uint8_t)((sub) & 0x7Fu))

uint8_t can_fd_codec_fault_to_error(fault_t fault);

uint8_t can_fd_codec_pad_canfd_len(uint8_t len);

int32_t can_fd_rad_to_urad(float rad);

int16_t can_fd_amp_to_ma(float amp);

void can_fd_write_i32_be(uint8_t *p, int32_t v);

#endif /* __CAN_FD_CUSTOM_CODEC_H__ */
