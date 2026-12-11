/* Foreground CAN parser/reporting; FOC ISR is compiled separately. */
#if defined(__CC_ARM)
#pragma Ospace
#endif
#include <math.h>
#include "can_fd_custom.h"
#include "sweep/sweep_protocol.h"
#include "comm.h"
#include "can_fd_custom_codec.h"
#include "can_fd_custom_iap.h"
#include "mc_interface.h"
#include "motor.h"
#include "motor_config.h"
#include "foc_fault.h"
#include "board.h"
#include "common.h"
#include <string.h>

static uint16_t s_node_id;
static bool (*s_send)(const comm_frame_t *frame);
static uint16_t s_report_clock;
static uint32_t s_report_elapsed;
static uint8_t s_tx_cnt;
static uint32_t s_report_interval_us = 1000u;
static uint32_t s_saved_report_interval_us;
static float s_mcu_temp_cal_c;
static motor_handle_t *s_motor;
static uint8_t s_tx_buf[COMM_FRAME_MAX_LEN];
static bool s_request_unicast;

/* Foreground-only response queue. PTB can be busy with a periodic report;
 * retry replies on subsequent polls instead of silently dropping them. */
#define REPLY_QUEUE_DEPTH 16u
static struct { uint16_t id; uint8_t cmd, len, data[COMM_FRAME_MAX_LEN - 2u]; }
    s_replies[REPLY_QUEUE_DEPTH];
static uint8_t s_reply_head;    ///< 下次写入位置
static uint8_t s_reply_tail;    ///< 下次读取(/发送)位置
static uint8_t s_reply_count;   ///< 回复队列中待发送的帧数
static uint32_t s_reply_drops;  ///< 丢弃的回复帧数

/**
 * 调试配置. 由 0xB8 命令设置.
 *     payload[1]: 调试配置掩码. `bit0` 电流环；`bit1` 速度环；`bit2` 位置环
 *     payload[2]: 周期. 单位: Hz
 * 
 * s_debug_mask: 调试配置掩码. `bit0` 电流环；`bit1` 速度环；`bit2` 位置环
 * s_debug_period: 调试周期(1000000u/hz). 单位: us
 */
static uint8_t s_debug_mask, s_debug_next;
static uint16_t s_debug_clock;
static uint32_t s_debug_elapsed[3];
static uint32_t s_debug_period = 10000u;

/**
 * @brief 发送 CAN-FD 帧
 * 
 * @param id CAN-FD ID
 * @param cmd 命令
 * @param payload 有效数据
 * @param payload_len 有效数据长度
 * @return true 成功
 * @return false 失败
 */
static bool can_fd_custom_send_frame(uint32_t id, uint8_t cmd, const uint8_t *payload, uint8_t payload_len)
{
  comm_frame_t frame;
  uint8_t total_len;
  uint8_t padded_len;

  if (s_send == NULL || !comm_tx_ready(cmd == 0xBFu))
  {
    return false;
  }

  total_len = (uint8_t)(2u + payload_len);
  padded_len = can_fd_codec_pad_canfd_len(total_len);
  if (padded_len > COMM_FRAME_MAX_LEN)
  {
    return false;
  }

  s_tx_buf[0] = s_tx_cnt++;
  s_tx_buf[1] = cmd;
  if (payload_len) memcpy(s_tx_buf + 2u, payload, payload_len);
  memset(s_tx_buf + total_len, 0, padded_len - total_len);

  frame.id = id;
  frame.len = padded_len;
  frame.bulk = cmd == 0xBFu;
  frame.data = s_tx_buf;

  return s_send(&frame);
}

/**
 * @brief 发送应答帧
 * 
 * @param cmd 命令
 * @param payload 有效数据
 * @param payload_len 有效数据长度
 */
static void can_fd_custom_flush_reply(void)
{
  if (s_reply_count != 0u &&
      can_fd_custom_send_frame(s_replies[s_reply_tail].id, s_replies[s_reply_tail].cmd,
                              s_replies[s_reply_tail].data, s_replies[s_reply_tail].len))
  {
    s_reply_tail = (uint8_t)((s_reply_tail + 1u) % REPLY_QUEUE_DEPTH);
    --s_reply_count;
  }
}

/**
 * @brief 入队
 * 
 * 1. 先尝试发出对头的一帧
 * 
 * 1. 检查队列是否已满
 * 2. 检查有效数据长度是否超过最大长度
 * 3. 添加到队列
 * 4. 刷新回复队列
 * 
 * @param cmd 命令
 * @param payload 有效数据. 最大长度为 COMM_FRAME_MAX_LEN - 2u
 * @param payload_len 有效数据长度
 * @return true 成功
 */
static bool can_fd_custom_queue_reply(uint8_t cmd, const uint8_t *payload, uint8_t payload_len)
{
  // 1. 先尝试发出对头的一帧
  can_fd_custom_flush_reply();
  // 2. 检查队列是否已满. 若队列满或载荷超过62Bytes，则入队失败
  if (s_reply_count >= REPLY_QUEUE_DEPTH || payload_len > COMM_FRAME_MAX_LEN - 2u)
  {
    return false;
  }
  // 3. 添加到队列
  s_replies[s_reply_head].id = s_node_id;
  s_replies[s_reply_head].cmd = cmd;
  s_replies[s_reply_head].len = payload_len;
  if (payload_len != 0u) memcpy(s_replies[s_reply_head].data, payload, payload_len);
  s_reply_head = (uint8_t)((s_reply_head + 1u) % REPLY_QUEUE_DEPTH);
  ++s_reply_count;
  // 4. 再尝试发送一帧
  can_fd_custom_flush_reply();
  return true;
}

static void can_fd_custom_reply(uint8_t cmd, const uint8_t *payload, uint8_t payload_len)
{
  if (s_request_unicast && !can_fd_custom_queue_reply(cmd, payload, payload_len))
    ++s_reply_drops;
}

static bool can_fd_custom_require_disabled(void)
{
  return mc_get_fsm_state() == STATE_IDLE && !motor_is_armed(s_motor);
}

static bool can_fd_custom_motor_id_match(uint8_t motor_id)
{
  if (motor_id == 0u)
  {
    return true;
  }

  return (motor_id == (uint8_t)(s_node_id & 0xFFu));
}

static control_mode_t can_fd_custom_wire_mode_to_ctrl(uint8_t wire_mode)
{
  /* Preserve invalid values so the common API rejects them explicitly. */
  return (control_mode_t)wire_mode;
}

static uint8_t can_fd_custom_ctrl_to_wire_mode(control_mode_t mode)
{
  if (mode >= CTRL_MODE_RESERVED)
  {
    return (uint8_t)CTRL_MODE_IDLE;
  }
  return (uint8_t)mode;
}

static bool can_fd_custom_id_match(uint32_t id)
{
  if (id == CAN_FD_BROADCAST_ID)
  {
    return true;
  }

  if (id == CAN_FD_IAP_ID)
  {
    return true;
  }

  return (id == (uint32_t)s_node_id);
}

static void can_fd_custom_cycle_set(uint8_t enable)
{
  if (enable == 0u)
  {
    if (s_report_interval_us != 0u)
    {
      s_saved_report_interval_us = s_report_interval_us;
    }
    s_report_interval_us = 0u;
  }
  else
  {
    if (s_saved_report_interval_us == 0u)
    {
      s_saved_report_interval_us = 1000000u / (uint32_t)CAN_FD_REPORT_HZ_DEFAULT;
    }
    s_report_interval_us = s_saved_report_interval_us;
  }
}

static void can_fd_custom_apply_pos(motor_handle_t *m, int16_t pos_raw)
{
  m->ref.position_rad = can_fd_codec_pos_q7_to_rad(pos_raw);
}

static void can_fd_custom_apply_vel(motor_handle_t *m, int16_t vel_raw)
{
  m->ref.speed_rad_s = can_fd_codec_vel_q7_rpm_to_rad_s(vel_raw);
}

static void can_fd_custom_apply_curr(motor_handle_t *m, int16_t curr_ma)
{
  /// TODO: 根据上层传递的参数类型,当前为电流,直接赋值 iq,若为 扭矩值, 则赋值 torque_nm
  foc_sweep_stop(m, SWEEP_COMMAND);
  m->ref.iq = (float)curr_ma / 1000.0f;
}

static void can_fd_custom_parse_entries(const uint8_t *payload, uint8_t payload_len, uint8_t entry_size,
                                        void (*apply_entry)(motor_handle_t *m, const uint8_t *entry))
{
  motor_handle_t *m = motor_get_handler();
  uint8_t offset = 0u;

  if (apply_entry == NULL)
  {
    return;
  }

  while ((uint8_t)(offset + entry_size) <= payload_len)
  {
    const uint8_t *entry = &payload[offset];

    if (can_fd_custom_motor_id_match(entry[0]))
    {
      apply_entry(m, entry);
    }

    offset = (uint8_t)(offset + entry_size);
  }
}

static void can_fd_custom_apply_pos_entry(motor_handle_t *m, const uint8_t *entry)
{
  can_fd_custom_apply_pos(m, can_fd_codec_read_i16_be(&entry[1]));
}

static void can_fd_custom_apply_vel_entry(motor_handle_t *m, const uint8_t *entry)
{
  can_fd_custom_apply_vel(m, can_fd_codec_read_i16_be(&entry[1]));
}

static void can_fd_custom_apply_curr_entry(motor_handle_t *m, const uint8_t *entry)
{
  can_fd_custom_apply_curr(m, can_fd_codec_read_i16_be(&entry[1]));
}

static void can_fd_custom_apply_pos_vel_entry(motor_handle_t *m, const uint8_t *entry)
{
  can_fd_custom_apply_pos(m, can_fd_codec_read_i16_be(&entry[1]));
  can_fd_custom_apply_vel(m, can_fd_codec_read_i16_be(&entry[3]));
}

static void can_fd_custom_apply_pos_curr_entry(motor_handle_t *m, const uint8_t *entry)
{
  can_fd_custom_apply_pos(m, can_fd_codec_read_i16_be(&entry[1]));
  can_fd_custom_apply_curr(m, can_fd_codec_read_i16_be(&entry[3]));
}

static void can_fd_custom_apply_vel_curr_entry(motor_handle_t *m, const uint8_t *entry)
{
  can_fd_custom_apply_vel(m, can_fd_codec_read_i16_be(&entry[1]));
  can_fd_custom_apply_curr(m, can_fd_codec_read_i16_be(&entry[3]));
}

static void can_fd_custom_apply_pos_vel_curr_entry(motor_handle_t *m, const uint8_t *entry)
{
  can_fd_custom_apply_pos(m, can_fd_codec_read_i16_be(&entry[1]));
  can_fd_custom_apply_vel(m, can_fd_codec_read_i16_be(&entry[3]));
  can_fd_custom_apply_curr(m, can_fd_codec_read_i16_be(&entry[5]));
}

static void can_fd_custom_handle_pos_vel_curr(const uint8_t *payload, uint8_t payload_len)
{
  uint8_t offset = 0u;

  if (payload_len >= 9u)
  {
    uint8_t total_frames = payload[0];
    uint8_t frame_index = payload[1];

    if ((total_frames >= 1u) && (total_frames <= 8u) && (frame_index < total_frames) &&
        (((payload_len - 2u) % 7u) == 0u))
    {
      offset = 2u;
    }
  }

  can_fd_custom_parse_entries(&payload[offset], (uint8_t)(payload_len - offset), 7u,
                            can_fd_custom_apply_pos_vel_curr_entry);
}

static void can_fd_custom_reply_pid(uint8_t reply_cmd, const pid_param_t *pid)
{
  uint8_t payload[24];

  if (pid == NULL)
  {
    return;
  }

  can_fd_codec_pack_pid_settings(pid, payload);
  can_fd_custom_reply(reply_cmd, payload, sizeof(payload));
}

#define CAN_FD_SPEED_LIMIT_FLAG_HARD_OVERSPEED  0x0001u

static void can_fd_reply_speed_limits(uint8_t cmd, error_t error)
{
  motor_runtime_t *rt = motor_runtime(s_motor);
  float gear = s_motor->config.param.gear_ratio;
  uint8_t p[20] = {3u, 0u};
  uint8_t status = 0u;
  if (!(gear > 0.0f)) gear = 1.0f;
  p[1] = (uint8_t)error;
  can_fd_codec_write_u16_be(&p[2], (uint16_t)(MAX_VELOCITY_RPM / gear));
  if (rt != NULL) {
    can_fd_codec_write_u16_be(&p[4], (uint16_t)(RAD_PER_SEC_TO_RPM(rt->current_soft_speed_rad_s) / gear + 0.0001f));
    if (rt->shaft_hard_overspeed_enabled)
    {
      status |= 2u;
    }
    if (s_motor->fsm == STATE_RUNNING && (s_motor->ctrl_mode == CTRL_MODE_TORQUE || s_motor->ctrl_mode == CTRL_MODE_CST) && rt->current_speed_limited)
    {
      status |= 1u;
    }
    p[7] = status;
    can_fd_write_i32_be(&p[16], (s_motor->fsm == STATE_RUNNING && (s_motor->ctrl_mode == CTRL_MODE_TORQUE || s_motor->ctrl_mode == CTRL_MODE_CST)) ?
                      can_fd_rad_to_urad(rt->current_iq_limited / 1000.0f) : 0);
  }
  p[6] = (uint8_t)s_motor->ctrl_mode;
  /* Reuse saturating float conversion for signed milli-units. */
  can_fd_write_i32_be(&p[8], can_fd_rad_to_urad(RAD_PER_SEC_TO_RPM(s_motor->state.shaft.velocity_rad_s) / gear / 1000.0f));
  can_fd_write_i32_be(&p[12], can_fd_rad_to_urad(s_motor->ref.iq / 1000.0f));
  can_fd_custom_reply(cmd, p, sizeof(p));
}

/**
 * @brief 电角度校准结果. 0xAB 命令回复.
 *
 * 本函数只组 62 字节 payload 并入队。发送时数据域为
 * [CNT, CMD=0xAB, payload...]，共 64 字节；Node ID 在仲裁段。
 * 下表 Byte 是数据域下标，多字节字段均为大端。
 * payload[0..13] 为对齐结果，payload[14..61] 为被动电流诊断。
 * 诊断记录的是关断前观察到的峰值样本，不是保护触发时刻的波形。
 *
 *  Byte 0:          CNT，payload length，发送时填写
 *  Byte 1:          CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE (0xAB)
 *  Byte 2:          payload[0], error_t. 0 成功，非 0 失败
 *  Byte 3:          payload[1], 方法. 0 Ud, 1 Uq, 2 Ud 双点, 3 Uq 双点, 4 HFI
 *  Byte 4:          payload[2], 方向 int8. 1 CW, -1(0xFF) CCW, 0 未知
 *  Byte 5:          payload[3], flags. bit0 对齐通过, bit1 本次翻转了方向,
 *                   bit2 转子已吸合, bit3 电气对齐完成
 *  Byte 6~9:        payload[4..7], 对齐后电角 int32, 1 LSB = 1e-6 rad
 *  Byte 10~13:      payload[8..11], 电角零偏 int32, 1 LSB = 1e-6 rad
 *  Byte 14~15:      payload[12..13], 极性探针 Iq int16, 单位 mA
 *  Byte 16:         payload[14], 诊断版本, 固定为 1
 *  Byte 17:         payload[15], peak_phase, 峰值样本所在对齐阶段
 *  Byte 18~21:      payload[16..19], fault uint32, 关断时锁存故障位.
 *                   软件过流为 0x00000004, 与周期上报错误码 0x02 不同
 *  Byte 22~25:      payload[20..23], peak_us uint32, 峰值时刻, 单位 us.
 *                   准备/唤醒阶段记为 0
 *  Byte 26~29:      payload[24..27], samples uint32, 已观察采样数
 *  Byte 30~31:      payload[28..29], over_count uint16, 超阈值样本数, 饱和于 65535
 *  Byte 32~33:      payload[30..31], max_run uint16, 最大连续超阈值样本数, 饱和于 65535
 *  Byte 34~45:      payload[32..43], current[3], 峰值同拍 U/V/W 相电流, float32, 单位 A
 *  Byte 46~51:      payload[44..49], raw[3], 峰值同拍三相 ADC 原始值, uint16
 *  Byte 52~57:      payload[50..55], offset[3], 峰值同拍三相 ADC 零偏, uint16
 *  Byte 58~61:      payload[56..59], threshold, 该样本的软件过流阈值, float32, 单位 A
 *  Byte 62:         payload[60], end_phase, 结束时的对齐阶段
 *  Byte 63:         payload[61], valid. 1 有诊断样本; 0 无, 启动被拒绝时不附带旧数据
 *
 * 阶段号与 foc_calibration.c 的 P_* 一致:
 *  0 IDLE, 1 PREPARED, 2 FIRST, 3 FORWARD, 4 REVERSE, 5 BASE,
 *  6 TO_PROBE, 7 PROBE, 8 RETURN, 9 FINAL, 10 SECOND, 11 DUAL_RETURN,
 *  12 POLARITY, 13 RELOCK, 14 HFI, 15 HFI_REST, 16 HFI_LOCK,
 *  17 VERIFY, 18 DRAIN, 19 DONE, 20 COMMIT_LOCK.
 *
 * @param r 硬件关闭后冻结的对齐结果
 * @return true 已入队
 */
static bool reply_align(const cal_alignment_result_t *r)
{
  const cal_alignment_diagnostic_t *d = &r->diagnostic;
  uint8_t p[CAN_FD_ALIGN_REPLY_LEN] = {0};
  p[0] = (uint8_t)r->error; p[1] = r->method;
  p[2] = (uint8_t)r->direction; p[3] = r->flags;
  can_fd_write_i32_be(&p[4], can_fd_rad_to_urad(r->theta_rad));
  can_fd_write_i32_be(&p[8], can_fd_rad_to_urad(r->offset_rad));
  can_fd_codec_write_i16_be(&p[12], can_fd_amp_to_ma(r->probe_a));
  p[14] = 1u; p[15] = d->peak_phase;
  can_fd_write_i32_be(&p[16], (int32_t)d->fault);
  can_fd_write_i32_be(&p[20], (int32_t)d->peak_us);
  can_fd_write_i32_be(&p[24], (int32_t)d->samples);
  can_fd_codec_write_u16_be(&p[28], d->over_count);
  can_fd_codec_write_u16_be(&p[30], d->max_run);
  for (unsigned k = 0; k < 4; ++k) {
    uint32_t bits; float value = k < 3 ? d->current[k] : d->threshold;
    memcpy(&bits, &value, sizeof(bits));
    can_fd_write_i32_be(&p[k < 3 ? 32u+4u*k : 56u], (int32_t)bits);
    if (k < 3) {
      can_fd_codec_write_u16_be(&p[44u+2u*k], d->raw[k]);
      can_fd_codec_write_u16_be(&p[50u+2u*k], d->offset[k]);
    }
  }
  p[60] = d->end_phase; p[61] = d->valid;
  return can_fd_custom_queue_reply(CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE, p, sizeof(p));
}

/**
 * @brief 电角验证曲线样本. 0xB2 推送.
 *
 * 本函数只组 32 字节 payload 并入队。发送时数据域为
 * [CNT, CMD=0xB2, payload...]，有效 34 字节，CAN-FD 补零到 48 字节；
 * Node ID 在仲裁段。下表 Byte 是数据域下标，多字节字段均为大端。
 * 验证过程中约每 50 ms 一帧，每个锁定点结束再推一帧验收样本。
 * 角度均为电角或机械位移，1 LSB = 1e-6 rad。
 *
 *  Byte 0:          CNT，发送时填写
 *  Byte 1:          CAN_FD_CMD_VERIFY_SAMPLE (0xB2)
 *  Byte 2:          payload[0], 版本, 固定为 1
 *  Byte 3:          payload[1], phase. 0 初始锁定, 1 正扫, 2 反扫
 *  Byte 4:          payload[2], settled. 1 锁定末验收点, 0 过程采样
 *  Byte 5:          payload[3], 保留, 固定为 0
 *  Byte 6~7:        payload[4..5], session uint16, 主机在 0xB1 请求里分配的会话号
 *  Byte 8~9:        payload[6..7], sequence uint16, 本次验证内的采样序号, 从 0 起
 *  Byte 10~13:      payload[8..11], elapsed_ms int32, 自验证开始经过的毫秒数
 *  Byte 14~17:      payload[12..15], target int32, 目标电角
 *  Byte 18~21:      payload[16..19], measured int32, 反馈电角
 *  Byte 22~25:      payload[20..23], error int32, 反馈相对目标的最短角差
 *  Byte 26~29:      payload[24..27], mechanical int32, 相对初始锁定结束位置的累计机械位移
 *  Byte 30~33:      payload[28..31], expected_mechanical int32,
 *                   由目标电角和极对数算出的期望机械位移
 *
 * @param sample 一帧已冻结的验证采样
 * @param session 启动该次验证的会话号
 * @return true 已入队
 */
static bool reply_sample(const cal_verify_sample_t *sample, uint16_t session)
{
  uint8_t p[32] = {0};
  p[0] = 1u; p[1] = sample->phase; p[2] = sample->settled ? 1u : 0u;
  can_fd_codec_write_u16_be(&p[4], session);
  can_fd_codec_write_u16_be(&p[6], sample->sequence);
  can_fd_write_i32_be(&p[8], (int32_t)sample->elapsed_ms);
  can_fd_write_i32_be(&p[12], can_fd_rad_to_urad(sample->target_rad));
  can_fd_write_i32_be(&p[16], can_fd_rad_to_urad(sample->measured_rad));
  can_fd_write_i32_be(&p[20], can_fd_rad_to_urad(sample->error_rad));
  can_fd_write_i32_be(&p[24], can_fd_rad_to_urad(sample->mechanical_rad));
  can_fd_write_i32_be(&p[28], can_fd_rad_to_urad(sample->expected_mechanical_rad));
  return can_fd_custom_queue_reply(CAN_FD_CMD_VERIFY_SAMPLE, p, sizeof(p));
}

/**
 * @brief 电角验证结束应答. 0xB1 命令回复.
 *
 * 本函数只组 12 字节 payload 并入队。发送时数据域为
 * [CNT, CMD=0xB1, payload...]，有效 14 字节，CAN-FD 补零到 16 字节；
 * Node ID 在仲裁段。下表 Byte 是数据域下标，多字节字段均为大端。
 * 启动被拒绝时立即回复，samples 与 max_error 为 0；
 * 正常结束排在最后一帧 0xB2 之后。max_error 只统计锁定点，
 * 提前退出时为 0 不表示通过。
 *
 *  Byte 0:          CNT，发送时填写
 *  Byte 1:          CAN_FD_CMD_VERIFY_ELECTRICAL (0xB1)
 *  Byte 2:          payload[0], 版本, 固定为 1
 *  Byte 3:          payload[1], error_t. 0 成功，非 0 失败
 *  Byte 4~5:        payload[2..3], session uint16, 与请求中的会话号相同
 *  Byte 6~7:        payload[4..5], samples uint16, 本次验证产生的 0xB2 样本数
 *  Byte 8~9:        payload[6..7], 保留, 固定为 0
 *  Byte 10~13:      payload[8..11], max_error int32, 锁定点最大角差绝对值,
 *                   1 LSB = 1e-6 rad
 *
 * @param error 结束或拒绝原因
 * @param session 启动该次验证的会话号
 * @param samples 本次验证产生的曲线样本数
 * @param max_error 已测锁定点的最大电角误差, 单位 rad
 * @return true 已入队
 */
static bool reply_verification(error_t error, uint16_t session, uint16_t samples, float max_error)
{
  uint8_t p[12] = {1u, 0u};
  p[1] = (uint8_t)error;
  can_fd_codec_write_u16_be(p+2, session);
  can_fd_codec_write_u16_be(p+4, samples);
  can_fd_write_i32_be(p+8, can_fd_rad_to_urad(max_error));
  return can_fd_custom_queue_reply(CAN_FD_CMD_VERIFY_ELECTRICAL, p, sizeof(p));
}

static void write_float(uint8_t *p, float v) { uint32_t b; memcpy(&b,&v,4); can_fd_write_i32_be(p,b); }

static bool send_status(uint8_t cmd, error_t err,
                        const foc_ident_status_t *s) {
  uint8_t out[46] = {1, 0};
  out[1]=(uint8_t)err; out[2]=(uint8_t)s->stage; out[3]=(uint8_t)s->error; out[4]=s->result.valid;
  can_fd_write_i32_be(out+8,s->elapsed_ms); write_float(out+12,s->result.rs);
  write_float(out+16,s->result.ld); write_float(out+20,s->result.lq); write_float(out+24,s->result.flux);
  out[5]=s->diagnostic.failed_stage; out[6]=s->diagnostic.rs_stage; out[7]=1; /* diagnostic extension */
  write_float(out+28,s->diagnostic.current_a); write_float(out+32,s->diagnostic.spread_a);
  write_float(out+36,s->diagnostic.voltage_v);
  if (s->error == IDENT_MOTION && s->diagnostic.motion_kind != IDENT_MOTION_NONE) {
    /* 40-byte prefix unchanged. This suffix fits in the existing 48-byte DLC. */
    out[40] = s->diagnostic.motion_kind;
    out[41] = 1u;
    write_float(out+42, s->diagnostic.motion_value);
    return can_fd_custom_queue_reply(cmd, out, sizeof(out));
  }
  return can_fd_custom_queue_reply(cmd, out, 40u);
}

/* MC retains the snapshot or sample until the queue accepts the frame. */
static bool can_fd_custom_calibration_event(const mc_calibration_event_t *event, uint16_t tag)
{
  if (event->sample) return reply_sample(&event->data.sample, tag);
  if (event->type == MC_CAL_ELECTRICAL_ALIGN)
    return reply_align(&event->data.alignment);
  if (event->type == MC_CAL_ELECTRICAL_VERIFY)
  {
    const cal_verify_result_t *r = &event->data.verification;
    return reply_verification(r->error, tag, r->samples, r->max_error);
  }
  const foc_ident_status_t *status = &event->data.identification;
  return send_status(IDENT_CMD_CONTROL, status->completion_error, status);
}

static void handle_identification(motor_handle_t *m, uint8_t cmd, const uint8_t *p, uint8_t len)
{
  foc_ident_status_t s;
  error_t err = ERR_NONE;
  if (!p || len < 1u || p[0] != 1u) err = ERR_PARAM;
  else if (cmd == IDENT_CMD_CONTROL) {
    if (len < 2u) err = ERR_PARAM;
    else if (p[1] == 0u) {
      if (mc_stop_identification()) return; /* The accepted request owns completion. */
    } else if (p[1] > IDENT_ALL || (len != 2u && len < 16u)) err = ERR_PARAM;
    else {
      mc_calibration_request_t r = {MC_CAL_RSLS, CAL_ELEC_ALIGN_UD, NULL, false};
      ident_config_t c;
      r.type = p[1] == IDENT_ALL ? MC_CAL_SEQUENCE : p[1] == IDENT_FLUX ? MC_CAL_FLUX : MC_CAL_RSLS;
      r.use_existing_alignment = len >= 17u && (p[16] & 1u);
      if (len >= 16u) {
        c.current_a = can_fd_codec_read_u16_be(p+2)*0.001f; c.voltage_v = can_fd_codec_read_u16_be(p+4)*0.001f;
        c.injection_v = can_fd_codec_read_u16_be(p+6)*0.001f; c.injection_hz = (float)can_fd_codec_read_u16_be(p+8);
        c.speed_rad_s = can_fd_codec_read_u16_be(p+10)*0.01f; c.current_trip_a = can_fd_codec_read_u16_be(p+12)*0.001f;
        c.speed_trip_rad_s = can_fd_codec_read_u16_be(p+14)*0.01f;
        r.config = &c;
      }
      err = mc_request_calibration(&r, can_fd_custom_calibration_event, 0u);
      if (err == ERR_NONE) return; /* Acceptance is only the dispatch ACK. */
    }
  } else if (cmd == IDENT_CMD_APPLY) err = foc_ident_apply(m);
  foc_ident_status(&s);
  if (!send_status(cmd, err, &s)) ++s_reply_drops;
}

static uint16_t can_fd_debug_us_u16(uint32_t us)
{
  return (uint16_t)((us > 65535u) ? 65535u : us);
}

/* Snapshot under a short IRQ mask; serialization/transmission occurs outside it. */
static bool can_fd_debug_send(unsigned loop)
{
  pid_state_t pid;
  pid_param_t cfg;
  float f[9];
  uint8_t p[CAN_FD_DEBUG_PAYLOAD_LEN] = {CAN_FD_DEBUG_PAYLOAD_VERSION, 0u};
  uint32_t irq, stamp, raw;
  motor_runtime_t *rt;
  unsigned i;
  bool active;
  control_mode_t mode;
  if (s_motor == NULL) return false;

  irq = __get_PRIMASK();
  __disable_irq();

  mode = s_motor->ctrl_mode;
  rt = motor_runtime(s_motor);
  
  if (loop == 0u) { pid = s_motor->iq_pid; cfg = s_motor->config.pid.iq; } // 电流PID
  else if (loop == 1u) { pid = s_motor->velocity_pid; cfg = s_motor->config.pid.velocity; } // 速度PID
  else if (loop == 2u) { pid = s_motor->position_pid; cfg = s_motor->config.pid.position; } // 位置PID
  else { pid = s_motor->position_pid; cfg = s_motor->config.pid.position; }

  active = s_motor->fsm == STATE_RUNNING &&
    (loop == 0u ? (mode == CTRL_MODE_TORQUE || mode == CTRL_MODE_CST || mode == CTRL_MODE_SPEED || mode == CTRL_MODE_POSITION) :
     loop == 1u ? (mode == CTRL_MODE_SPEED || mode == CTRL_MODE_POSITION) : mode == CTRL_MODE_POSITION);
  f[0] = loop == 0u ? s_motor->ref.iq :
         loop == 1u ? s_motor->ref.speed_rad_s : s_motor->ref.position_rad;
  f[1] = pid.feedback;
  f[2] = s_motor->state.i_q; f[3] = s_motor->state.i_d;
  f[4] = pid.dt; f[5] = pid.last_integral; f[6] = pid.last_output;
  f[7] = s_motor->state.vbus_filtered;
  f[8] = cfg.kp;
  stamp = pid.timestamp;
  if (loop == 1u && rt != NULL && rt->speed_debug_valid && rt->speed_debug_tick == stamp)
  {
    /* Keep angle/current/feedback/output tied to the same speed PID update,
     * even if foreground transmission occurs several current ticks later. */
    p[0] = CAN_FD_DEBUG_SPEED_PAYLOAD_VERSION;
    f[0] = rt->speed_debug_reference;
    f[2] = rt->speed_debug_iq;
    f[3] = rt->speed_debug_id;
    memcpy(&raw, &rt->speed_debug_shaft_angle_raw_rad, 4u);
    p[58] = (uint8_t)(raw >> 24); p[59] = (uint8_t)(raw >> 16);
    p[60] = (uint8_t)(raw >> 8); p[61] = (uint8_t)raw;
  }
  p[1] = 8u | (active ? 1u : 0u) | (cfg.ramp > 0.0f ? 2u : 0u) |
    (s_motor->fsm == STATE_FAULT ? 4u : 0u);

  if (rt != NULL)
  {
    can_fd_codec_write_u16_be(&p[42], can_fd_debug_us_u16(rt->foc_cur_loop_us));
    can_fd_codec_write_u16_be(&p[44], can_fd_debug_us_u16(rt->foc_vel_loop_us));
    can_fd_codec_write_u16_be(&p[46], can_fd_debug_us_u16(rt->foc_pos_loop_us));
    can_fd_codec_write_u16_be(&p[48], can_fd_debug_us_u16(rt->foc_ctrl_loop_us));
    can_fd_codec_write_u16_be(&p[50], can_fd_debug_us_u16(rt->foc_control_loop_us));
    can_fd_codec_write_u16_be(&p[52], can_fd_debug_us_u16(rt->foc_sense_update_us));
    can_fd_codec_write_u16_be(&p[54], can_fd_debug_us_u16(rt->foc_current_sense_us));
    can_fd_codec_write_u16_be(&p[56], can_fd_debug_us_u16(rt->foc_encoder_update_us));
  }

  __set_PRIMASK(irq); // 恢复中断

  p[2] = (uint8_t)(stamp >> 24); p[3] = (uint8_t)(stamp >> 16);
  p[4] = (uint8_t)(stamp >> 8); p[5] = (uint8_t)stamp;
  for (i = 0u; i < 9u; ++i) {
    memcpy(&raw, &f[i], 4u);
    p[6u+4u*i] = (uint8_t)(raw >> 24); p[7u+4u*i] = (uint8_t)(raw >> 16);
    p[8u+4u*i] = (uint8_t)(raw >> 8); p[9u+4u*i] = (uint8_t)raw;
  }
  return can_fd_custom_send_frame(s_node_id, (uint8_t)(CAN_FD_CMD_DEBUG_CURRENT+loop), p, sizeof(p));
}

static void can_fd_debug_clock(void)
{
  uint16_t now = (uint16_t)board_time_us();
  uint16_t delta = (uint16_t)(now-s_debug_clock);
  unsigned i;
  s_debug_clock = now;
  if (!s_debug_mask) return;
  for (i=0u; i<3u; ++i) {
    if (s_debug_elapsed[i] < s_debug_period) s_debug_elapsed[i] += delta;
  }
  if (can_fd_iap_is_active()) s_debug_mask = 0u;
}

/**
 * @brief 调试环的 poll 函数. 用于周期性发送调试数据.
 * 
 * 在电流、速度、位置三个调试环里，每次调用最多发一帧已经到期的调试数据，并用轮询指针保证多环同时开启时轮流发送。
 * 
 * 1. 检查是否启用调试模式
 * 2. 遍历三个调试环，检查是否需要发送数据
 * 3. 如果需要发送数据，则发送数据
 * 4. 如果不需要发送数据，则返回
 * 
 */
static void can_fd_debug_poll(void)
{
  unsigned j, loop;
  if (!s_debug_mask) return; // 非调试模式
  for (j = 0u; j < 3u; ++j) { // 遍历三个调试环
    loop = (s_debug_next + j) % 3u; // 计算当前调试环的索引
    // 检查是否需要发送数据: 调试模式启用且计时器到期
    if ((s_debug_mask & (1u << loop)) && s_debug_elapsed[loop] >= s_debug_period) {
      if (can_fd_debug_send(loop)) { // 发送数据
        s_debug_elapsed[loop] = 0u; // 重置计时器
        s_debug_next = (uint8_t)((loop + 1u) % 3u); // 更新轮询指针
      }
      return; // 最多一帧/次轮询；忙时重试
    }
  }
}

static void can_fd_custom_handle_command(uint8_t cmd, const uint8_t *payload, uint8_t payload_len)
{
  motor_handle_t *m = s_motor;
  uint8_t reply_payload[6];
  uint16_t hz;
  int16_t temp_cal_raw;
  uint8_t node_id_be[2];
  error_t result;

  if (m == NULL)
  {
    return;
  }

  if (can_fd_iap_is_active() && (cmd < CAN_FD_CMD_IAP_ENTER))
  {
    return;
  }

  if (s_request_unicast && cmd >= IDENT_CMD_CONTROL && cmd <= IDENT_CMD_APPLY) {
    handle_identification(m, cmd, payload, payload_len);
    return;
  }

  if (s_request_unicast && sweep_protocol_handle(m, cmd, payload, payload_len, can_fd_custom_reply)) return;

  switch (cmd)
  {
    case CAN_FD_CMD_DEBUG_CONFIG:
    {
      uint8_t reply[5] = {1u, 0u, s_debug_mask, 0u, 0u};
      uint16_t hz = payload_len >= 4u ? can_fd_codec_read_u16_be(&payload[2]) : 0u;
      if (!s_request_unicast) break;
      if (payload_len < 4u || payload[0] != 1u || (payload[1] & ~7u) ||
          (payload[1] && (hz < 1u || hz > 1000u ||
           hz * ((payload[1]&1u) + ((payload[1]>>1)&1u) + ((payload[1]>>2)&1u)) > 1000u))) {
        reply[1] = (uint8_t)ERR_PARAM;
      } else {
        if (s_debug_mask != payload[1] || (hz && s_debug_period != 1000000u/hz)) {
          memset(s_debug_elapsed, 0, sizeof(s_debug_elapsed));
        }
        s_debug_mask = payload[1];
        s_debug_clock = (uint16_t)board_time_us();
        if (hz) s_debug_period = 1000000u/hz;
        reply[2] = s_debug_mask;
      }
      can_fd_codec_write_u16_be(&reply[3], (uint16_t)(1000000u/s_debug_period));
      can_fd_custom_reply(cmd, reply, sizeof(reply));
      break;
    }

    case CAN_FD_CMD_SYNC:
      s_report_clock = (uint16_t)board_time_us();
      s_report_elapsed = 0u;
      break;

    case CAN_FD_CMD_TAR_POS:
      can_fd_custom_parse_entries(payload, payload_len, 3u, can_fd_custom_apply_pos_entry);
      break;

    case CAN_FD_CMD_TAR_VEL:
      can_fd_custom_parse_entries(payload, payload_len, 3u, can_fd_custom_apply_vel_entry);
      break;

    case CAN_FD_CMD_TAR_CURR:
      can_fd_custom_parse_entries(payload, payload_len, 3u, can_fd_custom_apply_curr_entry);
      break;

    case CAN_FD_CMD_TAR_POS_VEL:
      can_fd_custom_parse_entries(payload, payload_len, 5u, can_fd_custom_apply_pos_vel_entry);
      break;

    case CAN_FD_CMD_TAR_POS_CURR:
      can_fd_custom_parse_entries(payload, payload_len, 5u, can_fd_custom_apply_pos_curr_entry);
      break;

    case CAN_FD_CMD_TAR_VEL_CURR:
      can_fd_custom_parse_entries(payload, payload_len, 5u, can_fd_custom_apply_vel_curr_entry);
      break;

    case CAN_FD_CMD_TAR_POS_VEL_CURR:
      can_fd_custom_handle_pos_vel_curr(payload, payload_len);
      break;

    case CAN_FD_CMD_FAULT_RESET:
      result = mc_reset_from_exception();
      reply_payload[0] = (uint8_t)result;
      can_fd_custom_reply(cmd, reply_payload, 1u);
      break;

    case CAN_FD_CMD_ENABLE:
      result = (payload_len >= 1u && payload[0] <= 1u)
          ? (payload[0] ? mc_enable() : mc_disable()) : ERR_PARAM;
      reply_payload[0] = (uint8_t)result;
      can_fd_custom_reply(cmd, reply_payload, 1u);
      break;

    case CAN_FD_CMD_CONTROL_MODE:
      result = (payload_len >= 1u)
          ? mc_set_ctrl_mode(can_fd_custom_wire_mode_to_ctrl(payload[0])) : ERR_PARAM;
      reply_payload[0] = (uint8_t)result;
      can_fd_custom_reply(cmd, reply_payload, 1u);
      break;

    case CAN_FD_CMD_SET_POS_PID:
    case CAN_FD_CMD_SET_VEL_PID:
    case CAN_FD_CMD_SET_CUR_PID:
      if (payload_len >= 6u && can_fd_custom_require_disabled())
      {
        pid_param_t *pid = cmd == CAN_FD_CMD_SET_POS_PID ? &m->config.pid.position :
                           cmd == CAN_FD_CMD_SET_VEL_PID ? &m->config.pid.velocity : &m->config.pid.iq;
        uint8_t reply = cmd == CAN_FD_CMD_SET_POS_PID ? CAN_FD_CMD_GET_POS_PID :
                        cmd == CAN_FD_CMD_SET_VEL_PID ? CAN_FD_CMD_GET_VEL_PID : CAN_FD_CMD_GET_CUR_PID;
        if (!can_fd_codec_unpack_pid_settings(payload, payload_len, pid)) {
          reply_payload[0] = ERR_PARAM;
          can_fd_custom_reply(reply, reply_payload, 1u);
          break;
        }
        if (cmd == CAN_FD_CMD_SET_CUR_PID)
        {
          /* Only gains are shared: retain independent d/q limits and state. */
          m->config.pid.id.kp = pid->kp;
          m->config.pid.id.ki = pid->ki;
          m->config.pid.id.kd = pid->kd;
        }
        mc_clear_pid_state();
        can_fd_custom_reply_pid(reply, pid);
      }
      break;

    case CAN_FD_CMD_SET_STIFF_DAMP:
      if (payload_len >= 4u)
      {
        if (can_fd_custom_require_disabled())
        {
          m->config.mit.stiffness = can_fd_codec_q12_to_float(can_fd_codec_read_u16_be(&payload[0]));
          m->config.mit.damping = can_fd_codec_q12_to_float(can_fd_codec_read_u16_be(&payload[2]));
          can_fd_codec_write_u16_be(&reply_payload[0], can_fd_codec_float_to_q12(m->config.mit.stiffness));
          can_fd_codec_write_u16_be(&reply_payload[2], can_fd_codec_float_to_q12(m->config.mit.damping));
          can_fd_custom_reply(CAN_FD_CMD_GET_STIFF_DAMP, reply_payload, 4u);
        }
      }
      break;

    case CAN_FD_CMD_SET_PROTECT:
      if (payload_len >= 6u)
      {
        if (can_fd_custom_require_disabled())
        {
          can_fd_codec_unpack_protect(payload, &m->config.limits);
          can_fd_codec_pack_protect(&m->config.limits, reply_payload);
          can_fd_custom_reply(CAN_FD_CMD_GET_PROTECT, reply_payload, 6u);
        }
      }
      break;

    case CAN_FD_CMD_GET_POS_PID:
    case CAN_FD_CMD_GET_VEL_PID:
    case CAN_FD_CMD_GET_CUR_PID:
      can_fd_custom_reply_pid(cmd, cmd == CAN_FD_CMD_GET_POS_PID ? &m->config.pid.position :
                             cmd == CAN_FD_CMD_GET_VEL_PID ? &m->config.pid.velocity : &m->config.pid.iq);
      break;

    case CAN_FD_CMD_GET_STIFF_DAMP:
      can_fd_codec_write_u16_be(&reply_payload[0], can_fd_codec_float_to_q12(m->config.mit.stiffness));
      can_fd_codec_write_u16_be(&reply_payload[2], can_fd_codec_float_to_q12(m->config.mit.damping));
      can_fd_custom_reply(CAN_FD_CMD_GET_STIFF_DAMP, reply_payload, 4u);
      break;

    case CAN_FD_CMD_GET_PROTECT:
      can_fd_codec_pack_protect(&m->config.limits, reply_payload);
      can_fd_custom_reply(CAN_FD_CMD_GET_PROTECT, reply_payload, 6u);
      break;

    case CAN_FD_CMD_SET_NODE_ID:
      if ((payload_len >= 2u) && can_fd_custom_require_disabled())
      {
        uint16_t new_id = can_fd_codec_read_u16_be(payload);

        if ((new_id > 0u) && (new_id <= 0x7FEu))
        {
          m->config.comm.can_id = new_id;
          s_node_id = new_id;
          (void)comm_set_node_id_filter(new_id);
          can_fd_codec_write_u16_be(node_id_be, new_id);
          can_fd_custom_reply(cmd, node_id_be, 2u);
        }
      }
      break;

    case CAN_FD_CMD_SAVE_PARAMS:
      if (can_fd_custom_require_disabled())
      {
        reply_payload[0] = motor_config_save(&m->config) ? 1u : 0u;
        can_fd_custom_reply(cmd, reply_payload, 1u);
      }
      break;

    case CAN_FD_CMD_RESET_TO_FACTORY:
      if (can_fd_custom_require_disabled())
      {
        reply_payload[0] = motor_config_reset(&m->config) ? 1u : 0u;
        if (reply_payload[0] != 0u)
        {
          s_node_id = m->config.comm.can_id;
        }
        can_fd_custom_reply(cmd, reply_payload, 1u);
      }
      break;

    case CAN_FD_CMD_RESET_PID_TO_FACTORY:
      if (can_fd_custom_require_disabled())
      {
        reply_payload[0] = motor_config_reset_pid(&m->config) ? 1u : 0u;
        if (reply_payload[0] != 0u)
        {
          (void)mc_clear_pid_state();
        }
        can_fd_custom_reply(cmd, reply_payload, 1u);
      }
      break;

    case CAN_FD_CMD_CLEAR_FAULT:
      result = mc_try_recover_from_fault();
      reply_payload[0] = (uint8_t)result;
      can_fd_custom_reply(cmd, reply_payload, 1u);
      break;

    case CAN_FD_CMD_SET_ORIGIN:
      if (can_fd_custom_require_disabled())
      {
        (void)mc_set_joint_origin();
      }
      break;

    case CAN_FD_CMD_GET_MOTOR_TYPE:
      reply_payload[0] = 0u;
      can_fd_custom_reply(cmd, reply_payload, 1u);
      break;

    case CAN_FD_CMD_GET_MOTOR_PARAM:
    {
      uint8_t mp_reply[CAN_FD_MOTOR_PARAM_REPLY_LEN];
      float gear_ratio;
      uint16_t gear_x1000;
      uint16_t cpr_u16;

      memset(mp_reply, 0, sizeof(mp_reply));
      mp_reply[0] = m->config.param.pole_pairs;
      mp_reply[1] = (uint8_t)m->config.param.direction;
      gear_ratio = m->config.param.gear_ratio;
      if (gear_ratio < 0.0f)
      {
        gear_ratio = 0.0f;
      }
      if (gear_ratio > 65.535f)
      {
        gear_ratio = 65.535f;
      }
      gear_x1000 = (uint16_t)(gear_ratio * 1000.0f + 0.5f);
      can_fd_codec_write_u16_be(&mp_reply[2], gear_x1000);
      can_fd_write_i32_be(&mp_reply[4],
                            can_fd_rad_to_urad(m->config.param.theta_elec_offset_rad));
      can_fd_write_i32_be(&mp_reply[8], can_fd_rad_to_urad(m->config.param.theta_offset_rad));
      cpr_u16 = (uint16_t)m->config.param.encoder_counts_per_rev;
      if (m->config.param.encoder_counts_per_rev > 65535u)
      {
        cpr_u16 = 65535u;
      }
      can_fd_codec_write_u16_be(&mp_reply[12], cpr_u16);
      if (m->config.param.electrical_align_valid == 1u)
      {
        mp_reply[14] |= CAN_FD_MOTOR_PARAM_FLAG_ALIGN_DONE;
      }
      can_fd_custom_reply(cmd, mp_reply, CAN_FD_MOTOR_PARAM_REPLY_LEN);
      break;
    }

    case CAN_FD_CMD_SET_REPORT_RATE:
      if (payload_len >= 2u)
      {
        hz = can_fd_codec_read_u16_be(payload);
        if (hz <= CAN_FD_REPORT_HZ_MAX)
        {
          s_report_interval_us = (hz == 0u) ? 0u : (1000000u / (uint32_t)hz);
          if (s_report_interval_us != 0u)
          {
            s_saved_report_interval_us = s_report_interval_us;
          }
        }
      }
      break;

    case CAN_FD_CMD_GET_SPEED_LIMITS:
      can_fd_reply_speed_limits(cmd, ERR_NONE);
      break;
    case CAN_FD_CMD_SET_CURRENT_SOFT_SPEED:
      result = ERR_PARAM;
      if (payload_len >= 2u) {
        uint16_t rpm = can_fd_codec_read_u16_be(payload);
        float gear = m->config.param.gear_ratio;
        float shaft_rpm = (float)rpm * gear;
        motor_runtime_t *rt = motor_runtime(m);
        if (rt != NULL && gear > 0.0f && shaft_rpm <= MAX_VELOCITY_RPM) {
          rt->current_soft_speed_rad_s = RPM_TO_RAD_PER_SEC(shaft_rpm);
          if (payload_len >= 4u) {
            uint16_t flags = can_fd_codec_read_u16_be(&payload[2]);
            rt->shaft_hard_overspeed_enabled = (flags & CAN_FD_SPEED_LIMIT_FLAG_HARD_OVERSPEED) != 0u;
          }
          result = ERR_NONE;
        }
      }
      can_fd_reply_speed_limits(cmd, result);
      break;

    case CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE: {
      cal_alignment_result_t r = {ERR_NONE};
      mc_calibration_request_t request = {MC_CAL_ELECTRICAL_ALIGN, CAL_ELEC_ALIGN_UD, NULL, false};
      r.method = payload_len ? payload[0] : (uint8_t)CAL_ELEC_ALIGN_METHOD_DEFAULT;
      if (r.method == 0xFFu) {
        if (!mc_alignment_result(&r)) break;
      } else {
        request.method = (cal_elec_align_method_t)r.method;
        r.error = mc_request_calibration(&request, can_fd_custom_calibration_event, 0u);
        if (r.error == ERR_NONE) break;
      }
      if (!reply_align(&r)) ++s_reply_drops;
      break;
    }
    case CAN_FD_CMD_VERIFY_ELECTRICAL: {
      uint16_t session = payload_len >= 3u ? can_fd_codec_read_u16_be(payload+1) : 0u;
      mc_calibration_request_t request = {MC_CAL_ELECTRICAL_VERIFY, CAL_ELEC_ALIGN_UD, NULL, false};
      result = payload_len == 3u && payload[0] == 1u ?
          mc_request_calibration(&request, can_fd_custom_calibration_event, session) : ERR_PARAM;
      if (result != ERR_NONE && !reply_verification(result, session, 0u, 0.0f))
        ++s_reply_drops;
      break;
    }

    case CAN_FD_CMD_MCU_TEMP_CALIB:
      if ((payload_len >= 2u) && can_fd_custom_require_disabled())
      {
        temp_cal_raw = can_fd_codec_read_i16_be(payload);
        s_mcu_temp_cal_c = (float)temp_cal_raw / 100.0f;
        reply_payload[0] = 1u;
        can_fd_custom_reply(cmd, reply_payload, 1u);
      }
      break;

    case CAN_FD_CMD_KTH71_CAL_START:
      if (!mc_kth71_cal_active())
      {
        reply_payload[0] = (uint8_t)mc_kth71_cal_start();
        can_fd_custom_reply(cmd, reply_payload, 1u);
      }
      break;

    case CAN_FD_CMD_KTH71_CAL_STOP:
      reply_payload[0] = (uint8_t)mc_kth71_cal_stop();
      can_fd_custom_reply(cmd, reply_payload, 1u);
      break;

    case CAN_FD_CMD_KTH71_CAL_TRIGGER:
      reply_payload[0] = (uint8_t)mc_kth71_cal_trigger();
      can_fd_custom_reply(cmd, reply_payload, 1u);
      break;

    case CAN_FD_CMD_KTH71_CAL_STATUS:
    {
      uint8_t anlc_status = 0u;

      (void)mc_kth71_cal_get_status(&anlc_status);
      reply_payload[0] = anlc_status;
      can_fd_custom_reply(cmd, reply_payload, 1u);
      break;
    }

    default:
      break;
  }
}

static void can_fd_custom_period_report(void)
{
  motor_handle_t *m = motor_get_handler();
  motor_state_t *s = &m->state;
  uint8_t payload[64];
  int16_t pos_raw;
  int16_t vel_raw;
  int16_t iq_ma;
  int16_t id_ma;
  int16_t ia_ma;
  int16_t ib_ma;
  int16_t ic_ma;
  uint8_t status;
  uint8_t error;
  float temp_c;
  uint8_t temp_u8;
  uint8_t vbus_u8;
  fault_t fault_bits;

  /* joint 位置/速度均为控制系，与 ref 字段一一对应 */
  pos_raw = can_fd_codec_rad_to_pos_q7(s->joint.position_rad);
  vel_raw = can_fd_codec_rad_s_to_vel_q7_rpm(s->joint.velocity_rad_s);
  iq_ma = (int16_t)(s->i_q * 1000.0f);
  id_ma = (int16_t)(s->i_d * 1000.0f);
  ia_ma = (int16_t)(s->phase_current.ampere[0] * 1000.0f);
  ib_ma = (int16_t)(s->phase_current.ampere[1] * 1000.0f);
  ic_ma = (int16_t)(s->phase_current.ampere[2] * 1000.0f);

  status = (uint8_t)(can_fd_custom_ctrl_to_wire_mode(mc_get_ctrl_mode()) & 0x0Fu);
  if (mc_is_enabled())
  {
    status |= 0x10u;
  }

  fault_bits = motor_fault_latched_get(m);
  if (fault_bits == FAULT_NONE)
  {
    fault_bits = motor_fault_status_get(m);
  }
  error = can_fd_codec_fault_to_error(fault_bits);

  temp_c = s->board_temp.value;
  temp_u8 = (uint8_t)(temp_c + 0.5f);

  if (s->vbus < 0.0f)
  {
    s->vbus = 0.0f;
  }
  if (s->vbus > 25.5f)
  {
    vbus_u8 = 255u;
  }
  else
  {
    vbus_u8 = (uint8_t)(s->vbus * 10.0f + 0.5f);
  }

  can_fd_codec_write_i16_be(&payload[0], pos_raw);
  can_fd_codec_write_i16_be(&payload[2], vel_raw);
  can_fd_codec_write_i16_be(&payload[4], iq_ma);
  can_fd_codec_write_i16_be(&payload[6], id_ma);
  can_fd_codec_write_i16_be(&payload[8], ia_ma);
  can_fd_codec_write_i16_be(&payload[10], ib_ma);
  can_fd_codec_write_i16_be(&payload[12], ic_ma);
  payload[14] = status;
  payload[15] = error;
  payload[16] = temp_u8;
  payload[17] = vbus_u8;

  (void)can_fd_custom_send_frame(s_node_id, CAN_FD_CMD_PERIOD_REPORT, payload, 18u);
}

static bool can_fd_custom_init(uint16_t node_id)
{
  s_debug_mask = 0u; s_debug_next = 0u;
  s_debug_clock = (uint16_t)board_time_us();
  memset(s_debug_elapsed, 0, sizeof(s_debug_elapsed));

  s_node_id = node_id;
  s_motor = motor_get_handler();
  s_report_clock = (uint16_t)board_time_us();
      s_report_elapsed = 0u;
  s_tx_cnt = 0u;
  s_request_unicast = false;
  s_reply_head = s_reply_tail = s_reply_count = 0u;
  s_reply_drops = 0u;
  s_mcu_temp_cal_c = 0.0f;
  s_report_interval_us = 1000000u / (uint32_t)CAN_FD_REPORT_HZ_DEFAULT;
  s_saved_report_interval_us = s_report_interval_us;
  can_fd_iap_setup(can_fd_custom_send_frame, &s_node_id, can_fd_custom_cycle_set);
  return (node_id <= 0x7FFu);
}

static void can_fd_custom_deinit(void)
{
  s_send = NULL;
}

static void can_fd_custom_on_rx(const comm_frame_t *frame)
{
  uint8_t cmd;
  const uint8_t *payload;
  uint8_t payload_len;

  if (frame == NULL || frame->len < 2u)
  {
    return;
  }

  if (!can_fd_custom_id_match(frame->id))
  {
    return;
  }

  cmd = frame->data[1];
  payload = &frame->data[2];
  payload_len = (uint8_t)(frame->len - 2u);

  if (frame->id == CAN_FD_IAP_ID)
  {
    if (cmd >= CAN_FD_CMD_IAP_ENTER)
    {
      mc_stop_calibration();
      foc_sweep_stop(s_motor, SWEEP_STOP);
      can_fd_iap_on_rx(frame);
    }
    return;
  }

  if (cmd >= CAN_FD_CMD_IAP_ENTER)
  {
    mc_stop_calibration();
    foc_sweep_stop(s_motor, SWEEP_STOP);
    can_fd_iap_on_rx(frame);
    return;
  }

  /* 对齐/辨识等不支持广播操作 */
  if (frame->id != s_node_id &&
      (cmd == CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE || cmd == CAN_FD_CMD_VERIFY_ELECTRICAL ||
       (cmd >= IDENT_CMD_CONTROL && cmd <= IDENT_CMD_APPLY) ||
       cmd == CAN_FD_CMD_GET_SPEED_LIMITS || cmd == CAN_FD_CMD_SET_CURRENT_SOFT_SPEED ||
       (cmd >= SWEEP_CMD_CONTROL && cmd <= SWEEP_CMD_RESULT))) return;

  s_request_unicast = (frame->id == s_node_id); /* 请求是否为单播 */

  if (cmd == CAN_FD_CMD_COMMAND_ACK) return; /* response-only; no ACK loops */

  can_fd_custom_handle_command(cmd, payload, payload_len);
  if (s_request_unicast && !can_fd_iap_is_active())
  {
    /* Dispatch completion, NOT operation success. Preserve existing typed
     * replies for API results. Echo request identity for host RTT matching. */
    uint8_t ack[2] = {frame->data[0], cmd};
    can_fd_custom_reply(CAN_FD_CMD_COMMAND_ACK, ack, sizeof(ack));
  }
}

static void can_fd_custom_poll(void)
{
  uint32_t report_interval;
  bool recording = sweep_protocol_recording(s_motor);
  uint16_t now = (uint16_t)board_time_us();
  uint16_t delta = (uint16_t)(now - s_report_clock);
  s_report_clock = now;

  /* Accumulate across the 65.536 ms hardware wrap. Saturate while TX is busy
   * so status is sent once when available, never as a catch-up burst. */
  if (s_report_elapsed < 1000000u) s_report_elapsed += delta;

  can_fd_iap_poll();
  can_fd_debug_clock();
  can_fd_custom_flush_reply();
  // 若回复队列非空，则不执行周期上报
  if (s_reply_count != 0u) return;

  /* Debug owns high-rate reporting; retain 5 Hz status for fault/enable supervision. */
  report_interval = s_debug_mask ? 200000u : s_report_interval_us; // 调试模式下，上报周期为 200ms
  // 若使能 sweep, 则最小上报周期为 50ms, 若未使能 sweep, 则上报周期为 report_interval
  report_interval = sweep_protocol_report_interval(report_interval, recording);
  if (report_interval == 0u)
  {
    /* 未使能 sweep 时只执行 debug 的 poll, sweep_protocol_poll 实际无用 */
    if (!recording) can_fd_debug_poll();
    sweep_protocol_poll(s_node_id, can_fd_custom_send_frame);
    return;
  }

  if (s_report_elapsed >= report_interval)
  {
    s_report_elapsed = 0u;
    can_fd_custom_period_report();
  }
  if (!recording) can_fd_debug_poll();
  sweep_protocol_poll(s_node_id, can_fd_custom_send_frame);
}

static void can_fd_custom_bind_transport(bool (*send_fn)(const comm_frame_t *frame))
{
  s_send = send_fn;
}

static const comm_protocol_ops_t s_can_fd_custom_ops = {
    .name = "can_fd_custom",
    .init = can_fd_custom_init,
    .deinit = can_fd_custom_deinit,
    .on_rx = can_fd_custom_on_rx,
    .poll = can_fd_custom_poll,
    .bind_transport = can_fd_custom_bind_transport,
};

const comm_protocol_ops_t *can_fd_custom_protocol_ops(void)
{
  return &s_can_fd_custom_ops;
}

