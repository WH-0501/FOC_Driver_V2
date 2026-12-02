/* Foreground CAN parser/reporting; FOC ISR is compiled separately. */
#if defined(__CC_ARM)
#pragma Ospace
#endif
#include <math.h>
#include "can_fd_custom.h"
#include "identification/ident_protocol.h"
#include "sweep/sweep_protocol.h"
#include "comm.h"
#include "can_fd_custom_codec.h"
#include "can_fd_custom_iap.h"
#include "foc_calibration.h"
#include "mc_interface.h"
#include "foc_fsm.h"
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
static bool s_align_pending, s_verify_pending;
static uint16_t s_verify_session;
/* Foreground-only response queue. PTB can be busy with a periodic report;
 * retry replies on subsequent polls instead of silently dropping them. */
#define REPLY_QUEUE_DEPTH 16u
static struct { uint16_t id; uint8_t cmd, len, data[COMM_FRAME_MAX_LEN - 2u]; }
    s_replies[REPLY_QUEUE_DEPTH];
static uint8_t s_reply_head, s_reply_tail, s_reply_count;
static uint32_t s_reply_drops;
/* Diagnostic streaming is foreground only; persistent until explicitly stopped. */
static uint8_t s_debug_mask, s_debug_next;
static uint16_t s_debug_clock;
static uint32_t s_debug_elapsed[3], s_debug_period = 10000u;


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

static void can_fd_custom_reply(uint8_t cmd, const uint8_t *payload, uint8_t payload_len)
{
  if (!s_request_unicast) return;
  can_fd_custom_flush_reply();
  if (s_reply_count >= REPLY_QUEUE_DEPTH || payload_len > COMM_FRAME_MAX_LEN - 2u)
  {
    ++s_reply_drops;
    return;
  }
  s_replies[s_reply_head].id = s_node_id;
  s_replies[s_reply_head].cmd = cmd;
  s_replies[s_reply_head].len = payload_len;
  if (payload_len != 0u) memcpy(s_replies[s_reply_head].data, payload, payload_len);
  s_reply_head = (uint8_t)((s_reply_head + 1u) % REPLY_QUEUE_DEPTH);
  ++s_reply_count;
  can_fd_custom_flush_reply();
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

static bool can_fd_custom_is_for_this_node(uint32_t id)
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
  uint8_t payload[6];

  if (pid == NULL)
  {
    return;
  }

  can_fd_codec_pack_pid(pid->kp, pid->ki, pid->kd, payload);
  can_fd_custom_reply(reply_cmd, payload, 6u);
}

static int32_t can_fd_rad_to_urad(float rad)
{
  float scaled;

  if (rad != rad)
  {
    return 0;
  }

  scaled = rad * CAN_FD_ALIGN_ANGLE_SCALE;
  if (scaled >= 2147483647.0f)
  {
    return 2147483647;
  }
  if (scaled <= -2147483648.0f)
  {
    return (int32_t)(-2147483647 - 1);
  }
  if (scaled >= 0.0f)
  {
    scaled += 0.5f;
  }
  else
  {
    scaled -= 0.5f;
  }
  return (int32_t)scaled;
}

static int16_t can_fd_amp_to_ma(float amp)
{
  float ma;

  if (amp != amp)
  {
    return 0;
  }

  ma = amp * 1000.0f;
  if (ma >= 32767.0f)
  {
    return 32767;
  }
  if (ma <= -32768.0f)
  {
    return (int16_t)(-32767 - 1);
  }
  if (ma >= 0.0f)
  {
    ma += 0.5f;
  }
  else
  {
    ma -= 0.5f;
  }
  return (int16_t)ma;
}

static void can_fd_write_i32_be(uint8_t *p, int32_t v)
{
  uint32_t u = (uint32_t)v;

  p[0] = (uint8_t)(u >> 24);
  p[1] = (uint8_t)(u >> 16);
  p[2] = (uint8_t)(u >> 8);
  p[3] = (uint8_t)u;
}

/**
 * 0xAB 应答 14 B：
 * [0] error_t
 * [1] method
 * [2] direction int8（1=CW，-1=CCW，0=未知）
 * [3] flags
 * [4..7] 对齐后电角 int32 BE，1 LSB = 1e-6 rad
 * [8..11] 电角零偏 int32 BE，同单位
 * [12..13] 极性探针 Iq int16 BE，单位 mA
 */
/* Verification v1: explicit big-endian fields, no native struct on wire. */
static void can_fd_verify_sample(const cal_verify_sample_t *sample)
{
  uint8_t p[32] = {0};
  p[0] = 1u; p[1] = sample->phase; p[2] = sample->settled ? 1u : 0u;
  can_fd_codec_write_u16_be(&p[4], s_verify_session);
  can_fd_codec_write_u16_be(&p[6], sample->sequence);
  can_fd_write_i32_be(&p[8], (int32_t)sample->elapsed_ms);
  can_fd_write_i32_be(&p[12], can_fd_rad_to_urad(sample->target_rad));
  can_fd_write_i32_be(&p[16], can_fd_rad_to_urad(sample->measured_rad));
  can_fd_write_i32_be(&p[20], can_fd_rad_to_urad(sample->error_rad));
  can_fd_write_i32_be(&p[24], can_fd_rad_to_urad(sample->mechanical_rad));
  can_fd_write_i32_be(&p[28], can_fd_rad_to_urad(sample->expected_mechanical_rad));
  can_fd_custom_reply(CAN_FD_CMD_VERIFY_SAMPLE, p, sizeof(p));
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

static void can_fd_custom_reply_align(const cal_alignment_result_t *r)
{
  uint8_t reply[CAN_FD_ALIGN_REPLY_LEN] = {0};
  reply[0] = (uint8_t)r->error; reply[1] = r->method;
  reply[2] = (uint8_t)r->direction; reply[3] = r->flags;
  can_fd_write_i32_be(&reply[4], can_fd_rad_to_urad(r->theta_rad));
  can_fd_write_i32_be(&reply[8], can_fd_rad_to_urad(r->offset_rad));
  can_fd_codec_write_i16_be(&reply[12], can_fd_amp_to_ma(r->probe_a));
  can_fd_custom_reply(CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE, reply, sizeof(reply));
}

static void can_fd_identification_poll(void)
{
  bool unicast;
  if (s_reply_count >= REPLY_QUEUE_DEPTH) return;
  unicast = s_request_unicast; s_request_unicast = true;
  ident_protocol_poll(s_motor, can_fd_custom_reply);
  s_request_unicast = unicast;
}

static void can_fd_alignment_poll(void)
{
  cal_alignment_result_t r;
  /* Keep the job result until the foreground queue can take a complete copy.
   * The parser rejects another alignment while this response is pending. */
  if (s_align_pending && s_reply_count < REPLY_QUEUE_DEPTH && cal_alignment_result(&r)) {
    bool unicast = s_request_unicast;
    s_request_unicast = true; /* Subsequent broadcast traffic cannot suppress this reply. */
    can_fd_custom_reply_align(&r);
    s_request_unicast = unicast;
    s_align_pending = false;
  }
}

static void can_fd_verify_result(error_t error, uint16_t session, uint16_t samples, float max_error)
{
  uint8_t p[12] = {1u, 0u};
  p[1] = (uint8_t)error;
  can_fd_codec_write_u16_be(p+2, session);
  can_fd_codec_write_u16_be(p+4, samples);
  can_fd_write_i32_be(p+8, can_fd_rad_to_urad(max_error));
  can_fd_custom_reply(CAN_FD_CMD_VERIFY_ELECTRICAL, p, sizeof(p));
}
static void can_fd_verification_poll(void)
{
  cal_verify_sample_t sample;
  cal_verify_result_t result;
  bool unicast;
  if (!s_verify_pending || s_reply_count >= REPLY_QUEUE_DEPTH) return;
  unicast = s_request_unicast; s_request_unicast = true;
  if (cal_verification_sample(&sample)) can_fd_verify_sample(&sample);
  if (s_reply_count < REPLY_QUEUE_DEPTH && cal_verification_result(&result)) {
    can_fd_verify_result(result.error, s_verify_session, result.samples, result.max_error);
    s_verify_pending = false;
  }
  s_request_unicast = unicast;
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

static void can_fd_debug_poll(void)
{
  unsigned j, loop;
  if (!s_debug_mask) return;
  for (j=0u; j<3u; ++j) {
    loop = (s_debug_next+j)%3u;
    if ((s_debug_mask & (1u<<loop)) && s_debug_elapsed[loop] >= s_debug_period) {
      if (can_fd_debug_send(loop)) {
        s_debug_elapsed[loop] = 0u;
        s_debug_next = (uint8_t)((loop+1u)%3u);
      }
      return; /* at most one frame per foreground poll; retry on busy */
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

  if (s_request_unicast && ident_protocol_handle(m, cmd, payload, payload_len, can_fd_custom_reply)) return;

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
        can_fd_codec_unpack_pid(payload, &pid->kp, &pid->ki, &pid->kd);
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
      motor_runtime_t *rt = motor_runtime(m);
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
      if ((rt != NULL) && (rt->electrical_align_done != 0))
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

    case CAN_FD_CMD_VERIFY_ELECTRICAL:
      {
        uint16_t session = payload_len >= 3u ? can_fd_codec_read_u16_be(payload+1) : 0u;
        result = ERR_PARAM;
        if (payload_len == 3u && payload[0] == 1u) {
          result = (s_verify_pending || s_align_pending) ? ERR_CALIBRATING : mc_start_electrical_verification();
          if (result == ERR_NONE) { s_verify_pending = true; s_verify_session = session; }
        }
        if (result != ERR_NONE) can_fd_verify_result(result, session, 0u, 0.0f);
      }
      break;

    case CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE:
      {
        cal_alignment_result_t r = {ERR_NONE};
        r.method = payload_len ? payload[0] : (uint8_t)CAL_ELEC_ALIGN_METHOD_DEFAULT;
        /* Read-only recovery after a lost terminal frame; never starts a job.
         * An active job keeps its eventual terminal reply pending. */
        if (r.method == 0xFFu) {
          if (cal_alignment_result(&r)) can_fd_custom_reply_align(&r);
          else if (!cal_alignment_active(m)) {
            r.error = ERR_STATE; can_fd_custom_reply_align(&r);
          }
          break;
        }
        r.error = (s_align_pending || s_verify_pending) ? ERR_CALIBRATING :
                  mc_start_electrical_alignment((cal_elec_align_method_t)r.method);
        if (r.error != ERR_NONE) can_fd_custom_reply_align(&r);
        else s_align_pending = true; /* 0xAB is terminal-only, never a start ACK. */
      }
      break;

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
  pos_raw = can_fd_codec_rad_to_pos_q7(s->joint.angle_rad);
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
  s_align_pending = s_verify_pending = false;
  ident_protocol_reset();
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

  if (!can_fd_custom_is_for_this_node(frame->id))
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
      if (cal_alignment_active(s_motor)) (void)mc_disable();
    foc_fsm_stop_identification(s_motor);
      foc_sweep_stop(s_motor, SWEEP_STOP);
      can_fd_iap_on_rx(frame);
    }
    return;
  }

  if (cmd >= CAN_FD_CMD_IAP_ENTER)
  {
    if (cal_alignment_active(s_motor)) (void)mc_disable();
    foc_fsm_stop_identification(s_motor);
    foc_sweep_stop(s_motor, SWEEP_STOP);
    can_fd_iap_on_rx(frame);
    return;
  }

  if (cmd >= IDENT_CMD_CONTROL && cmd <= IDENT_CMD_APPLY && frame->id != s_node_id) return;
  if (cmd == CAN_FD_CMD_VERIFY_ELECTRICAL && frame->id != s_node_id) return;
  if ((cmd == CAN_FD_CMD_GET_SPEED_LIMITS || cmd == CAN_FD_CMD_SET_CURRENT_SOFT_SPEED) && frame->id != s_node_id) return;
  if (cmd >= SWEEP_CMD_CONTROL && cmd <= SWEEP_CMD_RESULT && frame->id != s_node_id) return;
  if (cmd == CAN_FD_CMD_ALIGN_ELECTRIC_ANGLE && frame->id != s_node_id) return;
  s_request_unicast = (frame->id == s_node_id);
  if (cmd == CAN_FD_CMD_COMMAND_ACK) return; /* response-only; no ACK loops */
  can_fd_alignment_poll();
  can_fd_identification_poll();
  can_fd_verification_poll();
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
  can_fd_alignment_poll();
  can_fd_identification_poll();
  can_fd_verification_poll();
  if (s_reply_count != 0u) return; /* replies before periodic telemetry */

  /* Debug owns high-rate reporting; retain 5 Hz status for fault/enable supervision. */
  report_interval = s_debug_mask ? 200000u : s_report_interval_us;
  report_interval = sweep_protocol_report_interval(report_interval, recording);
  if (report_interval == 0u)
  {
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

