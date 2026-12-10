#ifndef __MOTOR_H__
#define __MOTOR_H__

#include <stdbool.h>
#include <stdint.h>
#include "datatypes.h"
#include "error_types.h"
#include "gate/gate_driver.h"

/* Foreground wake-up transaction; only READY permits RUNNING ISR output. */
enum { 
  MOTOR_RUN_OFF,      ///< disarm/shutdown，停机，没有成功请求就进入 STATE_RUNNING 时都是该值
  MOTOR_RUN_WAKING,   ///< 运行状态 waking（请求运行，但未进入运行状态）,此时不输出 PWM
  MOTOR_RUN_READY     ///< 运行状态 ready（已请求运行，且进入运行状态）
};

/* Identification and alignment share one latch. Sweep keeps its own owner. */
enum { 
  MOTOR_CAL_OFF,      ///< 标定状态 off（未请求标定）
  MOTOR_CAL_IDENT,    ///< 标定状态 identification（辨识）
  MOTOR_CAL_ALIGN     ///< 标定状态 alignment（对齐）
};

typedef struct
{
  uint32_t offset_sum[3];
  uint32_t offset_cnt;
  uint8_t offset_active;

  float current_soft_speed_rad_s; ///< 扭矩模式下，电机轴速度限制值; 0 disables soft only, RAM-only
  bool shaft_hard_overspeed_enabled; ///< 电机轴硬超速保护（MAX_VELOCITY）；RAM-only，默认开启
  float current_iq_limited;       ///< Final current-loop reference after all limits [A]
  bool current_speed_limited;

  /* Speed PID diagnostic inputs latched in the same ISR iteration as its output.
   * Raw encoder angle: sensor coordinates, single turn, no direction/zero/PLL. */
  float speed_debug_shaft_angle_raw_rad;
  float speed_debug_iq, speed_debug_id, speed_debug_reference;
  uint32_t speed_debug_tick;
  bool speed_debug_valid;

  float open_loop_uq;              ///< 开环 Uq 参考值 VF
  float open_loop_iq;              ///< 开环 Iq 参考值 IF
  float open_loop_omega;           ///< 开环速度参考 [rad/s]（与 ref.speed_rad_s 同系）
  float open_loop_elec_angle_rad;  ///< 开环合成电角 [rad]（逆 Park 用，须与 theta_elec_rad 同步）

  uint8_t outer_loop_skip;      ///< 外环跳过计数，用于控制外环周期
  uint8_t fsm_enter_pending;   ///< FSM 请求待执行（含同一拍内退出再进入）
  uint8_t fsm_active_state;    ///< FSM 已执行进入动作的状态
  float align_theta_before_rad; ///< 对齐前电角（调试用）
  float align_theta_after_rad;  ///< 对齐锁定后电角（调试用，应≈align_angle）
  float align_raw_engage_rad;   ///< 转子吸合采样 raw 电角（未减 offset）
  float align_raw_elec_rad;     ///< 锁定瞬间 raw 电角（未减 offset）
  float align_polarity_test_iq; ///< 方向校准后的 +Vq 探针 i_q [A]
  bool align_direction_flipped; ///< 是否翻转了 param.direction
  bool align_ok;                ///< 对齐+极性校验是否通过
  bool align_engaged;           ///< 转子是否吸合到位
  volatile uint8_t run_enable;   /* Cancelled by every hardware disarm/shutdown. */
  /* Calibration job held until the disarm notification. m->fsm is only the
   * requested state and can change before the ISR releases this job. */
  volatile uint8_t cal_job;

  /* Normal running CST diagnostic: current_sense = ADC; encoder_update = shaft SPI;
   * pos_loop = positions/publication excluding SPI; vel_loop = speed service;
   * ctrl_loop = foc_control_run; cur_loop = foc_current. Units: whole us. */
  uint32_t foc_pos_loop_us;        ///< 位置环耗时 [us]（本周期未运行则为 0）
  uint32_t foc_vel_loop_us;        ///< 速度环耗时 [us]
  uint32_t foc_cur_loop_us;        ///< 电流环耗时 [us]
  uint32_t foc_ctrl_loop_us;       ///< foc_control_run 耗时 [us]
  uint32_t foc_control_loop_us;    ///< foc_control_loop 耗时 [us]
  uint32_t foc_sense_update_us;    ///< foc_sense_update 全函数 [us]
  uint32_t foc_current_sense_us;   ///< board_get_phase_current + current_sense_process_sample [us]
  uint32_t foc_encoder_update_us;  ///< encoder_update 整段 [us]（含 KTH71 SPI + 观测 + publish）
  /* Set only while the ISR itself is timing the outer CST stages. */
  bool profile_cst_outer;
  uint32_t cst_shaft_spi_ticks;    ///< 电机轴 SPI 耗时 [ticks]
} motor_runtime_t;

motor_handle_t *motor_get_handler(void);
motor_runtime_t *motor_runtime(motor_handle_t *m);
const gate_driver_t *motor_gate(motor_handle_t *m);

error_t motor_hw_init(void);

void motor_arm(motor_handle_t *m);
void motor_disarm(motor_handle_t *m);
void motor_shutdown(motor_handle_t *m);
bool motor_is_armed(const motor_handle_t *m);
void motor_enter_dc_cal_hw(motor_handle_t *m);
error_t motor_apply_pwm(motor_handle_t *m, const motor_actuation_t *actuation, float max_duty);

#endif /* __MOTOR_H__ */
