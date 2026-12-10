#ifndef C06_MOTOR_STUB_H
#define C06_MOTOR_STUB_H
#include "datatypes.h"
/* Foreground wake-up transaction; only READY permits RUNNING ISR output. */
enum { MOTOR_RUN_OFF, MOTOR_RUN_WAKING, MOTOR_RUN_READY };
enum { MOTOR_CAL_OFF, MOTOR_CAL_IDENT, MOTOR_CAL_ALIGN };

typedef struct {
  float current_soft_speed_rad_s,current_iq_limited;
  bool current_speed_limited,shaft_hard_overspeed_enabled;
  float speed_debug_shaft_angle_raw_rad;
  float speed_debug_iq,speed_debug_id,speed_debug_reference;
  uint32_t speed_debug_tick;
  bool speed_debug_valid;
  uint8_t outer_loop_skip;  /* Remaining inner ticks before the next outer update. */
  uint8_t fsm_enter_pending, fsm_active_state;
  volatile uint8_t run_enable;
  volatile uint8_t cal_job;
  bool align_ok,align_engaged,align_direction_flipped;
  float align_raw_elec_rad,align_raw_engage_rad,align_polarity_test_iq;
  float align_theta_before_rad,align_theta_after_rad;
  float open_loop_elec_angle_rad,open_loop_omega,open_loop_uq,open_loop_iq;
  uint32_t foc_pos_loop_us, foc_vel_loop_us, foc_cur_loop_us, foc_ctrl_loop_us, foc_control_loop_us;
  uint32_t foc_sense_update_us,foc_current_sense_us,foc_encoder_update_us;
  /* Set only while the ISR itself is timing the outer CST stages. */
  bool profile_cst_outer;
  uint32_t cst_shaft_spi_ticks;
} motor_runtime_t;
motor_handle_t *motor_get_handler(void);
motor_runtime_t *motor_runtime(motor_handle_t *m);
bool motor_is_armed(const motor_handle_t *m);
void motor_arm(motor_handle_t *m);
void motor_disarm(motor_handle_t *m);
void motor_shutdown(motor_handle_t *m);
#endif
