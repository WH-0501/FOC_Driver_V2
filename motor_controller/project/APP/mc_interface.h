#ifndef __MC_INTERFACE_H__
#define __MC_INTERFACE_H__

#include "datatypes.h"
#include "motor_config.h"
#include "FOC/foc_calibration.h"
#include "FOC/identification/foc_identification.h"

/** 从存储加载配置并初始化电机控制器（配置写入 motor_get_handler()->config）。 */
error_t mc_init(void);
void mc_poll(void);
void mc_current_loop_isr(void);

/** Only implemented modes are accepted. Non-idle changes require STATE_IDLE
 * and disarmed hardware; IDLE requests stop. Returns ERR_CTRL_MODE for an
 * unsupported mode. Call from the foreground, not from a control ISR. */
error_t mc_set_ctrl_mode(control_mode_t mode);
control_mode_t mc_get_ctrl_mode(void);
/* Current motor execution state; does not describe a retained request/result. */
fsm_state_t mc_get_fsm_state(void);

error_t mc_enable(void);
error_t mc_disable(void);
/** 清除运行中三环 PID 积分/状态（config.pid 不变）。 */
void mc_clear_pid_state(void);
bool mc_is_enabled(void);

/* Requested operation, not a second motor state. The type remains unchanged
 * through FSM stage transitions and until the completion receiver accepts it.
 * Numeric values are retained; NONE is invalid, ENCODER/ANTICOGGING unsupported. */
typedef enum
{
  MC_CAL_NONE = 0,
  MC_CAL_ENCODER,
  MC_CAL_RSLS,
  MC_CAL_FLUX,
  MC_CAL_ELECTRICAL_ALIGN,
  MC_CAL_ANTICOGGING,
  MC_CAL_SEQUENCE, /* Electrical parameters only: Rs -> Ld/Lq -> flux. */
  MC_CAL_ELECTRICAL_VERIFY,
} mc_calibration_type_t;

/* One foreground request; config is copied during prepare, never retained. */
typedef struct {
  mc_calibration_type_t type;
  cal_elec_align_method_t method;
  const ident_config_t *config;
  bool use_existing_alignment; /* Explicitly confirmed for this request only. */
} mc_calibration_request_t;

typedef struct {
  mc_calibration_type_t type; /* Original request type, including after IDLE/FAULT. */
  bool sample; /* Verification sample; otherwise a frozen terminal result. */
  union {
    cal_alignment_result_t alignment;
    foc_ident_status_t identification;
    cal_verify_sample_t sample;
    cal_verify_result_t verification;
  } data;
} mc_calibration_event_t;

/* Called only by mc_poll(), with interrupts enabled. Return true after taking
 * ownership (e.g. copying into a TX queue), false to retry the same result.
 * No reentrant start: request ownership is released AFTER this callback. */
typedef bool (*mc_calibration_notify_fn)(const mc_calibration_event_t *, uint16_t tag);
/* Call from the single foreground loop. ERR_NONE means execution was accepted. */
error_t mc_request_calibration(const mc_calibration_request_t *request,
                               mc_calibration_notify_fn notify, uint16_t tag);
/* Stops identification only. True means its accepted request still owns a
 * terminal notification, so callers must not synthesize another completion. */
bool mc_stop_identification(void);
/* Read-only alignment recovery: false while active; ERR_STATE if no result. */
bool mc_alignment_result(cal_alignment_result_t *result);

error_t mc_start_calibration(mc_calibration_type_t type);
void mc_stop_calibration(void);

error_t mc_try_recover_from_fault(void);

/** 异常复位：关断输出、清除故障、清零给定与 PID，回到 IDLE。 */
error_t mc_reset_from_exception(void);

/** 失能状态下将当前轴端位置设为零点（更新 theta_offset_rad）。 */
error_t mc_set_joint_origin(void);

/** Foreground start only: ERR_NONE means accepted, not alignment success.
 * Read cal_alignment_result() for the terminal result. IDLE/disarmed required. */
error_t mc_start_electrical_verification(void);
error_t mc_start_electrical_alignment(cal_elec_align_method_t method);

/**
 * KTH71 非线性自校准：须已使能（速度开环或电流/速度闭环）；不影响使能与 CAN 上报。
 */
error_t mc_kth71_cal_start(void);
/** 开环达速后由上位机调用，触发芯片 ANLC。 */
error_t mc_kth71_cal_trigger(void);
error_t mc_kth71_cal_stop(void);
/** 返回缓存的 ANLC 状态（不在 CAN 路径读寄存器）。 */
error_t mc_kth71_cal_get_status(uint8_t *status);
bool mc_kth71_cal_active(void);
/** mc_poll 内调用：节流刷新 ANLC 状态缓存（避免与读角争用 ISR）。 */
void mc_kth71_cal_service(void);

#endif /* __MC_INTERFACE_H__ */
