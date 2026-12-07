#ifndef __FOC_CALIBRATION_H__
#define __FOC_CALIBRATION_H__

#include "datatypes.h"
#include "error_types.h"

/**
 * @brief 电角度零位对齐方案。
 *
 * - UD：d 轴锁定；offset = raw − θ_open；对齐后 theta_elec ≈ θ_open
 * - UQ：q 轴锁定（dex-con）；offset = raw；对齐后 theta_elec ≈ 0（与 UD 公式不同，勿混比）
 * - DUAL_POINT：Ud 双点静摩擦对消，offset 公式同 UD
 * - DUAL_POINT_UQ：Uq 双点，offset = raw − (θ_open + uq_d_axis_offset)
 * - HFI：扫角后按 UD 公式写 offset
 */
typedef enum
{
  CAL_ELEC_ALIGN_UD = 0,
  CAL_ELEC_ALIGN_UQ,
  CAL_ELEC_ALIGN_DUAL_POINT,
  CAL_ELEC_ALIGN_DUAL_POINT_UQ,
  CAL_ELEC_ALIGN_HFI,
} cal_elec_align_method_t;

#ifndef CAL_ELEC_ALIGN_METHOD_DEFAULT
#define CAL_ELEC_ALIGN_METHOD_DEFAULT CAL_ELEC_ALIGN_UD
#endif

/** 对齐流程参数（NULL 时使用 cal_elec_align_cfg_default） */
typedef struct
{
  /** 对齐角度（默认 ALIGN_ELECTRICAL_ANGLE_RAD） */
  float align_angle_rad;
  /** Ud 锁定电压（UD / DUAL_POINT）；Uq 锁定见 voltage_q_v（默认 ALIGN_ELECTRICAL_VOLTAGE_D_V） */
  float voltage_d_v;
  /** Uq 锁定电压（UQ / DUAL_POINT_UQ）（默认 ALIGN_ELECTRICAL_VOLTAGE_Q_V） */
  float voltage_q_v;
  /** 锁定时间（默认 ALIGN_HOLD_MS） */
  uint32_t hold_ms;
  /** 采样点数（默认 ALIGN_SAMPLE_COUNT） */
  uint8_t sample_count;
  /** 采样间隔（默认 ALIGN_SAMPLE_INTERVAL_MS） */
  uint32_t sample_interval_ms;
  /** 重新锁定时间（默认 ALIGN_RELOCK_MS） */
  uint32_t relock_ms;
  /** 极性测试电压（默认 ALIGN_POLARITY_TEST_UQ_V） */
  float polarity_test_uq_v;
  /** 极性测试时间（默认 ALIGN_POLARITY_TEST_MS） */
  uint16_t polarity_test_ms;
  /** 极性测试电流最小值（默认 ALIGN_POLARITY_IQ_MIN_A） */
  float polarity_iq_min_a;
  /** 转子锁定容差（默认 ALIGN_ROTOR_ENGAGE_TOL_RAD） */
  float rotor_engage_tol_rad;
  /** 转子分散最大值（默认 ALIGN_ROTOR_SPREAD_MAX_RAD） */
  float rotor_spread_max_rad;
  /** DUAL_POINT：第二点相对第一点的电角偏移，默认 π */
  float dual_point_delta_rad;
  /**
   * UQ 锁定：转子 d 轴期望电角 = θ_open + uq_d_axis_offset_rad。
   * 默认 −π/2（正 Uq 拖拽时 d 轴落后 q 轴 90°）。
   */
  float uq_d_axis_offset_rad;
  /** HFI：注入幅值 [V]、频率 [Hz]、每扫角点累积周期数、扫角步数 */
  float hfi_voltage_v;
  /** HFI：频率（默认 ALIGN_HFI_FREQ_HZ） */
  float hfi_freq_hz;
  /** HFI：每扫角点累积周期数（默认 ALIGN_HFI_CYCLES） */
  uint8_t hfi_cycles;
  /** HFI：扫角步数（默认 ALIGN_HFI_SCAN_STEPS） */
  uint8_t hfi_scan_steps;
} cal_elec_align_cfg_t;

void cal_elec_align_cfg_default(cal_elec_align_cfg_t *cfg);

/* Single motor job. Preparation/begin are foreground-only under the FSM
 * request lock. The control ISR calls step once after common sensing. */
/* Passive alignment-only evidence. Peak sample is NOT the exact foreground
 * protection sample; counters describe samples observed before disarm. */
typedef struct {
  uint32_t fault, peak_us, samples;
  float current[3], threshold;
  uint16_t raw[3], offset[3], over_count, max_run;
  uint8_t peak_phase, end_phase, valid;
} cal_alignment_diagnostic_t;
typedef struct {
  error_t error;
  float theta_rad, offset_rad, probe_a;
  uint8_t method, flags;
  int8_t direction;
  cal_alignment_diagnostic_t diagnostic;
} cal_alignment_result_t;
error_t cal_alignment_prepare(motor_handle_t *m, cal_elec_align_method_t method);
bool cal_alignment_begin(motor_handle_t *m);
bool cal_alignment_active(const motor_handle_t *m);
bool cal_alignment_step(motor_handle_t *m); /* true while running/prepared; false asks FSM to disarm */
void cal_alignment_on_disarm(motor_handle_t *m);
bool cal_alignment_result(cal_alignment_result_t *result);

typedef struct {
  uint16_t sequence;
  uint32_t elapsed_ms;
  uint8_t phase; /* 0 initial lock, 1 forward, 2 reverse */
  bool settled;
  float target_rad, measured_rad, error_rad;
  float mechanical_rad, expected_mechanical_rad;
} cal_verify_sample_t;
typedef struct {
  error_t error;
  uint16_t samples;
  float max_error;
} cal_verify_result_t;
error_t cal_verification_prepare(motor_handle_t *m);
/* Foreground consumes the ISR mailbox; terminal result is available after
 * hardware disarm and the last sample has been consumed. No callbacks in ISR. */
/* Peek with consume=false; acknowledge only after the receiver accepts it.
 * consume=true permits sample=NULL to acknowledge without a second copy. */
bool cal_verification_sample(cal_verify_sample_t *sample, bool consume);
bool cal_verification_result(cal_verify_result_t *result);

#endif
