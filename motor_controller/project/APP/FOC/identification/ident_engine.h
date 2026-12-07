#ifndef IDENT_ENGINE_H
#define IDENT_ENGINE_H
#include <stdbool.h>
#include <stdint.h>

/* All currents are phase-peak dq quantities; speed is SHAFT rad/s. */
typedef enum { IDENT_RSLS = 1, IDENT_FLUX = 2, IDENT_ALL = 3 } ident_mode_t;
typedef enum {
  IDENT_IDLE, IDENT_RS_LOW, IDENT_RS_HIGH, IDENT_LD, IDENT_LQ,
  IDENT_SPIN, IDENT_FLUX_SAMPLE, IDENT_DONE, IDENT_FAILED, IDENT_CANCELLED
} ident_stage_t;
typedef enum {
  IDENT_OK, IDENT_BAD_CONFIG, IDENT_CURRENT, IDENT_MOTION, IDENT_TIMEOUT,
  IDENT_SIGNAL, IDENT_NONFINITE, IDENT_VOLTAGE, IDENT_EXTERNAL, IDENT_TIMING,
  IDENT_RS_CURRENT, IDENT_RS_UNSTABLE, IDENT_L_SIGNAL, IDENT_L_REACTIVE,
  IDENT_L_UNSTABLE, IDENT_FLUX_UNSTABLE, IDENT_FLUX_RESULT, IDENT_FLUX_VOLTAGE
} ident_error_t;
typedef struct {
  float current_a;        /* high Rs current; flux torque current ceiling */
  float voltage_v;        /* absolute vector voltage ceiling */
  float injection_v;      /* AC peak, additionally capped by measured Rs */
  float injection_hz;
  float speed_rad_s;      /* positive shaft speed for flux */
  float current_trip_a;   /* instantaneous phase/dq magnitude trip */
  float speed_trip_rad_s;
} ident_config_t;
typedef struct {
  float rs, ld, lq, flux;
  uint8_t valid;          /* bit0=Rs/Ld/Lq, bit1=flux; only valid on DONE */
} ident_result_t;
typedef struct {
  float id;
  float iq;
  float speed;
  float position;
  float phase_peak; /* 三相绝对值的最大值 */
  float vd;
  float vq;          /* reconstructed APPLIED voltage in rotor dq frame */
} ident_sample_t;
typedef struct {
  float vd;
  float vq;
} ident_output_t;
typedef enum {
  IDENT_MOTION_NONE, IDENT_MOTION_SPEED_TRIP, IDENT_MOTION_STATIC_TRAVEL, IDENT_MOTION_STATIC_SPEED
} ident_motion_kind_t;

typedef struct {
  float current_a;
  float spread_a;
  float voltage_v; /* Last Rs window: mean, block-mean stddev, mean voltage. */
  uint8_t rs_stage;
  uint8_t failed_stage;
  uint8_t motion_kind; /* ident_motion_kind_t */
  float motion_value;  /* Absolute shaft rad/s or electrical rad at the trip. */
} ident_diagnostic_t;

typedef struct {
  ident_config_t cfg;
  ident_diagnostic_t diagnostic;
  ident_result_t result;
  ident_stage_t stage;
  ident_error_t error;
  ident_mode_t mode;
  uint32_t tick, total, period, n, dc_period, dc_tick;
  uint16_t static_speed_samples, static_speed_trip_samples;
  float dt, pole_pairs, origin, vd_int, vq_int;
  float sum_i, sum_v, sum_i2, l_first, sum_s, sum_c, sum_vs, sum_vc;
  float low_i, low_v, amplitude, first_iq, flux_num, flux_den;
  float min_speed, max_speed;
} ident_engine_t;
bool ident_engine_start(ident_engine_t *e, const ident_config_t *cfg, ident_mode_t mode,
                        float dt, unsigned pole_pairs, const ident_result_t *seed,
                        float position);
void ident_engine_abort(ident_engine_t *e, ident_error_t error);
bool ident_engine_active(const ident_engine_t *e);
ident_output_t ident_engine_step(ident_engine_t *e, const ident_sample_t *s);
#endif
