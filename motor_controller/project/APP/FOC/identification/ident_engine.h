#ifndef IDENT_ENGINE_H
#define IDENT_ENGINE_H
#include <stdbool.h>
#include <stdint.h>

/* All currents are phase-peak dq quantities; speed is SHAFT rad/s. */
typedef enum { IDENT_RSLS = 1, IDENT_FLUX = 2, IDENT_ALL = 3 } ident_mode_t;
typedef enum {
  IDENT_IDLE, 
  IDENT_RS_LOW,       ///< 电阻低阶段
  IDENT_RS_HIGH,      ///< 电阻高阶段
  IDENT_LD,           ///< 电感阶段
  IDENT_LQ,           ///< 电感阶段
  IDENT_SPIN,         ///< 转速阶段
  IDENT_FLUX_SAMPLE,  ///< 磁链采样阶段
  IDENT_DONE,         ///< 完成
  IDENT_FAILED,       ///< 失败
  IDENT_CANCELLED,    ///< 取消
} ident_stage_t;

typedef enum {
  IDENT_OK, 
  IDENT_BAD_CONFIG,   ///< 配置错误
  IDENT_CURRENT,      ///< 电流超限
  IDENT_MOTION,       ///< 运动超限
  IDENT_TIMEOUT,      ///< 超时
  IDENT_SIGNAL,       ///< 信号错误
  IDENT_NONFINITE,    ///< 非有限
  IDENT_VOLTAGE,      ///< 电压超限
  IDENT_EXTERNAL,     ///< 外部错误
  IDENT_TIMING,       ///< 定时错误
  IDENT_RS_CURRENT,   ///< RS电流超限
  IDENT_RS_UNSTABLE,  ///< RS不稳定
  IDENT_L_SIGNAL,     ///< L信号错误
  IDENT_L_REACTIVE,   ///< L电感不平衡
  IDENT_L_UNSTABLE,   ///< L不稳定
  IDENT_FLUX_UNSTABLE, ///< 磁链不稳定
  IDENT_FLUX_RESULT,  ///< 磁链结果错误
  IDENT_FLUX_VOLTAGE, ///< 磁链电压超限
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
  IDENT_MOTION_NONE, 
  IDENT_MOTION_SPEED_TRIP,    ///< 速度超过设定值
  IDENT_MOTION_STATIC_TRAVEL, ///< 静止时间超过设定值
  IDENT_MOTION_STATIC_SPEED,  ///< 静止速度超过设定值
  IDENT_MOTION_VOLTAGE_TRIP,  ///< 电压超过设定值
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
  uint32_t tick;
  uint32_t total;
  uint32_t period;
  uint32_t l_window_ticks; ///< 建立窗及每个电感测量窗的采样点数
  uint32_t n;         ///< 已完结的采样块
  uint32_t dc_period; ///< 10ms 里有多少个电流环样本
  uint32_t dc_tick;   ///< 当前这个 10ms 周期已采样的样本数
  uint16_t static_speed_samples;
  uint16_t static_speed_trip_samples;
  float dt;
  float pole_pairs;
  float origin;       ///< 起始位置
  float vd_int;       ///< Vd电压积分
  float vq_int;       ///< Vq电压积分
  float sum_i;        ///< 电流和
  float sum_v;        ///< 电压和
  float sum_i2;       ///< 电流平方和
  float l_first;      ///< 电感第一次
  float sum_s;        ///< 电流和
  float sum_c;        ///< 电容和
  float sum_vs;       ///< 电压和
  float sum_vc;       ///< 电容和
  float low_i;        ///< 低电流
  float low_v;        ///< 低电压
  float amplitude;    ///< 幅值
  float first_iq, flux_num, flux_den; ///< 磁链积分的初始电流、分子和分母
  float min_speed, max_speed;         ///< 磁链积分窗中的轴速均值范围
} ident_engine_t;

bool ident_engine_start(ident_engine_t *e, const ident_config_t *cfg, ident_mode_t mode,
                        float dt, unsigned pole_pairs, const ident_result_t *seed,
                        float position);
void ident_engine_abort(ident_engine_t *e, ident_error_t error);
bool ident_engine_active(const ident_engine_t *e);
ident_output_t ident_engine_step(ident_engine_t *e, const ident_sample_t *s);
#endif
