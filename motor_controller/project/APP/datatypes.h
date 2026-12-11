/**
 * @file datatypes.h
 *
 * FOC 数据分层（配置 / 测量 / 观测 / 给定 / 执行 / 调节器）：
 * - motor_param_t：铭牌或离线识别得到的电机本体参数，电流环内通常当只读使用
 * - motor_limits_t：母线/电流/电压限幅与保护
 * - motor_motion_cfg_t：机械侧轨线约束（最大角速度/角加速度/jerk/snap），供规划/外环使用
 * - motor_config_t：单轴 param + limits + motion + pid，便于整体加载/落盘
 * - encoder_sample_t：编码器/机械节点位置速度观测量（encoder 模块写入，state 与 observer 共用）
 * - motor_state_t：运行时测量 + 电气观测
 * - motor_reference_t / motor_actuation_t：给定 / PWM 等
 * - control_mode_t / motor_handle_t.ctrl_mode：外环工作模式（给定 ref 哪条有效）
 * - motor_handle_t：单轴控制器实例
 * - fault_t / motor_fault_report_t：故障码（位掩码）与锁存，便于上位机解析
 */

#ifndef __DATATYPES_H__
#define __DATATYPES_H__

#include <stdbool.h>
#include <stdint.h>
#include "error_types.h"
#include "foc_filter.h"
#include "foc_pid.h"


#define CURRENT_OFFSET_CALIBRATION_TIME         16     ///< 电流零漂平均：以 2 的幂次采样次数的指数部分
#define CURRENT_OFFSET_CALIBRATION_TIMES_SHIFT  (1u << CURRENT_OFFSET_CALIBRATION_TIME) ///< 零漂累计次数 2^n

typedef enum
{
  DIR_CW = 1,
  DIR_CCW = -1,
  DIR_UNKNOWN = 0,
} direction_t;

/** 运行时故障寄存器：status 可表达当前条件，latched 需显式清除才可 Recovery */
typedef struct
{
  fault_t status; ///< 当前瞬时故障位
  fault_t latched;///< 锁存故障位（典型：触发保护直至复位）
} fault_report_t;

typedef enum
{
  STATE_IDLE = 0,                     ///< 空闲
  STATE_STARTUP = 1,                  ///< 启动（电流零漂见 motor_handle：pending/calibrating/done）
  STATE_ENCODER_CALIBRATION = 2,      ///< 编码器校准
  STATE_IDENTIFICATION = 3,          ///< 电机参数辨识（阶段由辨识算法管理）
  STATE_ELECTRICAL_ALIGNMENT = 4,     ///< 电角度对齐
  STATE_ANTICOGGING = 5,             ///< 齿槽转矩补偿标定
  STATE_RUNNING = 6,                 ///< 闭环运行
  STATE_FAULT = 7,                   ///< 故障
  STATE_MAX = 8,
} fsm_state_t;

/**
 * 控制模式：决定外环如何产生电流目标（ref.id / ref.iq 或由速度环、位置环算出）。
 * 外环 ref 与 state.joint 均在控制坐标系（见 encoder_sample_t）。
 */
typedef enum
{
  CTRL_MODE_IDLE = 0,       ///< 空闲
  CTRL_MODE_TORQUE,      ///< 转矩兼容模式（PT）：当前协议以 ref.iq [A] 给定，无轨迹规划
  CTRL_MODE_SPEED,       ///< 速度环：给定 ref.speed_rad_s
  CTRL_MODE_POSITION,     ///< 位置环：给定 ref.position_rad
  CTRL_MODE_CSP,
  CTRL_MODE_CSV,
  CTRL_MODE_CST, ///< 周期转矩：每个电流环周期采纳最新 ref.iq [A]，自定义协议无 SYNC
  CTRL_MODE_MIT,
  CTRL_MODE_HOMING,
  CTRL_MODE_TORQUE_OPEN_LOOP, ///< 电流环开环：给定 ref.id / ref.iq
  CTRL_MODE_SPEED_OPEN_LOOP, ///< 速度环开环：给定 ref.speed_rad_s
  CTRL_MODE_POSITION_OPEN_LOOP, ///< 位置环开环：给定 ref.position_rad
  CTRL_MODE_VOLTAGE,  ///< 电压直接控制模式：给定 ref.v_d / ref.v_q
  CTRL_MODE_RESERVED, ///< 保留
  CTRL_MODE_MAX,
} control_mode_t;

typedef struct
{
  uint16_t adc_raw; ///< 温度通道 ADC 原始计数值
  float value;      ///< 换算后的物理量（如电压 V，或已标定 ℃）
} temperature_t;

typedef struct
{
  uint16_t adc_raw[3];   ///< 三相电流 ADC 原始计数值
  uint16_t adc_offset[3]; ///< 三相零电流平均 ADC（零漂）
  float ampere[3];       ///< 三相电流实测值 [A]（已去共模，满足 ia+ib+ic≈0）
  float kcl_residual;    ///< 去共模前 ia+ib+ic [A]，用于观测采样/接线误差
} motor_phase_current_t;

/**
 * 电机本体参数（Rs、Ld/Lq、磁链、极对、编码器、零位等）。
 * 运行期勿在电流环 ISR 内改写；若需在线辨识，应在慢任务中更新并注意同步。
 */
typedef struct
{
  float phase_resistance;         ///< 相电阻 Rs [Ω]
  float inductance_d;             ///< d 轴电感 Ld [H]
  float inductance_q;             ///< q 轴电感 Lq [H]
  float flux_linkage;             ///< 永磁磁链 ψf [Wb]（或等价常数）
  uint8_t pole_pairs;             ///< 极对数 p
  int8_t direction;               ///< 控制正方向（编码器方向）：1=CW，-1=CCW；在 encoder 观测层统一施加
  uint8_t electrical_align_valid; ///< 1 = 电角方向及零偏由成功对齐确认
  float gear_ratio;               ///< 电机到关节减速比（直驱填 1.0）
  uint32_t encoder_counts_per_rev; ///< 机械旋转一圈编码器计数（分辨率定义依传感器）
  float theta_elec_offset_rad;    ///< FOC 电角零偏 [rad]（对齐流程写入，见 cal_elec_align）
  float theta_offset_rad;         ///< SHAFT 机械零偏 [rad]（传感器系；bind.zero_rad 为 0 时使用）
} motor_param_t;

typedef struct
{
  pid_param_t id;       ///< d 轴电流环 PID 参数
  pid_param_t iq;       ///< q 轴电流环 PID 参数
  pid_param_t velocity; ///< 速度环 PID 参数
  pid_param_t position; ///< 位置环 PID 参数
} motor_pid_config_t;

typedef struct
{
  uint16_t can_id;  ///< 电机节点 CAN ID（11-bit 标准帧建议范围：1~0x7FE）
} motor_comm_config_t;

/**
 * 保护与控制用限幅（非电机铭牌常数，但同样建议跑环时只读；部分由上位机下发）。
 */
typedef struct
{
  float vbus_nominal;               ///< 标称母线电压 [V]
  float vbus_uv_threshold;          ///< 欠压阈值 [V]，母线低于此值可关断或报故障；≤0 关闭
  float vbus_ov_threshold;          ///< 过压阈值 [V]，母线高于此值报故障（再生/电源异常等）；≤0 关闭
  float id_limit;                   ///< d 轴电流指令/反馈限幅 [A]
  float iq_limit;                   ///< q 轴电流限幅 [A]
  float vd_limit;                   ///< d 轴电压输出限幅 [V]
  float vq_limit;                   ///< q 轴电压输出限幅 [V]
  float temp_limit;                 ///< 温度限幅 [℃]
  float sw_ocp;                     ///< 软件过流阈值 [A]，max(|Ia|,|Ib|,|Ic|) 超此值报故障；≤0 关闭
  uint16_t sw_ocp_hold_ms;          ///< 上位机配置：超阈值持续该时间 [ms] 后确认过流；0 为立即（实现侧定）
  float phase_diag_i_avg_min_a;     ///< 缺相/不平衡检测门限：三相平均电流 |( |Ia|+|Ib|+|Ic| )/3 | 需 > 此值 [A]；≤0 关闭
  float phase_imbalance_ratio_max;  ///< 缺相判据：(Imax-Imin)/avg 超此比值报 MOTOR_FAULT_PHASE_LOSS；≤0 关闭
  float phase_imbalance_warn_ratio; ///< 不平衡预警：超此比值报 MOTOR_FAULT_CURRENT_IMBALANCE（应 < phase_imbalance_ratio_max）；≤0 关闭
} motor_limits_t;

/**
 * 机械侧运动学上限（相对转子机械角，均指绝对值上限；用于梯形/S 曲线等规划与超速保护）。
 * 单位见字段名后缀；不需要的项填 0，实现里按 >0 再启用。
 */
typedef struct
{
  float max_speed_rad_s;   ///< 最大角速度 [rad/s]（|ω|）. 最大运行速度, 在 PID 之外
  float max_accel_rad_s2;  ///< 最大角加速度 [rad/s²]（|dω/dt|）
  float max_jerk_rad_s3;   ///< 最大加加速度（jerk）[rad/s³]
  float max_snap_rad_s4;   ///< 最大 snap（角加速度对时间的导数）[rad/s⁴]，不用则 0
} motor_motion_cfg_t;

/** MIT 模式阻抗参数（CAN 0x45 刚度/阻尼，Q12 标度）。 */
typedef struct
{
  float stiffness; ///< 刚度 kp [N·m/rad] 或等价标度
  float damping;   ///< 阻尼 kd [N·m·s/rad]
} motor_mit_config_t;

/** 上电加载的静态配置：本体参数 + 电气限幅 + 运动轨线约束 */
typedef struct
{
  motor_param_t param;         ///< 电机铭牌/辨识参数
  motor_limits_t limits;       ///< 电气与保护限幅
  motor_motion_cfg_t motion;   ///< 机械运动轨迹约束
  motor_pid_config_t pid;      ///< 各控制环 PID 配置参数
  motor_comm_config_t comm;    ///< 通信配置
  motor_mit_config_t mit;      ///< MIT 刚度/阻尼
  uint16_t temp;               ///< 电机温度 [℃]
  uint16_t temp_adc;           ///< 电机温度 ADC 值
  bool auto_align_electrical;  ///< 上电是否自动执行电角对齐
} motor_config_t;

typedef struct
{
  float id;             ///< d 轴电流给定 [A]
  float iq;             ///< q 轴电流给定 [A]
  float torque_nm;      ///< 转矩给定 [N·m]（若外环用转矩模式）
  float speed_rad_s;    ///< 关节角速度给定 [rad/s]（控制系，同 joint.velocity_rad_s）
  float position_rad;   ///< 关节多圈位置给定 [rad]（控制系，同 joint.position_rad）
} motor_reference_t;

typedef struct
{
  float duty_a;     ///< A 相（或桥臂 A）PWM 占空比
  float duty_b;     ///< B 相占空比
  float duty_c;     ///< C 相占空比
  uint8_t pwm_enable; ///< 非 0 时允许输出 PWM
} motor_actuation_t;

/**
 * 机械位置/速度观测量（shaft / joint 共用，均为控制坐标系）。
 *
 * encoder_update 内部用 raw counts 解包 turn，发布时统一施加 direction：
 * - angle_rad      = normalize(raw_angle * direction)
 * - position_rad   = direction * (turn*2π + raw_angle - zero_rad)，zero 为传感器系
 * - velocity_rad_s = Δangle/dt+LPF（默认）或 PLL 速度估计（FOC_ENCODER_USE_PLL=1）
 * - theta_elec_rad = normalize(shaft.angle_rad * pole_pairs - theta_elec_offset)
 *
 * counts / turn_count 仍为传感器系，仅供调试或重建。
 */
typedef struct
{
  uint32_t raw_counts;    ///< 单圈原始计数（传感器系）
  uint32_t counts;        ///< 单圈原始计数（传感器系）
  int32_t turn_count;     ///< 累计整圈数（传感器系，由 raw angle 跨圈检测）
  float angle_rad;        ///< 单圈机械角 [0, 2π) [rad]（控制系）
  float position_rad;     ///< 多圈机械角 [rad]（控制系）
  float velocity_rad_s;   ///< 机械角速度 [rad/s]（控制系，正=控制正方向）
} encoder_sample_t;

typedef struct
{
  float vbus;           ///< 母线电压瞬时采样 [V]（board 写入）
  float vbus_filtered;  ///< 母线电压 LPF [V]（foc_sense_poll_vbus 更新）

  float v_a; ///< a 相电压（重构或测量）[V]
  float v_b; ///< b 相电压 [V]
  float v_c; ///< c 相电压 [V]

  float i_d; ///< d 轴电流 [A]
  float i_q; ///< q 轴电流 [A]
  float v_d; ///< d 轴电压 [V]
  float v_q; ///< q 轴电压 [V]
  float v_alpha; ///< α 轴电压 [V]
  float v_beta;  ///< β 轴电压 [V]
  float i_alpha; ///< α 轴电流 [A]
  float i_beta;  ///< β 轴电流 [A]
  float i_mod;   ///< 模电流 [A] iα 和 iβ 的合成电流
  float i_bus;   ///< 本拍 |Idq| [A]（foc_sense 写入；i_mod LPF 同拍采样）

  float theta_elec_rad;     ///< 电角 [rad]：normalize(shaft.angle_rad * pole_pairs - offset)，Park/逆 Park 用
  encoder_sample_t shaft;   ///< 电机轴端观测量（控制系）
  encoder_sample_t joint;   ///< 关节端观测量；速度由电机轴经 gear_ratio 推算，单编时位置同样推算（控制系）

  float sin_elec;       ///< sin(θ_e)；FOC_REUSE_PARK_SINCOS 时由 foc_sense Park 写入
  float cos_elec;       ///< cos(θ_e)；与 theta_elec_rad 同拍，供逆 Park 复用

  motor_phase_current_t phase_current;  ///< 三相电流采样与标定结果
  temperature_t board_temp;             ///< 板载/驱动端温度采样
  temperature_t motor_temp;             ///< 电机温度（`foc_sense_poll_vbus` 慢路径更新）[℃]
} motor_state_t;

typedef struct
{
  float u_a;     ///< A 相电压 [V]
  float u_b;     ///< B 相电压 [V]
  float u_c;     ///< C 相电压 [V]
} inv_clarke_result_t;

typedef struct
{
  float u_alpha; ///< α 轴电压 [V]
  float u_beta;  ///< β 轴电压 [V]
} inv_park_result_t;

typedef struct
{
  motor_config_t config; ///< 静态配置（参数、限幅、运动约束）
  control_mode_t ctrl_mode; ///< 当前控制模式（与 ref 字段含义对应）
  motor_reference_t ref; ///< 各环给定值，即：目标值
  motor_state_t state;   ///< 运行状态与观测量
  motor_actuation_t out; ///< 调制/功率级输出
  fsm_state_t fsm; ///< 运行状态机当前状态

  /**< 三相电流 ADC 零漂：上电单次，PWM 须关断，在电流采样后由上层 current_sense 推进 */
  bool current_offset_cal_pending;   ///< 1：请求从零开始累加（首部电流环 ISR 清零 pending 并开始）
  bool current_offset_calibrating; ///< 1：正在 ADC 累加平均（供观测或与 pending 区分阶段）
  bool current_offset_cal_done;    ///< 1：本轮上电零漂已完成，ampere 走 adc_offset 扣除路径

  pid_state_t id_pid;         ///< d 轴电流环 PID 状态
  pid_state_t iq_pid;         ///< q 轴电流环 PID 状态
  pid_state_t velocity_pid;   ///< 速度环 PID 状态
  pid_state_t position_pid;   ///< 位置环 PID 状态

  lpf1_t vbus_lpf;      ///< 母线电压低通滤波器
  lpf1_t v_a_lpf;       ///< a 相电压低通滤波器
  lpf1_t v_b_lpf;       ///< b 相电压低通滤波器
  lpf1_t v_c_lpf;       ///< c 相电压低通滤波器
  lpf1_t i_d_lpf;       ///< d 轴电流低通滤波器
  lpf1_t i_q_lpf;       ///< q 轴电流低通滤波器
  lpf1_t i_mod_lpf;     ///< 模电流低通滤波器
  lpf1_t i_bus_lpf;     ///< 母线电流低通滤波器
  lpf1_t v_d_lpf;       ///< d 轴电压低通滤波器
  lpf1_t v_q_lpf;       ///< q 轴电压低通滤波器

  fault_report_t fault; ///< 故障码与锁存

  ///< for test
  inv_clarke_result_t inv_clarke_result;
  inv_park_result_t inv_park_result;
} motor_handle_t;

#endif /* __DATATYPES_H__ */
