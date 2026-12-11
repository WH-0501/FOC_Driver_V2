/* Foreground-only module: reduce code size without changing floating-point mode. */
#if defined(__CC_ARM)
#pragma Ospace
#endif
#include "motor_config.h"
#include "common.h"
#include "foc_pid.h"
#include <stddef.h>
#include <string.h>

#define MOTOR_CONFIG_BLOB_MAGIC   (0x4D434647u) /* 'MCFG' */
#define MOTOR_CONFIG_BLOB_VERSION (5u)
#define MOTOR_CONFIG_COMMITTED_VERSION (4u)
#define MOTOR_CONFIG_COMMIT (0x43464734u)
#define MOTOR_CONFIG_BLOB_VERSION_V2 (2u)
#define MOTOR_CONFIG_BLOB_VERSION_V1 (1u)
#define MOTOR_CONFIG_V1_PAYLOAD_LEN ((uint16_t)offsetof(motor_config_t, mit))

/* Preserve the V4 payload and EEPROM/Flash slot layout. */
typedef char motor_param_layout_check[(sizeof(motor_param_t) == 36u &&
                                      offsetof(motor_param_t, gear_ratio) == 20u) ? 1 : -1];

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t payload_len;
  uint32_t checksum;
} motor_config_blob_header_t;

typedef struct
{
  motor_config_blob_header_t header;
  uint8_t payload[sizeof(motor_config_t)];
  uint32_t generation;
  uint32_t commit;
} motor_config_blob_t;

static const motor_config_storage_ops_t *s_storage_ops[MOTOR_CONFIG_MAX_STORAGE_BACKENDS];
static unsigned int s_storage_count = 0u;
float s_inv_gear_ratio = 1.0f; /* 1/gear_ratio，初始化时计算，后续位置/速度只乘这个值 */

static uint32_t motor_config_checksum32(const uint8_t *data, uint32_t len)
{
  uint32_t hash = 2166136261u;
  uint32_t i;

  for (i = 0u; i < len; ++i)
  {
    hash ^= (uint32_t)data[i];
    hash *= 16777619u;
  }

  return hash;
}

/* V1--V3 retain their payload-only checksum. V4 and later also protect the
 * version, length and generation. */
static uint32_t record_checksum(const uint8_t *buf, uint32_t payload_len, bool v4)
{
  uint32_t h = motor_config_checksum32(buf + 12u, payload_len);
  if (v4) {
    unsigned i;
    for (i = 0; i < 8u; ++i) { h ^= buf[i]; h *= 16777619u; }
    for (i = 12u + payload_len; i < 16u + payload_len; ++i) { h ^= buf[i]; h *= 16777619u; }
  }
  return h;
}
bool motor_config_record_info(const uint8_t *buf, uint32_t len, uint32_t *generation)
{
  motor_config_blob_header_t h;
  uint32_t seq = 0, commit;
  if (!buf || len < sizeof(h)) return false;
  memcpy(&h, buf, sizeof(h));
  if (h.magic != MOTOR_CONFIG_BLOB_MAGIC || h.payload_len > sizeof(motor_config_t) ||
      h.payload_len > len - sizeof(h)) return false;
  if (h.version == MOTOR_CONFIG_BLOB_VERSION_V1) {
    if (h.payload_len != MOTOR_CONFIG_V1_PAYLOAD_LEN) return false;
  } else if (h.version >= 2u && h.version <= MOTOR_CONFIG_BLOB_VERSION) {
    if (h.payload_len != sizeof(motor_config_t)) return false;
  } else return false;
  if (h.version >= MOTOR_CONFIG_COMMITTED_VERSION) {
    if (len < MOTOR_CONFIG_RECORD_SIZE) return false;
    memcpy(&seq, buf + 12u + h.payload_len, 4u);
    memcpy(&commit, buf + 16u + h.payload_len, 4u);
    if (commit != MOTOR_CONFIG_COMMIT) return false;
  }
  if (h.checksum != record_checksum(buf, h.payload_len, h.version >= MOTOR_CONFIG_COMMITTED_VERSION)) return false;
  if (generation) *generation = seq;
  return true;
}
void motor_config_record_seal(uint8_t *buf, uint32_t generation)
{
  uint32_t checksum, commit = MOTOR_CONFIG_COMMIT;
  memcpy(buf + 12u + sizeof(motor_config_t), &generation, 4u);
  memcpy(buf + 16u + sizeof(motor_config_t), &commit, 4u);
  checksum = record_checksum(buf, sizeof(motor_config_t), true);
  memcpy(buf + 8u, &checksum, 4u);
}
static void motor_config_blob_build(motor_config_blob_t *blob, const motor_config_t *config)
{
  memset(blob, 0, sizeof(*blob));
  blob->header.magic = MOTOR_CONFIG_BLOB_MAGIC;
  blob->header.version = MOTOR_CONFIG_BLOB_VERSION;
  blob->header.payload_len = sizeof(motor_config_t);
  memcpy(blob->payload, config, sizeof(*config));
  motor_config_record_seal((uint8_t *)blob, 0u);
}
static bool motor_config_blob_parse(const motor_config_blob_t *blob, motor_config_t *config)
{
  if (!config || !motor_config_record_info((const uint8_t *)blob, sizeof(*blob), NULL)) return false;
  if (blob->header.version == MOTOR_CONFIG_BLOB_VERSION_V1) {
    motor_config_set_defaults(config);
    memcpy(config, blob->payload, MOTOR_CONFIG_V1_PAYLOAD_LEN);
  } else memcpy(config, blob->payload, sizeof(*config));
  /* The corresponding bytes were padding before V5. */
  if (blob->header.version < MOTOR_CONFIG_BLOB_VERSION)
    config->param.electrical_align_valid = 0u;
  if (blob->header.version == MOTOR_CONFIG_BLOB_VERSION_V2) {
    config->pid.id.ki /= FOC_PID_CUR_KI_SCALE;
    config->pid.iq.ki /= FOC_PID_CUR_KI_SCALE;
  }
  return true;
}

static bool motor_config_has_storage(void)
{
  return (s_storage_count > 0u);
}

bool motor_config_register_storage(const motor_config_storage_ops_t *ops)
{
  if ((ops == NULL) || (ops->read == NULL))
  {
    return false;
  }

  if (s_storage_count >= MOTOR_CONFIG_MAX_STORAGE_BACKENDS)
  {
    return false;
  }

  s_storage_ops[s_storage_count++] = ops;
  return true;
}

void motor_config_clear_storage(void)
{
  memset(s_storage_ops, 0, sizeof(s_storage_ops));
  s_storage_count = 0u;
}

void motor_config_set_defaults(motor_config_t *config)
{
  /* One immutable image also zero-initializes unspecified fields/padding. */
  static const motor_config_t defaults = {
    .param.pole_pairs = POLE_PAIRS,
    .param.direction = DIR_UNKNOWN,
    .param.gear_ratio = GEAR_RATIO,
    .param.encoder_counts_per_rev = ENCODER_COUNTS_PER_REV,
    .param.theta_elec_offset_rad = THETA_ELEC_OFFSET_RAD,
    .param.theta_offset_rad = THETA_OFFSET_RAD,
    .limits.vbus_nominal = BUS_VOLTAGE,
    .limits.vbus_uv_threshold = DEF_UVLO_VOLTAGE,
    .limits.vbus_ov_threshold = DEF_OVP_VOLTAGE,
    .limits.sw_ocp = DEF_OCP_CURRENT,
    .limits.sw_ocp_hold_ms = DEF_SW_OCP_HOLD_MS,
    .limits.id_limit = DEF_OCP_CURRENT,
    .limits.iq_limit = DEF_OCP_CURRENT,
    .limits.vd_limit = BUS_VOLTAGE * ONE_DIV_SQRT_3,
    .limits.vq_limit = BUS_VOLTAGE * ONE_DIV_SQRT_3,
    .limits.temp_limit = DEF_TEMP_LIMIT,
    .motion.max_speed_rad_s = MAX_VELOCITY_RAD_S / GEAR_RATIO * MAX_VELOCITY_RAD_RATIO,
    .motion.max_accel_rad_s2 = MAX_ACC_RAD_S2,
    .motion.max_jerk_rad_s3 = MAX_JERK_RAD_S3,
    .pid.id.kp = DEF_D_KP,
    .pid.id.ki = DEF_D_KI / FOC_PID_CUR_KI_SCALE,
    .pid.id.kd = DEF_D_KD,
    .pid.id.ramp = DEF_D_RAMP,
    .pid.id.limit = (float)(BUS_VOLTAGE * ONE_DIV_SQRT_3),
    .pid.id.d_filter = DEF_D_D_FILTER,
    .pid.id.i_limit = (float)(BUS_VOLTAGE * ONE_DIV_SQRT_3) * DEF_I_LIMIT_FACTOR,
    .pid.id.anti_windup_gain = DEF_D_ANTI_WINDUP_GAIN,
    .pid.iq.kp = DEF_Q_KP,
    .pid.iq.ki = DEF_Q_KI / FOC_PID_CUR_KI_SCALE,
    .pid.iq.kd = DEF_Q_KD,
    .pid.iq.ramp = DEF_Q_RAMP,
    .pid.iq.limit = (float)(BUS_VOLTAGE * ONE_DIV_SQRT_3),
    .pid.iq.d_filter = DEF_Q_D_FILTER,
    .pid.iq.i_limit = (float)(BUS_VOLTAGE * ONE_DIV_SQRT_3) * DEF_I_LIMIT_FACTOR,
    .pid.iq.anti_windup_gain = DEF_Q_ANTI_WINDUP_GAIN,
    .pid.velocity.kp = DEF_VEL_KP,
    .pid.velocity.ki = DEF_VEL_KI,
    .pid.velocity.kd = DEF_VEL_KD,
    .pid.velocity.ramp = DEF_VEL_RAMP,
    .pid.velocity.limit = (float)(DEF_OCP_CURRENT),
    .pid.velocity.d_filter = DEF_VEL_D_FILTER,
    .pid.velocity.i_limit = (float)((float)(DEF_OCP_CURRENT)) * DEF_I_LIMIT_FACTOR,
    .pid.position.kp = DEF_POS_KP,
    .pid.position.ki = DEF_POS_KI,
    .pid.position.kd = DEF_POS_KD,
    .pid.position.ramp = DEF_POS_RAMP,
    .pid.position.limit = (float)(MAX_VELOCITY_RAD_S / GEAR_RATIO * MAX_VELOCITY_RAD_RATIO),
    .pid.position.d_filter = DEF_POS_D_FILTER,
    .pid.position.i_limit = (float)((float)(MAX_VELOCITY_RAD_S / GEAR_RATIO)) * DEF_I_LIMIT_FACTOR,
    .comm.can_id = 0x01u,
    .mit.stiffness = 0.0f,
    .mit.damping = 0.0f,
    .temp = DEFAULT_TEMP,
    .temp_adc = DEFAULT_TEMP_ADC,
    .auto_align_electrical = false,
  };
  if (config != NULL) memcpy(config, &defaults, sizeof(*config));
}

bool motor_config_init(motor_config_t *config)
{
  bool rtn = false;

  if (config == NULL)
  {
    return false;
  }

  rtn = motor_config_load(config);
  if (!rtn)
  {
    rtn = motor_config_save(config);
  }

  s_inv_gear_ratio = 1.0f / config->param.gear_ratio;

  return rtn;
}

bool motor_config_load(motor_config_t *config)
{
  unsigned int i;
  motor_config_blob_t blob;

  if (config == NULL)
  {
    return false;
  }

  for (i = 0u; i < s_storage_count; ++i)
  {
    const motor_config_storage_ops_t *ops = s_storage_ops[i];

    if ((ops != NULL) && (ops->read != NULL) &&
        ops->read(ops->ctx, (uint8_t *)&blob, (uint32_t)sizeof(blob)) &&
        motor_config_blob_parse(&blob, config))
    {
      return true;
    }
  }

  motor_config_set_defaults(config);
  return false;
}

bool motor_config_save(const motor_config_t *config)
{
  unsigned int i;
  bool all_ok = true;
  bool any_write = false;
  motor_config_blob_t blob;

  if (config == NULL)
  {
    return false;
  }

  motor_config_blob_build(&blob, config);

  if (!motor_config_has_storage())
  {
    return false;
  }

  for (i = 0u; i < s_storage_count; ++i)
  {
    const motor_config_storage_ops_t *ops = s_storage_ops[i];

    if ((ops == NULL) || (ops->write == NULL))
    {
      continue;
    }

    any_write = true;
    if (!ops->write(ops->ctx, (const uint8_t *)&blob, (uint32_t)sizeof(blob)))
    {
      all_ok = false;
    }
  }

  return (any_write && all_ok);
}

static void motor_config_apply_default_pid_only(motor_config_t *config)
{
  motor_config_t defaults;

  motor_config_set_defaults(&defaults);
  config->pid = defaults.pid;

  config->pid.id.limit = config->limits.vd_limit;
  config->pid.id.i_limit = config->limits.vd_limit * DEF_I_LIMIT_FACTOR;
  config->pid.iq.limit = config->limits.vq_limit;
  config->pid.iq.i_limit = config->limits.vq_limit * DEF_I_LIMIT_FACTOR;
  config->pid.velocity.limit = config->limits.iq_limit;
  config->pid.velocity.i_limit = config->pid.velocity.limit * DEF_I_LIMIT_FACTOR;
  config->pid.position.limit = config->motion.max_speed_rad_s;
  config->pid.position.i_limit = config->pid.position.limit * DEF_I_LIMIT_FACTOR;
}

bool motor_config_reset(motor_config_t *config)
{
  motor_config_t defaults;
  bool saved_ok;

  motor_config_set_defaults(&defaults);
  saved_ok = motor_config_save(&defaults);

  if (config != NULL)
  {
    *config = defaults;
  }

  if (!motor_config_has_storage())
  {
    return true;
  }

  return saved_ok;
}

bool motor_config_reset_pid(motor_config_t *config)
{
  if (config == NULL)
  {
    return false;
  }

  motor_config_apply_default_pid_only(config);

  if (!motor_config_has_storage())
  {
    return true;
  }

  return motor_config_save(config);
}
