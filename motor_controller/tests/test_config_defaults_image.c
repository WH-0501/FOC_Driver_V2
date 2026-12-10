#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "motor_config.h"
#include "common.h"
#include "foc_pid.h"
void reference_defaults(motor_config_t *config)
{
  if (config == NULL)
  {
    return;
  }

  memset(config, 0, sizeof(*config));

  config->param.pole_pairs = POLE_PAIRS;
  config->param.direction = DIR_UNKNOWN;
  config->param.gear_ratio = GEAR_RATIO;
  config->param.encoder_counts_per_rev = ENCODER_COUNTS_PER_REV;
  config->param.theta_elec_offset_rad = THETA_ELEC_OFFSET_RAD;
  config->param.theta_offset_rad = THETA_OFFSET_RAD;

  config->limits.vbus_nominal = BUS_VOLTAGE;
  config->limits.vbus_uv_threshold = DEF_UVLO_VOLTAGE;
  config->limits.vbus_ov_threshold = DEF_OVP_VOLTAGE;
  config->limits.sw_ocp = DEF_OCP_CURRENT;
  config->limits.sw_ocp_hold_ms = DEF_SW_OCP_HOLD_MS;
  config->limits.id_limit = DEF_OCP_CURRENT;
  config->limits.iq_limit = DEF_OCP_CURRENT;
  config->limits.vd_limit = BUS_VOLTAGE * ONE_DIV_SQRT_3;
  config->limits.vq_limit = BUS_VOLTAGE * ONE_DIV_SQRT_3;
  config->limits.temp_limit = DEF_TEMP_LIMIT;

  config->motion.max_speed_rad_s = MAX_VELOCITY_RAD_S / GEAR_RATIO;
  config->motion.max_accel_rad_s2 = MAX_ACC_RAD_S2;
  config->motion.max_jerk_rad_s3 = MAX_JERK_RAD_S3;

  config->pid.id.kp = DEF_D_KP;
  config->pid.id.ki = DEF_D_KI / FOC_PID_CUR_KI_SCALE;
  config->pid.id.kd = DEF_D_KD;
  config->pid.id.ramp = DEF_D_RAMP;
  config->pid.id.limit = config->limits.vd_limit;
  config->pid.id.d_filter = DEF_D_D_FILTER;
  config->pid.id.i_limit = config->limits.vd_limit * DEF_I_LIMIT_FACTOR;
  config->pid.id.anti_windup_gain = DEF_D_ANTI_WINDUP_GAIN;

  config->pid.iq.kp = DEF_Q_KP;
  config->pid.iq.ki = DEF_Q_KI / FOC_PID_CUR_KI_SCALE;
  config->pid.iq.kd = DEF_Q_KD;
  config->pid.iq.ramp = DEF_Q_RAMP;
  config->pid.iq.limit = config->limits.vq_limit;
  config->pid.iq.d_filter = DEF_Q_D_FILTER;
  config->pid.iq.i_limit = config->limits.vq_limit * DEF_I_LIMIT_FACTOR;
  config->pid.iq.anti_windup_gain = DEF_Q_ANTI_WINDUP_GAIN;

  config->pid.velocity.kp = DEF_VEL_KP;
  config->pid.velocity.ki = DEF_VEL_KI;
  config->pid.velocity.kd = DEF_VEL_KD;
  config->pid.velocity.ramp = DEF_VEL_RAMP;
  config->pid.velocity.limit = config->limits.iq_limit;
  config->pid.velocity.d_filter = DEF_VEL_D_FILTER;
  config->pid.velocity.i_limit = config->pid.velocity.limit * DEF_I_LIMIT_FACTOR;

  config->pid.position.kp = DEF_POS_KP;
  config->pid.position.ki = DEF_POS_KI;
  config->pid.position.kd = DEF_POS_KD;
  config->pid.position.ramp = DEF_POS_RAMP;
  config->pid.position.limit = config->motion.max_speed_rad_s;
  config->pid.position.d_filter = DEF_POS_D_FILTER;
  config->pid.position.i_limit = config->pid.position.limit * DEF_I_LIMIT_FACTOR;

  config->comm.can_id = 0x01u;
  config->mit.stiffness = 0.0f;
  config->mit.damping = 0.0f;

  config->temp = DEFAULT_TEMP;
  config->temp_adc = DEFAULT_TEMP_ADC;
  config->auto_align_electrical = false;
}

int main(void) {
 motor_config_t expected,actual;
 memset(&expected,0xa5,sizeof(expected));memset(&actual,0x5a,sizeof(actual));
 reference_defaults(&expected);motor_config_set_defaults(&actual);
 assert(!memcmp(&expected,&actual,sizeof(actual)));
 motor_config_set_defaults(NULL);
 FILE *f=fopen("expected-defaults.bin","wb");assert(f);
 assert(fwrite(&expected,1,sizeof(expected),f)==sizeof(expected));assert(!fclose(f));
 printf("PASS defaults image: all %u bytes match original, including zero fields/padding\n",(unsigned)sizeof(actual));
 return 0;
}
