#ifndef __MATH_COMPAT_H__
#define __MATH_COMPAT_H__

#include <math.h>
#include <stdbool.h>
#include "compiler_port.h"

#define CLAMP(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))

#define FMAX(a, b) ((a) > (b) ? (a) : (b))
#define FMIN(a, b) ((a) < (b) ? (a) : (b))

#define SQ(x) ((x) * (x))

/**
 * @brief 把数值限制在 [-lim, lim] 范围内
 * 
 * @param x 
 * @param lim 限制范围
 * @return float 
 */
APP_STATIC_INLINE float clip(float x, float lim) { return x < -lim ? -lim : (x > lim ? lim : x); }

APP_STATIC_INLINE bool finite_f(float x) { return x >= -FLT_MAX && x <= FLT_MAX; }

APP_STATIC_INLINE bool range(float x, float lo, float hi) { return x >= lo && x <= hi; }

/* 以最大步长 step 将 current 向 target 逼近 */
APP_STATIC_INLINE float ramp_toward(float current, float target, float step)
{
  float delta;

  if (step <= 0.0f)
  {
    return current;
  }

  delta = target - current;
  if (delta > step)
  {
    return current + step;
  }
  if (delta < -step)
  {
    return current - step;
  }
  return target;
}

#endif /* __MATH_COMPAT_H__ */
