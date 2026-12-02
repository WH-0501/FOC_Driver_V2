/* Compare the foreground DDS normalization to its former double implementation.
 * Including the implementation also tests exact phase rounding independently. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../project/APP/FOC/sweep/sweep_chirp.c"

float reference_prepare(sweep_chirp_t *s, float low, float high, float fs, uint32_t length)
{
  uint32_t last, difference, i;
  double sum = 0.0, weight = 0.0;
  float maximum = 0.0f;
  memset(s, 0, sizeof(*s));
  s->first_step = (uint32_t)((double)low * 4294967296.0 / fs + 0.5);
  last = (uint32_t)((double)high * 4294967296.0 / fs + 0.5);
  difference = last - s->first_step;
  s->delta = difference / (length - 1u);
  s->remainder = difference % (length - 1u);
  s->ramp_gain = (1000.0f / SWEEP_CHIRP_EDGE_MS) / fs;
  sweep_chirp_reset(s);
  for (i = 0; i < length; ++i) {
    uint32_t edge = i < length-1u-i ? i : length-1u-i;
    float u = (float)edge * s->ramp_gain;
    weight += u < 1.0f ? u*u*(3.0f-2.0f*u) : 1.0f;
    sum += sweep_chirp_step(s, length, i);
  }
  s->dc = (float)(sum / weight); /* zero mean, without nonzero endpoint steps */
  sweep_chirp_reset(s);
  for (i = 0; i < length; ++i) {
    float x = sweep_chirp_step(s, length, i);
    if (x < 0.0f) x = -x;
    if (x > maximum) maximum = x;
  }
  sweep_chirp_reset(s);
  return maximum;
}

static uint32_t seed = 12345u;
static uint32_t random_u32(void) { seed = seed*1664525u+1013904223u; return seed; }
int main(void)
{
  unsigned rate, j, cases = 0;
  float worst_dc = 0, worst_wave = 0, worst_peak = 0;
  for (rate = 10000u; rate <= 40000u; ++rate) {
    for (j = 0; j < 12; ++j) {
      float f = j == 0 ? 20.0f : j == 1 ? 2000.0f :
                20.0f + (float)(random_u32() & 0xffffffu)*(1980.0f/16777216.0f);
      assert(phase_step(f, (float)rate) == (uint32_t)((double)f*4294967296.0/rate+0.5));
    }
  }
  /* Include exact half-integer ties in DDS rounding. */
  for (j = 0; j < 128u; ++j) {
    float f = 20.0f + (float)j/524288.0f;
    assert(phase_step(f, 16384.0f) == (uint32_t)((double)f*4294967296.0/16384.0+0.5));
  }
  for (j = 0; j < 128u; ++j) {
    sweep_chirp_t old, now;
    unsigned i, n;
    float lo, hi, peak_old, peak_now;
    double mean = 0;
    rate = j%4u == 0 ? 10000u : j%4u == 1 ? 40000u : 10000u + random_u32()%30001u;
    n = rate * (j < 8u ? 7u : 1u);
    lo = j < 8u ? 20.0f : 20.0f + (float)(random_u32()%98000u)/100.0f;
    hi = j < 8u ? (float)rate/20.0f : lo + (float)(random_u32()%10000u+1u)/100.0f;
    if (hi > 2000.0f) hi = 2000.0f;
    if (hi > (float)rate/10.0f) hi = (float)rate/10.0f;
    if (hi <= lo) lo = hi-1.0f;
    peak_old = reference_prepare(&old, lo, hi, (float)rate, n);
    peak_now = sweep_chirp_prepare(&now, lo, hi, (float)rate, n);
    assert(old.first_step == now.first_step && old.delta == now.delta && old.remainder == now.remainder);
    if (fabsf(old.dc-now.dc) > worst_dc) worst_dc = fabsf(old.dc-now.dc);
    if (fabsf(peak_old-peak_now) > worst_peak) worst_peak = fabsf(peak_old-peak_now);
    assert(fabsf(old.dc-now.dc) < 2e-8f);
    assert(fabsf(peak_old-peak_now) < 3e-7f);
    for (i = 0; i < n; ++i) {
      float a = sweep_chirp_step(&old,n,i), b = sweep_chirp_step(&now,n,i);
      float diff = fabsf(a/peak_old-b/peak_now);
      if (diff > worst_wave) worst_wave = diff;
      assert(old.phase == now.phase && old.step == now.step && old.error == now.error);
      assert(diff < 5e-7f);
      if (i == 0 || i == n-1u) assert(a == 0 && b == 0);
      mean += b;
    }
    assert(fabs(mean/n) < 2e-8);
    ++cases;
  }
  printf("PASS: 360140 phase cases, %u waveforms; max DC/peak/wave difference %.9g / %.9g / %.9g\n",
         cases, worst_dc, worst_peak, worst_wave);
  return 0;
}
