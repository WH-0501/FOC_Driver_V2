#include <assert.h>
#include <string.h>
#include <stdio.h>
#include "at32m412_416_adc.h"
#include "at32m412_416_tmr.h"
#include "init_impl.inc"
#include "init_support/reference_adc.c"
#include "init_support/reference_tmr.c"
static uint32_t seed=12345u;
static uint32_t random_u32(void) {seed=seed*1664525u+1013904223u;return seed;}
static void fill(void *ptr,size_t n,unsigned pattern) {
 unsigned char *p=ptr;
 for(size_t i=0;i<n;i++)p[i]=pattern==0?0:pattern==1?255:(unsigned char)random_u32();
}
int main(void) {
 unsigned adc_cases=0,tmr_cases=0;
 adc_type a,b;
 tmr_type x,y;
 for(int channel=-1;channel<=35;channel++)
 for(unsigned sample=0;sample<16;sample++)
 for(unsigned pattern=0;pattern<4;pattern++) {
  for(unsigned rank=0;rank<256;rank++) {
   fill(&a,sizeof(a),pattern);b=a;
   reference_adc_ordinary_channel_set(&a,(adc_channel_select_type)channel,(uint8_t)rank,(adc_sampletime_select_type)sample);
   adc_ordinary_channel_set(&b,(adc_channel_select_type)channel,(uint8_t)rank,(adc_sampletime_select_type)sample);
   assert(!memcmp(&a,&b,sizeof(a)));adc_cases++;
  }
  for(unsigned length=0;length<4;length++)
  for(unsigned rank=0;rank<256;rank++) {
   fill(&a,sizeof(a),pattern);a.psq_bit.pclen=length;b=a;
   reference_adc_preempt_channel_set(&a,(adc_channel_select_type)channel,(uint8_t)rank,(adc_sampletime_select_type)sample);
   adc_preempt_channel_set(&b,(adc_channel_select_type)channel,(uint8_t)rank,(adc_sampletime_select_type)sample);
   assert(!memcmp(&a,&b,sizeof(a)));adc_cases++;
  }
 }
 for(int channel=-1;channel<=15;channel++)
 for(unsigned mode=0;mode<32;mode++)
 for(unsigned flags=0;flags<64;flags++)
 for(unsigned pattern=0;pattern<4;pattern++) {
  tmr_output_config_type c;
  memset(&c,0,sizeof(c));c.oc_mode=(tmr_output_control_mode_type)mode;
  c.oc_polarity=flags&1u;c.occ_polarity=(flags>>1)&1u;
  c.oc_idle_state=(flags>>2)&1u;c.occ_idle_state=(flags>>3)&1u;
  c.oc_output_state=(flags>>4)&1u;c.occ_output_state=(flags>>5)&1u;
  fill(&x,sizeof(x),pattern);y=x;
  reference_tmr_output_channel_config(&x,(tmr_channel_select_type)channel,&c);
  tmr_output_channel_config(&y,(tmr_channel_select_type)channel,&c);
  assert(!memcmp(&x,&y,sizeof(x)));tmr_cases++;
 }
 printf("PASS ADC %u and TMR %u register comparisons, including invalid channels/ranks and reserved bits\n",adc_cases,tmr_cases);
 return 0;
}
