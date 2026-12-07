#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include "motor_config.h"
#include "motor_config_storage_ops.h"
static uint8_t flash_mem[6144], eeprom_mem[1024], snapshot[6144];
static int budget=-1, events, read_fail;
static unsigned reads, fail_on_read;
static bool is_flash;
static uint8_t *memory(uint32_t addr) {
  if(is_flash) {assert(addr>=0x0800e800u && addr<0x08010000u);return flash_mem+addr-0x0800e800u;}
  assert(addr<sizeof(eeprom_mem));return eeprom_mem+addr;
}
static bool read_raw(uint32_t addr,uint8_t *out,uint32_t n) {
  if(read_fail || ++reads==fail_on_read)return false;
  memcpy(out,memory(addr),n);return true;
}
static bool change(uint8_t *p,uint8_t v) {
  if(budget==0)return false;
  if(budget>0)--budget;
  *p=v;events++;return true;
}
static bool write_raw(uint32_t addr,const uint8_t *p,uint32_t n) {
  uint8_t *d=memory(addr);
  for(unsigned i=0;i<n;i++) {
    if(is_flash && (d[i]&p[i])!=p[i])return false;
    if(!change(d+i,p[i]))return false;
  }
  return true;
}
static bool erase_raw(uint32_t addr,uint32_t n) {
  uint8_t *d=memory(addr);
  for(unsigned i=0;i<n;i++)if(!change(d+i,255))return false;
  return true;
}
static const motor_cfg_storage_adapter_t adapter={read_raw,write_raw,read_raw,erase_raw,write_raw};
static void mount(void) {
  motor_cfg_storage_mode_t mode=is_flash?MOTOR_CFG_STORAGE_MODE_FLASH_ONLY:MOTOR_CFG_STORAGE_MODE_EEPROM_ONLY;
  assert(mode==MOTOR_CFG_STORAGE_MODE_DEFAULT ? motor_config_register_default_storage_ops(&adapter) :
         motor_config_register_storage_ops_by_mode(mode,&adapter));
}
static uint32_t hash(const uint8_t *p,unsigned n) {
  uint32_t h=2166136261u;while(n--){h^=*p++;h*=16777619u;}return h;
}
static void legacy(uint8_t *d,const motor_config_t *c,unsigned version) {
  uint32_t magic=0x4d434647,checksum;
  uint16_t v=version,n=version==1?offsetof(motor_config_t,mit):sizeof(*c);
  memset(d,255,MOTOR_CONFIG_RECORD_SIZE);memcpy(d,&magic,4);memcpy(d+4,&v,2);memcpy(d+6,&n,2);
  memcpy(d+12,c,n);checksum=hash(d+12,n);memcpy(d+8,&checksum,4);
  if (version == 4) motor_config_record_seal(d, 0u);
}
int main(void) {
  motor_config_t a,b,out;
  motor_config_set_defaults(&a);b=a;a.param.phase_resistance=1;b.param.phase_resistance=2;
  a.param.electrical_align_valid=1u;
  a.param.direction=DIR_CCW;
  a.param.theta_elec_offset_rad=.8f;
  for(unsigned medium=0;medium<2;medium++) {
    is_flash=medium!=0;mount();
    uint8_t *mem=is_flash?flash_mem:eeprom_mem;unsigned size=is_flash?sizeof(flash_mem):sizeof(eeprom_mem);
    unsigned primary=is_flash?2048:0,backup=is_flash?4096:512;
    memset(mem,255,size);assert(motor_config_save(&a));assert(motor_config_load(&out)&&out.param.phase_resistance==1);
    assert(out.param.electrical_align_valid==1u && out.param.direction==DIR_CCW &&
           out.param.theta_elec_offset_rad==.8f);
    memcpy(snapshot,mem,size);events=0;assert(motor_config_save(&b));unsigned total=events;
    assert(motor_config_load(&out)&&out.param.phase_resistance==2);
    for(unsigned cut=0;cut<=total;cut++) {
      memcpy(mem,snapshot,size);budget=cut;
      bool saved=motor_config_save(&b);budget=-1;mount();
      assert(motor_config_load(&out));
      assert(out.param.phase_resistance==(saved?2:1));
      assert(out.param.electrical_align_valid==(saved?0u:1u));
      assert(!memcmp(mem+primary,snapshot+primary,MOTOR_CONFIG_RECORD_SIZE));
    }
    /* Both slots valid, newest is selected; a damaged newest falls back. */
    memcpy(mem,snapshot,size);assert(motor_config_save(&b));
    mem[backup+12]^=1;assert(motor_config_load(&out)&&out.param.phase_resistance==1);
    assert(motor_config_save(&b));mem[primary+6]=255;mem[primary+7]=255;
    assert(motor_config_load(&out)&&out.param.phase_resistance==2);
    /* No erase/write on transport read failure. */
    read_fail=1;events=0;assert(!motor_config_save(&a)&&!events);read_fail=0;
    memcpy(mem,snapshot,size);reads=0;fail_on_read=3;events=0;
    assert(!motor_config_save(&b)&&!events);fail_on_read=0;
    for(unsigned version=1;version<=4;version++) {
      memset(mem,255,size);legacy(mem+primary,&a,version);
      assert(motor_config_load(&out)&&out.param.phase_resistance==1);
      assert(out.param.electrical_align_valid==0u && out.param.theta_elec_offset_rad==.8f);
      assert(motor_config_save(&b));assert(motor_config_load(&out)&&out.param.phase_resistance==2);
      assert(!memcmp(mem+primary+12,&a,version==1?offsetof(motor_config_t,mit):sizeof(a)));
    }
    /* Corrupt primary metadata must not prevent a valid legacy backup load. */
    memset(mem,255,size);legacy(mem+primary,&a,3);legacy(mem+backup,&b,3);
    mem[primary+6]=255;mem[primary+7]=255;assert(motor_config_load(&out)&&out.param.phase_resistance==2);
    /* Sequence wrap selects 0 after UINT32_MAX. */
    memset(mem,255,size);assert(motor_config_save(&a));
    motor_config_record_seal(mem+primary,0xffffffffu);assert(motor_config_save(&b));
    assert(motor_config_load(&out)&&out.param.phase_resistance==2);
    for(unsigned n=0;n<12;n++)assert(!motor_config_record_info(mem+primary,n,NULL));
    puts(is_flash?"PASS flash: every erase/body/commit byte power cut, fallback, legacy migration, sequence wrap":"PASS EEPROM: every invalidate/body/commit byte power cut, fallback, legacy migration, sequence wrap");
  }
  /* Factory fallback remains read-only. */
  is_flash=true;mount();memset(flash_mem,255,sizeof(flash_mem));legacy(flash_mem,&a,3);
  assert(motor_config_load(&out)&&out.param.phase_resistance==1);
  assert(motor_config_save(&b));assert(motor_config_load(&out)&&out.param.phase_resistance==2);
  assert(!memcmp(flash_mem+12,&a,sizeof(a)));
  assert(motor_config_reset(&out) && out.param.electrical_align_valid==0u);
  return 0;
}
