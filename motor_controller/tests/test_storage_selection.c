#include <assert.h>
#include <stdio.h>
#include "motor_config.h"
#include "motor_config_storage_ops.h"
static const motor_config_storage_ops_t *registered[4];
static unsigned count,read_eeprom,read_flash;
bool motor_config_register_storage(const motor_config_storage_ops_t *ops) {registered[count++]=ops;return true;}
void motor_config_clear_storage(void) {count=0;}
bool motor_config_record_info(const uint8_t *p,uint32_t n,uint32_t *g) {(void)p;(void)n;(void)g;return false;}
void motor_config_record_seal(uint8_t *p,uint32_t g) {(void)p;(void)g;assert(0);}
static bool eeprom_read(uint32_t a,uint8_t *p,uint32_t n) {(void)a;(void)p;(void)n;read_eeprom++;return false;}
static bool flash_read(uint32_t a,uint8_t *p,uint32_t n) {(void)a;(void)p;(void)n;read_flash++;return false;}
static bool eeprom_write(uint32_t a,const uint8_t *p,uint32_t n) {(void)a;(void)p;(void)n;assert(0);return false;}
static bool flash_write(uint32_t a,const uint8_t *p,uint32_t n) {(void)a;(void)p;(void)n;assert(0);return false;}
static bool flash_erase(uint32_t a,uint32_t n) {(void)a;(void)n;assert(0);return false;}
int main(void) {
 unsigned mode=MOTOR_CFG_STORAGE_MODE_DEFAULT;
 uint8_t buf[MOTOR_CONFIG_RECORD_SIZE];
 #include "storage_adapter.inc"
 assert((motor_cfg_adapter.eeprom_read!=NULL)==(mode!=MOTOR_CFG_STORAGE_MODE_FLASH_ONLY));
 assert((motor_cfg_adapter.eeprom_write!=NULL)==(mode!=MOTOR_CFG_STORAGE_MODE_FLASH_ONLY));
 assert((motor_cfg_adapter.flash_read!=NULL)==(mode!=MOTOR_CFG_STORAGE_MODE_EEPROM_ONLY));
 assert((motor_cfg_adapter.flash_write!=NULL)==(mode==MOTOR_CFG_STORAGE_MODE_FLASH_ONLY));
 assert((motor_cfg_adapter.flash_erase!=NULL)==(mode==MOTOR_CFG_STORAGE_MODE_FLASH_ONLY));
 assert(motor_config_register_default_storage_ops(&motor_cfg_adapter));
 assert(count==(mode==MOTOR_CFG_STORAGE_MODE_EEPROM_ONLY?1u:2u));
 assert(registered[0]->write && !registered[0]->erase);
 assert(!registered[0]->read(registered[0]->ctx,buf,sizeof(buf)));
 assert(read_eeprom==(mode==MOTOR_CFG_STORAGE_MODE_FLASH_ONLY?0u:2u));
 assert(read_flash==(mode==MOTOR_CFG_STORAGE_MODE_FLASH_ONLY?2u:0u));
 if(count==2) {
  assert(!registered[1]->write && !registered[1]->erase);
  unsigned before=read_flash;
  assert(!registered[1]->read(registered[1]->ctx,buf,sizeof(buf)));
  assert(read_flash==before+1u);
 }
 const motor_config_storage_ops_t *first=registered[0],*last=registered[count-1u];
 assert(motor_config_register_storage_ops_by_mode((motor_cfg_storage_mode_t)mode,&motor_cfg_adapter));
 assert(registered[0]==first && registered[count-1u]==last);
 printf("PASS default storage mode %u: actual startup adapter, active backend and read-only factory fallback\n",mode);
 return 0;
}
