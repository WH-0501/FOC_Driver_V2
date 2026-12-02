/* Foreground-only module: reduce code size without changing floating-point mode. */
#if defined(__CC_ARM)
#pragma Ospace
#endif
#include "motor_config_storage_ops.h"
#include "motor_config.h"
#include <string.h>

/* Keep each backend's descriptor separate so a fixed default does not retain
 * callbacks for unrelated storage hardware. Runtime selection still links all. */
#if defined(__CC_ARM) || defined(__GNUC__)
#define CFG_BACKEND_DATA(name) __attribute__((section(".constdata.cfg_" #name)))
#else
#define CFG_BACKEND_DATA(name)
#endif

typedef struct
{
  uint32_t primary_addr;
  uint32_t backup_addr;
  uint32_t region_size;
} motor_cfg_region_t;

static const motor_cfg_region_t s_eeprom_region = {
  MOTOR_CFG_EEPROM_PRIMARY_ADDR,
  MOTOR_CFG_EEPROM_BACKUP_ADDR,
  MOTOR_CFG_EEPROM_REGION_SIZE
};

static const motor_cfg_region_t s_flash_region = {
  MOTOR_CFG_FLASH_PRIMARY_ADDR,
  MOTOR_CFG_FLASH_BACKUP_ADDR,
  MOTOR_CFG_FLASH_REGION_SIZE
};

static const motor_cfg_region_t s_flash_factory_region = {
  MOTOR_CFG_FLASH_FACTORY_ADDR,
  MOTOR_CFG_FLASH_FACTORY_ADDR, /* 出厂参数默认单副本 */
  MOTOR_CFG_FLASH_FACTORY_REGION_SIZE
};

static const motor_cfg_storage_adapter_t *s_adapter = NULL;

/* Select the newest VALID record, including legacy records (generation 0).
 * Re-read the primary only when needed, using one bounded scratch buffer. */
static int select_record(motor_cfg_raw_read_fn read, const motor_cfg_region_t *r,
                         uint8_t *buf, uint32_t len, uint32_t *generation, bool strict)
{
  uint32_t a = 0, b = 0;
  bool va, vb, ra, rb;
  if (!read || !r || !buf || len != MOTOR_CONFIG_RECORD_SIZE || len > r->region_size) return -1;
  ra = read(r->primary_addr, buf, len);
  va = ra && motor_config_record_info(buf, len, &a);
  rb = read(r->backup_addr, buf, len);
  vb = rb && motor_config_record_info(buf, len, &b);
  if (strict && (!ra || !rb)) return -2; /* Unknown validity: do not erase either slot. */
  if (vb && (!va || (int32_t)(b - a) > 0)) { *generation = b; return 1; }
  if (va && read(r->primary_addr, buf, len) && motor_config_record_info(buf, len, &a)) {
    *generation = a; return 0;
  }
  if (va && strict) return -2;
  /* A transient re-read failure must not hide a usable backup. */
  if (vb && read(r->backup_addr, buf, len) && motor_config_record_info(buf, len, &b)) {
    *generation = b; return 1;
  }
  return -1;
}
static bool read_pair(motor_cfg_raw_read_fn read, const motor_cfg_region_t *r, uint8_t *buf, uint32_t len)
{
  uint32_t generation;
  return select_record(read, r, buf, len, &generation, false) >= 0;
}
/* Never erase/invalidate the selected slot. Commit is the final write, and a
 * read-back validation is required before reporting success. Foreground only. */
static bool write_pair(motor_cfg_raw_read_fn read, motor_cfg_raw_write_fn write,
                       motor_cfg_raw_erase_fn erase, const motor_cfg_region_t *r,
                       const uint8_t *buf, uint32_t len)
{
  uint8_t record[MOTOR_CONFIG_RECORD_SIZE];
  uint32_t generation = 0, check, addr, invalid = 0;
  int active;
  if (!read || !write || !r || len != sizeof(record) || len > r->region_size ||
      !motor_config_record_info(buf, len, NULL)) return false;
  active = select_record(read, r, record, len, &generation, true);
  if (active == -2) return false;
  addr = active == 0 ? r->backup_addr : r->primary_addr;
  memcpy(record, buf, len);
  motor_config_record_seal(record, generation + 1u);
  if (erase) {
    if (!erase(addr, r->region_size)) return false;
  } else if (!write(addr + len - 4u, (const uint8_t *)&invalid, 4u)) return false;
  if (!write(addr, record, len - 4u) || !write(addr + len - 4u, record + len - 4u, 4u)) return false;
  return read(addr, record, len) && motor_config_record_info(record, len, &check) && check == generation + 1u;
}
static bool eeprom_storage_read(void *ctx, uint8_t *buf, uint32_t len)
{
  return read_pair(s_adapter ? s_adapter->eeprom_read : NULL, ctx, buf, len);
}
static bool eeprom_storage_write(void *ctx, const uint8_t *buf, uint32_t len)
{
  return s_adapter && write_pair(s_adapter->eeprom_read, s_adapter->eeprom_write, NULL, ctx, buf, len);
}
static bool flash_storage_read(void *ctx, uint8_t *buf, uint32_t len)
{
  return read_pair(s_adapter ? s_adapter->flash_read : NULL, ctx, buf, len);
}
static bool flash_storage_write(void *ctx, const uint8_t *buf, uint32_t len)
{
  return s_adapter && s_adapter->flash_erase &&
      write_pair(s_adapter->flash_read, s_adapter->flash_write, s_adapter->flash_erase, ctx, buf, len);
}

static bool flash_factory_storage_read(void *ctx, uint8_t *buf, uint32_t len)
{
  const motor_cfg_region_t *region = (const motor_cfg_region_t *)ctx;

  if ((region == NULL) || (buf == NULL) || (len == 0u))
  {
    return false;
  }
  if (len > region->region_size)
  {
    return false;
  }

  if ((s_adapter == NULL) || (s_adapter->flash_read == NULL))
  {
    return false;
  }

  return s_adapter->flash_read(region->primary_addr, buf, len);
}

static const motor_config_storage_ops_t s_eeprom_ops CFG_BACKEND_DATA(s_eeprom_ops) = {
  .read = eeprom_storage_read,
  .write = eeprom_storage_write,
  .erase = NULL,
  .ctx = (void *)&s_eeprom_region
};

static const motor_config_storage_ops_t s_flash_ops CFG_BACKEND_DATA(s_flash_ops) = {
  .read = flash_storage_read,
  .write = flash_storage_write,
  .erase = NULL,
  .ctx = (void *)&s_flash_region
};

static const motor_config_storage_ops_t s_flash_factory_readonly_ops CFG_BACKEND_DATA(s_flash_factory_readonly_ops) = {
  .read = flash_factory_storage_read,
  .write = NULL,
  .erase = NULL,
  .ctx = (void *)&s_flash_factory_region
};

/* Let the default-mode wrapper discard unselected backends at link time;
 * explicit runtime mode selection remains available to other callers. */
#if defined(__CC_ARM)
__forceinline
#endif
bool motor_config_register_storage_ops_by_mode(motor_cfg_storage_mode_t mode,
                                               const motor_cfg_storage_adapter_t *adapter)
{
  bool ok = false;

  if (adapter == NULL)
  {
    return false;
  }

  /* 模式切换时清理旧注册，避免重复叠加。 */
  motor_config_clear_storage();
  s_adapter = adapter;

  switch (mode)
  {
    case MOTOR_CFG_STORAGE_MODE_EEPROM_ONLY:
      if ((s_adapter->eeprom_read == NULL) || (s_adapter->eeprom_write == NULL))
      {
        return false;
      }
      /* 仅 EEPROM：双槽校验选新，保存到非当前有效槽。 */
      if (motor_config_register_storage(&s_eeprom_ops))
      {
        ok = true;
      }
      break;

    case MOTOR_CFG_STORAGE_MODE_EEPROM_WITH_FACTORY_FLASH:
      if ((s_adapter->eeprom_read == NULL) || (s_adapter->eeprom_write == NULL) ||
          (s_adapter->flash_read == NULL))
      {
        return false;
      }
      /*
       * EEPROM + 出厂 FLASH：
       * - 读：EEPROM 双槽校验选新，均无效时回退到 FLASH 出厂参数
       * - 写：仅 EEPROM（FLASH 出厂参数后端为只读）
       */
      if (motor_config_register_storage(&s_eeprom_ops))
      {
        ok = true;
      }
      if (motor_config_register_storage(&s_flash_factory_readonly_ops))
      {
        ok = true;
      }
      break;

    case MOTOR_CFG_STORAGE_MODE_FLASH_ONLY:
      if ((s_adapter->flash_read == NULL) || (s_adapter->flash_erase == NULL) ||
          (s_adapter->flash_write == NULL))
      {
        return false;
      }
      /*
       * 仅 FLASH：
       * - 运行参数：FLASH 双槽交替提交（可写）
       * - 出厂参数：FLASH 只读区（回退）
       */
      if (motor_config_register_storage(&s_flash_ops))
      {
        ok = true;
      }
      if (motor_config_register_storage(&s_flash_factory_readonly_ops))
      {
        ok = true;
      }
      break;

    default:
      break;
  }

  return ok;
}

bool motor_config_register_default_storage_ops(const motor_cfg_storage_adapter_t *adapter)
{
  return motor_config_register_storage_ops_by_mode(MOTOR_CFG_STORAGE_MODE_DEFAULT, adapter);
}
