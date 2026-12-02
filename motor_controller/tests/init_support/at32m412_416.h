#ifndef INIT_TEST_DEVICE_H
#define INIT_TEST_DEVICE_H
#include <stdint.h>
#define MAKE_VALUE(reg_offset, bit_num) (((reg_offset) << 16) | ((bit_num) & 0x1f))
#define __IO volatile
#define __I volatile const
#define __O volatile
typedef enum {FALSE=0,TRUE=1} confirm_state;
typedef enum {RESET=0,SET=1} flag_status;
#endif
