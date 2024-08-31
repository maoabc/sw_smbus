
/**
 * 模拟i2c以及smbus协议
 *
 */
#ifndef __SMBUS_H__
#define __SMBUS_H__

#include <stdint.h>

typedef enum {
  SMBUS_SET_SDA_LOW,
  SMBUS_SET_SDA_HIGH,
  SMBUS_SET_SCL_LOW,
  SMBUS_SET_SCL_HIGH,
} smbus_io_state;

typedef enum {
  SMBUS_GET_SDA,
  SMBUS_GET_SCL,
} smbus_io_get_state;

typedef struct {
  void (*init)(void);

  void (*sda_out)(void);

  void (*sda_in)(void);

  void (*io_set_state)(smbus_io_state state);

  uint8_t (*io_get_state)(smbus_io_get_state state);

  void (*delay_us)(uint32_t us);
} sw_smbus;

typedef enum { OK = 0, ADDR_ERR, CMD_ERR, WRITE_ERR, CRC_ERR } smbus_status;

void smbus_init(const sw_smbus *smbus);

smbus_status smbus_write(const sw_smbus *smbus, uint8_t slave_addr, uint8_t cmd,
                         const uint8_t *dat, uint8_t dat_len);

smbus_status smbus_read(const sw_smbus *smbus, uint8_t slave_addr, uint8_t cmd,
                        uint8_t *dat, uint8_t dat_len);

smbus_status smbus_read_u16(const sw_smbus *smbus, uint8_t slave_addr,
                            uint8_t cmd, uint16_t *dat);

#endif
