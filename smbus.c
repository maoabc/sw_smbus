
/**
 *
 * 模拟smbus，核心逻辑来自网络
 * 分离了具体的io操作，不同平台实现结构体内的函数指针
 *
 */
#include "smbus.h"

#define READ_SDA(_smbus) (_smbus)->io_get_state(SMBUS_GET_SDA)

#define SCL_HIGH(_smbus)                                                       \
  do {                                                                         \
    (_smbus)->io_set_state(SMBUS_SET_SCL_HIGH);                                \
    /*use for smbus, wait until the slave to release iic bus*/                 \
    /*uint32_t _timeout = 1000;*/                                              \
    /*while (_timeout && ((_smbus)->io_get_state(SMBUS_GET_SCL) != 1))*/       \
    /*  _timeout--;*/                                                          \
  } while (0)

#define SCL_LOW(_smbus) (_smbus)->io_set_state(SMBUS_SET_SCL_LOW)

#define SDA_HIGH(_smbus) (_smbus)->io_set_state(SMBUS_SET_SDA_HIGH)

#define SDA_LOW(_smbus) (_smbus)->io_set_state(SMBUS_SET_SDA_LOW)

#define delay_us(_smbus, _us) (_smbus)->delay_us(_us)

void smbus_init(const sw_smbus *smbus) { smbus->init(); }

// 产生IIC起始信号
static void smbus_start(const sw_smbus *smbus) {
  delay_us(smbus, 50);
  smbus->sda_out();
  SCL_HIGH(smbus);
  SDA_HIGH(smbus);
  delay_us(smbus, 10);
  SDA_LOW(smbus);
  delay_us(smbus, 10);
  SCL_LOW(smbus);
  delay_us(smbus, 5);
}

// 产生IIC停止信号
static void smbus_stop(const sw_smbus *smbus) {
  delay_us(smbus, 50);
  smbus->sda_out();
  SCL_HIGH(smbus);
  SDA_LOW(smbus);
  delay_us(smbus, 10);
  SDA_HIGH(smbus);
  delay_us(smbus, 10);
}

// 产生ACK应答
static void smbus_ack(const sw_smbus *smbus) {
  smbus->sda_out();
  SCL_LOW(smbus);
  SDA_LOW(smbus);
  delay_us(smbus, 10);
  SCL_HIGH(smbus);
  delay_us(smbus, 10);
  SCL_LOW(smbus);
  delay_us(smbus, 5);
}

// 不产生ACK应答
static void smbus_nack(const sw_smbus *smbus) {
  smbus->sda_out();
  SCL_LOW(smbus);
  SDA_HIGH(smbus);
  delay_us(smbus, 10);
  SCL_HIGH(smbus);
  delay_us(smbus, 10);
  SCL_LOW(smbus);
  delay_us(smbus, 5);
}

// 等待应答信号到来，返回值：1表示Ack，0表示NAck
static uint8_t smbus_wait_ack(const sw_smbus *smbus) {
  uint16_t timeout = 1000;
  smbus->sda_out();
  SCL_LOW(smbus);
  SDA_HIGH(smbus);
  smbus->sda_in();
  delay_us(smbus, 50);
  while (READ_SDA(smbus)) {
    timeout--;
    if (timeout == 0) {
      smbus_stop(smbus);
      return 1;
    }
    delay_us(smbus, 1);
  }
  SCL_HIGH(smbus); // 在从机应答期间，给予一个SCL高电平信号
  delay_us(smbus, 10);
  SCL_LOW(smbus);
  delay_us(smbus, 10);
  return 0;
}

static void smbus_write_one(const sw_smbus *smbus, uint8_t dat) {
  smbus->sda_out();
  for (uint8_t i = 0; i < 8; i++) {
    if ((dat & 0x80) >> 7)
      SDA_HIGH(smbus);
    else
      SDA_LOW(smbus);
    dat <<= 1;
    delay_us(smbus, 10);
    SCL_HIGH(smbus); // 置时钟线为高，通知被控器开始接收数据位
    delay_us(smbus, 10);
    SCL_LOW(smbus);
    delay_us(smbus, 10);
  }
  delay_us(smbus, 5);
}

static uint8_t smbus_read_one(const sw_smbus *smbus) {
  uint8_t receive = 0;
  smbus->sda_in();
  SCL_LOW(smbus);
  delay_us(smbus, 300); // 读取前要加足够长的延时，不然容易出错！
  for (uint8_t i = 0; i < 8; i++) {
    delay_us(smbus, 20);
    SCL_HIGH(smbus);
    receive <<= 1;
    if (READ_SDA(smbus))
      receive++;
    delay_us(smbus, 10);
    SCL_LOW(smbus);
  }
  delay_us(smbus, 5);
  return receive;
}
// 模拟I2C部分结束---------------------------------------------------------------------------------------

// smbus
//  CRC校验函数
static uint8_t calculate_crc8(uint8_t *message,
                              uint8_t len) // CRC-8校验 X8+X2+X+1
{
  uint8_t crc = 0;
  while (len--) {
    crc ^= (*message++);
    for (uint8_t i = 0; i < 8; i++) {
      if (crc & 0x80)
        crc = (crc << 1) ^ 0x07;
      else
        crc <<= 1;
    }
  }
  return crc;
}

// SMBus写区块指令，返回0表示正常
// slave_addr表示从机地址，放高7位，最后1位无效
// cmd表示写入的寄存器地址
// dat表示要写入的数据的指针
// dat_len表示写入数据的长度
smbus_status smbus_write(const sw_smbus *smbus, uint8_t slave_addr, uint8_t cmd,
                         const uint8_t *dat, uint8_t dat_len) {
  if (dat_len > 64)
    return 0;
  slave_addr &= 0xFE; // 只保留前7位地址
  smbus_start(smbus);
  smbus_write_one(smbus, slave_addr);
  if (smbus_wait_ack(smbus))
    return 1;

  smbus_write_one(smbus, cmd);
  if (smbus_wait_ack(smbus))
    return 2;

  smbus_write_one(smbus, dat_len);
  if (smbus_wait_ack(smbus))
    return 3;

  // 第4位开始为block数据
  for (uint8_t i = 0; i < dat_len; i++) {
    smbus_write_one(smbus, dat[i]);
    if (smbus_wait_ack(smbus))
      return 4;
  }

  smbus_stop(smbus);
  return 0;
}

// SMBus读区块指令，返回实际block数据长度，返回0表示正常
// slave_addr表示从机地址，放高7位，最后1位无效
// cmd表示读取的寄存器地址
// dat表示返回的数据要保存到的变量的指针
// dat_len表示读取长度(最多64字节)
smbus_status smbus_read(const sw_smbus *smbus, uint8_t slave_addr, uint8_t cmd,
                        uint8_t *dat, uint8_t dat_len) {
  if (dat_len > 64)
    return 0;
  slave_addr &= 0xFE; // 只保留前7位地址
  // 保存传输期间所有数据，其格式如下:
  // 从机写地址+命令+从机读地址+后续数据长度+写block时写入的地址(2字节)+数据(最多64字节)
  uint8_t message[70] = {0};
  uint8_t pec = 0; // 校验字节
  message[0] = slave_addr;
  message[1] = cmd;
  message[2] = slave_addr + 1;
  smbus_start(smbus);
  smbus_write_one(smbus, slave_addr);
  if (smbus_wait_ack(smbus))
    return 1;

  smbus_write_one(smbus, cmd);
  if (smbus_wait_ack(smbus))
    return 2;

  smbus_start(smbus);
  smbus_write_one(smbus, slave_addr + 1);
  if (smbus_wait_ack(smbus))
    return 3;

  // 读取到的第1个字节为之后接收的数据长度
  message[3] = smbus_read_one(smbus);
  if (message[3] != dat_len + 2)
    return 4;
  smbus_ack(smbus);

  message[4] = smbus_read_one(smbus); // 写block时候发送的寄存器低位地址
  smbus_ack(smbus);
  message[5] = smbus_read_one(smbus); // 写block时候发送的寄存器高位地址
  smbus_ack(smbus);

  // 从block中读取数据，最长64个字节
  for (uint8_t i = 0; i < dat_len && i < 64; i++) {
    message[i + 6] = smbus_read_one(smbus);
    smbus_ack(smbus);
  }
  pec = smbus_read_one(smbus);
  smbus_nack(smbus);
  smbus_stop(smbus);

  if (pec != calculate_crc8(message, dat_len + 6))
    return 5;

  for (uint8_t i = 0; i < dat_len && i < 64; i++)
    dat[i] = message[i + 6];

  return 0;
}

// SMBus读一个字，返回0表示正常
// slave_addr表示从机地址，放前7位，最后1位无效
// cmd表示读取的寄存器地址
// dat表示返回的数据要保存到的变量的指针
smbus_status smbus_read_u16(const sw_smbus *smbus, uint8_t slave_addr,
                            uint8_t cmd, uint16_t *dat) {
  slave_addr &= 0xFE; // 只保留前7位地址
  // 保存传输期间所有数据，其格式如下:
  // 从机写地址+命令+从机读地址+数据(2字节)
  uint8_t message[5] = {0};
  uint8_t pec = 0;
  message[0] = slave_addr;
  message[1] = cmd;
  message[2] = slave_addr + 1;
  smbus_start(smbus);
  smbus_write_one(smbus, slave_addr);
  if (smbus_wait_ack(smbus)) {
    return 1;
  }

  smbus_write_one(smbus, cmd);
  if (smbus_wait_ack(smbus))
    return 2;

  smbus_start(smbus);
  smbus_write_one(smbus, slave_addr + 1);
  if (smbus_wait_ack(smbus))
    return 3;

  message[3] = smbus_read_one(smbus);
  smbus_ack(smbus);
  message[4] = smbus_read_one(smbus);
  smbus_ack(smbus);
  pec = smbus_read_one(smbus); // 数据校验
  smbus_nack(smbus);
  smbus_stop(smbus);

  // 对传输数据进行crc校验
  if (pec != calculate_crc8(message, 5))
    return 4;

  *dat = (message[4] << 8) | message[3];

  return 0;
}
