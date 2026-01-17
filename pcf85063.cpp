#include <stdio.h>
#include "pcf85063.h"
#include "esp_log.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *tag = "pcf85063";

#define PCF85063_I2C_ADDR   0x51
#define PCF85063_TIME_REG   0x04
#define I2C_TIMEOUT_MS      100

static i2c_port_t s_i2c_port = I2C_NUM_0;

void pcf85063_init(i2c_port_t port)
{
  s_i2c_port = port;

  uint8_t buf[7] = {0};
  esp_err_t err = PCF85063_register_read(PCF85063_TIME_REG, buf, 7);
  if (err != ESP_OK) {
    ESP_LOGW(tag, "PCF85063 read failed: %s", esp_err_to_name(err));
    return;
  }
  ESP_LOGI(tag, "RTC regs: %02X %02X %02X %02X %02X %02X %02X",
           buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6]);
}

static uint8_t decToBcd(uint8_t val) { return (uint8_t)((val / 10 * 16) + (val % 10)); }
static uint8_t bcdToDec(uint8_t val) { return (uint8_t)((val / 16 * 10) + (val % 16)); }

esp_err_t PCF85063_register_write(uint8_t reg_addr, uint8_t *data, int len)
{
  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (PCF85063_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
  i2c_master_write_byte(cmd, reg_addr, true);
  if (len > 0) i2c_master_write(cmd, data, len, true);
  i2c_master_stop(cmd);

  esp_err_t ret = i2c_master_cmd_begin(s_i2c_port, cmd, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
  i2c_cmd_link_delete(cmd);
  return ret;
}

esp_err_t PCF85063_register_read(uint8_t reg, uint8_t *buf, uint8_t len)
{
  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (PCF85063_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
  i2c_master_write_byte(cmd, reg, true);
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (PCF85063_I2C_ADDR << 1) | I2C_MASTER_READ, true);
  i2c_master_read(cmd, buf, len, I2C_MASTER_LAST_NACK);
  i2c_master_stop(cmd);

  esp_err_t ret = i2c_master_cmd_begin(s_i2c_port, cmd, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
  i2c_cmd_link_delete(cmd);
  return ret;
}

static int getWeek(int y, int m, int d)
{
  int week = 0;
  if (m == 1 || m == 2) { m += 12; y--; }
  week = (d + 2*m + 3*(m+1)/5 + y + y/4 - y/100 + y/400) % 7;
  return (week + 1) % 7; // 0 domingo
}

void PCF85063_setTime(CTime tm, int isAutoCalcWeek)
{
  uint8_t data[7] = {0};

  if (isAutoCalcWeek) tm.nWeek = getWeek(tm.nYear, tm.nMonth, tm.nDay);

  bool flag_19xx = true;
  uint16_t yr = (uint16_t)tm.nYear;
  if (tm.nYear >= 2000) { flag_19xx = false; yr -= 2000; }
  else { yr -= 1900; }

  data[0] = decToBcd((uint8_t)tm.nSec);   // VL=0
  data[1] = decToBcd((uint8_t)tm.nMin);
  data[2] = decToBcd((uint8_t)tm.nHour);
  data[3] = decToBcd((uint8_t)tm.nDay);
  data[4] = decToBcd((uint8_t)tm.nWeek);
  data[5] = decToBcd((uint8_t)tm.nMonth);
  data[6] = decToBcd((uint8_t)yr);

  if (flag_19xx) data[5] |= 0x80;

  (void)PCF85063_register_write(PCF85063_TIME_REG, data, 7);
}

bool PCF85063_getTime(CTime *tm)
{
  tm->nYear = 2000; tm->nMonth = 1; tm->nWeek = 0; tm->nDay = 1;
  tm->nHour = 0; tm->nMin = 0; tm->nSec = 0;

  uint8_t data[7] = {0};
  esp_err_t ret = PCF85063_register_read(PCF85063_TIME_REG, data, 7);
  if (ret != ESP_OK) return true;

  bool flag_19xx = (data[5] >> 7) & 0x01;
  bool flag_vl   = (data[0] >> 7) & 0x01;

  tm->nSec   = bcdToDec(data[0] & 0x7f);
  tm->nMin   = bcdToDec(data[1] & 0x7f);
  tm->nHour  = bcdToDec(data[2] & 0x3f);
  tm->nDay   = bcdToDec(data[3] & 0x3f);
  tm->nWeek  = bcdToDec(data[4]);
  tm->nMonth = bcdToDec(data[5] & 0x1f);
  tm->nYear  = bcdToDec(data[6]);

  tm->nYear += flag_19xx ? 1900 : 2000;
  return flag_vl;
}