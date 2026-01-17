#ifndef PCF85063_H
#define PCF85063_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  int nYear;
  int nMonth;
  int nWeek;
  int nDay;
  int nHour;
  int nMin;
  int nSec;
} CTime;

void pcf85063_init(i2c_port_t port);

esp_err_t PCF85063_register_write(uint8_t reg_addr, uint8_t *data, int len);
esp_err_t PCF85063_register_read(uint8_t reg, uint8_t *buf, uint8_t len);

void PCF85063_setTime(CTime tm, int isAutoCalcWeek);
bool PCF85063_getTime(CTime *tm); // true = VL (no fiable)

#ifdef __cplusplus
}
#endif

#endif