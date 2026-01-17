#include <stdio.h>
#include <string.h>
#include <time.h>
#include <sys/stat.h>
#include <Preferences.h>
#include <WiFi.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "driver/i2c.h"
#include "driver/spi_master.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"

#include "lvgl.h"
#include "esp_lcd_sh8601.h"
#include "esp_lcd_touch_ft5x06.h"
#include "gpio_bsp.h"

#include "pcf85063.h"
#include "espwifi.h"

// Cambiado: Usar driver ADC legacy según wiki
#include "driver/adc.h"
#include "esp_adc_cal.h"

// SD Card
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"

#define Rotate_90 0
#define AMOLED_Rotate Rotate_90

// ---------- Colors ----------
#define BG_DARK_GRAY 0x121212
#define COLOR_NEON_ORANGE 0xFF6B00
#define COLOR_NEON_CYAN 0x00FFFF
#define COLOR_WHITE 0xFFFFFF
#define COLOR_GRAY_TEXT 0xBDBDBD
#define COLOR_GRAY_MID 0x2A2A2A
#define COLOR_GREEN 0x16C79A
#define COLOR_BLUE 0x4C8DFF
#define COLOR_PURPLE 0x9B59B6
#define COLOR_PINK 0xE91E63

// Madrid AUTODST (CET/CEST)
#define TZ_INFO "CET-1CEST,M3.5.0/2,M10.5.0/3"
#define NTP_SERVER_1 "pool.ntp.org"
#define NTP_SERVER_2 "time.google.com"
#define NTP_SERVER_3 "time.nist.gov"

// ---------- HW LCD ----------
#define LCD_HOST SPI2_HOST
#define TOUCH_HOST I2C_NUM_0
#define LCD_BIT_PER_PIXEL (16)

#define EXAMPLE_PIN_NUM_LCD_CS (GPIO_NUM_9)
#define EXAMPLE_PIN_NUM_LCD_PCLK (GPIO_NUM_10)
#define EXAMPLE_PIN_NUM_LCD_DATA0 (GPIO_NUM_11)
#define EXAMPLE_PIN_NUM_LCD_DATA1 (GPIO_NUM_12)
#define EXAMPLE_PIN_NUM_LCD_DATA2 (GPIO_NUM_13)
#define EXAMPLE_PIN_NUM_LCD_DATA3 (GPIO_NUM_14)
#define EXAMPLE_PIN_NUM_LCD_RST (GPIO_NUM_21)

#if (AMOLED_Rotate == Rotate_90)
#define EXAMPLE_LCD_H_RES 600
#define EXAMPLE_LCD_V_RES 450
#else
#define EXAMPLE_LCD_H_RES 450
#define EXAMPLE_LCD_V_RES 600
#endif

#define EXAMPLE_USE_TOUCH 1
#if EXAMPLE_USE_TOUCH
#define EXAMPLE_PIN_NUM_TOUCH_SCL (GPIO_NUM_48)
#define EXAMPLE_PIN_NUM_TOUCH_SDA (GPIO_NUM_47)
#define EXAMPLE_PIN_NUM_TOUCH_RST (gpio_num_t)(-1)
#define EXAMPLE_PIN_NUM_TOUCH_INT (gpio_num_t)(-1)
esp_lcd_touch_handle_t tp = NULL;
#endif

#define EXAMPLE_LVGL_BUF_HEIGHT (EXAMPLE_LCD_V_RES / 10)
#define EXAMPLE_LVGL_TICK_PERIOD_MS 2
#define EXAMPLE_LVGL_TASK_STACK_SIZE (4 * 1024)
#define EXAMPLE_LVGL_TASK_PRIORITY 2

#define LCD_OPCODE_WRITE_CMD (0x02ULL)

// ---------- TMP117 ----------
#define TMP117_ADDR 0x48
#define TMP117_TEMP_REG 0x00
#define TMP117_RESOLUTION 0.0078125f

// ---------- Battery ----------
#define BAT_VOLTAGE_MAX 4.20f
#define BAT_VOLTAGE_MIN 3.0f
#define DEFAULT_VREF 1100
#define NO_OF_SAMPLES 64

// ---------- Temperature chart ----------
#define TEMP_CHART_MIN -20
#define TEMP_CHART_MAX 60
#define TEMP_CHART_POINTS_MAX 360

// ---------- SD Card ----------
#define SD_SPI SPI3_HOST
#define SD_PIN_MISO (gpio_num_t)6
#define SD_PIN_MOSI (gpio_num_t)5
#define SD_PIN_CLK (gpio_num_t)4
#define SD_PIN_CS (gpio_num_t)2
#define SD_MOUNT_POINT "/sd_card"
#define SD_LOG_FILE "/sd_card/temp_log.csv"

// Save interval options (in seconds)
#define SAVE_1_MIN 60
#define SAVE_5_MIN 300
#define SAVE_10_MIN 600
#define SAVE_30_MIN 1800
#define SAVE_1_HOUR 3600
#define SAVE_6_HOUR 21600
#define SAVE_12_HOUR 43200
#define SAVE_1_DAY 86400
#define SAVE_1_WEEK 604800

// ---------- Semaphores ----------
static SemaphoreHandle_t lvgl_mux = NULL;
static SemaphoreHandle_t i2c_mux = NULL;

// ---------- LCD handles ----------
esp_lcd_panel_handle_t panel_handle = NULL;
esp_lcd_panel_io_handle_t io_handle = NULL;
bool use_qspi = false;

// ---------- SD Card ----------
static sdmmc_card_t *sd_card = NULL;
static bool sd_card_mounted = false;

// ---------- Screens ----------
lv_obj_t *screen_main = NULL;
lv_obj_t *screen_settings = NULL;
lv_obj_t *screen_wifi = NULL;
lv_obj_t *screen_chart = NULL;

// ---------- Main UI ----------
lv_obj_t *temp_value_label = NULL;
lv_obj_t *temp_max_label = NULL;
lv_obj_t *temp_min_label = NULL;
lv_obj_t *time_value_label = NULL;
lv_obj_t *date_value_label = NULL;
lv_obj_t *battery_icon_label = NULL;
lv_obj_t *battery_percent_label = NULL;
lv_obj_t *battery_voltage_label = NULL;
lv_obj_t *sd_status_label = NULL;

lv_obj_t *wifi_btn_main = NULL;
lv_obj_t *wifi_icon_label = NULL;
lv_obj_t *wifi_state_label = NULL;
lv_obj_t *ntp_state_label = NULL;

// ---------- Settings UI ----------
lv_obj_t *brightness_value_label = NULL;
lv_obj_t *temp_period_value_label = NULL;
lv_obj_t *temp_alarm_max_value_label = NULL;
lv_obj_t *temp_alarm_min_value_label = NULL;
lv_obj_t *chart_time_value_label = NULL;
lv_obj_t *sd_save_value_label = NULL;
lv_obj_t *time_sync_status_label = NULL;

// ---------- Chart UI ----------
lv_obj_t *temp_chart = NULL;
lv_chart_series_t *temp_series = NULL;
lv_obj_t *chart_info_label = NULL;

// ---------- WiFi screen UI ----------
lv_obj_t *wifi_list = NULL;
lv_obj_t *ta_ssid = NULL;
lv_obj_t *ta_pass = NULL;
lv_obj_t *kb = NULL;
lv_obj_t *wifi_screen_status_label = NULL;
lv_timer_t *wifi_scan_poll_timer = NULL;

// ---------- Timers ----------
static lv_timer_t *temp_timer = NULL;
static lv_timer_t *chart_timer = NULL;
static lv_timer_t *blink_timer = NULL;
static lv_timer_t *sd_save_timer = NULL;

// ---------- Preferences ----------
static Preferences prefs_ui;
static uint8_t brightness_value = 255;
static uint32_t temp_read_period_ms = 1000;
static uint32_t last_ntp_epoch = 0;

// ---------- Temperature tracking ----------
static float temp_recorded_max = -999.0f;
static float temp_recorded_min = 999.0f;
static float current_temperature = 0.0f;

// ---------- Alarm settings ----------
static int8_t temp_alarm_max = 40;
static int8_t temp_alarm_min = 5;
static uint8_t chart_time_minutes = 10;
static uint8_t sd_save_interval_idx = 2;

// Save intervals array (seconds)
static const uint32_t save_intervals[] = {
  SAVE_1_MIN, SAVE_5_MIN, SAVE_10_MIN, SAVE_30_MIN,
  SAVE_1_HOUR, SAVE_6_HOUR, SAVE_12_HOUR, SAVE_1_DAY, SAVE_1_WEEK
};
static const char *save_interval_names[] = {
  "1 min", "5 min", "10 min", "30 min",
  "1 hora", "6 horas", "12 horas", "1 dia", "1 semana"
};

#define SAVE_INTERVALS_COUNT 9

static const char *day_names[] = {
  "DOMINGO", "LUNES", "MARTES", "MIERCOLES", "JUEVES", "VIERNES", "SABADO"
};

// ---------- Alarm state ----------
static bool alarm_max_active = false;
static bool alarm_min_active = false;
static bool blink_state = false;

static volatile bool time_sync_in_progress = false;

typedef enum {
  WIFI_UI_OFF,
  WIFI_UI_DISCONNECTED,
  WIFI_UI_CONNECTING,
  WIFI_UI_CONNECTED
} wifi_ui_state_t;

static volatile wifi_ui_state_t wifi_ui_state = WIFI_UI_OFF;

// ---------- ADC Battery (según wiki) ----------
static esp_adc_cal_characteristics_t *adc_chars = NULL;
static const adc_channel_t channel = ADC_CHANNEL_6;
static const adc_bits_width_t width = ADC_WIDTH_BIT_12;
static const adc_atten_t atten = ADC_ATTEN_DB_11;
static const adc_unit_t unit = ADC_UNIT_2;
static float last_valid_battery_reading = 0.0f;

// ---------- Locks ----------
static bool lvgl_lock(int timeout_ms) {
  const TickType_t t = (timeout_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
  return xSemaphoreTake(lvgl_mux, t) == pdTRUE;
}

static void lvgl_unlock() {
  xSemaphoreGive(lvgl_mux);
}

static bool i2c_lock(int timeout_ms) {
  const TickType_t t = (timeout_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
  return xSemaphoreTake(i2c_mux, t) == pdTRUE;
}

static void i2c_unlock() {
  xSemaphoreGive(i2c_mux);
}

// ---------- ADC Battery (según wiki de la placa) ----------
static void adc_battery_init(void) {
  // Configure ADC
  adc2_config_channel_atten((adc2_channel_t)channel, atten);
  
  // Characterize ADC
  adc_chars = (esp_adc_cal_characteristics_t *)calloc(1, sizeof(esp_adc_cal_characteristics_t));
  esp_adc_cal_value_t val_type = esp_adc_cal_characterize(unit, atten, width, DEFAULT_VREF, adc_chars);
  
  printf("ADC Calibration type: ");
  if (val_type == ESP_ADC_CAL_VAL_EFUSE_TP) {
    printf("Two Point\n");
  } else if (val_type == ESP_ADC_CAL_VAL_EFUSE_VREF) {
    printf("eFuse Vref\n");
  } else {
    printf("Default\n");
  }
}

static float adc_battery_read_voltage(void) {
  // Si WiFi está activo, ADC2 no funcionará correctamente
  if (WiFi.getMode() != WIFI_OFF) {
    return last_valid_battery_reading;
  }
  
  uint32_t adc_reading = 0;
  int raw = 0;
  
  // Multisampling
  for (int i = 0; i < NO_OF_SAMPLES; i++) {
    esp_err_t err = adc2_get_raw((adc2_channel_t)channel, width, &raw);
    if (err == ESP_OK) {
      adc_reading += raw;
    } else {
      // ADC2 no disponible
      return last_valid_battery_reading;
    }
  }
  adc_reading /= NO_OF_SAMPLES;
  
  // Convert adc_reading to voltage in mV
  uint32_t voltage_mv = esp_adc_cal_raw_to_voltage(adc_reading, adc_chars);
  
  // Aplicar divisor de voltaje

  float voltage = (voltage_mv / 1000.0f) * 3.060f;
  
  // Guardar última lectura válida
  last_valid_battery_reading = voltage;
  
  return voltage;
}

static int battery_voltage_to_percent(float voltage) {
  if (voltage >= BAT_VOLTAGE_MAX) return 100;
  if (voltage <= BAT_VOLTAGE_MIN) return 0;
  return (int)(((voltage - BAT_VOLTAGE_MIN) / (BAT_VOLTAGE_MAX - BAT_VOLTAGE_MIN)) * 100.0f);
}

static uint32_t battery_percent_to_color(int percent) {
  if (percent >= 60) return COLOR_GREEN;
  if (percent >= 30) return 0xFFD166;
  return 0xE63946;
}

static const char *battery_percent_to_icon(int percent) {
  if (percent >= 95) return LV_SYMBOL_BATTERY_FULL;
  if (percent >= 65) return LV_SYMBOL_BATTERY_3;
  if (percent >= 35) return LV_SYMBOL_BATTERY_2;
  if (percent >= 10) return LV_SYMBOL_BATTERY_1;
  return LV_SYMBOL_BATTERY_EMPTY;
}

// ---------- SD Card ----------
static bool sd_card_init(void) {
  esp_vfs_fat_sdmmc_mount_config_t mount_config = {
    .format_if_mount_failed = false,
    .max_files = 5,
    .allocation_unit_size = 16 * 1024
  };

  spi_bus_config_t bus_cfg = {
    .mosi_io_num = SD_PIN_MOSI,
    .miso_io_num = SD_PIN_MISO,
    .sclk_io_num = SD_PIN_CLK,
    .quadwp_io_num = -1,
    .quadhd_io_num = -1,
    .max_transfer_sz = 4000,
  };

  esp_err_t ret = spi_bus_initialize(SD_SPI, &bus_cfg, SDSPI_DEFAULT_DMA);
  if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
    printf("SD: SPI bus init failed\n");
    return false;
  }

  sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
  slot_config.gpio_cs = SD_PIN_CS;
  slot_config.host_id = SD_SPI;

  sdmmc_host_t host = SDSPI_HOST_DEFAULT();
  host.slot = SD_SPI;

  ret = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_config, &mount_config, &sd_card);
  if (ret != ESP_OK) {
    printf("SD: Mount failed (0x%x)\n", ret);
    sd_card = NULL;
    sd_card_mounted = false;
    return false;
  }

  sdmmc_card_print_info(stdout, sd_card);
  printf("SD: Size %.2f GB\n", (float)(sd_card->csd.capacity) / 2048 / 1024);
  sd_card_mounted = true;

  // Create CSV header if file doesn't exist
  struct stat st;
  if (stat(SD_LOG_FILE, &st) != 0) {
    FILE *f = fopen(SD_LOG_FILE, "w");
    if (f) {
      fprintf(f, "timestamp,temperature,temp_max,temp_min,alarm_max,alarm_min\n");
      fclose(f);
      printf("SD: Created log file with header\n");
    }
  }

  return true;
}

static bool sd_card_write_log(float temp, float temp_max, float temp_min) {
  if (!sd_card_mounted || sd_card == NULL) return false;

  esp_err_t err = sdmmc_get_status(sd_card);
  if (err != ESP_OK) {
    printf("SD: Card not available\n");
    return false;
  }

  // Get timestamp from RTC
  CTime tm;
  char timestamp[32];

  if (i2c_lock(200)) {
    PCF85063_getTime(&tm);
    i2c_unlock();
    snprintf(timestamp, sizeof(timestamp), "%04d-%02d-%02d %02d:%02d:%02d",
             tm.nYear, tm.nMonth, tm.nDay, tm.nHour, tm.nMin, tm.nSec);
  } else {
    snprintf(timestamp, sizeof(timestamp), "0000-00-00 00:00:00");
  }

  FILE *f = fopen(SD_LOG_FILE, "a");
  if (f == NULL) {
    printf("SD: Failed to open file for append\n");
    return false;
  }

  fprintf(f, "%s,%.2f,%.2f,%.2f,%d,%d\n",
          timestamp, temp, temp_max, temp_min,
          alarm_max_active ? 1 : 0, alarm_min_active ? 1 : 0);
  fclose(f);

  printf("SD: Logged %.2f°C at %s\n", temp, timestamp);
  return true;
}

static uint32_t sd_get_file_size(void) {
  if (!sd_card_mounted) return 0;

  struct stat st;
  if (stat(SD_LOG_FILE, &st) == 0) {
    return (uint32_t)st.st_size;
  }
  return 0;
}

static bool sd_delete_log(void) {
  if (!sd_card_mounted) return false;

  if (unlink(SD_LOG_FILE) == 0) {
    // Recreate with header
    FILE *f = fopen(SD_LOG_FILE, "w");
    if (f) {
      fprintf(f, "timestamp,temperature,temp_max,temp_min,alarm_max,alarm_min\n");
      fclose(f);
    }
    return true;
  }
  return false;
}

// ---------- LCD init cmds ----------
static const sh8601_lcd_init_cmd_t lcd_init_cmds[] = {
  { 0xFE, (uint8_t[]){ 0x20 }, 1, 0 },
  { 0x26, (uint8_t[]){ 0x0A }, 1, 0 },
  { 0x24, (uint8_t[]){ 0x80 }, 1, 0 },
  { 0xFE, (uint8_t[]){ 0x00 }, 1, 0 },
  { 0x3A, (uint8_t[]){ 0x55 }, 1, 0 },
  { 0xC2, (uint8_t[]){ 0x00 }, 1, 10 },
  { 0x35, (uint8_t[]){ 0x00 }, 0, 0 },
  { 0x51, (uint8_t[]){ 0x00 }, 1, 10 },
  { 0x11, (uint8_t[]){ 0x00 }, 0, 80 },
  { 0x2A, (uint8_t[]){ 0x00, 0x10, 0x01, 0xD1 }, 4, 0 },
  { 0x2B, (uint8_t[]){ 0x00, 0x00, 0x02, 0x57 }, 4, 0 },
  { 0x29, (uint8_t[]){ 0x00 }, 0, 10 },
#if (AMOLED_Rotate == Rotate_90)
  { 0x36, (uint8_t[]){ 0x30 }, 1, 0 },
#endif
  { 0x53, (uint8_t[]){ 0x20 }, 1, 0 },
  { 0x51, (uint8_t[]){ 0xFF }, 1, 0 },
};

// ---------- Styles ----------
static void style_dark_textarea(lv_obj_t *ta) {
  lv_obj_set_style_bg_color(ta, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(ta, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_color(ta, lv_color_hex(0x444444), LV_PART_MAIN);
  lv_obj_set_style_border_width(ta, 1, LV_PART_MAIN);
  lv_obj_set_style_radius(ta, 8, LV_PART_MAIN);
  lv_obj_set_style_text_color(ta, lv_color_white(), LV_PART_MAIN);
  lv_obj_set_style_pad_left(ta, 10, LV_PART_MAIN);
  lv_obj_set_style_pad_right(ta, 10, LV_PART_MAIN);
  lv_obj_set_style_pad_top(ta, 6, LV_PART_MAIN);
  lv_obj_set_style_pad_bottom(ta, 6, LV_PART_MAIN);
}

static void style_flat_button(lv_obj_t *btn) {
  lv_obj_set_style_bg_color(btn, lv_color_hex(COLOR_GRAY_MID), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_bg_grad_color(btn, lv_color_hex(COLOR_GRAY_MID), LV_PART_MAIN);
  lv_obj_set_style_bg_grad_dir(btn, LV_GRAD_DIR_NONE, LV_PART_MAIN);
  lv_obj_set_style_border_width(btn, 0, LV_PART_MAIN);
  lv_obj_set_style_shadow_width(btn, 0, LV_PART_MAIN);
  lv_obj_set_style_radius(btn, 10, LV_PART_MAIN);
  lv_obj_set_style_text_color(btn, lv_color_white(), LV_PART_MAIN);

  lv_obj_set_style_bg_color(btn, lv_color_hex(0x3D3D3D), LV_STATE_PRESSED);
  lv_obj_set_style_bg_grad_color(btn, lv_color_hex(0x3D3D3D), LV_STATE_PRESSED);
  lv_obj_set_style_bg_grad_dir(btn, LV_GRAD_DIR_NONE, LV_STATE_PRESSED);
}

static void style_dark_keyboard(lv_obj_t *kbd) {
  lv_obj_remove_style_all(kbd);

  lv_obj_set_style_bg_color(kbd, lv_color_hex(0x1A1A1A), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(kbd, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_width(kbd, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(kbd, 8, LV_PART_MAIN);
  lv_obj_set_style_pad_row(kbd, 6, LV_PART_MAIN);
  lv_obj_set_style_pad_column(kbd, 6, LV_PART_MAIN);

  lv_obj_set_style_bg_color(kbd, lv_color_hex(0x3A3A3A), LV_PART_ITEMS);
  lv_obj_set_style_bg_opa(kbd, LV_OPA_COVER, LV_PART_ITEMS);
  lv_obj_set_style_bg_grad_dir(kbd, LV_GRAD_DIR_NONE, LV_PART_ITEMS);
  lv_obj_set_style_text_color(kbd, lv_color_hex(0xFFFFFF), LV_PART_ITEMS);
  lv_obj_set_style_border_width(kbd, 0, LV_PART_ITEMS);
  lv_obj_set_style_shadow_width(kbd, 0, LV_PART_ITEMS);
  lv_obj_set_style_radius(kbd, 6, LV_PART_ITEMS);

  lv_obj_set_style_bg_color(kbd, lv_color_hex(COLOR_GREEN), LV_PART_ITEMS | LV_STATE_PRESSED);
  lv_obj_set_style_bg_grad_dir(kbd, LV_GRAD_DIR_NONE, LV_PART_ITEMS | LV_STATE_PRESSED);
  lv_obj_set_style_text_color(kbd, lv_color_hex(0xFFFFFF), LV_PART_ITEMS | LV_STATE_PRESSED);

  lv_obj_set_style_bg_color(kbd, lv_color_hex(0x505050), LV_PART_ITEMS | LV_STATE_CHECKED);
  lv_obj_set_style_bg_grad_dir(kbd, LV_GRAD_DIR_NONE, LV_PART_ITEMS | LV_STATE_CHECKED);
  lv_obj_set_style_text_color(kbd, lv_color_hex(0xFFFFFF), LV_PART_ITEMS | LV_STATE_CHECKED);

  lv_obj_set_style_bg_color(kbd, lv_color_hex(COLOR_GREEN), LV_PART_ITEMS | LV_STATE_CHECKED | LV_STATE_PRESSED);
  lv_obj_set_style_bg_grad_dir(kbd, LV_GRAD_DIR_NONE, LV_PART_ITEMS | LV_STATE_CHECKED | LV_STATE_PRESSED);
  lv_obj_set_style_text_color(kbd, lv_color_hex(0xFFFFFF), LV_PART_ITEMS | LV_STATE_CHECKED | LV_STATE_PRESSED);

  lv_obj_invalidate(kbd);
}

// ---------- TMP117 ----------
static float tmp117_read_temperature(void) {
  if (!i2c_lock(200)) return -999.0f;

  uint8_t data[2];
  uint8_t reg = TMP117_TEMP_REG;

  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (TMP117_ADDR << 1) | I2C_MASTER_WRITE, true);
  i2c_master_write_byte(cmd, reg, true);
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (TMP117_ADDR << 1) | I2C_MASTER_READ, true);
  i2c_master_read(cmd, data, 2, I2C_MASTER_LAST_NACK);
  i2c_master_stop(cmd);
  esp_err_t ret = i2c_master_cmd_begin(TOUCH_HOST, cmd, pdMS_TO_TICKS(100));
  i2c_cmd_link_delete(cmd);

  i2c_unlock();

  if (ret != ESP_OK) return -999.0f;
  int16_t raw = (data[0] << 8) | data[1];
  return raw * TMP117_RESOLUTION;
}

static bool tmp117_init(void) {
  if (!i2c_lock(200)) return false;

  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (TMP117_ADDR << 1) | I2C_MASTER_WRITE, true);
  i2c_master_stop(cmd);
  esp_err_t ret = i2c_master_cmd_begin(TOUCH_HOST, cmd, pdMS_TO_TICKS(100));
  i2c_cmd_link_delete(cmd);

  i2c_unlock();
  return (ret == ESP_OK);
}

// ---------- Brightness ----------
static esp_err_t tx_param_qspi(esp_lcd_panel_io_handle_t io, int lcd_cmd, const void *param, size_t param_size) {
  if (use_qspi) {
    lcd_cmd &= 0xff;
    lcd_cmd <<= 8;
    lcd_cmd |= LCD_OPCODE_WRITE_CMD << 24;
  }
  return esp_lcd_panel_io_tx_param(io, lcd_cmd, param, param_size);
}

static void set_brightness(uint8_t brightness) {
  if (io_handle) tx_param_qspi(io_handle, 0x51, &brightness, 1);
}

// ---------- LVGL display glue ----------
static bool notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io,
                                    esp_lcd_panel_io_event_data_t *edata,
                                    void *user_ctx) {
  lv_disp_drv_t *disp_driver = (lv_disp_drv_t *)user_ctx;
  lv_disp_flush_ready(disp_driver);
  return false;
}

static void lvgl_flush_cb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_map) {
  esp_lcd_panel_handle_t ph = (esp_lcd_panel_handle_t)drv->user_data;
#if (AMOLED_Rotate == Rotate_90)
  const int ox1 = area->x1;
  const int ox2 = area->x2;
  const int oy1 = area->y1 + 16;
  const int oy2 = area->y2 + 16;
#else
  const int ox1 = area->x1 + 16;
  const int ox2 = area->x2 + 16;
  const int oy1 = area->y1;
  const int oy2 = area->y2;
#endif
  esp_lcd_panel_draw_bitmap(ph, ox1, oy1, ox2 + 1, oy2 + 1, color_map);
}

static void lvgl_update_cb(lv_disp_drv_t *drv) {
  esp_lcd_panel_handle_t ph = (esp_lcd_panel_handle_t)drv->user_data;
  switch (drv->rotated) {
    case LV_DISP_ROT_NONE:
      esp_lcd_panel_swap_xy(ph, false);
      esp_lcd_panel_mirror(ph, true, false);
      break;
    case LV_DISP_ROT_90:
      esp_lcd_panel_swap_xy(ph, true);
      esp_lcd_panel_mirror(ph, true, true);
      break;
    case LV_DISP_ROT_180:
      esp_lcd_panel_swap_xy(ph, false);
      esp_lcd_panel_mirror(ph, false, true);
      break;
    case LV_DISP_ROT_270:
      esp_lcd_panel_swap_xy(ph, true);
      esp_lcd_panel_mirror(ph, false, false);
      break;
  }
}

static void lvgl_rounder_cb(struct _lv_disp_drv_t *disp_drv, lv_area_t *area) {
  uint16_t x1 = area->x1, x2 = area->x2, y1 = area->y1, y2 = area->y2;
  area->x1 = (x1 >> 1) << 1;
  area->y1 = (y1 >> 1) << 1;
  area->x2 = ((x2 >> 1) << 1) + 1;
  area->y2 = ((y2 >> 1) << 1) + 1;
}

#if EXAMPLE_USE_TOUCH
static void lvgl_touch_cb(lv_indev_drv_t *drv, lv_indev_data_t *data) {
  esp_lcd_touch_handle_t tp_h = (esp_lcd_touch_handle_t)drv->user_data;
  if (!tp_h) {
    data->state = LV_INDEV_STATE_RELEASED;
    return;
  }

  if (!i2c_lock(30)) {
    data->state = LV_INDEV_STATE_RELEASED;
    return;
  }

  uint16_t tp_x, tp_y;
  uint8_t tp_cnt = 0;
  esp_lcd_touch_read_data(tp_h);
  bool pressed = esp_lcd_touch_get_coordinates(tp_h, &tp_x, &tp_y, NULL, &tp_cnt, 1);

  i2c_unlock();

  if (pressed && tp_cnt > 0) {
    data->point.x = tp_x;
    data->point.y = tp_y;
    data->state = LV_INDEV_STATE_PRESSED;
  } else {
    data->state = LV_INDEV_STATE_RELEASED;
  }
}
#endif

static void lvgl_tick_cb(void *arg) {
  lv_tick_inc(EXAMPLE_LVGL_TICK_PERIOD_MS);
}

static void lvgl_task(void *arg) {
  while (1) {
    if (lvgl_lock(-1)) {
      uint32_t d = lv_timer_handler();
      lvgl_unlock();
      if (d > 500) d = 500;
      if (d < 1) d = 1;
      vTaskDelay(pdMS_TO_TICKS(d));
    }
  }
}

// ---------- NTP -> RTC ----------
static bool ntp_sync_and_set_rtc(uint32_t timeout_ms, uint32_t *out_epoch) {
  configTzTime(TZ_INFO, NTP_SERVER_1, NTP_SERVER_2, NTP_SERVER_3);

  struct tm t;
  if (!getLocalTime(&t, timeout_ms)) return false;

  time_t now = time(nullptr);
  if (out_epoch) *out_epoch = (uint32_t)now;

  CTime ct;
  ct.nYear = t.tm_year + 1900;
  ct.nMonth = t.tm_mon + 1;
  ct.nDay = t.tm_mday;
  ct.nHour = t.tm_hour;
  ct.nMin = t.tm_min;
  ct.nSec = t.tm_sec;
  ct.nWeek = t.tm_wday;

  if (!i2c_lock(500)) return false;
  PCF85063_setTime(ct, 1);
  i2c_unlock();
  return true;
}

static void time_sync_task(void *param) {
  time_sync_in_progress = true;

  if (lvgl_lock(1000)) {
    if (time_sync_status_label) lv_label_set_text(time_sync_status_label, "SINCRONIZANDO...");
    lvgl_unlock();
  }

  if (!wifi_has_credentials()) {
    if (lvgl_lock(1000)) {
      if (time_sync_status_label) lv_label_set_text(time_sync_status_label, "NO HAY WiFi");
      lvgl_unlock();
    }
    time_sync_in_progress = false;
    vTaskDelete(NULL);
  }

  wifi_ui_state = WIFI_UI_CONNECTING;
  wifi_connect_saved();

  uint32_t waited = 0;
  while (!wifi_is_connected() && waited < 15000) {
    vTaskDelay(pdMS_TO_TICKS(200));
    waited += 200;
  }

  bool ok = false;
  uint32_t epoch = 0;

  if (wifi_is_connected()) {
    wifi_ui_state = WIFI_UI_CONNECTED;
    ok = ntp_sync_and_set_rtc(15000, &epoch);
  }

  if (ok && epoch != 0) {
    prefs_ui.putUInt("last_ntp", epoch);
    last_ntp_epoch = epoch;
  }

  wifi_disconnect_off();
  wifi_ui_state = WIFI_UI_OFF;

  if (lvgl_lock(1000)) {
    if (time_sync_status_label) lv_label_set_text(time_sync_status_label, ok ? "HORA OK" : "FALLO NTP");
    lvgl_unlock();
  }

  time_sync_in_progress = false;
  vTaskDelete(NULL);
}

// ---------- Timers ----------
static void temp_timer_cb(lv_timer_t *t) {
  float temp = tmp117_read_temperature();

  if (temp > -900) {
    current_temperature = temp;

    if (temp > temp_recorded_max) temp_recorded_max = temp;
    if (temp < temp_recorded_min) temp_recorded_min = temp;

    alarm_max_active = (temp >= temp_alarm_max);
    alarm_min_active = (temp <= temp_alarm_min);

    if (temp_value_label) lv_label_set_text_fmt(temp_value_label, "%.1f °C", temp);

    if (temp_max_label) {
      lv_label_set_text_fmt(temp_max_label, "%.1f°", temp_recorded_max);
    }
    if (temp_min_label) {
      lv_label_set_text_fmt(temp_min_label, "%.1f°", temp_recorded_min);
    }
  } else {
    if (temp_value_label) lv_label_set_text(temp_value_label, "ERROR");
  }
}

static void chart_timer_cb(lv_timer_t *t) {
  if (!temp_chart || !temp_series) return;

  lv_coord_t chart_value = (lv_coord_t)((current_temperature - TEMP_CHART_MIN) * 100 / (TEMP_CHART_MAX - TEMP_CHART_MIN));
  if (chart_value < 0) chart_value = 0;
  if (chart_value > 100) chart_value = 100;

  lv_chart_set_next_value(temp_chart, temp_series, chart_value);

  if (chart_info_label) {
    lv_label_set_text_fmt(chart_info_label, "Actual: %.1f°C  |  Max: %.1f°C  |  Min: %.1f°C",
                          current_temperature, temp_recorded_max, temp_recorded_min);
  }
}

static void blink_timer_cb(lv_timer_t *t) {
  blink_state = !blink_state;

  if (temp_max_label) {
    if (alarm_max_active) {
      lv_obj_set_style_text_color(temp_max_label,
                                  blink_state ? lv_color_hex(COLOR_NEON_ORANGE) : lv_color_hex(BG_DARK_GRAY), 0);
    } else {
      lv_obj_set_style_text_color(temp_max_label, lv_color_hex(COLOR_NEON_ORANGE), 0);
    }
  }

  if (temp_min_label) {
    if (alarm_min_active) {
      lv_obj_set_style_text_color(temp_min_label,
                                  blink_state ? lv_color_hex(COLOR_NEON_CYAN) : lv_color_hex(BG_DARK_GRAY), 0);
    } else {
      lv_obj_set_style_text_color(temp_min_label, lv_color_hex(COLOR_NEON_CYAN), 0);
    }
  }
}

static void sd_save_timer_cb(lv_timer_t *t) {
  if (sd_card_mounted) {
    sd_card_write_log(current_temperature, temp_recorded_max, temp_recorded_min);
  }
}

static void clock_timer_cb(lv_timer_t *t) {
  if (!time_value_label) return;

  CTime tm;
  bool vl = true;

  if (i2c_lock(200)) {
    vl = PCF85063_getTime(&tm);
    i2c_unlock();
  }

  // Hora
  lv_label_set_text_fmt(time_value_label, "%02d:%02d:%02d%s",
                        tm.nHour, tm.nMin, tm.nSec,
                        vl ? " !" : "");

  // Fecha
  if (date_value_label) {
    int week_idx = tm.nWeek;
    if (week_idx < 0 || week_idx > 6) week_idx = 0;

    lv_label_set_text_fmt(date_value_label, "%s   %d - %d - %d",
                          day_names[week_idx], tm.nDay, tm.nMonth, tm.nYear);
  }
}

static void battery_timer_cb(lv_timer_t *t) {
  float voltage = adc_battery_read_voltage();
  int percent = battery_voltage_to_percent(voltage);
  uint32_t color = battery_percent_to_color(percent);
  const char *icon = battery_percent_to_icon(percent);

  if (battery_icon_label) {
    lv_label_set_text(battery_icon_label, icon);
    lv_obj_set_style_text_color(battery_icon_label, lv_color_hex(color), 0);
  }
  if (battery_percent_label) {
    lv_label_set_text_fmt(battery_percent_label, "%d%%", percent);
    lv_obj_set_style_text_color(battery_percent_label, lv_color_hex(color), 0);
  }
  if (battery_voltage_label) {
    lv_label_set_text_fmt(battery_voltage_label, "%.2fV", voltage);
  }

  // Update SD status
  if (sd_status_label) {
    if (sd_card_mounted) {
      uint32_t size_kb = sd_get_file_size() / 1024;
      lv_label_set_text_fmt(sd_status_label, LV_SYMBOL_SD_CARD "  %dKB", size_kb);
      lv_obj_set_style_text_color(sd_status_label, lv_color_hex(COLOR_PINK), 0);
    } else {
      lv_label_set_text(sd_status_label, LV_SYMBOL_SD_CARD "  --");
      lv_obj_set_style_text_color(sd_status_label, lv_color_hex(0x666666), 0);
    }
  }
}

static void wifi_status_timer_cb(lv_timer_t *t) {
  wifi_ui_state_t st;
  if (WiFi.getMode() == WIFI_OFF) st = WIFI_UI_OFF;
  else if (wifi_is_connected()) st = WIFI_UI_CONNECTED;
  else {
    st = wifi_ui_state;
    if (st != WIFI_UI_CONNECTING) st = WIFI_UI_DISCONNECTED;
  }

  uint32_t icon_color = 0x666666;
  const char *txt = "OFF";
  if (st == WIFI_UI_CONNECTING) {
    icon_color = 0xFFD166;
    txt = "...";
  } else if (st == WIFI_UI_CONNECTED) {
    icon_color = COLOR_GREEN;
    txt = "OK";
  } else if (st == WIFI_UI_DISCONNECTED) {
    icon_color = 0x999999;
    txt = "X";
  }

  if (wifi_icon_label) lv_obj_set_style_text_color(wifi_icon_label, lv_color_hex(icon_color), 0);
  if (wifi_state_label) lv_label_set_text(wifi_state_label, txt);

  if (ntp_state_label) {
    lv_label_set_text(ntp_state_label, (last_ntp_epoch == 0) ? "NTP:-" : "NTP:OK");
  }

  if (wifi_screen_status_label) {
    lv_obj_set_style_text_font(wifi_screen_status_label, &lv_font_montserrat_20, 0);
    if (wifi_is_connected()) {
      String s = "Conectado: " + wifi_ssid() + "  IP: " + wifi_ip_string();
      lv_label_set_text(wifi_screen_status_label, s.c_str());
    } else if (WiFi.getMode() == WIFI_OFF) {
      lv_label_set_text(wifi_screen_status_label, "WiFi APAGADO");
    } else {
      lv_label_set_text(wifi_screen_status_label, "NO CONECTADO");
    }
  }
}

// ---------- WiFi screen helpers ----------
static void wifi_list_item_event_cb(lv_event_t *e) {
  lv_obj_t *btn = (lv_obj_t *)lv_event_get_target(e);
  const char *txt = lv_list_get_btn_text(wifi_list, btn);
  if (!txt) return;

  String s(txt);
  int p = s.indexOf("  (");
  if (p > 0) s = s.substring(0, p);

  lv_textarea_set_text(ta_ssid, s.c_str());
}

static void wifi_scan_poll_cb(lv_timer_t *t) {
  int n = wifi_scan_complete();
  if (n == -1) return;

  if (n < 0) {
    if (wifi_screen_status_label) lv_label_set_text(wifi_screen_status_label, "SCAN FALLO");
  } else {
    lv_obj_clean(wifi_list);

    for (int i = 0; i < n && i < 25; i++) {
      String ssid = wifi_scan_ssid(i);
      int rssi = wifi_scan_rssi(i);
      wifi_auth_mode_t auth = wifi_scan_auth(i);

      if (ssid.length() == 0) ssid = "<OCULTA>";
      String line = ssid + "  (" + String(rssi) + " dBm)";

      const char *icon = (auth == WIFI_AUTH_OPEN) ? LV_SYMBOL_OK : LV_SYMBOL_KEYBOARD;
      lv_obj_t *b = lv_list_add_btn(wifi_list, icon, line.c_str());
      lv_obj_add_event_cb(b, wifi_list_item_event_cb, LV_EVENT_CLICKED, NULL);
    }

    wifi_scan_delete();
    if (wifi_screen_status_label) lv_label_set_text(wifi_screen_status_label, "SCAN OK");
  }

  if (wifi_scan_poll_timer) {
    lv_timer_del(wifi_scan_poll_timer);
    wifi_scan_poll_timer = NULL;
  }
}

static void wifi_btn_scan_event_cb(lv_event_t *e) {
  if (wifi_screen_status_label) lv_label_set_text(wifi_screen_status_label, "BUSCANDO...");
  wifi_scan_start_async(true);

  if (wifi_scan_poll_timer) lv_timer_del(wifi_scan_poll_timer);
  wifi_scan_poll_timer = lv_timer_create(wifi_scan_poll_cb, 250, NULL);
}

static void ta_focus_cb(lv_event_t *e) {
  lv_obj_t *ta = (lv_obj_t *)lv_event_get_target(e);
  if (kb) lv_keyboard_set_textarea(kb, ta);
}

static void wifi_btn_connect_event_cb(lv_event_t *e) {
  String ssid = lv_textarea_get_text(ta_ssid);
  String pass = lv_textarea_get_text(ta_pass);

  if (ssid.length() == 0) {
    if (wifi_screen_status_label) lv_label_set_text(wifi_screen_status_label, "SSID VACIO");
    return;
  }

  wifi_save_credentials(ssid, pass);
  wifi_ui_state = WIFI_UI_CONNECTING;
  wifi_connect(ssid, pass);

  if (wifi_screen_status_label) lv_label_set_text(wifi_screen_status_label, "CONECTANDO...");
}

static void wifi_btn_off_event_cb(lv_event_t *e) {
  wifi_disconnect_off();
  wifi_ui_state = WIFI_UI_OFF;
  if (wifi_screen_status_label) lv_label_set_text(wifi_screen_status_label, "WiFi APAGADO");
}

static void wifi_btn_back_event_cb(lv_event_t *e) {
  if (!wifi_is_connected()) {
    wifi_disconnect_off();
    wifi_ui_state = WIFI_UI_OFF;
  }
  lv_scr_load_anim(screen_main, LV_SCR_LOAD_ANIM_MOVE_RIGHT, 300, 0, false);
}

// ---------- Navigation ----------
static void wifi_icon_main_event_cb(lv_event_t *e) {
  lv_scr_load_anim(screen_wifi, LV_SCR_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

static void btn_settings_event_cb(lv_event_t *e) {
  lv_scr_load_anim(screen_settings, LV_SCR_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

static void btn_back_event_cb(lv_event_t *e) {
  lv_scr_load_anim(screen_main, LV_SCR_LOAD_ANIM_MOVE_RIGHT, 300, 0, false);
}

static void btn_sync_time_event_cb(lv_event_t *e) {
  if (time_sync_in_progress) return;
  xTaskCreate(time_sync_task, "time_sync", 4096, NULL, 3, NULL);
}

static void temp_label_click_event_cb(lv_event_t *e) {
  lv_scr_load_anim(screen_chart, LV_SCR_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

static void chart_back_event_cb(lv_event_t *e) {
  lv_scr_load_anim(screen_main, LV_SCR_LOAD_ANIM_MOVE_RIGHT, 300, 0, false);
}

static void chart_reset_event_cb(lv_event_t *e) {
  temp_recorded_max = current_temperature;
  temp_recorded_min = current_temperature;

  if (temp_chart && temp_series) {
    lv_chart_set_all_value(temp_chart, temp_series, LV_CHART_POINT_NONE);
  }
}

static void sd_clear_event_cb(lv_event_t *e) {
  if (sd_delete_log()) {
    if (chart_info_label) lv_label_set_text(chart_info_label, "SD: LOG BORRADO");
  }
}

// ---------- Screens ----------
static void create_main_screen() {
  screen_main = lv_obj_create(NULL);
  lv_obj_set_style_bg_color(screen_main, lv_color_hex(BG_DARK_GRAY), 0);

// Margen uniforme para todas las esquinas
#define CORNER_MARGIN 20

  // ===== ESQUINA SUPERIOR IZQUIERDA: WiFi =====
  wifi_btn_main = lv_btn_create(screen_main);
  lv_obj_set_size(wifi_btn_main, 130, 50);
  lv_obj_align(wifi_btn_main, LV_ALIGN_TOP_LEFT, CORNER_MARGIN, CORNER_MARGIN);
  lv_obj_set_style_bg_opa(wifi_btn_main, LV_OPA_0, 0);
  lv_obj_set_style_shadow_width(wifi_btn_main, 0, 0);
  lv_obj_add_event_cb(wifi_btn_main, wifi_icon_main_event_cb, LV_EVENT_CLICKED, NULL);

  wifi_icon_label = lv_label_create(wifi_btn_main);
  lv_label_set_text(wifi_icon_label, LV_SYMBOL_WIFI);
  lv_obj_set_style_text_font(wifi_icon_label, &lv_font_montserrat_26, 0);
  lv_obj_align(wifi_icon_label, LV_ALIGN_LEFT_MID, 0, 0);

  wifi_state_label = lv_label_create(wifi_btn_main);
  lv_label_set_text(wifi_state_label, "OFF");
  lv_obj_set_style_text_color(wifi_state_label, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(wifi_state_label, &lv_font_montserrat_26, 0);
  lv_obj_align(wifi_state_label, LV_ALIGN_LEFT_MID, 40, 0);

  // ===== ESQUINA SUPERIOR DERECHA: Batería =====
  lv_obj_t *battery_container = lv_obj_create(screen_main);
  lv_obj_set_size(battery_container, 150, 50);
  lv_obj_align(battery_container, LV_ALIGN_TOP_RIGHT, -CORNER_MARGIN, CORNER_MARGIN);
  lv_obj_set_style_bg_opa(battery_container, LV_OPA_0, 0);
  lv_obj_set_style_border_width(battery_container, 0, 0);
  lv_obj_set_style_pad_all(battery_container, 0, 0);
  lv_obj_clear_flag(battery_container, LV_OBJ_FLAG_SCROLLABLE);

  battery_icon_label = lv_label_create(battery_container);
  lv_label_set_text(battery_icon_label, LV_SYMBOL_BATTERY_FULL);
  lv_obj_set_style_text_font(battery_icon_label, &lv_font_montserrat_26, 0);
  lv_obj_set_style_text_color(battery_icon_label, lv_color_hex(COLOR_GREEN), 0);
  lv_obj_align(battery_icon_label, LV_ALIGN_RIGHT_MID, 0, 0);

  battery_percent_label = lv_label_create(battery_container);
  lv_label_set_text(battery_percent_label, "--%");
  lv_obj_set_style_text_font(battery_percent_label, &lv_font_montserrat_26, 0);
  lv_obj_set_style_text_color(battery_percent_label, lv_color_hex(COLOR_GREEN), 0);
  lv_obj_align(battery_percent_label, LV_ALIGN_RIGHT_MID, -45, 0);

  // Voltaje debajo del contenedor de batería
  battery_voltage_label = lv_label_create(screen_main);
  lv_label_set_text(battery_voltage_label, "-.--V");
  lv_obj_set_style_text_font(battery_voltage_label, &lv_font_montserrat_22, 0);
  lv_obj_set_style_text_color(battery_voltage_label, lv_color_hex(0x888888), 0);
  lv_obj_align(battery_voltage_label, LV_ALIGN_TOP_RIGHT, -CORNER_MARGIN, CORNER_MARGIN + 55);

  // ===== ESQUINA INFERIOR IZQUIERDA: NTP =====
  ntp_state_label = lv_label_create(screen_main);
  lv_label_set_text(ntp_state_label, "NTP: -");
  lv_obj_set_style_text_color(ntp_state_label, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(ntp_state_label, &lv_font_montserrat_26, 0);
  lv_obj_align(ntp_state_label, LV_ALIGN_BOTTOM_LEFT, CORNER_MARGIN, -CORNER_MARGIN);

  // ===== ESQUINA INFERIOR DERECHA: SD =====
  sd_status_label = lv_label_create(screen_main);
  lv_label_set_text(sd_status_label, LV_SYMBOL_SD_CARD "  --");
  lv_obj_set_style_text_color(sd_status_label, lv_color_hex(0x666666), 0);
  lv_obj_set_style_text_font(sd_status_label, &lv_font_montserrat_26, 0);
  lv_obj_align(sd_status_label, LV_ALIGN_BOTTOM_RIGHT, -CORNER_MARGIN, -CORNER_MARGIN);

    // ===== CENTRO: Fecha =====
  date_value_label = lv_label_create(screen_main);
  lv_label_set_text(date_value_label, "---  ----------");
  lv_obj_set_style_text_color(date_value_label, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(date_value_label, &lv_font_montserrat_26, 0);
  lv_obj_align(date_value_label, LV_ALIGN_TOP_MID, 0, 80);

  // ===== CENTRO: Hora =====
  time_value_label = lv_label_create(screen_main);
  lv_label_set_text(time_value_label, "--:--:--");
  lv_obj_set_style_text_color(time_value_label, lv_color_hex(0xE6E6E6), 0);
  lv_obj_set_style_text_font(time_value_label, &lv_font_montserrat_34, 0);
  lv_obj_align(time_value_label, LV_ALIGN_TOP_MID, 0, 110);

  // ===== CENTRO: Contenedor temperatura (clickable) =====
  lv_obj_t *temp_container = lv_obj_create(screen_main);
  lv_obj_set_size(temp_container, EXAMPLE_LCD_H_RES - 40, 110);
  lv_obj_align(temp_container, LV_ALIGN_CENTER, 0, 20);
  lv_obj_set_style_bg_opa(temp_container, LV_OPA_0, 0);
  lv_obj_set_style_border_width(temp_container, 0, 0);
  lv_obj_set_style_pad_all(temp_container, 0, 0);
  lv_obj_clear_flag(temp_container, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(temp_container, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(temp_container, temp_label_click_event_cb, LV_EVENT_CLICKED, NULL);

  // Min temperature (left)
  temp_min_label = lv_label_create(temp_container);
  lv_label_set_text(temp_min_label, "--.-°");
  lv_obj_set_style_text_font(temp_min_label, &lv_font_montserrat_46, 0);
  lv_obj_set_style_text_color(temp_min_label, lv_color_hex(COLOR_NEON_CYAN), 0);
  lv_obj_align(temp_min_label, LV_ALIGN_LEFT_MID, 0, 0);

  // Main temperature (center)
  temp_value_label = lv_label_create(temp_container);
  lv_label_set_text(temp_value_label, "-- °C");
  lv_obj_set_style_text_color(temp_value_label, lv_color_white(), 0);
  lv_obj_set_style_text_font(temp_value_label, &lv_font_montserrat_48, 0);
  lv_obj_align(temp_value_label, LV_ALIGN_CENTER, 0, 0);

  // Max temperature (right)
  temp_max_label = lv_label_create(temp_container);
  lv_label_set_text(temp_max_label, "--.-°");
  lv_obj_set_style_text_font(temp_max_label, &lv_font_montserrat_46, 0);
  lv_obj_set_style_text_color(temp_max_label, lv_color_hex(COLOR_NEON_ORANGE), 0);
  lv_obj_align(temp_max_label, LV_ALIGN_RIGHT_MID, 0, 0);

  // ===== CENTRO INFERIOR: Botón ajustes =====
  lv_obj_t *btn_settings = lv_btn_create(screen_main);
  lv_obj_set_size(btn_settings, 140, 45);
  lv_obj_align(btn_settings, LV_ALIGN_BOTTOM_MID, 0, -10);
  style_flat_button(btn_settings);
  lv_obj_set_style_text_font(btn_settings, &lv_font_montserrat_20, 0);
  lv_obj_add_event_cb(btn_settings, btn_settings_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *btn_label = lv_label_create(btn_settings);
  lv_label_set_text(btn_label, LV_SYMBOL_SETTINGS " AJUSTES");
  lv_obj_center(btn_label);

  // ===== Timers =====
  temp_timer = lv_timer_create(temp_timer_cb, temp_read_period_ms, NULL);
  lv_timer_create(clock_timer_cb, 1000, NULL);
  lv_timer_create(wifi_status_timer_cb, 500, NULL);
  lv_timer_create(battery_timer_cb, 2000, NULL);
  blink_timer = lv_timer_create(blink_timer_cb, 500, NULL);

  // SD save timer
  uint32_t save_interval_ms = save_intervals[sd_save_interval_idx] * 1000;
  sd_save_timer = lv_timer_create(sd_save_timer_cb, save_interval_ms, NULL);
}

// ---------- Slider callbacks ----------
static void brightness_slider_event_cb(lv_event_t *e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_t *slider = lv_event_get_target(e);
  int32_t value = lv_slider_get_value(slider);

  if (code == LV_EVENT_VALUE_CHANGED) {
    brightness_value = (uint8_t)value;
    if (brightness_value_label) lv_label_set_text_fmt(brightness_value_label, "%d", (int)value);
    set_brightness(brightness_value);
  } else if (code == LV_EVENT_RELEASED) {
    prefs_ui.putUChar("bright", brightness_value);
  }
}

static void temp_period_slider_event_cb(lv_event_t *e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_t *slider = lv_event_get_target(e);
  int32_t seconds = lv_slider_get_value(slider);

  if (code == LV_EVENT_VALUE_CHANGED) {
    temp_read_period_ms = (uint32_t)seconds * 1000;
    if (temp_period_value_label) lv_label_set_text_fmt(temp_period_value_label, "%ds", (int)seconds);
    if (temp_timer) lv_timer_set_period(temp_timer, temp_read_period_ms);
  } else if (code == LV_EVENT_RELEASED) {
    prefs_ui.putUChar("tsec", (uint8_t)seconds);
  }
}

static void temp_alarm_max_slider_event_cb(lv_event_t *e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_t *slider = lv_event_get_target(e);
  int32_t value = lv_slider_get_value(slider);

  if (code == LV_EVENT_VALUE_CHANGED) {
    temp_alarm_max = (int8_t)value;
    if (temp_alarm_max_value_label) lv_label_set_text_fmt(temp_alarm_max_value_label, "%d°C", (int)value);
  } else if (code == LV_EVENT_RELEASED) {
    prefs_ui.putChar("almax", temp_alarm_max);
  }
}

static void temp_alarm_min_slider_event_cb(lv_event_t *e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_t *slider = lv_event_get_target(e);
  int32_t value = lv_slider_get_value(slider);

  if (code == LV_EVENT_VALUE_CHANGED) {
    temp_alarm_min = (int8_t)value;
    if (temp_alarm_min_value_label) lv_label_set_text_fmt(temp_alarm_min_value_label, "%d°C", (int)value);
  } else if (code == LV_EVENT_RELEASED) {
    prefs_ui.putChar("almin", temp_alarm_min);
  }
}

static void chart_time_slider_event_cb(lv_event_t *e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_t *slider = lv_event_get_target(e);
  int32_t value = lv_slider_get_value(slider);

  if (code == LV_EVENT_VALUE_CHANGED) {
    chart_time_minutes = (uint8_t)value;
    if (chart_time_value_label) lv_label_set_text_fmt(chart_time_value_label, "%dmin", (int)value);

    if (temp_chart) {
      uint16_t points = chart_time_minutes * 6;
      lv_chart_set_point_count(temp_chart, points);
    }
  } else if (code == LV_EVENT_RELEASED) {
    prefs_ui.putUChar("chtime", chart_time_minutes);
  }
}

static void sd_save_slider_event_cb(lv_event_t *e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_t *slider = lv_event_get_target(e);
  int32_t value = lv_slider_get_value(slider);

  if (code == LV_EVENT_VALUE_CHANGED) {
    sd_save_interval_idx = (uint8_t)value;
    if (sd_save_value_label) lv_label_set_text(sd_save_value_label, save_interval_names[sd_save_interval_idx]);

    if (sd_save_timer) {
      uint32_t save_interval_ms = save_intervals[sd_save_interval_idx] * 1000;
      lv_timer_set_period(sd_save_timer, save_interval_ms);
    }
  } else if (code == LV_EVENT_RELEASED) {
    prefs_ui.putUChar("sdsave", sd_save_interval_idx);
  }
}

static void create_settings_screen() {
  screen_settings = lv_obj_create(NULL);
  lv_obj_set_style_bg_color(screen_settings, lv_color_hex(BG_DARK_GRAY), 0);
  lv_obj_set_scroll_dir(screen_settings, LV_DIR_VER);

  lv_obj_t *title = lv_label_create(screen_settings);
  lv_label_set_text(title, LV_SYMBOL_SETTINGS " AJUSTES");
  lv_obj_set_style_text_color(title, lv_color_hex(0xF2F2F2), 0);
  lv_obj_set_style_text_font(title, &lv_font_montserrat_22, 0);
  lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 10);

  int y_pos = 45;
  int slider_height = 14;
  int row_height = 55;
  int slider_width = EXAMPLE_LCD_H_RES - 40;

  // ===== BRILLO =====
  lv_obj_t *brightness_label = lv_label_create(screen_settings);
  lv_label_set_text(brightness_label, "BRILLO");
  lv_obj_set_style_text_color(brightness_label, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(brightness_label, &lv_font_montserrat_14, 0);
  lv_obj_align(brightness_label, LV_ALIGN_TOP_LEFT, 20, y_pos);

  brightness_value_label = lv_label_create(screen_settings);
  lv_label_set_text_fmt(brightness_value_label, "%d", (int)brightness_value);
  lv_obj_set_style_text_color(brightness_value_label, lv_color_white(), 0);
  lv_obj_set_style_text_font(brightness_value_label, &lv_font_montserrat_14, 0);
  lv_obj_align(brightness_value_label, LV_ALIGN_TOP_RIGHT, -20, y_pos);

  lv_obj_t *slider = lv_slider_create(screen_settings);
  lv_obj_set_width(slider, slider_width);
  lv_obj_set_height(slider, slider_height);
  lv_obj_align(slider, LV_ALIGN_TOP_MID, 0, y_pos + 20);
  lv_slider_set_range(slider, 10, 255);
  lv_slider_set_value(slider, brightness_value, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(slider, lv_color_hex(COLOR_GRAY_MID), LV_PART_MAIN);
  lv_obj_set_style_bg_color(slider, lv_color_hex(COLOR_GREEN), LV_PART_INDICATOR);
  lv_obj_set_style_bg_color(slider, lv_color_hex(0xE6E6E6), LV_PART_KNOB);
  lv_obj_add_event_cb(slider, brightness_slider_event_cb, LV_EVENT_ALL, NULL);

  y_pos += row_height;

  // ===== LECTURA TEMP =====
  lv_obj_t *period_label = lv_label_create(screen_settings);
  lv_label_set_text(period_label, "LECTURA");
  lv_obj_set_style_text_color(period_label, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(period_label, &lv_font_montserrat_14, 0);
  lv_obj_align(period_label, LV_ALIGN_TOP_LEFT, 20, y_pos);

  temp_period_value_label = lv_label_create(screen_settings);
  lv_label_set_text_fmt(temp_period_value_label, "%ds", (int)(temp_read_period_ms / 1000));
  lv_obj_set_style_text_color(temp_period_value_label, lv_color_white(), 0);
  lv_obj_set_style_text_font(temp_period_value_label, &lv_font_montserrat_14, 0);
  lv_obj_align(temp_period_value_label, LV_ALIGN_TOP_RIGHT, -20, y_pos);

  lv_obj_t *period_slider = lv_slider_create(screen_settings);
  lv_obj_set_width(period_slider, slider_width);
  lv_obj_set_height(period_slider, slider_height);
  lv_obj_align(period_slider, LV_ALIGN_TOP_MID, 0, y_pos + 20);
  lv_slider_set_range(period_slider, 1, 60);
  lv_slider_set_value(period_slider, (int)(temp_read_period_ms / 1000), LV_ANIM_OFF);
  lv_obj_set_style_bg_color(period_slider, lv_color_hex(COLOR_GRAY_MID), LV_PART_MAIN);
  lv_obj_set_style_bg_color(period_slider, lv_color_hex(COLOR_BLUE), LV_PART_INDICATOR);
  lv_obj_set_style_bg_color(period_slider, lv_color_hex(0xE6E6E6), LV_PART_KNOB);
  lv_obj_add_event_cb(period_slider, temp_period_slider_event_cb, LV_EVENT_ALL, NULL);

  y_pos += row_height;

  // ===== ALARMA MAX =====
  lv_obj_t *alarm_max_label = lv_label_create(screen_settings);
  lv_label_set_text(alarm_max_label, "ALARMA MAX");
  lv_obj_set_style_text_color(alarm_max_label, lv_color_hex(COLOR_NEON_ORANGE), 0);
  lv_obj_set_style_text_font(alarm_max_label, &lv_font_montserrat_14, 0);
  lv_obj_align(alarm_max_label, LV_ALIGN_TOP_LEFT, 20, y_pos);

  temp_alarm_max_value_label = lv_label_create(screen_settings);
  lv_label_set_text_fmt(temp_alarm_max_value_label, "%d°C", (int)temp_alarm_max);
  lv_obj_set_style_text_color(temp_alarm_max_value_label, lv_color_hex(COLOR_NEON_ORANGE), 0);
  lv_obj_set_style_text_font(temp_alarm_max_value_label, &lv_font_montserrat_14, 0);
  lv_obj_align(temp_alarm_max_value_label, LV_ALIGN_TOP_RIGHT, -20, y_pos);

  lv_obj_t *alarm_max_slider = lv_slider_create(screen_settings);
  lv_obj_set_width(alarm_max_slider, slider_width);
  lv_obj_set_height(alarm_max_slider, slider_height);
  lv_obj_align(alarm_max_slider, LV_ALIGN_TOP_MID, 0, y_pos + 20);
  lv_slider_set_range(alarm_max_slider, 0, 60);
  lv_slider_set_value(alarm_max_slider, temp_alarm_max, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(alarm_max_slider, lv_color_hex(COLOR_GRAY_MID), LV_PART_MAIN);
  lv_obj_set_style_bg_color(alarm_max_slider, lv_color_hex(COLOR_NEON_ORANGE), LV_PART_INDICATOR);
  lv_obj_set_style_bg_color(alarm_max_slider, lv_color_hex(0xE6E6E6), LV_PART_KNOB);
  lv_obj_add_event_cb(alarm_max_slider, temp_alarm_max_slider_event_cb, LV_EVENT_ALL, NULL);

  y_pos += row_height;

  // ===== ALARMA MIN =====
  lv_obj_t *alarm_min_label = lv_label_create(screen_settings);
  lv_label_set_text(alarm_min_label, "ALARMA MIN");
  lv_obj_set_style_text_color(alarm_min_label, lv_color_hex(COLOR_NEON_CYAN), 0);
  lv_obj_set_style_text_font(alarm_min_label, &lv_font_montserrat_14, 0);
  lv_obj_align(alarm_min_label, LV_ALIGN_TOP_LEFT, 20, y_pos);

  temp_alarm_min_value_label = lv_label_create(screen_settings);
  lv_label_set_text_fmt(temp_alarm_min_value_label, "%d°C", (int)temp_alarm_min);
  lv_obj_set_style_text_color(temp_alarm_min_value_label, lv_color_hex(COLOR_NEON_CYAN), 0);
  lv_obj_set_style_text_font(temp_alarm_min_value_label, &lv_font_montserrat_14, 0);
  lv_obj_align(temp_alarm_min_value_label, LV_ALIGN_TOP_RIGHT, -20, y_pos);

  lv_obj_t *alarm_min_slider = lv_slider_create(screen_settings);
  lv_obj_set_width(alarm_min_slider, slider_width);
  lv_obj_set_height(alarm_min_slider, slider_height);
  lv_obj_align(alarm_min_slider, LV_ALIGN_TOP_MID, 0, y_pos + 20);
  lv_slider_set_range(alarm_min_slider, -20, 30);
  lv_slider_set_value(alarm_min_slider, temp_alarm_min, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(alarm_min_slider, lv_color_hex(COLOR_GRAY_MID), LV_PART_MAIN);
  lv_obj_set_style_bg_color(alarm_min_slider, lv_color_hex(COLOR_NEON_CYAN), LV_PART_INDICATOR);
  lv_obj_set_style_bg_color(alarm_min_slider, lv_color_hex(0xE6E6E6), LV_PART_KNOB);
  lv_obj_add_event_cb(alarm_min_slider, temp_alarm_min_slider_event_cb, LV_EVENT_ALL, NULL);

  y_pos += row_height;

    // ===== TIEMPO GRAFICA =====
  lv_obj_t *chart_time_label = lv_label_create(screen_settings);
  lv_label_set_text(chart_time_label, "GRAFICA");
  lv_obj_set_style_text_color(chart_time_label, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(chart_time_label, &lv_font_montserrat_14, 0);
  lv_obj_align(chart_time_label, LV_ALIGN_TOP_LEFT, 20, y_pos);

  chart_time_value_label = lv_label_create(screen_settings);
  lv_label_set_text_fmt(chart_time_value_label, "%dmin", (int)chart_time_minutes);
  lv_obj_set_style_text_color(chart_time_value_label, lv_color_white(), 0);
  lv_obj_set_style_text_font(chart_time_value_label, &lv_font_montserrat_14, 0);
  lv_obj_align(chart_time_value_label, LV_ALIGN_TOP_RIGHT, -20, y_pos);

  lv_obj_t *chart_time_slider = lv_slider_create(screen_settings);
  lv_obj_set_width(chart_time_slider, slider_width);
  lv_obj_set_height(chart_time_slider, slider_height);
  lv_obj_align(chart_time_slider, LV_ALIGN_TOP_MID, 0, y_pos + 20);
  lv_slider_set_range(chart_time_slider, 5, 60);
  lv_slider_set_value(chart_time_slider, chart_time_minutes, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(chart_time_slider, lv_color_hex(COLOR_GRAY_MID), LV_PART_MAIN);
  lv_obj_set_style_bg_color(chart_time_slider, lv_color_hex(COLOR_PURPLE), LV_PART_INDICATOR);
  lv_obj_set_style_bg_color(chart_time_slider, lv_color_hex(0xE6E6E6), LV_PART_KNOB);
  lv_obj_add_event_cb(chart_time_slider, chart_time_slider_event_cb, LV_EVENT_ALL, NULL);

  y_pos += row_height;

  // ===== GUARDADO SD =====
  lv_obj_t *sd_save_label = lv_label_create(screen_settings);
  lv_label_set_text(sd_save_label, "GUARDAR SD");
  lv_obj_set_style_text_color(sd_save_label, lv_color_hex(COLOR_PINK), 0);
  lv_obj_set_style_text_font(sd_save_label, &lv_font_montserrat_14, 0);
  lv_obj_align(sd_save_label, LV_ALIGN_TOP_LEFT, 20, y_pos);

  sd_save_value_label = lv_label_create(screen_settings);
  lv_label_set_text(sd_save_value_label, save_interval_names[sd_save_interval_idx]);
  lv_obj_set_style_text_color(sd_save_value_label, lv_color_hex(COLOR_PINK), 0);
  lv_obj_set_style_text_font(sd_save_value_label, &lv_font_montserrat_14, 0);
  lv_obj_align(sd_save_value_label, LV_ALIGN_TOP_RIGHT, -20, y_pos);

  lv_obj_t *sd_save_slider = lv_slider_create(screen_settings);
  lv_obj_set_width(sd_save_slider, slider_width);
  lv_obj_set_height(sd_save_slider, slider_height);
  lv_obj_align(sd_save_slider, LV_ALIGN_TOP_MID, 0, y_pos + 20);
  lv_slider_set_range(sd_save_slider, 0, SAVE_INTERVALS_COUNT - 1);
  lv_slider_set_value(sd_save_slider, sd_save_interval_idx, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(sd_save_slider, lv_color_hex(COLOR_GRAY_MID), LV_PART_MAIN);
  lv_obj_set_style_bg_color(sd_save_slider, lv_color_hex(COLOR_PINK), LV_PART_INDICATOR);
  lv_obj_set_style_bg_color(sd_save_slider, lv_color_hex(0xE6E6E6), LV_PART_KNOB);
  lv_obj_add_event_cb(sd_save_slider, sd_save_slider_event_cb, LV_EVENT_ALL, NULL);

  y_pos += row_height;

  // ===== STATUS =====
  time_sync_status_label = lv_label_create(screen_settings);
  lv_label_set_text(time_sync_status_label, "");
  lv_obj_set_style_text_color(time_sync_status_label, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(time_sync_status_label, &lv_font_montserrat_14, 0);
  lv_obj_align(time_sync_status_label, LV_ALIGN_TOP_MID, 0, y_pos);

  // ===== BOTONES =====
  lv_obj_t *btn_back = lv_btn_create(screen_settings);
  lv_obj_set_size(btn_back, 120, 40);
  lv_obj_align(btn_back, LV_ALIGN_BOTTOM_LEFT, 15, -12);
  style_flat_button(btn_back);
  lv_obj_set_style_text_font(btn_back, &lv_font_montserrat_16, 0);
  lv_obj_add_event_cb(btn_back, btn_back_event_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lb_back = lv_label_create(btn_back);
  lv_label_set_text(lb_back, LV_SYMBOL_LEFT " VOLVER");
  lv_obj_center(lb_back);

  lv_obj_t *btn_sync = lv_btn_create(screen_settings);
  lv_obj_set_size(btn_sync, 150, 40);
  lv_obj_align(btn_sync, LV_ALIGN_BOTTOM_RIGHT, -15, -12);
  style_flat_button(btn_sync);
  lv_obj_set_style_text_font(btn_sync, &lv_font_montserrat_16, 0);
  lv_obj_add_event_cb(btn_sync, btn_sync_time_event_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lb_sync = lv_label_create(btn_sync);
  lv_label_set_text(lb_sync, LV_SYMBOL_REFRESH " SINC NTP");
  lv_obj_center(lb_sync);
}

static void create_chart_screen() {
  screen_chart = lv_obj_create(NULL);
  lv_obj_set_style_bg_color(screen_chart, lv_color_hex(BG_DARK_GRAY), 0);

  // Title
  lv_obj_t *title = lv_label_create(screen_chart);
  lv_label_set_text(title, LV_SYMBOL_EYE_OPEN " TEMPERATURA");
  lv_obj_set_style_text_color(title, lv_color_hex(0xF2F2F2), 0);
  lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
  lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 10);

  // Chart info
  chart_info_label = lv_label_create(screen_chart);
  lv_label_set_text(chart_info_label, "Actual: --.-°C  |  Max: --.-°C  |  Min: --.-°C");
  lv_obj_set_style_text_color(chart_info_label, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(chart_info_label, &lv_font_montserrat_14, 0);
  lv_obj_align(chart_info_label, LV_ALIGN_TOP_MID, 0, 38);

  // Chart
  temp_chart = lv_chart_create(screen_chart);
  lv_obj_set_size(temp_chart, EXAMPLE_LCD_H_RES - 70, EXAMPLE_LCD_V_RES - 160);
  lv_obj_align(temp_chart, LV_ALIGN_CENTER, 10, 5);
  lv_chart_set_type(temp_chart, LV_CHART_TYPE_LINE);

  // Chart styling
  lv_obj_set_style_bg_color(temp_chart, lv_color_hex(0x1A1A1A), LV_PART_MAIN);
  lv_obj_set_style_border_color(temp_chart, lv_color_hex(0x333333), LV_PART_MAIN);
  lv_obj_set_style_border_width(temp_chart, 1, LV_PART_MAIN);
  lv_obj_set_style_radius(temp_chart, 8, LV_PART_MAIN);
  lv_obj_set_style_pad_all(temp_chart, 5, LV_PART_MAIN);

  // Grid lines
  lv_obj_set_style_line_color(temp_chart, lv_color_hex(0x333333), LV_PART_MAIN);
  lv_chart_set_div_line_count(temp_chart, 8, 5);

  // Range
  lv_chart_set_range(temp_chart, LV_CHART_AXIS_PRIMARY_Y, 0, 100);

  // Points
  uint16_t points = chart_time_minutes * 6;
  lv_chart_set_point_count(temp_chart, points);

  // Add series
  temp_series = lv_chart_add_series(temp_chart, lv_color_hex(COLOR_GREEN), LV_CHART_AXIS_PRIMARY_Y);
  lv_chart_set_all_value(temp_chart, temp_series, LV_CHART_POINT_NONE);

  // Series styling
  lv_obj_set_style_line_width(temp_chart, 2, LV_PART_ITEMS);
  lv_obj_set_style_size(temp_chart, 0, LV_PART_INDICATOR);

  // Y axis labels
  lv_obj_t *label_max = lv_label_create(screen_chart);
  lv_label_set_text(label_max, "60°");
  lv_obj_set_style_text_color(label_max, lv_color_hex(COLOR_NEON_ORANGE), 0);
  lv_obj_set_style_text_font(label_max, &lv_font_montserrat_12, 0);
  lv_obj_align_to(label_max, temp_chart, LV_ALIGN_OUT_LEFT_TOP, -5, 5);

  lv_obj_t *label_mid = lv_label_create(screen_chart);
  lv_label_set_text(label_mid, "20°");
  lv_obj_set_style_text_color(label_mid, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(label_mid, &lv_font_montserrat_12, 0);
  lv_obj_align_to(label_mid, temp_chart, LV_ALIGN_OUT_LEFT_MID, -5, 0);

  lv_obj_t *label_min = lv_label_create(screen_chart);
  lv_label_set_text(label_min, "-20°");
  lv_obj_set_style_text_color(label_min, lv_color_hex(COLOR_NEON_CYAN), 0);
  lv_obj_set_style_text_font(label_min, &lv_font_montserrat_12, 0);
  lv_obj_align_to(label_min, temp_chart, LV_ALIGN_OUT_LEFT_BOTTOM, -5, -5);

  // Buttons
  lv_obj_t *btn_back = lv_btn_create(screen_chart);
  lv_obj_set_size(btn_back, 120, 40);
  lv_obj_align(btn_back, LV_ALIGN_BOTTOM_LEFT, 15, -12);
  style_flat_button(btn_back);
  lv_obj_set_style_text_font(btn_back, &lv_font_montserrat_16, 0);
  lv_obj_add_event_cb(btn_back, chart_back_event_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lb_back = lv_label_create(btn_back);
  lv_label_set_text(lb_back, LV_SYMBOL_LEFT " VOLVER");
  lv_obj_center(lb_back);

  lv_obj_t *btn_reset = lv_btn_create(screen_chart);
  lv_obj_set_size(btn_reset, 100, 40);
  lv_obj_align(btn_reset, LV_ALIGN_BOTTOM_MID, 0, -12);
  style_flat_button(btn_reset);
  lv_obj_set_style_text_font(btn_reset, &lv_font_montserrat_16, 0);
  lv_obj_add_event_cb(btn_reset, chart_reset_event_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lb_reset = lv_label_create(btn_reset);
  lv_label_set_text(lb_reset, LV_SYMBOL_REFRESH " RESET");
  lv_obj_center(lb_reset);

  lv_obj_t *btn_sd_clear = lv_btn_create(screen_chart);
  lv_obj_set_size(btn_sd_clear, 120, 40);
  lv_obj_align(btn_sd_clear, LV_ALIGN_BOTTOM_RIGHT, -15, -12);
  style_flat_button(btn_sd_clear);
  lv_obj_set_style_text_font(btn_sd_clear, &lv_font_montserrat_16, 0);
  lv_obj_add_event_cb(btn_sd_clear, sd_clear_event_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lb_sd = lv_label_create(btn_sd_clear);
  lv_label_set_text(lb_sd, LV_SYMBOL_SD_CARD " BORRAR");
  lv_obj_center(lb_sd);

  // Chart timer (every 10 seconds)
  chart_timer = lv_timer_create(chart_timer_cb, 10000, NULL);
}

static void create_wifi_screen() {
  screen_wifi = lv_obj_create(NULL);
  lv_obj_set_style_bg_color(screen_wifi, lv_color_hex(BG_DARK_GRAY), 0);

  // Botón volver
  lv_obj_t *btn_back = lv_btn_create(screen_wifi);
  lv_obj_set_size(btn_back, 120, 40);
  lv_obj_align(btn_back, LV_ALIGN_TOP_LEFT, 15, 10);
  style_flat_button(btn_back);
  lv_obj_set_style_text_font(btn_back, &lv_font_montserrat_16, 0);
  lv_obj_add_event_cb(btn_back, wifi_btn_back_event_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lb_back = lv_label_create(btn_back);
  lv_label_set_text(lb_back, LV_SYMBOL_LEFT " VOLVER");
  lv_obj_center(lb_back);

  // Título
  lv_obj_t *title = lv_label_create(screen_wifi);
  lv_label_set_text(title, LV_SYMBOL_WIFI " WiFi");
  lv_obj_set_style_text_color(title, lv_color_hex(0xF2F2F2), 0);
  lv_obj_set_style_text_font(title, &lv_font_montserrat_22, 0);
  lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 15);

  // Estado
  wifi_screen_status_label = lv_label_create(screen_wifi);
  lv_label_set_text(wifi_screen_status_label, "WiFi APAGADO");
  lv_obj_set_style_text_color(wifi_screen_status_label, lv_color_hex(COLOR_GRAY_TEXT), 0);
  lv_obj_set_style_text_font(wifi_screen_status_label, &lv_font_montserrat_16, 0);
  lv_obj_align(wifi_screen_status_label, LV_ALIGN_TOP_MID, 0, 50);

  // Lista
  wifi_list = lv_list_create(screen_wifi);
  lv_obj_set_style_text_font(wifi_list, &lv_font_montserrat_16, 0);
  lv_obj_set_size(wifi_list, EXAMPLE_LCD_H_RES - 30, 85);
  lv_obj_align(wifi_list, LV_ALIGN_TOP_MID, 0, 75);
  lv_obj_set_scroll_dir(wifi_list, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(wifi_list, LV_SCROLLBAR_MODE_AUTO);
  lv_obj_set_style_bg_color(wifi_list, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(wifi_list, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_color(wifi_list, lv_color_hex(0x333333), LV_PART_MAIN);
  lv_obj_set_style_border_width(wifi_list, 1, LV_PART_MAIN);

  // Botón Buscar
  lv_obj_t *btn_scan = lv_btn_create(screen_wifi);
  lv_obj_set_size(btn_scan, 110, 38);
  lv_obj_align(btn_scan, LV_ALIGN_TOP_LEFT, 15, 165);
  style_flat_button(btn_scan);
  lv_obj_set_style_text_font(btn_scan, &lv_font_montserrat_16, 0);
  lv_obj_add_event_cb(btn_scan, wifi_btn_scan_event_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lb_scan = lv_label_create(btn_scan);
  lv_label_set_text(lb_scan, "BUSCAR");
  lv_obj_center(lb_scan);

  // Botón Conectar
  lv_obj_t *btn_conn = lv_btn_create(screen_wifi);
  lv_obj_set_size(btn_conn, 130, 38);
  lv_obj_align(btn_conn, LV_ALIGN_TOP_MID, 0, 165);
  style_flat_button(btn_conn);
  lv_obj_set_style_text_font(btn_conn, &lv_font_montserrat_16, 0);
  lv_obj_add_event_cb(btn_conn, wifi_btn_connect_event_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lb_conn = lv_label_create(btn_conn);
  lv_label_set_text(lb_conn, "CONECTAR");
  lv_obj_center(lb_conn);

  // Botón Apagar
  lv_obj_t *btn_off = lv_btn_create(screen_wifi);
  lv_obj_set_size(btn_off, 110, 38);
  lv_obj_align(btn_off, LV_ALIGN_TOP_RIGHT, -15, 165);
  style_flat_button(btn_off);
  lv_obj_set_style_text_font(btn_off, &lv_font_montserrat_16, 0);
  lv_obj_add_event_cb(btn_off, wifi_btn_off_event_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lb_off = lv_label_create(btn_off);
  lv_label_set_text(lb_off, "APAGAR");
  lv_obj_center(lb_off);

  // Textareas
  ta_ssid = lv_textarea_create(screen_wifi);
  lv_obj_set_size(ta_ssid, EXAMPLE_LCD_H_RES - 30, 30);
  lv_obj_align(ta_ssid, LV_ALIGN_TOP_MID, 0, 208);
  lv_obj_set_style_text_font(ta_ssid, &lv_font_montserrat_16, 0);
  lv_textarea_set_one_line(ta_ssid, true);
  lv_textarea_set_placeholder_text(ta_ssid, "SSID");
  lv_obj_add_event_cb(ta_ssid, ta_focus_cb, LV_EVENT_FOCUSED, NULL);
  style_dark_textarea(ta_ssid);

  ta_pass = lv_textarea_create(screen_wifi);
  lv_obj_set_size(ta_pass, EXAMPLE_LCD_H_RES - 30, 30);
  lv_obj_align(ta_pass, LV_ALIGN_TOP_MID, 0, 242);
  lv_obj_set_style_text_font(ta_pass, &lv_font_montserrat_16, 0);
  lv_textarea_set_one_line(ta_pass, true);
  lv_textarea_set_password_mode(ta_pass, true);
  lv_textarea_set_placeholder_text(ta_pass, "PASSWORD");
  lv_obj_add_event_cb(ta_pass, ta_focus_cb, LV_EVENT_FOCUSED, NULL);
  style_dark_textarea(ta_pass);

  // Teclado
  kb = lv_keyboard_create(screen_wifi);
  style_dark_keyboard(kb);
  lv_obj_set_style_text_font(kb, &lv_font_montserrat_18, 0);
  lv_obj_set_size(kb, EXAMPLE_LCD_H_RES - 20, 160);
  lv_obj_align(kb, LV_ALIGN_BOTTOM_MID, 0, -5);
  lv_keyboard_set_textarea(kb, ta_pass);

  // Cargar credenciales
  String s, p;
  wifi_load_credentials(s, p);
  if (s.length()) lv_textarea_set_text(ta_ssid, s.c_str());
  if (p.length()) lv_textarea_set_text(ta_pass, p.c_str());
}

// ---------- setup ----------
void setup() {
  static lv_disp_draw_buf_t disp_buf;
  static lv_disp_drv_t disp_drv;

  prefs_ui.begin("ui", false);
  brightness_value = prefs_ui.getUChar("bright", 255);

  uint8_t sec = prefs_ui.getUChar("tsec", 1);
  if (sec < 1) sec = 1;
  if (sec > 60) sec = 60;
  temp_read_period_ms = (uint32_t)sec * 1000;

  last_ntp_epoch = prefs_ui.getUInt("last_ntp", 0);

  // Load alarm settings
  temp_alarm_max = prefs_ui.getChar("almax", 40);
  temp_alarm_min = prefs_ui.getChar("almin", 5);
  chart_time_minutes = prefs_ui.getUChar("chtime", 10);
  if (chart_time_minutes < 5) chart_time_minutes = 5;
  if (chart_time_minutes > 60) chart_time_minutes = 60;

  sd_save_interval_idx = prefs_ui.getUChar("sdsave", 2);
  if (sd_save_interval_idx >= SAVE_INTERVALS_COUNT) sd_save_interval_idx = 2;

  WiFi.mode(WIFI_OFF);
  wifi_ui_state = WIFI_UI_OFF;

  esp32_gpio_init();
  BAT_ON();

  adc_battery_init();

  // SD Card init
  sd_card_init();

  // SPI/LCD
  const spi_bus_config_t buscfg = SH8601_PANEL_BUS_QSPI_CONFIG(
    EXAMPLE_PIN_NUM_LCD_PCLK, EXAMPLE_PIN_NUM_LCD_DATA0, EXAMPLE_PIN_NUM_LCD_DATA1,
    EXAMPLE_PIN_NUM_LCD_DATA2, EXAMPLE_PIN_NUM_LCD_DATA3,
    EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES * LCD_BIT_PER_PIXEL / 8);

  ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

  const esp_lcd_panel_io_spi_config_t io_config =
    SH8601_PANEL_IO_QSPI_CONFIG(EXAMPLE_PIN_NUM_LCD_CS, notify_lvgl_flush_ready, &disp_drv);

  sh8601_vendor_config_t vendor_config = {
    .init_cmds = lcd_init_cmds,
    .init_cmds_size = sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]),
    .flags = { .use_qspi_interface = 1 },
  };
  use_qspi = vendor_config.flags.use_qspi_interface;

  ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config, &io_handle));

  const esp_lcd_panel_dev_config_t panel_config = {
    .reset_gpio_num = EXAMPLE_PIN_NUM_LCD_RST,
    .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
    .bits_per_pixel = LCD_BIT_PER_PIXEL,
    .vendor_config = &vendor_config,
  };

  ESP_ERROR_CHECK(esp_lcd_new_panel_sh8601(io_handle, &panel_config, &panel_handle));
  ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
  ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
  ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));
  set_brightness(brightness_value);

    // I2C
  const i2c_config_t i2c_conf = {
    .mode = I2C_MODE_MASTER,
    .sda_io_num = EXAMPLE_PIN_NUM_TOUCH_SDA,
    .scl_io_num = EXAMPLE_PIN_NUM_TOUCH_SCL,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
    .master = { .clk_speed = 300 * 1000 },
  };
  ESP_ERROR_CHECK(i2c_param_config(TOUCH_HOST, &i2c_conf));
  ESP_ERROR_CHECK(i2c_driver_install(TOUCH_HOST, i2c_conf.mode, 0, 0, 0));

  i2c_mux = xSemaphoreCreateMutex();
  lvgl_mux = xSemaphoreCreateMutex();
  assert(i2c_mux && lvgl_mux);

  pcf85063_init(TOUCH_HOST);
  tmp117_init();

#if EXAMPLE_USE_TOUCH
  esp_lcd_panel_io_handle_t tp_io_handle = NULL;
  const esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_FT5x06_CONFIG();
  ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c((esp_lcd_i2c_bus_handle_t)TOUCH_HOST, &tp_io_config, &tp_io_handle));

  const esp_lcd_touch_config_t tp_cfg = {
    .x_max = EXAMPLE_LCD_V_RES - 1,
    .y_max = EXAMPLE_LCD_H_RES - 1,
    .rst_gpio_num = EXAMPLE_PIN_NUM_TOUCH_RST,
    .int_gpio_num = EXAMPLE_PIN_NUM_TOUCH_INT,
    .levels = { .reset = 0, .interrupt = 0 },
    .flags = {
#if (AMOLED_Rotate == Rotate_90)
      .swap_xy = 1,
      .mirror_x = 0,
      .mirror_y = 1,
#else
      .swap_xy = 0,
      .mirror_x = 0,
      .mirror_y = 0,
#endif
    },
  };
  ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_ft5x06(tp_io_handle, &tp_cfg, &tp));
#endif

  // LVGL init
  lv_init();

  lv_color_t *buf1 = (lv_color_t *)heap_caps_malloc(EXAMPLE_LCD_H_RES * EXAMPLE_LVGL_BUF_HEIGHT * sizeof(lv_color_t), MALLOC_CAP_DMA);
  lv_color_t *buf2 = (lv_color_t *)heap_caps_malloc(EXAMPLE_LCD_H_RES * EXAMPLE_LVGL_BUF_HEIGHT * sizeof(lv_color_t), MALLOC_CAP_DMA);
  assert(buf1 && buf2);

  lv_disp_draw_buf_init(&disp_buf, buf1, buf2, EXAMPLE_LCD_H_RES * EXAMPLE_LVGL_BUF_HEIGHT);

  lv_disp_drv_init(&disp_drv);
  disp_drv.hor_res = EXAMPLE_LCD_H_RES;
  disp_drv.ver_res = EXAMPLE_LCD_V_RES;
  disp_drv.flush_cb = lvgl_flush_cb;
  disp_drv.rounder_cb = lvgl_rounder_cb;
  disp_drv.drv_update_cb = lvgl_update_cb;
  disp_drv.draw_buf = &disp_buf;
  disp_drv.user_data = panel_handle;

  lv_disp_t *disp = lv_disp_drv_register(&disp_drv);

  const esp_timer_create_args_t tick_args = { .callback = &lvgl_tick_cb, .name = "lvgl_tick" };
  esp_timer_handle_t tick_timer = NULL;
  ESP_ERROR_CHECK(esp_timer_create(&tick_args, &tick_timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(tick_timer, EXAMPLE_LVGL_TICK_PERIOD_MS * 1000));

#if EXAMPLE_USE_TOUCH
  static lv_indev_drv_t indev_drv;
  lv_indev_drv_init(&indev_drv);
  indev_drv.type = LV_INDEV_TYPE_POINTER;
  indev_drv.disp = disp;
  indev_drv.read_cb = lvgl_touch_cb;
  indev_drv.user_data = tp;
  lv_indev_drv_register(&indev_drv);
#endif

  xTaskCreate(lvgl_task, "LVGL", EXAMPLE_LVGL_TASK_STACK_SIZE, NULL, EXAMPLE_LVGL_TASK_PRIORITY, NULL);

  if (lvgl_lock(-1)) {
    create_main_screen();
    create_settings_screen();
    create_chart_screen();
    create_wifi_screen();
    lv_scr_load(screen_main);
    lvgl_unlock();
  }
}

void loop() {}


