#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>

#include "fonts.h"

#define PIN_MOSI GPIO_NUM_23
#define PIN_SCLK GPIO_NUM_18
#define PIN_CS GPIO_NUM_5
#define PIN_DC GPIO_NUM_2
#define PIN_RST GPIO_NUM_4
#define SCREEN_WIDTH 320
#define SCREEN_HEIGHT 240

#define ILI9341_PWCTR1 0xC0
#define ILI9341_PWCTR2 0xC1
#define ILI9341_VMCTR1 0xC5
#define ILI9341_VMCTR2 0xC7
#define ILI9341_MADCTL 0x36 // note: the forum comment says 0x0B, that's wrong — MADCTL is 0x36 per the datasheet
#define ILI9341_PIXFMT 0x3A
#define ILI9341_FRMCTR1 0xB1
#define ILI9341_DFUNCTR 0xB6
#define ILI9341_GAMMASET 0x26
#define ILI9341_GMCTRP1 0xE0
#define ILI9341_GMCTRN1 0xE1
#define ILI9341_SLPOUT 0x11
#define ILI9341_VSCRSADD 0x37
#define ILI9341_DISPON 0x29

// clang-format off
static const uint8_t initcmd[] = {
    0xEF, 3, 0x03, 0x80, 0x02,
    0xCF, 3, 0x00, 0xC1, 0x30,
    0xED, 4, 0x64, 0x03, 0x12, 0x81,
    0xE8, 3, 0x85, 0x00, 0x78,
    0xCB, 5, 0x39, 0x2C, 0x00, 0x34, 0x02,
    0xF7, 1, 0x20,
    0xEA, 2, 0x00, 0x00,
    ILI9341_PWCTR1, 1, 0x23,        // Power control VRH[5:0]
    ILI9341_PWCTR2, 1, 0x10,        // Power control SAP[2:0];BT[3:0]
    ILI9341_VMCTR1, 2, 0x3e, 0x28,  // VCM control
    ILI9341_VMCTR2, 1, 0x86,        // VCM control2
    ILI9341_MADCTL, 1, 0x28,        // Horizontal orientation
    ILI9341_VSCRSADD, 1, 0x00,      // Vertical scroll zero
    ILI9341_PIXFMT, 1, 0x55,
    ILI9341_FRMCTR1, 2, 0x00, 0x18,
    ILI9341_DFUNCTR, 3, 0x08, 0x82, 0x27,  // Display Function Control
    0xF2, 1, 0x00,                         // 3Gamma Function Disable
    ILI9341_GAMMASET, 1, 0x01,             // Gamma curve selected
    ILI9341_GMCTRP1, 15, 0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1, 0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00,  // Set Gamma
    ILI9341_GMCTRN1, 15, 0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1, 0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F,  // Set Gamma
    ILI9341_SLPOUT, 0x80,   // Exit Sleep
    ILI9341_DISPON, 0x80,   // Display on
    0x00                    // End of list
};
// clang-format on

// BME280 Read Calibration Instructions
typedef struct {
  int16_t dig_T2, dig_T3, dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9, dig_H2, dig_H4, dig_H5;
  uint16_t dig_T1, dig_P1;
  unsigned char dig_H1, dig_H3;
  char dig_H6;
} bme280_calib_t;

// Fine resolution temperature measurement (for BME280 compensation formulas)
static int32_t t_fine;

void send_command(spi_device_handle_t spi, uint8_t cmd);
void send_data(spi_device_handle_t spi, uint8_t data);
void ili9341_init(spi_device_handle_t spi);
void draw_pixel(spi_device_handle_t spi, int x, int y, uint16_t color);
void draw_char(spi_device_handle_t spi, char c, int x, int y, uint16_t color);
void draw_string(spi_device_handle_t spi, char *str, int x, int y, uint16_t color);
void sensor_read_calibration(i2c_master_dev_handle_t sensor, bme280_calib_t *calib);
int32_t read_raw_temp(i2c_master_dev_handle_t sensor);
int32_t compensate_T_int32(bme280_calib_t *calib, int32_t adc_T);
int32_t calculate_temp_F(bme280_calib_t *calib, int32_t adc_T);
void fill_background(spi_device_handle_t spi, uint16_t color);
int32_t read_raw_pressure(i2c_master_dev_handle_t sensor);
int32_t compensate_P_int64(bme280_calib_t *calib, int32_t adc_P);
int32_t calculate_pressure_kPa_x10(bme280_calib_t *calib, int32_t adc_P);

void app_main() {
  spi_bus_config_t bus_config = {
      .mosi_io_num = PIN_MOSI,
      .miso_io_num = -1,
      .sclk_io_num = PIN_SCLK,
      .quadwp_io_num = -1,
      .quadhd_io_num = -1,
      .max_transfer_sz = 4096
  };

  spi_device_interface_config_t interface_config = {
      .clock_speed_hz = 20 * 1000 * 1000,
      .mode = 0,
      .clock_source = SPI_CLK_SRC_DEFAULT,
      .spics_io_num = PIN_CS,
      .queue_size = 7
  };

  spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_CH_AUTO);
  spi_device_handle_t spi;
  spi_bus_add_device(SPI2_HOST, &interface_config, &spi);

  gpio_config_t io_config = {.pin_bit_mask = (1ULL << PIN_DC) | (1ULL << PIN_RST), .mode = GPIO_MODE_OUTPUT};

  gpio_config(&io_config);

  // Hardware reset sequence — MUST run before ili9341_init()
  gpio_set_level(PIN_RST, 1);
  vTaskDelay(pdMS_TO_TICKS(10));
  gpio_set_level(PIN_RST, 0);
  vTaskDelay(pdMS_TO_TICKS(10));
  gpio_set_level(PIN_RST, 1);
  vTaskDelay(pdMS_TO_TICKS(120));

  printf("Starting init...\n");
  ili9341_init(spi);
  printf("Init done\n");

  i2c_master_bus_handle_t sensor_bus_handle;

  i2c_master_bus_config_t sensor_bus_config = {
      .i2c_port = -1,
      .sda_io_num = GPIO_NUM_21,
      .scl_io_num = GPIO_NUM_22,
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7,
      .intr_priority = 0,
      .trans_queue_depth = 0,
      .flags.enable_internal_pullup = true
  };

  i2c_device_config_t sensor_config = {
      .dev_addr_length = I2C_ADDR_BIT_LEN_7,
      .device_address = 0x77,
      .scl_speed_hz = 100000,
      .scl_wait_us = 0,
      .flags.disable_ack_check = false
  };

  i2c_master_dev_handle_t sensor_handle;

  // Create new buses and device for I2C Temp Sensor
  i2c_new_master_bus(&sensor_bus_config, &sensor_bus_handle);                   // Allocate bus for i2c sensor
  i2c_master_bus_add_device(sensor_bus_handle, &sensor_config, &sensor_handle); // Add i2c bus device (sensor)

  // Configure BME sensor
  bme280_calib_t calib;
  sensor_read_calibration(sensor_handle, &calib);

  // Set pressure and temperature data acquisition options on BME280
  uint8_t ctrl_meas[2] = {0xF4, 0x27};
  i2c_master_transmit(sensor_handle, ctrl_meas, 2, -1);

  // Change/fill background color
  fill_background(spi, 0xFFFF);

  int32_t old_temp = 0;
  int32_t old_press = 0;
  while (true) {
    printf("ESP32 is running\n");
    draw_string(spi, "hello, trevor", 10, 10, 0x0000);
    draw_string(spi, "room temp", 10, 60, 0x0000);
    draw_string(spi, "pressure", 10, 110, 0x0000);
    draw_string(spi, "humidity", 10, 160, 0x0000);

    // Read temperature and calculate in F
    int32_t adc_T = read_raw_temp(sensor_handle);
    int32_t temp_F_x100 = calculate_temp_F(&calib, adc_T);

    // Read room pressure and calculate in Pa
    int32_t adc_P = read_raw_pressure(sensor_handle);
    int32_t press_hPa_x10 = calculate_pressure_kPa_x10(&calib, adc_P);

    // Compare temperature/pressure from previous reading to update LCD with new temp without overlap
    if (old_temp != temp_F_x100) {
      char old_str[16];
      snprintf(old_str, sizeof(old_str), "%" PRId32 ".%02" PRId32 "F", old_temp / 100, old_temp % 100);
      draw_string(spi, old_str, 100, 60, 0xFFFF);
    }
    old_temp = temp_F_x100;

    if (old_press != press_hPa_x10) {
      char old_str[24];
      snprintf(old_str, sizeof(old_str), "%" PRId32 ".%" PRId32 "hPa", old_press / 10, old_press % 10);
      draw_string(spi, old_str, 100, 110, 0xFFFF);
    }
    old_press = press_hPa_x10;

    // Display new temperature
    char str[24];
    snprintf(str, sizeof(str), "%" PRId32 ".%02" PRId32 "F", temp_F_x100 / 100, temp_F_x100 % 100);
    draw_string(spi, str, 100, 60, 0x0000);

    // Display new pressure
    snprintf(str, sizeof(str), "%" PRId32 ".%" PRId32 "hPa", press_hPa_x10 / 10, press_hPa_x10 % 10);
    draw_string(spi, str, 100, 110, 0x0000);

    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

void send_command(spi_device_handle_t spi, uint8_t cmd) {
  gpio_set_level(PIN_DC, 0);
  spi_transaction_t transaction = {.length = 8, .tx_buffer = &cmd};
  esp_err_t ret = spi_device_transmit(spi, &transaction);
  if (ret != ESP_OK) {
    printf("send_command failed: %d\n", ret);
  }
}

void send_data(spi_device_handle_t spi, uint8_t data) {
  gpio_set_level(PIN_DC, 1);
  spi_transaction_t transaction = {.length = 8, .tx_buffer = &data};
  esp_err_t ret = spi_device_transmit(spi, &transaction);
  if (ret != ESP_OK) {
    printf("send_command failed: %d\n", ret);
  }
}

void ili9341_init(spi_device_handle_t spi) {
  uint8_t cmd, x, numArgs;
  const uint8_t *addr = initcmd;
  while ((cmd = *addr++) > 0) {
    x = *addr++;
    numArgs = x & 0x7F;
    send_command(spi, cmd);
    for (int i = 0; i < numArgs; i++) {
      send_data(spi, *addr++);
    }
    if (x & 0x80)
      vTaskDelay(pdMS_TO_TICKS(150));
  }
}

void draw_pixel(spi_device_handle_t spi, int x, int y, uint16_t color) {
  // Column Address
  send_command(spi, 0x2A);         // Column Address Set
  send_data(spi, (x >> 8) & 0xFF); // SC (Start Column) 15:8
  send_data(spi, x & 0xFF);        // SC 7:0
  send_data(spi, (x >> 8) & 0xFF); // EC 15:8
  send_data(spi, x & 0xFF);        // EC 7:0

  // Row Address
  send_command(spi, 0x2B);         // Page Address Set
  send_data(spi, (y >> 8) & 0xFF); // SP (Start Page) 15:8
  send_data(spi, y & 0xFF);        // SP 7:0
  send_data(spi, (y >> 8) & 0xFF); // EP 15:8
  send_data(spi, y & 0xFF);        // EP 7:0

  // Change Pixel Values
  send_command(spi, 0x2C); // Memory Write
  send_data(spi, color >> 8);
  send_data(spi, color & 0xFF);
}

void draw_char(spi_device_handle_t spi, char c, int x, int y, uint16_t color) {
  for (int row = 0; row < 16; row++) {
    uint8_t byte = font8x16[(unsigned char)c][row]; // byte is each hex value within each char array stored in font8x16
    for (int col = 0; col < 8; col++) {             // Each byte represents what pixels are on for each row for font
      if (byte & (0x80 >> col)) {                   // 0x80 to start at bit 7 and shift down using col
        draw_pixel(spi, x + col, y + row, color);
      }
    }
  }
}

void draw_string(spi_device_handle_t spi, char *str, int x, int y, uint16_t color) {
  int curr_x = x;
  int i = 0;
  while (str[i] != '\0') {
    draw_char(spi, str[i], curr_x, y, color);
    curr_x += 9;
    str++;
  }
}

void sensor_read_calibration(i2c_master_dev_handle_t sensor, bme280_calib_t *calib) {
  int16_t values[15];
  uint8_t reg_addr[15] = {0x88, 0x8A, 0x8C, 0x8E, 0x90, 0x92, 0x94, 0x96, 0x98, 0x9A, 0x9C, 0x9E, 0xA1, 0xE1, 0xE3};
  for (int i = 0; i < 15; i++) {
    // 0xA1 and 0xE3 are 1-byte registers
    if (reg_addr[i] == 0xA1 || reg_addr[i] == 0xE3) {
      uint8_t data;
      i2c_master_transmit_receive(sensor, &reg_addr[i], 1, &data, 1, -1);
      values[i] = data;
    } else {
      uint8_t data[2];
      i2c_master_transmit_receive(sensor, &reg_addr[i], 1, data, 2, -1);
      values[i] = (data[1] << 8) | data[0];
    }
  }

  calib->dig_T1 = (uint16_t)values[0];
  calib->dig_T2 = values[1];
  calib->dig_T3 = values[2];
  calib->dig_P1 = (uint16_t)values[3];
  calib->dig_P2 = values[4];
  calib->dig_P3 = values[5];
  calib->dig_P4 = values[6];
  calib->dig_P5 = values[7];
  calib->dig_P6 = values[8];
  calib->dig_P7 = values[9];
  calib->dig_P8 = values[10];
  calib->dig_P9 = values[11];
  calib->dig_H1 = values[12];
  calib->dig_H2 = values[13];
  calib->dig_H3 = values[14];

  // Calibrate 0xE4, 0xE5, 0xE6 (dig_H4, dig_H5)
  uint8_t reg = 0xE4;
  uint8_t dig_H456[3];
  i2c_master_transmit_receive(sensor, &reg, 1, dig_H456, 3, -1);
  calib->dig_H4 = (int16_t)((dig_H456[0] << 4) | (dig_H456[1] & 0x0F));
  calib->dig_H5 = (int16_t)((dig_H456[2] << 4) | (dig_H456[1] >> 4));

  // Calibrate 0xE7 (dig_H6)
  uint8_t h6;
  reg = 0xE7;
  i2c_master_transmit_receive(sensor, &reg, 1, &h6, 1, -1);
  calib->dig_H6 = (int8_t)h6;
}

int32_t read_raw_temp(i2c_master_dev_handle_t sensor) {
  uint8_t reg = 0xFA; // "temp" register (raw temperature measurement)
  uint8_t data[3];
  i2c_master_transmit_receive(sensor, &reg, 1, data, 3, -1);

  int32_t adc_T = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | (data[2] >> 4);
  return adc_T;
}

int32_t compensate_T_int32(bme280_calib_t *calib, int32_t adc_T) {
  int32_t var1, var2, T;
  var1 = ((((adc_T >> 3) - ((int32_t)calib->dig_T1 << 1))) * ((int32_t)calib->dig_T2)) >> 11;
  var2 = (((((adc_T >> 4) - ((int32_t)calib->dig_T1)) * ((adc_T >> 4) - ((int32_t)calib->dig_T1))) >> 12) *
          ((int32_t)calib->dig_T3)) >>
         14;
  t_fine = var1 + var2;
  T = (t_fine * 5 + 128) >> 8;
  return T;
}

int32_t calculate_temp_F(bme280_calib_t *calib, int32_t adc_T) {
  return (compensate_T_int32(calib, adc_T) * 9 / 5) + 3200;
}

void fill_background(spi_device_handle_t spi, uint16_t color) {
  for (int x = 0; x < SCREEN_WIDTH; x++) {
    for (int y = 0; y < SCREEN_HEIGHT; y++) {
      draw_pixel(spi, x, y, color);
    }
  }
}

int32_t read_raw_pressure(i2c_master_dev_handle_t sensor) {
  uint8_t reg = 0xF7; // "press" register (raw pressure measurements)
  uint8_t data[3];
  i2c_master_transmit_receive(sensor, &reg, 1, data, 3, -1);

  int32_t adc_P = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | (data[2] >> 4);
  return adc_P;
}

int32_t compensate_P_int64(bme280_calib_t *calib, int32_t adc_P) {
  int64_t var1, var2, p;
  var1 = ((int64_t)t_fine) - 128000;
  var2 = var1 * var1 * (int64_t)calib->dig_P6;
  var2 = var2 + ((var1 * (int64_t)calib->dig_P5) << 17);
  var2 = var2 + (((int64_t)calib->dig_P4) << 35);
  var1 = ((var1 * var1 * (int64_t)calib->dig_P3) >> 8) + ((var1 * (int64_t)calib->dig_P2) << 12);
  var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)calib->dig_P1) >> 33;
  if (var1 == 0) {
    return 0; // avoid exception caused by division by zero
  }
  p = 1048576 - adc_P;
  p = (((p << 31) - var2) * 3125) / var1;
  var1 = (((int64_t)calib->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  var2 = (((int64_t)calib->dig_P8) * p) >> 19;
  p = ((p + var1 + var2) >> 8) + (((int64_t)calib->dig_P7) << 4);
  return (int32_t)p;
}

int32_t calculate_pressure_kPa_x10(bme280_calib_t *calib, int32_t adc_P) {
  return compensate_P_int64(calib, adc_P) / 256 / 10;
}