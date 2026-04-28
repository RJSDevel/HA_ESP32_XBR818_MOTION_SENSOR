
#include "xbr818_driver.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "iot_button.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "xbr818";

#define REGISTER_TRANSMITTING_POWER 0x03
#define REGISTER_PSM_CONFIG 0x04
#define REGISTER_ADC_FREQUENCY 0x10
#define REGISTER_UNKNOWN_FOR_RESET 0x13
#define REGISTER_INDUCTION_THRESHOLD 0x18
#define REGISTER_NOISE_UPDATE 0x1A
#define REGISTER_UNKNOWN_FOR_RESET_2 0x1C
#define REGISTER_INDUCTION_DELAY_TIME 0x1D
#define REGISTER_BLOCADE_TIME 0x20
#define REGISTER_UNKNOWN_FOR_RESET_3 0x23
#define REGISTER_IO_VAL_PIN 0x24

esp_err_t enable_sensor_i2c(xbr818_handle_t *handle) {
  gpio_set_level(handle->ii_enable_io, 1);
  return i2c_master_probe(handle->bus_handle, XBR818_I2C_ADDR, XBR818_I2C_TIMEOUT);
}

esp_err_t disable_sensor_i2c(xbr818_handle_t *handle) {
  gpio_set_level(handle->ii_enable_io, 0);
  return ESP_OK;
}

static esp_err_t i2c_write_command(xbr818_handle_t *handle,
                                   uint8_t register_address,
                                   const uint8_t *write_buffer,
                                   size_t write_size) {
  uint8_t *write_buffer_register = malloc(write_size + 1);
  write_buffer_register[0] = register_address;
  memcpy(write_buffer_register + 1, write_buffer, write_size);

  ESP_LOG_BUFFER_HEXDUMP(TAG, write_buffer_register, write_size + 1,
                         ESP_LOG_WARN);

  esp_err_t error = i2c_master_transmit(
      handle->dev_handle, write_buffer_register, write_size + 1, 1000);

  free(write_buffer_register);

  return error;
}

static esp_err_t i2c_write_command_single(xbr818_handle_t *handle,
                                          uint8_t register_address,
                                          const uint8_t write_buffer) {
  uint8_t command[] = {write_buffer};
  return i2c_write_command(handle, register_address, command, 1);
}

static esp_err_t i2c_read_command(xbr818_handle_t *handle,
                                  uint8_t register_address,
                                  uint8_t *read_buffer, size_t read_size) {

  uint8_t write_buffer[] = {register_address};

  ESP_LOG_BUFFER_HEXDUMP(TAG, write_buffer, sizeof(write_buffer), ESP_LOG_INFO);

  esp_err_t error = i2c_master_transmit_receive(
      handle->dev_handle, write_buffer, sizeof(write_buffer), read_buffer,
      read_size, 1000);

  ESP_LOG_BUFFER_HEXDUMP(TAG, read_buffer, read_size, ESP_LOG_INFO);

  return error;
}

static void sensor_output_up_handler(void *button_handle, void *usr_data) {
  if (usr_data != NULL) ((xbr818_handle_t*) usr_data)->callback(usr_data, 1);
}

static void sensor_output_down_handler(void *button_handle, void *usr_data) {
  if (usr_data != NULL) ((xbr818_handle_t*) usr_data)->callback(usr_data, 0);
}

esp_err_t xbr818_install_driver(xbr818_config_t *config,
                                xbr818_handle_t *handle) {
									
  handle->ii_enable_io = config->ii_enable_io;
  handle->callback = config->callback;

  i2c_master_bus_config_t i2c_mst_config = {.clk_source = I2C_CLK_SRC_DEFAULT,
                                            .i2c_port = config->i2c_port,
                                            .scl_io_num = config->scl_io_num,
                                            .sda_io_num = config->sda_io_num};

  ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_mst_config, &handle->bus_handle));

  gpio_config_t gpio_output_config = {.pin_bit_mask = (1ULL << config->ii_enable_io),
                                      .pull_down_en = GPIO_PULLDOWN_ENABLE,
                                      .pull_up_en = GPIO_PULLUP_DISABLE,
                                      .mode = GPIO_MODE_OUTPUT};

  ESP_ERROR_CHECK(gpio_config(&gpio_output_config));

  esp_err_t error = enable_sensor_i2c(handle);
  if (error != ESP_OK)
    return error;
    
  disable_sensor_i2c(handle);

  i2c_device_config_t dev_cfg = {
      .dev_addr_length = I2C_ADDR_BIT_LEN_7,
      .device_address = config->device_address == 0 ? XBR818_I2C_ADDR : config->device_address,
      .scl_speed_hz = 100000,
  };

  ESP_ERROR_CHECK(i2c_master_bus_add_device(handle->bus_handle, &dev_cfg,
                                            &handle->dev_handle));

  button_config_t gpio_btn1_cfg = {
      .type = BUTTON_TYPE_GPIO,
      .long_press_time = 0,
      .short_press_time = 0,
      .gpio_button_config = {.gpio_num = config->output_io, .active_level = 0},
  };
  button_handle_t gpio_btn = iot_button_create(&gpio_btn1_cfg);
  if (NULL == gpio_btn) {
    ESP_LOGE(TAG, "Button create failed");
  }

  iot_button_register_cb(gpio_btn, BUTTON_PRESS_DOWN,
                         sensor_output_down_handler, handle);
  iot_button_register_cb(gpio_btn, BUTTON_PRESS_UP, sensor_output_up_handler,
                         handle);

  return error;
}

esp_err_t xbr818_write_default_config(xbr818_handle_t *handle) {
  esp_err_t error = enable_sensor_i2c(handle);
  if (error != ESP_OK)
    return error;

  uint8_t buffer_for_check_write[3];
  for (int8_t i = 0; i < 5; i++) {
    esp_err_t error =
        i2c_write_command_single(handle, REGISTER_UNKNOWN_FOR_RESET, 0x9b);
    if (error != ESP_OK)
      return error;

    error = i2c_read_command(handle, REGISTER_UNKNOWN_FOR_RESET,
                             buffer_for_check_write, 1);
    if (error != ESP_OK)
      return error;
    if (buffer_for_check_write[0] != 0x9b)
      return ESP_ERR_INVALID_STATE;
    memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));
  }

  error = i2c_write_command_single(handle, REGISTER_IO_VAL_PIN, 0x03);
  if (error != ESP_OK)
    return error;

  error = i2c_read_command(handle, REGISTER_IO_VAL_PIN, buffer_for_check_write, 1);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != 0x03)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  error = i2c_write_command_single(handle, REGISTER_PSM_CONFIG, XBR818_PSM_PULSE);
  if (error != ESP_OK)
    return error;

  error = i2c_read_command(handle, REGISTER_PSM_CONFIG, buffer_for_check_write, 1);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != XBR818_PSM_PULSE)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  error = i2c_write_command_single(handle, REGISTER_ADC_FREQUENCY, 0x20);
  if (error != ESP_OK)
    return error;

  error = i2c_read_command(handle, REGISTER_ADC_FREQUENCY,
                           buffer_for_check_write, 1);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != 0x20)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  error = i2c_write_command_single(handle, REGISTER_TRANSMITTING_POWER, 0x45);
  if (error != ESP_OK)
    return error;

  error = i2c_read_command(handle, REGISTER_TRANSMITTING_POWER,
                           buffer_for_check_write, 1);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != 0x45)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  error = i2c_write_command_single(handle, REGISTER_UNKNOWN_FOR_RESET_2, 0x21);
  if (error != ESP_OK)
    return error;

  error = i2c_read_command(handle, REGISTER_UNKNOWN_FOR_RESET_2,
                           buffer_for_check_write, 1);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != 0x21)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  uint8_t param_treshold[] = {0x5a, 0x01};
  error = i2c_write_command(handle, REGISTER_INDUCTION_THRESHOLD,
                            param_treshold, sizeof(param_treshold));
  if (error != ESP_OK)
    return error;

  error = i2c_read_command(handle, REGISTER_INDUCTION_THRESHOLD,
                           buffer_for_check_write, 2);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != 0x5a && buffer_for_check_write[1] != 0x01)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  uint8_t param_noize_update[] = {0x55, 0x01};
  error = i2c_write_command(handle, REGISTER_NOISE_UPDATE, param_noize_update,
                            sizeof(param_noize_update));
  if (error != ESP_OK)
    return error;

  error = i2c_read_command(handle, REGISTER_NOISE_UPDATE,
                           buffer_for_check_write, 2);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != 0x55 && buffer_for_check_write[1] != 0x01)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  uint8_t param_delay_time[] = {0x80, 0x0C, 0x00};
  error = i2c_write_command(handle, REGISTER_INDUCTION_DELAY_TIME, param_delay_time,
                            sizeof(param_delay_time));
  if (error != ESP_OK)
    return error;

  error =
      i2c_read_command(handle, REGISTER_INDUCTION_DELAY_TIME, buffer_for_check_write, 3);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != 0x80 && buffer_for_check_write[1] != 0x0C &&
      buffer_for_check_write[2] != 0x00)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  uint8_t param_blocade_time[] = {0x00, 0x7D, 0x00};
  error = i2c_write_command(handle, REGISTER_BLOCADE_TIME, param_blocade_time,
                            sizeof(param_blocade_time));
  if (error != ESP_OK)
    return error;

  error = i2c_read_command(handle, REGISTER_BLOCADE_TIME,
                           buffer_for_check_write, 3);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != 0x00 && buffer_for_check_write[1] != 0x7D &&
      buffer_for_check_write[2] != 0x00)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  error = i2c_write_command_single(handle, REGISTER_UNKNOWN_FOR_RESET_3, 0x0C);
  if (error != ESP_OK)
    return error;

  error = i2c_read_command(handle, REGISTER_UNKNOWN_FOR_RESET_3,
                           buffer_for_check_write, 1);
  if (error != ESP_OK)
    return error;
  if (buffer_for_check_write[0] != 0x0C)
    return ESP_ERR_INVALID_STATE;
  memset(buffer_for_check_write, 0, sizeof(buffer_for_check_write));

  return disable_sensor_i2c(handle);
}

esp_err_t set_io_val_clear(xbr818_handle_t* handle, bool clear) {
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
  	
  	error = i2c_write_command_single(handle, REGISTER_IO_VAL_PIN, clear ? 0x03 : 0x07);
  	disable_sensor_i2c(handle);
  	return error;
}

esp_err_t set_working_mode(xbr818_handle_t* handle, xbr818_psm_t mode){
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
  	error = i2c_write_command_single(handle, REGISTER_PSM_CONFIG, mode);
	disable_sensor_i2c(handle);
    return error;
}

esp_err_t set_adc_sampling_frequency(xbr818_handle_t* handle, xbr818_adc_sf_t frequency){
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
  	
  	uint8_t frq = 0;
  	switch (frequency) {
		case XBR818_ADC_SF_1KHz:
		frq = 0x20;
		break;
		case XBR818_ADC_SF_2KHz:
		frq = 0x10;
		break;
		case XBR818_ADC_SF_4KHz:
		frq = 0x08;
		break;
		case XBR818_ADC_SF_16KHz:
		frq = 0x02;
		break;
	}
  	
  	error = i2c_write_command_single(handle, REGISTER_ADC_FREQUENCY, frq);
	disable_sensor_i2c(handle);
    return error;
}

esp_err_t set_transmitting_power(xbr818_handle_t* handle, xbr818_tpower_t power){
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
  	error = i2c_write_command_single(handle, REGISTER_TRANSMITTING_POWER, 0x40+power);
	disable_sensor_i2c(handle);
    return error;
}

esp_err_t set_induction_threshold(xbr818_handle_t* handle, uint16_t threshold){
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
  	
  	uint8_t params[] = {threshold & 0xFF, (threshold >> 8) & 0xFF};
  	error = i2c_write_command(handle, REGISTER_INDUCTION_THRESHOLD,params, sizeof(params));
                            
    disable_sensor_i2c(handle);
    return error;
}

esp_err_t set_noise_update(xbr818_handle_t* handle, uint16_t noise_update){
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
  	
  	uint8_t params[] = {noise_update & 0xFF, (noise_update >> 8) & 0xFF};
  	error = i2c_write_command(handle, REGISTER_NOISE_UPDATE,params, sizeof(params));
                            
    disable_sensor_i2c(handle);
    return error;
}

esp_err_t set_induction_delay_time(xbr818_handle_t* handle, uint32_t delay_time_ms){
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
  	delay_time_ms = delay_time_ms * 32;
  	uint8_t params[] = {delay_time_ms & 0xFF, (delay_time_ms >> 8) & 0xFF, (delay_time_ms >> 16) & 0xFF};
  	error = i2c_write_command(handle, REGISTER_INDUCTION_DELAY_TIME,params, sizeof(params));
                            
    disable_sensor_i2c(handle);
    return error;
}

esp_err_t set_blocking_time(xbr818_handle_t* handle, uint32_t blocking_time_ms){
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
  	blocking_time_ms = blocking_time_ms * 32;
  	uint8_t params[] = {blocking_time_ms & 0xFF, (blocking_time_ms >> 8) & 0xFF, (blocking_time_ms >> 16) & 0xFF};
  	error = i2c_write_command(handle, REGISTER_BLOCADE_TIME,params, sizeof(params));
                            
    disable_sensor_i2c(handle);
    return error;
}

bool get_io_val_enable(xbr818_handle_t* handle) {
	uint8_t buffer[1];
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
	error = i2c_read_command(handle, REGISTER_IO_VAL_PIN, buffer, sizeof(buffer));
	disable_sensor_i2c(handle);
	return buffer[0] == 0x03 ? true : false;
}

xbr818_psm_t get_working_mode(xbr818_handle_t* handle) {
	uint8_t buffer[1];
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
	error = i2c_read_command(handle, REGISTER_PSM_CONFIG, buffer, sizeof(buffer));
	disable_sensor_i2c(handle);
	return buffer[0];
}

xbr818_adc_sf_t get_adc_sampling_frequency(xbr818_handle_t* handle){
	uint8_t buffer[1];
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return 0;
	error = i2c_read_command(handle, REGISTER_ADC_FREQUENCY, buffer, sizeof(buffer));
	disable_sensor_i2c(handle);
	
  	switch (buffer[0]) {
		case 0x20:
		return XBR818_ADC_SF_1KHz;
		case 0x10:
		return XBR818_ADC_SF_2KHz;
		case 0x08:
		return XBR818_ADC_SF_4KHz;
		case 0x02:
		return XBR818_ADC_SF_16KHz;
	}
	
	return 0;
}

xbr818_tpower_t get_transmitting_power(xbr818_handle_t* handle){
	uint8_t buffer[1];
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
	error = i2c_read_command(handle, REGISTER_TRANSMITTING_POWER, buffer, sizeof(buffer));
	disable_sensor_i2c(handle);
	return buffer[0] - 0x40;
}

uint16_t get_induction_threshold(xbr818_handle_t* handle){
	uint8_t buffer[2];
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
	error = i2c_read_command(handle, REGISTER_INDUCTION_THRESHOLD, buffer, sizeof(buffer));
	disable_sensor_i2c(handle);
	return buffer[1] << 8 | buffer[0];
}

uint16_t get_noise_update(xbr818_handle_t* handle){
	uint8_t buffer[2];
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
	error = i2c_read_command(handle, REGISTER_NOISE_UPDATE, buffer, sizeof(buffer));
	disable_sensor_i2c(handle);
	return buffer[1] << 8 | buffer[0];
}

uint32_t get_induction_delay_time(xbr818_handle_t* handle){
	uint8_t buffer[3];
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
	error = i2c_read_command(handle, REGISTER_INDUCTION_DELAY_TIME, buffer, sizeof(buffer));
	disable_sensor_i2c(handle);
	return (buffer[2] << 16 | buffer[1] << 8 | buffer[0]) / 32;
}

uint32_t get_blocking_time(xbr818_handle_t* handle){
	uint8_t buffer[3];
	esp_err_t error = enable_sensor_i2c(handle);
  	if (error != ESP_OK) return error;
	error = i2c_read_command(handle, REGISTER_BLOCADE_TIME, buffer, sizeof(buffer));
	disable_sensor_i2c(handle);
	return (buffer[2] << 16 | buffer[1] << 8 | buffer[0]) / 32;
}
