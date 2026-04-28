
#include <driver/i2c_master.h>
#include <stdbool.h>
#include <stdint.h>
#include "esp_check.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef XBR818_I2C_ADDR
#define XBR818_I2C_ADDR 0x71
#endif

#ifndef XBR818_I2C_TIMEOUT
#define XBR818_I2C_TIMEOUT 10000
#endif

typedef enum {
    XBR818_PSM_PULSE = 0x20,			//Pulse gap operation
    XBR818_PSM_CONTINUOUS = 0xA0, 		//Continuous operation
} xbr818_psm_t;

typedef enum {
    XBR818_ADC_SF_1KHz = 0,
    XBR818_ADC_SF_2KHz,
    XBR818_ADC_SF_4KHz,
    XBR818_ADC_SF_16KHz,
} xbr818_adc_sf_t;

typedef enum {
    XBR818_TPOWER_0 = 0,  //(Transmission power (0)-- 124.1uA@6V Proximity induction response normal - maximum emission power)
    XBR818_TPOWER_1,      //(Transmission power (1)-- 123.2uA@6V Proximity induction response is normal)
    XBR818_TPOWER_2,      //(Transmission power (2)-- 121.1uA@6V Proximity induction response is normal)
    XBR818_TPOWER_3,      //(Transmission power (3)-- 119.7uA@6V Proximity induction response is normal)
    XBR818_TPOWER_4,      //(Transmission power (4)-- 117.9uA@6V Proximity induction response is normal)
    XBR818_TPOWER_5,      //(Transmission power (5)-- 115.2uA@6V Proximity induction response is normal)
    XBR818_TPOWER_6,      //(Transmission power (6)-- 114.5uA@6V Proximity induction response normal (very close))
    XBR818_TPOWER_7       //(Transmission power (7)-- 108.5uA@6V Proximity induction without response)
} xbr818_tpower_t;


typedef struct xbr818_handle_t xbr818_handle_t;

typedef void (*xbr818_event_handler_t) (xbr818_handle_t* config, uint8_t state);

typedef struct {
	i2c_port_num_t i2c_port;
	gpio_num_t sda_io_num;
	gpio_num_t scl_io_num; 
	gpio_num_t ii_enable_io; 
	gpio_num_t output_io;
	xbr818_event_handler_t callback;
	uint16_t device_address; 
} xbr818_config_t;

typedef struct xbr818_handle_t {
	i2c_master_bus_handle_t bus_handle;
	i2c_master_dev_handle_t dev_handle;
	xbr818_event_handler_t callback;
	gpio_num_t ii_enable_io;
} xbr818_handle_t;


extern esp_err_t xbr818_install_driver(xbr818_config_t* config, xbr818_handle_t* handle);

extern esp_err_t xbr818_write_default_config(xbr818_handle_t* handle);

extern esp_err_t set_io_val_clear(xbr818_handle_t* handle, bool clear);

extern esp_err_t set_working_mode(xbr818_handle_t* handle, xbr818_psm_t mode);

extern esp_err_t set_adc_sampling_frequency(xbr818_handle_t* handle, xbr818_adc_sf_t frequency);

extern esp_err_t set_transmitting_power(xbr818_handle_t* handle, xbr818_tpower_t power);

extern esp_err_t set_induction_threshold(xbr818_handle_t* handle, uint16_t threshold);

extern esp_err_t set_noise_update(xbr818_handle_t* handle, uint16_t noise_update);

extern esp_err_t set_induction_delay_time(xbr818_handle_t* handle, uint32_t delay_time_ms);

extern esp_err_t set_blocking_time(xbr818_handle_t* handle, uint32_t blocking_time_ms);

extern bool get_io_val_enable(xbr818_handle_t* handle);

extern xbr818_psm_t get_working_mode(xbr818_handle_t* handle);

extern xbr818_adc_sf_t get_adc_sampling_frequency(xbr818_handle_t* handle);

extern xbr818_tpower_t get_transmitting_power(xbr818_handle_t* handle);

extern uint16_t get_induction_threshold(xbr818_handle_t* handle);

extern uint16_t get_noise_update(xbr818_handle_t* handle);

extern uint32_t get_induction_delay_time(xbr818_handle_t* handle);

extern uint32_t get_blocking_time(xbr818_handle_t* handle);


#ifdef __cplusplus
} // extern "C"
#endif
