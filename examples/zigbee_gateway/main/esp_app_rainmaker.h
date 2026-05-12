/* Zigbee Gateway Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#pragma once
#include <esp_err.h>
#include <esp_zigbee_core.h>

void      esp_app_rainmaker_main(void);

/* Register a newly joined device — device_type is one of ESP_ZB_HA_* or ZB_DEVICE_TYPE_* */
esp_err_t esp_app_rainmaker_add_joining_device(uint16_t device_type,
                                                uint16_t short_address,
                                                uint8_t  endpoint);

/* IAS zone update (door open/close, PIR motion) */
esp_err_t esp_app_rainmaker_update_ias_param(uint16_t short_address,
                                              uint8_t  endpoint,
                                              bool     value);

/* Temperature update (°C, float) */
esp_err_t esp_app_rainmaker_update_temperature(uint16_t short_address,
                                                uint8_t  endpoint,
                                                float    celsius);

/* Humidity update (%, float) */
esp_err_t esp_app_rainmaker_update_humidity(uint16_t short_address,
                                             uint8_t  endpoint,
                                             float    percent);

/* Remove a device from RainMaker and NVS (used for reclassification) */
esp_err_t esp_app_rainmaker_remove_device(uint16_t short_address, uint8_t endpoint);

/* Battery update (%, 0-100) */
esp_err_t esp_app_rainmaker_update_battery(uint16_t short_address,
                                            uint8_t  endpoint,
                                            uint8_t  percent);

/* Illuminance update (lux, uint16) */
esp_err_t esp_app_rainmaker_update_illuminance(uint16_t short_address,
                                                uint8_t  endpoint,
                                                uint16_t lux);

uint8_t get_zigbee_device_count(void);

#if !CONFIG_ZIGBEE_INSTALLCODE_ENABLED
void esp_app_enable_zigbee_add_device(void);
void esp_app_disable_zigbee_add_device(void);
void esp_rainmaker_report_zigbee_add_device_state(bool new_state);
#endif