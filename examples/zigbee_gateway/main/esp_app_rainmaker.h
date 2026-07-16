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

/* Register a newly joined device — device_type is one of ESP_ZB_HA_* or ZB_DEVICE_TYPE_*.
 * ieee_addr (8 bytes, may be NULL if unavailable/not applicable) is used to
 * detect a device rejoining under a new short address -- Zigbee short
 * addresses are not permanent, so without this a rejoining device would
 * be registered as a brand-new duplicate ("ghost") while its old entry
 * goes stale. Pass NULL only for in-place type reclassification of an
 * already-known (short_addr, endpoint), where no rejoin has occurred. */
esp_err_t esp_app_rainmaker_add_joining_device(uint16_t device_type,
                                                uint16_t short_address,
                                                uint8_t  endpoint,
                                                const uint8_t *ieee_addr);

/* IAS zone update (door open/close, PIR motion) */
esp_err_t esp_app_rainmaker_update_ias_param(uint16_t short_address,
                                              uint8_t  endpoint,
                                              bool     value);

/* Start periodic electrical measurement polling for smart plugs */
esp_err_t esp_app_rainmaker_start_plug_polling(uint16_t short_address, uint8_t endpoint);

/* Update electrical measurement scaling factors (read from device on join) */
esp_err_t esp_app_rainmaker_update_elec_scaling(uint16_t short_address, uint8_t endpoint,
                                                  uint16_t attr_id, uint16_t value);

/* Get electrical scaling for a device — returns false if device not found */
bool esp_app_rainmaker_get_elec_scaling(uint16_t short_address, uint8_t endpoint,
                                         uint16_t *v_mul, uint16_t *v_div,
                                         uint16_t *i_mul, uint16_t *i_div,
                                         uint16_t *p_mul, uint16_t *p_div);

/* On/Off state update (confirmed read-back from device) */
esp_err_t esp_app_rainmaker_update_onoff(uint16_t short_address, uint8_t endpoint, bool state);

/* Power monitoring updates (smart plugs) */
esp_err_t esp_app_rainmaker_update_power(uint16_t short_address, uint8_t endpoint, float watts);
esp_err_t esp_app_rainmaker_update_current(uint16_t short_address, uint8_t endpoint, float amps);
esp_err_t esp_app_rainmaker_update_voltage(uint16_t short_address, uint8_t endpoint, float volts);

/* Extra Electrical Measurement attribute -- Power Factor is read from the
 * BL0939's real phase measurement (or falls back to P/S) on devices that
 * expose it; the param just stays at its 0.0 default for those that don't. */
esp_err_t esp_app_rainmaker_update_power_factor(uint16_t short_address, uint8_t endpoint, float pf);

/* Start periodic Electrical Measurement + Metering polling for a
 * measurement-only energy meter (no relay). Same idea as
 * esp_app_rainmaker_start_plug_polling() but also reads ReactivePower/
 * ApparentPower/PowerFactor and both Metering summation attributes
 * (Delivered + Received) instead of just the plug's 3+1. */
/* Request AC scaling factors (Voltage/Current/Power multiplier+divisor)
 * from a device. Sends immediately, then retries a bounded couple more
 * times a few seconds apart purely during this boot-time window, then
 * stops for good -- guards against a single dropped response without
 * ever re-requesting on the recurring poll cycle. Call once at
 * registration/resume for any device with cluster 0x0B04. */
void esp_app_rainmaker_request_elec_scaling(uint16_t short_addr, uint8_t endpoint);

esp_err_t esp_app_rainmaker_start_meter_polling(uint16_t short_address, uint8_t endpoint);

/* Update a string setting param on plug (indicator_mode, power_outage_memory) */
esp_err_t esp_app_rainmaker_update_plug_setting(uint16_t short_address, uint8_t endpoint,
                                                  const char *param_name, const char *value);

/* Update a bool setting param on plug (child_lock) */
esp_err_t esp_app_rainmaker_update_plug_bool(uint16_t short_address, uint8_t endpoint,
                                               const char *param_name, bool value);

/* Energy update (kWh, float) — from seMetering cluster 0x0702 attr 0x0000 */
esp_err_t esp_app_rainmaker_update_energy(uint16_t short_address, uint8_t endpoint, float kwh);

/* Energy received (kWh, float) — bidirectional/exported energy, from
 * seMetering cluster 0x0702 attr 0x0001 (CurrentSummationReceived). Only
 * meaningful for devices that can export (our 2-channel CT meter); smart
 * plugs never populate this. */
esp_err_t esp_app_rainmaker_update_energy_received(uint16_t short_address, uint8_t endpoint, float kwh);
esp_err_t esp_app_rainmaker_update_meter_temp(uint16_t short_address, uint8_t endpoint, float celsius);

/* Temperature update (°C, float) */
esp_err_t esp_app_rainmaker_update_temperature(uint16_t short_address,
                                                uint8_t  endpoint,
                                                float    celsius);

/* Humidity update (%, float) */
esp_err_t esp_app_rainmaker_update_humidity(uint16_t short_address,
                                             uint8_t  endpoint,
                                             float    percent);

/* Queue a ZCL write attribute for a sleepy device — sent on next device wake.
 * Same pattern as Z2M sendWhen:'active'. Last-write-wins per attr_id. */
esp_err_t esp_app_rainmaker_queue_zcl_write(uint16_t short_address, uint8_t endpoint,
                                             uint16_t cluster_id, uint16_t attr_id,
                                             uint8_t attr_type,
                                             const uint8_t *value, uint8_t value_len);

/* Flush all pending ZCL writes for a device — call when any frame arrives
 * from the device (it is awake at that moment). */
esp_err_t esp_app_rainmaker_flush_pending_writes(uint16_t short_address, uint8_t endpoint);

/* Update sensitivity param in RainMaker (0=low,1=medium,2=high) */
esp_err_t esp_app_rainmaker_update_sensitivity(uint16_t short_address, uint8_t endpoint,
                                                uint8_t value);

/* Update keep_time param in RainMaker (0=10s,1=30s,2=60s,3=120s) */
esp_err_t esp_app_rainmaker_update_keeptime(uint16_t short_address, uint8_t endpoint,
                                             uint8_t value);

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