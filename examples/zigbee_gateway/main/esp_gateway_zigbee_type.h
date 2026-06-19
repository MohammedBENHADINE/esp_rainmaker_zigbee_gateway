/* Zigbee Gateway Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#pragma once
#include <esp_rmaker_core.h>
#include <esp_zigbee_core.h>
#include <esp_timer.h>

#define ZB_IC_KEY_SIZE  16

/* Custom device type sentinels (beyond the standard ESP_ZB_HA_* IDs) */
#define ZB_DEVICE_TYPE_PIR_LUX       0x0A01   /* PIR motion + illuminance */
#define ZB_DEVICE_TYPE_TEMP_HUMIDITY 0x0A02   /* Temperature (+ humidity) */
#define ZB_DEVICE_TYPE_WATER_LEAK    0x0A03   /* IAS Zone type: water/flood */
#define ZB_DEVICE_TYPE_MOTION        0x0A04   /* IAS Zone type: motion only */
#define ZB_DEVICE_TYPE_FIRE          0x0A05   /* IAS Zone type: fire/smoke */
#define ZB_DEVICE_TYPE_ENERGY_METER  0x0A06   /* Electrical Measurement +/or */

/* IAS Zone Type attribute values (cluster 0x0500, attr 0x0001) */
#define ZB_IAS_ZONE_TYPE_MOTION      0x000D
#define ZB_IAS_ZONE_TYPE_CONTACT     0x0115   /* door/window */
#define ZB_IAS_ZONE_TYPE_FIRE        0x0028
#define ZB_IAS_ZONE_TYPE_WATER       0x002A

typedef struct esp_zigbee_ic_mac_address_s {
    uint8_t ic[ZB_IC_KEY_SIZE + 2];
    esp_zb_ieee_addr_t addr;
} esp_zigbee_ic_mac_address_t;

typedef struct device_params_s {
    esp_zb_ieee_addr_t ieee_addr;
    uint8_t  endpoint;
    uint16_t short_addr;
    uint8_t  retry_count;  /* simple_desc retry counter */
} device_params_t;

/* Pending ZCL write attribute command — queued until device wakes up.
 * Used for sleepy devices (PIR, door sensor) where writes must be deferred
 * to a moment when the device is actively transmitting (sendWhen: 'active').
 * Same pattern as Z2M's ZM35HQ_attr toZigbee converter. */
typedef struct pending_zcl_write_s {
    uint16_t cluster_id;
    uint16_t attr_id;
    uint8_t  attr_type;
    uint8_t  value[8];
    uint8_t  value_len;
    struct pending_zcl_write_s *next;
} pending_zcl_write_t;

/* Electrical measurement scaling factors (read from device on join) */
typedef struct {
    uint16_t voltage_multiplier;    /* ACVoltageMultiplier 0x0600 */
    uint16_t voltage_divisor;       /* ACVoltageDivisor    0x0601 */
    uint16_t current_multiplier;    /* ACCurrentMultiplier 0x0602 */
    uint16_t current_divisor;       /* ACCurrentDivisor    0x0603 */
    uint16_t power_multiplier;      /* ACPowerMultiplier   0x0604 */
    uint16_t power_divisor;         /* ACPowerDivisor      0x0605 */
} elec_scaling_t;

typedef struct esp_rainmaker_gateway_end_device_list_s {
    esp_rmaker_device_t              *device;
    uint16_t                          device_type;
    device_params_t                   zigbee_info;
    bool                              attribute_value;
    pending_zcl_write_t              *pending_writes;  /* queued ZCL writes, sent on next wake */
    elec_scaling_t                    elec_scale;      /* for smart plugs */
    esp_timer_handle_t                poll_timer;      /* NULL = not polling */
    struct esp_rainmaker_gateway_end_device_list_s *next;
} esp_rainmaker_gateway_joining_device_list_t;