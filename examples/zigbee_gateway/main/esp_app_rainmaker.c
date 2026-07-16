/* Zigbee Gateway Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#include "esp_check.h"
#include "sdkconfig.h"
#include <esp_log.h>
#include <esp_err.h>
#include <nvs_flash.h>
#include <app_network.h>
#include <app_insights.h>
#include <esp_app_rainmaker.h>
#include <iot_button.h>
#include <esp_rmaker_utils.h>
#include <math.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <esp_rmaker_standard_types.h>
#include <esp_rmaker_standard_params.h>
#include <esp_rmaker_standard_devices.h>
#include <esp_rmaker_schedule.h>
#include <esp_rmaker_scenes.h>
#include <esp_gateway_control.h>
#include "esp_gateway_main.h"
#include "esp_gateway_zigbee_type.h"
#if CONFIG_M5STACK_ZIGBEE_GATEWAY_BOARD
#include "m5display.h"
#endif

/* -----------------------------------------------------------------------
 * Constants
 * --------------------------------------------------------------------- */
#define BUTTON_GPIO          0
#define REBOOT_DELAY         2
#define RESET_DELAY          2
#define ZIGBEE_GATEWAY_INFO_PART_NAME  "nvs"
#define ZIGBEE_GATEWAY_NAMESPACE       "zggw"
#define ZIGBEE_GATEWAY_DEVICE_TYPE_KEY     "type_%04x_%d"
#define ZIGBEE_GATEWAY_DEVICE_ADDRS_KEY    "addr"
#define ZIGBEE_MAX_DEVICE_COUNT  16

/* device_addrs[] used to store bare short addresses, which silently
 * collapsed multi-endpoint devices that share one short address (e.g. a
 * 2-channel energy meter with EP1 + EP2 on the same node) into a single
 * slot -- registering the second endpoint overwrote the first endpoint's
 * NVS entry ("ep_<addr>"/"type_<addr>" were keyed by short_addr only),
 * losing it on the next reboot. Pack (short_addr, endpoint) together so
 * each endpoint gets its own slot and its own NVS key. */
#define DEVICE_ADDR_SENTINEL     0xFFFFFFFFUL
#define PACK_ADDR_EP(addr, ep)   (((uint32_t)(uint16_t)(addr) << 8) | (uint8_t)(ep))
#define UNPACK_ADDR(v)           ((uint16_t)((v) >> 8))
#define UNPACK_EP(v)             ((uint8_t)((v) & 0xFF))

/* RainMaker parameter names */
#define PARAM_DOOR_STATUS    "Door Status"
#define PARAM_MOTION         "Motion"
#define PARAM_TEMPERATURE    "Temperature"
#define PARAM_HUMIDITY       "Humidity"
#define PARAM_ILLUMINANCE    "Illuminance"
#define PARAM_BATTERY        "Battery"
#define PARAM_SENSITIVITY    "Sensitivity"
#define PARAM_KEEP_TIME      "Keep Time"
#define PARAM_DELETE         "Delete device"
#define PARAM_ENERGY         "Energy (kWh)"
#define PARAM_ENERGY_RESET   "Reset Energy"
#define PARAM_ENERGY_RECEIVED "Energy Received (kWh)"
#define PARAM_POWER_FACTOR   "Power Factor"
#define PARAM_BOARD_TEMP     "Board Temp (C)"

static const char *TAG = "esp_app_rainmaker";

static uint8_t  device_count = 0;
static uint32_t device_addrs[ZIGBEE_MAX_DEVICE_COUNT];
static bool     home_mode = false;  /* when true, motion alerts are suppressed */

esp_rmaker_device_t                    *zigbee_gw_device;
esp_rainmaker_gateway_joining_device_list_t *end_device_list = NULL;

/* -----------------------------------------------------------------------
 * NVS helpers (unchanged from original)
 * --------------------------------------------------------------------- */

uint8_t get_zigbee_device_count(void) { return device_count; }

static esp_err_t app_gateway_store_device_info(uint16_t short_addr, uint8_t endpoint, uint16_t device_type)
{
    esp_err_t err;
    nvs_handle_t handle;
    err = nvs_open_from_partition(ZIGBEE_GATEWAY_INFO_PART_NAME, ZIGBEE_GATEWAY_NAMESPACE,
                                  NVS_READWRITE, &handle);
    ESP_RETURN_ON_ERROR(err, TAG, "NVS open failed");
    char key[24];
    snprintf(key, sizeof(key), ZIGBEE_GATEWAY_DEVICE_TYPE_KEY, short_addr, endpoint);
    nvs_set_blob(handle, key, &device_type, sizeof(device_type));
    nvs_commit(handle);
    nvs_close(handle);
    return ESP_OK;
}

static esp_err_t app_gateway_remove_device_info(uint16_t short_addr, uint8_t endpoint)
{
    esp_err_t err;
    nvs_handle_t handle;
    err = nvs_open_from_partition(ZIGBEE_GATEWAY_INFO_PART_NAME, ZIGBEE_GATEWAY_NAMESPACE,
                                  NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    char key[24];
    snprintf(key, sizeof(key), ZIGBEE_GATEWAY_DEVICE_TYPE_KEY, short_addr, endpoint);
    nvs_erase_key(handle, key);
    nvs_commit(handle);
    nvs_close(handle);
    return ESP_OK;
}

static esp_err_t app_gateway_read_device_info(uint16_t short_addr, uint8_t endpoint, uint16_t *device_type)
{
    esp_err_t err;
    nvs_handle_t handle;
    err = nvs_open_from_partition(ZIGBEE_GATEWAY_INFO_PART_NAME, ZIGBEE_GATEWAY_NAMESPACE,
                                  NVS_READONLY, &handle);
    if (err != ESP_OK) return err;
    char key[24];
    size_t len = sizeof(*device_type);
    snprintf(key, sizeof(key), ZIGBEE_GATEWAY_DEVICE_TYPE_KEY, short_addr, endpoint);
    err = nvs_get_blob(handle, key, device_type, &len);
    nvs_close(handle);
    return err;
}

static esp_err_t app_gateway_store_device_addrs(void)
{
    esp_err_t err;
    nvs_handle_t handle;
    err = nvs_open_from_partition(ZIGBEE_GATEWAY_INFO_PART_NAME, ZIGBEE_GATEWAY_NAMESPACE,
                                  NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    nvs_set_blob(handle, ZIGBEE_GATEWAY_DEVICE_ADDRS_KEY, device_addrs, sizeof(device_addrs));
    nvs_commit(handle);
    nvs_close(handle);
    return ESP_OK;
}

static esp_err_t app_gateway_read_device_addrs(void)
{
    esp_err_t err;
    nvs_handle_t handle;
    err = nvs_open_from_partition(ZIGBEE_GATEWAY_INFO_PART_NAME, ZIGBEE_GATEWAY_NAMESPACE,
                                  NVS_READONLY, &handle);
    if (err != ESP_OK) return err;
    size_t len = sizeof(device_addrs);
    err = nvs_get_blob(handle, ZIGBEE_GATEWAY_DEVICE_ADDRS_KEY, device_addrs, &len);
    nvs_close(handle);
    if (err != ESP_OK || len != sizeof(device_addrs)) {
        /* Missing, or wrong size -- e.g. upgrading from older firmware
         * that stored bare 16-bit short addresses instead of packed
         * (addr,endpoint) pairs. Don't risk decoding old/partial bytes
         * into bogus entries -- start with a clean slate. Previously
         * joined devices simply need to rejoin once after this update. */
        for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) device_addrs[i] = DEVICE_ADDR_SENTINEL;
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * Network open/close timer
 * --------------------------------------------------------------------- */

#if !CONFIG_ZIGBEE_INSTALLCODE_ENABLED
static esp_timer_handle_t zigbee_network_open_timer_handle = NULL;
static uint64_t zigbee_network_open_timeout_us =
    ESP_ZIGBEE_GATWAY_OPEN_NETWORK_DEFAULT_TIME * 1000ULL * 1000ULL;

static void esp_rainmaker_update_zigbee_add_device_state(bool new_state);

static void zigbee_open_network_timer_stop(void *arg)
{
    esp_rainmaker_update_zigbee_add_device_state(false);
    ESP_LOGI(TAG, "Zigbee gateway network closed");
    esp_timer_stop(zigbee_network_open_timer_handle);
    esp_timer_delete(zigbee_network_open_timer_handle);
    zigbee_network_open_timer_handle = NULL;
#if CONFIG_M5STACK_ZIGBEE_GATEWAY_BOARD
    bool flag = false;
    esp_event_post(M5STACK_DISPLAY_EVENT, DISPLAY_ZIGBEE_ADD_DEVICE_STATE, &flag, sizeof(flag), portMAX_DELAY);
#endif
}

static esp_err_t zigbee_network_close_start_timer(void)
{
    esp_timer_create_args_t conf = {
        .callback        = zigbee_open_network_timer_stop,
        .arg             = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "zb_net_close",
    };
    if (esp_timer_create(&conf, &zigbee_network_open_timer_handle) == ESP_OK) {
        esp_timer_start_once(zigbee_network_open_timer_handle, zigbee_network_open_timeout_us);
        ESP_LOGI(TAG, "Zigbee network close after %d seconds",
                 ESP_ZIGBEE_GATWAY_OPEN_NETWORK_DEFAULT_TIME);
        return ESP_OK;
    }
    ESP_LOGE(TAG, "Failed to create zigbee network open timer");
    return ESP_FAIL;
}

static void esp_rainmaker_update_zigbee_add_device_state(bool new_state)
{
    esp_rmaker_param_update_and_notify(
        esp_rmaker_device_get_param_by_name(zigbee_gw_device, ESP_RMAKER_DEF_ADD_ZIGBEE_DEVICE),
        esp_rmaker_bool(new_state));
}

void esp_rainmaker_report_zigbee_add_device_state(bool new_state)
{
    esp_rmaker_param_update_and_report(
        esp_rmaker_device_get_param_by_name(zigbee_gw_device, ESP_RMAKER_DEF_ADD_ZIGBEE_DEVICE),
        esp_rmaker_bool(new_state));
}

void esp_app_enable_zigbee_add_device(void)
{
    ESP_LOGI(TAG, "Zigbee gateway open network for %d second",
             ESP_ZIGBEE_GATWAY_OPEN_NETWORK_DEFAULT_TIME);
    esp_gateway_control_permit_join(ESP_ZIGBEE_GATWAY_OPEN_NETWORK_DEFAULT_TIME);
    if (!zigbee_network_open_timer_handle) {
        zigbee_network_close_start_timer();
    }
}

void esp_app_disable_zigbee_add_device(void)
{
    esp_gateway_control_permit_join(0);
    ESP_LOGI(TAG, "Zigbee gateway network closed");
    if (zigbee_network_open_timer_handle) {
        esp_timer_stop(zigbee_network_open_timer_handle);
        esp_timer_delete(zigbee_network_open_timer_handle);
        zigbee_network_open_timer_handle = NULL;
    }
}
#endif /* !CONFIG_ZIGBEE_INSTALLCODE_ENABLED */

/* -----------------------------------------------------------------------
 * RainMaker device creation helpers
 * --------------------------------------------------------------------- */

esp_rmaker_device_t *esp_rmaker_zigbee_gateway_device_create(const char *dev_name, void *priv_data)
{
    esp_rmaker_device_t *device = esp_rmaker_device_create(dev_name,
                                      ESP_RMAKER_DEVICE_ZIGBEE_GATEWAY, priv_data);
    if (device) {
        esp_rmaker_device_add_param(device,
            esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, dev_name));
#if CONFIG_ZIGBEE_INSTALLCODE_ENABLED
        esp_rmaker_param_t *param = esp_rmaker_param_create(
            ESP_RMAKER_DEF_ADD_ZIGBEE_DEVICE, ESP_RMAKER_PARAM_ADD_ZIGBEE_DEVICE,
            esp_rmaker_str(""), PROP_FLAG_READ | PROP_FLAG_WRITE);
        esp_rmaker_param_add_ui_type(param, ESP_RMAKER_UI_QR_SCAN);
#else
        esp_rmaker_param_t *param = esp_rmaker_param_create(
            ESP_RMAKER_DEF_ADD_ZIGBEE_DEVICE, ESP_RMAKER_PARAM_ADD_ZIGBEE_DEVICE,
            esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_WRITE);
        esp_rmaker_param_add_ui_type(param, ESP_RMAKER_UI_TOGGLE);
#endif
        esp_rmaker_device_add_param(device, param);
    }
    return device;
}

/* -----------------------------------------------------------------------
 * zigbee_device_write_cb — handles Delete and On/Off from cloud
 * --------------------------------------------------------------------- */

static void leave_cb(esp_zb_zdp_status_t zdo_status, void *user_ctx)
{
    uint16_t *short_addr = (uint16_t *)user_ctx;
    if (zdo_status == ESP_ZB_ZDP_STATUS_SUCCESS)
        ESP_LOGI(TAG, "Device 0x%04X has left", *short_addr);
    free(user_ctx);
}

static esp_err_t zigbee_device_write_cb(const esp_rmaker_device_t *device,
                                         const esp_rmaker_param_t  *param,
                                         const esp_rmaker_param_val_t val,
                                         void *priv_data,
                                         esp_rmaker_write_ctx_t *ctx)
{
    const char *param_name = esp_rmaker_param_get_name(param);

    if (strcmp(param_name, ESP_RMAKER_DEF_POWER_NAME) == 0) {
        /* On/Off light/plug control */
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        device_params_t info = {
            .short_addr = (uint16_t)(private_data >> 16),
            .endpoint   = (uint8_t)(private_data),
        };
        esp_gateway_control_light_on_off(val.val.b, &info);
        /* Do not report optimistically — device pushes On/Off state via
         * attribute report (~60ms later) which is the single source of truth. */
        return ESP_OK;
    }

    if (strcmp(param_name, PARAM_SENSITIVITY) == 0) {
        /* Sensitivity → ZCL write attr cluster 0x0500, attr 0x0013
         * (currentZoneSensitivityLevel): 0=low, 1=medium, 2=high
         * Queued and sent on next device wake — Z2M uses sendWhen:'active'. */
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        uint8_t  val_raw;
        if      (strcmp(val.val.s, "Low")    == 0) val_raw = 0;
        else if (strcmp(val.val.s, "Medium") == 0) val_raw = 1;
        else if (strcmp(val.val.s, "High")   == 0) val_raw = 2;
        else { ESP_LOGW(TAG, "Unknown sensitivity: %s", val.val.s); return ESP_OK; }
        esp_app_rainmaker_queue_zcl_write(short_addr, endpoint,
            ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE, 0x0013,
            ESP_ZB_ZCL_ATTR_TYPE_U8, &val_raw, 1);
        esp_rmaker_param_update_and_report(param, val);
        return ESP_OK;
    }

    if (strcmp(param_name, PARAM_KEEP_TIME) == 0) {
        /* Keep time → ZCL write attr cluster 0x0500, attr 0xF001:
         * 0=30s, 1=60s, 2=120s
         * Queued and sent on next device wake — Z2M uses sendWhen:'active'. */
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        uint8_t  val_raw;
        if      (strcmp(val.val.s, "30s")  == 0) val_raw = 0;
        else if (strcmp(val.val.s, "60s")  == 0) val_raw = 1;
        else if (strcmp(val.val.s, "120s") == 0) val_raw = 2;
        else { ESP_LOGW(TAG, "Unknown keep time: %s", val.val.s); return ESP_OK; }
        esp_app_rainmaker_queue_zcl_write(short_addr, endpoint,
            ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE, 0xF001,
            ESP_ZB_ZCL_ATTR_TYPE_U8, &val_raw, 1);
        esp_rmaker_param_update_and_report(param, val);
        return ESP_OK;
    }

    if (strcmp(param_name, PARAM_ENERGY_RESET) == 0) {
        if (!val.val.b) return ESP_OK;
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        /* Step 1: send genBasic resetFactDefault (cmd 0x00) — no payload, no ACK.
         * This is the only confirmed working method for TS011F energy reset.
         * Z2M docs: Cluster 0x00, Command 0, Payload: empty. */
        esp_zb_zcl_custom_cluster_cmd_req_t cmd = {0};
        cmd.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
        cmd.zcl_basic_cmd.dst_endpoint          = endpoint;
        cmd.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
        cmd.address_mode     = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
        cmd.profile_id       = ESP_ZB_AF_HA_PROFILE_ID;
        cmd.cluster_id       = 0x0000;  /* genBasic */
        cmd.custom_cmd_id    = 0x00;    /* resetFactDefault */
        cmd.dis_default_resp = true;
        cmd.direction        = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV;
        cmd.data.type        = ESP_ZB_ZCL_ATTR_TYPE_NULL;
        cmd.data.size        = 0;
        cmd.data.value       = NULL;
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_custom_cluster_cmd_req(&cmd);
        esp_zb_lock_release();
        ESP_LOGI(TAG, "[0x%04X EP%d] Energy reset sent — reading back to verify", short_addr, endpoint);

        /* Step 2: read back currentSummDelivered (seMetering attr 0x0000) to verify.
         * Response arrives in zb_read_attr_resp_handler which will update the
         * Energy param in RainMaker with the new value (should be 0). */
        static uint16_t energy_attr_id = 0x0000;  /* currentSummDelivered */
        esp_zb_zcl_read_attr_cmd_t read_cmd = {0};
        read_cmd.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
        read_cmd.zcl_basic_cmd.dst_endpoint          = endpoint;
        read_cmd.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
        read_cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
        read_cmd.clusterID    = 0x0702;  /* seMetering */
        read_cmd.attr_number  = 1;
        read_cmd.attr_field   = &energy_attr_id;
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_read_attr_cmd_req(&read_cmd);
        esp_zb_lock_release();

        esp_rmaker_param_update_and_report(param, esp_rmaker_bool(false));
        return ESP_OK;
    }

    if (strcmp(param_name, "Power Outage Memory") == 0) {
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        /* cluster 0x0006 (genOnOff), attr 0x8002 (Power On State):
         * 0=off, 1=on, 2=last (restore)
         * Type: enum8 (0x30) — different from child lock which is bool (0x10).
         * Confirmed from ZHA zigpy discussion #823 full TS011F attr map. */
        static uint8_t attr_val_mem;
        static esp_zb_zcl_attribute_t attr_field_mem;
        if      (strcmp(val.val.s, "off")     == 0) attr_val_mem = 0;
        else if (strcmp(val.val.s, "on")      == 0) attr_val_mem = 1;
        else if (strcmp(val.val.s, "restore") == 0) attr_val_mem = 2;
        else { ESP_LOGW(TAG, "Unknown power memory: %s", val.val.s); return ESP_OK; }
        attr_field_mem.id                  = 0x8002;
        attr_field_mem.data.type           = ESP_ZB_ZCL_ATTR_TYPE_8BIT_ENUM;  /* 0x30 */
        attr_field_mem.data.size           = sizeof(uint8_t);
        attr_field_mem.data.value          = &attr_val_mem;
        esp_zb_zcl_write_attr_cmd_t wcmd = {
            .zcl_basic_cmd.dst_addr_u.addr_short = short_addr,
            .zcl_basic_cmd.dst_endpoint          = endpoint,
            .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
            .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
            .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
            .clusterID    = ESP_ZB_ZCL_CLUSTER_ID_ON_OFF,
            .attr_number  = 1,
            .attr_field   = &attr_field_mem,
        };
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_write_attr_cmd_req(&wcmd);
        esp_zb_lock_release();
        ESP_LOGI(TAG, "[0x%04X EP%d] Power Outage Memory → %s (raw=%d) [cluster=0x0006 attr=0x8002 type=enum8]",
                 short_addr, endpoint, val.val.s, attr_val_mem);
        esp_rmaker_param_update_and_report(param, val);
        return ESP_OK;
    }

    if (strcmp(param_name, "Indicator Mode") == 0) {
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        /* cluster 0x0006 (genOnOff), attr 0x8001 (Backlight Mode):
         * 0=off, 1=mode1 (off/on), 2=mode2 (on/off)
         * Type: enum8 (0x30) — same cluster as child lock (0x8000) which uses bool.
         * Confirmed from ZHA zigpy discussion #823 full TS011F attr map. */
        static uint8_t attr_val_ind;
        static esp_zb_zcl_attribute_t attr_field_ind;
        if      (strcmp(val.val.s, "off")    == 0) attr_val_ind = 0;
        else if (strcmp(val.val.s, "off/on") == 0) attr_val_ind = 1;
        else if (strcmp(val.val.s, "on/off") == 0) attr_val_ind = 2;
        else if (strcmp(val.val.s, "on")     == 0) attr_val_ind = 2;
        else { ESP_LOGW(TAG, "Unknown indicator mode: %s", val.val.s); return ESP_OK; }
        attr_field_ind.id                  = 0x8001;
        attr_field_ind.data.type           = ESP_ZB_ZCL_ATTR_TYPE_8BIT_ENUM;  /* 0x30 */
        attr_field_ind.data.size           = sizeof(uint8_t);
        attr_field_ind.data.value          = &attr_val_ind;
        esp_zb_zcl_write_attr_cmd_t wcmd = {
            .zcl_basic_cmd.dst_addr_u.addr_short = short_addr,
            .zcl_basic_cmd.dst_endpoint          = endpoint,
            .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
            .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
            .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
            .clusterID    = ESP_ZB_ZCL_CLUSTER_ID_ON_OFF,
            .attr_number  = 1,
            .attr_field   = &attr_field_ind,
        };
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_write_attr_cmd_req(&wcmd);
        esp_zb_lock_release();
        ESP_LOGI(TAG, "[0x%04X EP%d] Indicator Mode → %s (raw=%d) [cluster=0x0006 attr=0x8001 type=enum8]",
                 short_addr, endpoint, val.val.s, attr_val_ind);
        esp_rmaker_param_update_and_report(param, val);
        return ESP_OK;
    }

    if (strcmp(param_name, "Child Lock") == 0) {
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        /* cluster 0x0006 (genOnOff), attr 0x8000: 0=unlock, 1=lock (bool)
         * Confirmed by Tasmota sniffer on TS011F (Tasmota discussion #14727)
         * and Tuya developer docs for TS011F smart plug cluster. */
        static uint8_t attr_val_lock;
        static esp_zb_zcl_attribute_t attr_field_lock;
        attr_val_lock = val.val.b ? 1 : 0;
        attr_field_lock.id                  = 0x8000;  /* child lock / tuyaChildLock */
        attr_field_lock.data.type           = ESP_ZB_ZCL_ATTR_TYPE_BOOL;
        attr_field_lock.data.size           = sizeof(uint8_t);
        attr_field_lock.data.value          = &attr_val_lock;
        esp_zb_zcl_write_attr_cmd_t wcmd = {
            .zcl_basic_cmd.dst_addr_u.addr_short = short_addr,
            .zcl_basic_cmd.dst_endpoint          = endpoint,
            .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
            .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
            .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
            .clusterID    = ESP_ZB_ZCL_CLUSTER_ID_ON_OFF,  /* 0x0006 */
            .attr_number  = 1,
            .attr_field   = &attr_field_lock,
        };
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_write_attr_cmd_req(&wcmd);
        esp_zb_lock_release();
        ESP_LOGI(TAG, "[0x%04X EP%d] Child Lock → %s [cluster=0x0006 attr=0x8000]",
                 short_addr, endpoint, val.val.b ? "LOCK" : "UNLOCK");
        esp_rmaker_param_update_and_report(param, val);
        return ESP_OK;
    }

    if (strcmp(param_name, PARAM_DELETE) == 0) {
        /* Trigger sends true then false — only act on true */
        if (!val.val.b) return ESP_OK;

        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        device_params_t info = {
            .short_addr = (uint16_t)(private_data >> 16),
            .endpoint   = (uint8_t)(private_data),
        };

        /* Tell the Zigbee device to leave (best-effort, ignore if unreachable) */
        esp_zb_ieee_addr_t ieee_addr;
        if (esp_zb_ieee_address_by_short(info.short_addr, ieee_addr) == ESP_OK) {
            esp_zb_zdo_mgmt_leave_req_param_t cmd = {
                .dst_nwk_addr    = info.short_addr,
                .rejoin          = 0,
                .remove_children = 1,
            };
            memcpy(cmd.device_address, ieee_addr, sizeof(ieee_addr));
            uint16_t *addr_copy = malloc(sizeof(uint16_t));
            if (addr_copy) {
                *addr_copy = info.short_addr;
                esp_zb_lock_acquire(portMAX_DELAY);
                esp_zb_zdo_device_leave_req(&cmd, leave_cb, addr_copy);
                esp_zb_lock_release();
            }
        }

        /* Remove from NVS and linked list */
        esp_rainmaker_gateway_joining_device_list_t *curr = end_device_list, *pre = NULL;
        while (curr) {
            if (curr->zigbee_info.short_addr == info.short_addr &&
                curr->zigbee_info.endpoint   == info.endpoint) {
                for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) {
                    if (device_addrs[i] == PACK_ADDR_EP(info.short_addr, info.endpoint)) {
                        device_addrs[i] = DEVICE_ADDR_SENTINEL; break;
                    }
                }
                device_count--;
                app_gateway_store_device_addrs();
                app_gateway_remove_device_info(info.short_addr, info.endpoint);

                /* Remove from node — do NOT call esp_rmaker_device_delete()
                 * here because we are inside the device's own write callback;
                 * deleting it now causes a use-after-free crash in the
                 * RainMaker framework.  The node_remove call is enough to
                 * hide it from the app; memory is small and intentionally leaked. */
                esp_rmaker_node_remove_device(esp_rmaker_get_node(), curr->device);
                esp_rmaker_report_node_details();

                if (pre) pre->next = curr->next;
                else      end_device_list = curr->next;
                free(curr);
                ESP_LOGI(TAG, "Removed device 0x%04X", info.short_addr);
#if CONFIG_M5STACK_ZIGBEE_GATEWAY_BOARD
                esp_event_post(M5STACK_DISPLAY_EVENT, DISPLAY_ZIGBEE_DEVICE_COUNT_EVENT,
                               &device_count, sizeof(device_count), portMAX_DELAY);
#endif
                break;
            }
            pre = curr; curr = curr->next;
        }
        return ESP_OK;
    }
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * Gateway write_cb — handles Add_zigbee_device toggle
 * --------------------------------------------------------------------- */

static esp_err_t write_cb(const esp_rmaker_device_t *device,
                           const esp_rmaker_param_t  *param,
                           const esp_rmaker_param_val_t val,
                           void *priv_data,
                           esp_rmaker_write_ctx_t *ctx)
{
    if (ctx) ESP_LOGI(TAG, "Received write request via : %s",
                      esp_rmaker_device_cb_src_to_str(ctx->src));

    const char *param_name = esp_rmaker_param_get_name(param);
    ESP_LOGI(TAG, "Received device=%s param=%s",
             esp_rmaker_device_get_name(device), param_name);

    if (strcmp(param_name, "Home Mode") == 0) {
        home_mode = val.val.b;
        ESP_LOGI(TAG, "Home Mode: %s — motion alerts %s",
                 home_mode ? "ON" : "OFF",
                 home_mode ? "SUPPRESSED" : "ACTIVE");
        esp_rmaker_param_update_and_report(param, val);
        return ESP_OK;
    }

    if (strcmp(param_name, ESP_RMAKER_DEF_ADD_ZIGBEE_DEVICE) == 0) {
#if CONFIG_ZIGBEE_INSTALLCODE_ENABLED
        esp_zigbee_ic_mac_address_t *ic = malloc(sizeof(*ic));
        if (esp_zb_prase_ic_obj(val.val.s, ic) == ESP_OK) {
            esp_gateway_control_permit_join(ESP_ZIGBEE_GATWAY_OPEN_NETWORK_DEFAULT_TIME);
            esp_gateway_control_secur_ic_add(ic, ESP_ZB_IC_TYPE_128);
        } else {
            ESP_LOGE(TAG, "Failed to parse install code");
        }
        free(ic);
#else
        if (val.val.b) esp_app_enable_zigbee_add_device();
        else           esp_app_disable_zigbee_add_device();
#if CONFIG_M5STACK_ZIGBEE_GATEWAY_BOARD
        esp_event_post(M5STACK_DISPLAY_EVENT, DISPLAY_ZIGBEE_ADD_DEVICE_STATE,
                       &val.val.b, sizeof(val.val.b), portMAX_DELAY);
#endif
#endif
    }
    esp_rmaker_param_update_and_report(param, val);
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * Add end device — creates the right RainMaker device per type
 * --------------------------------------------------------------------- */

/* Defined further down in this file; forward-declared here since
 * esp_app_rainmaker_add_end_device() (right below) needs it, and this is
 * the earliest point in the file anything needs it. */
static esp_rainmaker_gateway_joining_device_list_t *find_device(uint16_t short_address, uint8_t endpoint);
static esp_rainmaker_gateway_joining_device_list_t *find_device_by_ieee(const uint8_t *ieee_addr, uint8_t endpoint);
static void telemetry_stage_update(esp_rmaker_param_t *param, esp_rmaker_param_val_t val);

static esp_err_t esp_app_rainmaker_add_end_device(uint16_t device_type,
                                                    uint16_t short_address,
                                                    uint8_t  endpoint,
                                                    bool     storage)
{
    /* This is the one place that actually creates a device node -- both
     * the live-join path (via esp_app_rainmaker_add_joining_device(),
     * which already deduped before calling here) AND resume_device()
     * (which calls straight in here, with NO dedup of its own) end up
     * here. Without this check, a device resuming from NVS at boot and
     * that same physical device sending a fresh announce shortly after
     * (routine right after a coordinator restart) could each create their
     * own separate node for the same (short_addr, endpoint) -- two node
     * entries, one still holding default electrical scaling and one
     * holding the real values, with polling and scale-factor updates
     * potentially landing on different entries depending on find_device()
     * timing. That's a coherent explanation for scaling staying wrong
     * (e.g. Voltage read 10x too high) indefinitely instead of
     * self-correcting on the next poll cycle. */
    if (find_device(short_address, endpoint)) {
        ESP_LOGI(TAG, "Device 0x%04X EP%d already has a node -- not creating a duplicate",
                 short_address, endpoint);
        return ESP_OK;
    }

    char device_name[50];
    uint32_t *priv = malloc(sizeof(uint32_t));
    if (!priv) return ESP_ERR_NO_MEM;
    *priv = ((uint32_t)short_address << 16U) | endpoint;

    esp_rmaker_device_t *device = NULL;

    switch (device_type) {

    /* ── On/Off light / smart plug ── */
    case ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID:
        snprintf(device_name, sizeof(device_name), "Light_0x%04X_%d", short_address, endpoint);
        device = esp_rmaker_lightbulb_device_create(device_name, (void *)priv, false);
        if (device) {
            /* Power monitoring params — present on smart plugs (TS011F etc.)
             * Note: lightbulb_device_create already adds "Power" (on/off bool).
             * We use "Active Power" for wattage to avoid collision. */
            esp_rmaker_param_t *pp = esp_rmaker_param_create(
                "Active Power", NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pp, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pp);
            esp_rmaker_param_t *pc = esp_rmaker_param_create(
                "Current", NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pc, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pc);
            esp_rmaker_param_t *pv = esp_rmaker_param_create(
                "Voltage", NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pv, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pv);
            /* Energy counter (kWh) from seMetering cluster */
            esp_rmaker_param_t *pe = esp_rmaker_param_create(
                PARAM_ENERGY, NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pe, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pe);
            esp_rmaker_param_t *pr = esp_rmaker_param_create(
                PARAM_ENERGY_RESET, NULL, esp_rmaker_bool(false),
                PROP_FLAG_READ | PROP_FLAG_WRITE);
            esp_rmaker_param_add_ui_type(pr, ESP_RMAKER_UI_TRIGGER);
            esp_rmaker_device_add_param(device, pr);
            /* Power outage memory — cluster 0x0006 attr 0x8002 (enum8) */
            esp_rmaker_param_t *pmem = esp_rmaker_param_create(
                "Power Outage Memory", NULL,
                esp_rmaker_str("off"), PROP_FLAG_READ | PROP_FLAG_WRITE);
            static const char *mem_list[] = {"off", "on", "restore"};
            esp_rmaker_param_add_valid_str_list(pmem, mem_list, 3);
            esp_rmaker_param_add_ui_type(pmem, ESP_RMAKER_UI_DROPDOWN);
            esp_rmaker_device_add_param(device, pmem);
            /* Indicator LED mode — cluster 0x0006 attr 0x8001 (enum8) */
            esp_rmaker_param_t *pind = esp_rmaker_param_create(
                "Indicator Mode", NULL,
                esp_rmaker_str("off/on"), PROP_FLAG_READ | PROP_FLAG_WRITE);
            static const char *ind_list[] = {"off", "off/on", "on/off"};
            esp_rmaker_param_add_valid_str_list(pind, ind_list, 3);
            esp_rmaker_param_add_ui_type(pind, ESP_RMAKER_UI_DROPDOWN);
            esp_rmaker_device_add_param(device, pind);
            /* Child lock — cluster 0x0006 attr 0x8000 (bool) */
            esp_rmaker_param_t *plock = esp_rmaker_param_create(
                "Child Lock", NULL,
                esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_WRITE);
            esp_rmaker_param_add_ui_type(plock, ESP_RMAKER_UI_TOGGLE);
            esp_rmaker_device_add_param(device, plock);
            /* Over Current Alarm — cluster 0x0006 attr 0x8003 (bool, read-only) */
            esp_rmaker_param_t *poc = esp_rmaker_param_create(
                "Overcurrent Alarm", NULL,
                esp_rmaker_bool(false), PROP_FLAG_READ);
            esp_rmaker_param_add_ui_type(poc, ESP_RMAKER_UI_TOGGLE);
            esp_rmaker_device_add_param(device, poc);
        }
        break;

    /* ── Energy meter (measurement-only, no relay) ──
     * Same Electrical Measurement + Metering data as the smart-plug case
     * above, minus anything relay-related, plus the three attributes the
     * plug case never bothered with (most plugs don't report them) and
     * the bidirectional "Energy Received" counter. Generic sensor
     * template since there's no RainMaker "energy meter" device type —
     * same choice already made here for water-leak/motion/etc. below. */
    case ZB_DEVICE_TYPE_ENERGY_METER:
        snprintf(device_name, sizeof(device_name), "Meter_0x%04X_%d", short_address, endpoint);
        device = esp_rmaker_device_create(device_name, "esp.device.sensor", (void *)priv);
        if (device) {
            esp_rmaker_device_add_param(device,
                esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, device_name));

            esp_rmaker_param_t *pv = esp_rmaker_param_create(
                "Voltage", NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pv, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pv);

            esp_rmaker_param_t *pc = esp_rmaker_param_create(
                "Current", NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pc, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pc);

            esp_rmaker_param_t *pp = esp_rmaker_param_create(
                "Active Power", NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pp, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pp);

            esp_rmaker_param_t *ppf = esp_rmaker_param_create(
                PARAM_POWER_FACTOR, NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(ppf, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, ppf);

            esp_rmaker_param_t *pe = esp_rmaker_param_create(
                PARAM_ENERGY, NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pe, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pe);

            esp_rmaker_param_t *per = esp_rmaker_param_create(
                PARAM_ENERGY_RECEIVED, NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(per, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, per);

            esp_rmaker_param_t *pbt = esp_rmaker_param_create(
                PARAM_BOARD_TEMP, NULL, esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pbt, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pbt);
        }
        break;

    /* ── Door / window sensor ── */
    case ESP_ZB_HA_IAS_ZONE_ID:
        snprintf(device_name, sizeof(device_name), "Door_0x%04X_%d", short_address, endpoint);
        device = esp_rmaker_device_create(device_name, "esp.device.contact-sensor", (void *)priv);
        if (device) {
            esp_rmaker_device_add_param(device,
                esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, device_name));
            esp_rmaker_param_t *p = esp_rmaker_param_create(
                PARAM_DOOR_STATUS, ESP_RMAKER_PARAM_MODE,
                esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_SIMPLE_TIME_SERIES);
            esp_rmaker_param_add_ui_type(p, ESP_RMAKER_UI_TOGGLE);
            esp_rmaker_device_add_param(device, p);
        }
        break;

    /* ── Water leak sensor ── */
    case ZB_DEVICE_TYPE_WATER_LEAK:
        snprintf(device_name, sizeof(device_name), "Leak_0x%04X_%d", short_address, endpoint);
        device = esp_rmaker_device_create(device_name, "esp.device.sensor", (void *)priv);
        if (device) {
            esp_rmaker_device_add_param(device,
                esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, device_name));
            esp_rmaker_param_t *p = esp_rmaker_param_create(
                "Leak", ESP_RMAKER_PARAM_MODE,
                esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_SIMPLE_TIME_SERIES);
            esp_rmaker_param_add_ui_type(p, ESP_RMAKER_UI_TOGGLE);
            esp_rmaker_device_add_param(device, p);
        }
        break;

    /* ── Motion only sensor ── */
    case ZB_DEVICE_TYPE_MOTION:
        snprintf(device_name, sizeof(device_name), "Motion_0x%04X_%d", short_address, endpoint);
        device = esp_rmaker_device_create(device_name, "esp.device.sensor", (void *)priv);
        if (device) {
            esp_rmaker_device_add_param(device,
                esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, device_name));
            esp_rmaker_param_t *p = esp_rmaker_param_create(
                PARAM_MOTION, ESP_RMAKER_PARAM_MODE,
                esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_SIMPLE_TIME_SERIES);
            esp_rmaker_param_add_ui_type(p, ESP_RMAKER_UI_TOGGLE);
            esp_rmaker_device_add_param(device, p);
        }
        break;

    /* ── PIR + Illuminance sensor ── */
    case ZB_DEVICE_TYPE_PIR_LUX:
        snprintf(device_name, sizeof(device_name), "PIR_0x%04X_%d", short_address, endpoint);
        device = esp_rmaker_device_create(device_name, "esp.device.sensor", (void *)priv);
        if (device) {
            esp_rmaker_device_add_param(device,
                esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, device_name));
            esp_rmaker_param_t *pm = esp_rmaker_param_create(
                PARAM_MOTION, ESP_RMAKER_PARAM_MODE,
                esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_SIMPLE_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pm, ESP_RMAKER_UI_TOGGLE);
            esp_rmaker_device_add_param(device, pm);
            esp_rmaker_param_t *pi = esp_rmaker_param_create(
                PARAM_ILLUMINANCE, NULL,
                esp_rmaker_int(0), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pi, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pi);
            /* Sensitivity: selectable list — writable */
            esp_rmaker_param_t *ps = esp_rmaker_param_create(
                PARAM_SENSITIVITY, NULL,
                esp_rmaker_str("Medium"), PROP_FLAG_READ | PROP_FLAG_WRITE);
            static const char *sens_list[] = {"Low", "Medium", "High"};
            esp_rmaker_param_add_valid_str_list(ps, sens_list, 3);
            esp_rmaker_param_add_ui_type(ps, ESP_RMAKER_UI_DROPDOWN);
            esp_rmaker_device_add_param(device, ps);
            /* Keep time: selectable list — writable (30s/60s/120s only for ZM-35H-Q) */
            esp_rmaker_param_t *pk = esp_rmaker_param_create(
                PARAM_KEEP_TIME, NULL,
                esp_rmaker_str("30s"), PROP_FLAG_READ | PROP_FLAG_WRITE);
            static const char *time_list[] = {"30s", "60s", "120s"};
            esp_rmaker_param_add_valid_str_list(pk, time_list, 3);
            esp_rmaker_param_add_ui_type(pk, ESP_RMAKER_UI_DROPDOWN);
            esp_rmaker_device_add_param(device, pk);
        }
        break;

    /* ── Temperature + Humidity sensor ── */
    case ZB_DEVICE_TYPE_TEMP_HUMIDITY:
        snprintf(device_name, sizeof(device_name), "TempHumi_0x%04X_%d", short_address, endpoint);
        device = esp_rmaker_device_create(device_name, "esp.device.temperature-sensor", (void *)priv);
        if (device) {
            esp_rmaker_device_add_param(device,
                esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, device_name));
            esp_rmaker_param_t *pt = esp_rmaker_param_create(
                PARAM_TEMPERATURE, ESP_RMAKER_PARAM_TEMPERATURE,
                esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(pt, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, pt);
            esp_rmaker_param_t *ph = esp_rmaker_param_create(
                PARAM_HUMIDITY, NULL,
                esp_rmaker_float(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
            esp_rmaker_param_add_ui_type(ph, ESP_RMAKER_UI_TEXT);
            esp_rmaker_device_add_param(device, ph);
        }
        break;

    default:
        ESP_LOGW(TAG, "Unknown device type 0x%04X — not creating RainMaker device", device_type);
        free(priv);
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (!device) { free(priv); return ESP_ERR_NO_MEM; }

    /* Battery % — only for battery-powered devices. Both smart plugs and
     * energy meters are mains-powered (the meter has no battery either,
     * it just also lacks a relay) so both are excluded here. */
    if (device_type != ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID &&
        device_type != ZB_DEVICE_TYPE_ENERGY_METER) {
        esp_rmaker_param_t *bat = esp_rmaker_param_create(
            PARAM_BATTERY, NULL,
            esp_rmaker_int(0), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
        esp_rmaker_param_add_ui_type(bat, ESP_RMAKER_UI_TEXT);
        esp_rmaker_device_add_param(device, bat);
    }

    /* Delete param — trigger button.  Write callback ignores val==false. */
    esp_rmaker_param_t *del = esp_rmaker_param_create(
        PARAM_DELETE, NULL,
        esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_WRITE);
    esp_rmaker_param_add_ui_type(del, ESP_RMAKER_UI_TRIGGER);
    esp_rmaker_device_add_param(device, del);

    /* Link into list */
    esp_rainmaker_gateway_joining_device_list_t *node = malloc(sizeof(*node));
    if (!node) { free(priv); return ESP_ERR_NO_MEM; }
    node->device          = device;
    node->device_type     = device_type;
    node->attribute_value = false;
    node->pending_writes  = NULL;
    node->poll_timer      = NULL;
    /* Default scaling: multiplier=1, divisor=1 (raw value = real value) */
    node->elec_scale.voltage_multiplier = 1;
    node->elec_scale.voltage_divisor    = 1;
    node->elec_scale.current_multiplier = 1;
    node->elec_scale.current_divisor    = 1000; /* current in mA by default */
    node->elec_scale.power_multiplier   = 1;
    node->elec_scale.power_divisor      = 1;
    node->poll_timer                    = NULL;
    node->zigbee_info.endpoint   = endpoint;
    node->zigbee_info.short_addr = short_address;
    node->next            = end_device_list;
    end_device_list       = node;

    esp_rmaker_device_add_cb(device, zigbee_device_write_cb, NULL);
    if (esp_rmaker_node_add_device(esp_rmaker_get_node(), device) != ESP_OK) {
        /* Device object was created locally but never actually attached
         * to the RainMaker node (e.g. name collision) -- its params would
         * never reach the cloud even though polling/etc. would still run
         * against it. Undo the link and bail instead of leaving a
         * phantom device behind. */
        ESP_LOGE(TAG, "[0x%04X EP%d] Failed to add device '%s' to node -- aborting registration",
                 short_address, endpoint, esp_rmaker_device_get_name(device));
        end_device_list = node->next;
        free(node);
        return ESP_FAIL;
    }

    if (storage) {
        bool found_slot = false;
        for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) {
            if (device_addrs[i] == DEVICE_ADDR_SENTINEL) {
                device_addrs[i] = PACK_ADDR_EP(short_address, endpoint);
                found_slot = true;
                break;
            }
        }
        if (!found_slot) { ESP_LOGE(TAG, "No slot for device"); return ESP_ERR_NO_MEM; }
        device_count++;
        app_gateway_store_device_info(short_address, endpoint, device_type);
        app_gateway_store_device_addrs();
    }
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * Public: add joining device
 * --------------------------------------------------------------------- */

esp_err_t esp_app_rainmaker_add_joining_device(uint16_t device_type,
                                                uint16_t short_address,
                                                uint8_t  endpoint,
                                                const uint8_t *ieee_addr)
{
    /* Already exists under this exact (short_addr, endpoint)? */
    for (esp_rainmaker_gateway_joining_device_list_t *c = end_device_list; c; c = c->next) {
        if (c->zigbee_info.short_addr == short_address &&
            c->zigbee_info.endpoint   == endpoint) {
            ESP_LOGI(TAG, "Device 0x%04X EP%d already online", short_address, endpoint);
            return ESP_OK;
        }
    }

    /* Same physical device (same IEEE addr, same endpoint) already known
     * under a DIFFERENT short address? Zigbee short addresses are not
     * permanent -- a reset, dropped association, or re-pair attempt can
     * get a device a brand-new one. Without this check that shows up as
     * a duplicate "ghost" device under the new address while the old
     * entry silently stops updating forever. Migrate in place instead. */
    esp_rainmaker_gateway_joining_device_list_t *existing = find_device_by_ieee(ieee_addr, endpoint);
    if (existing) {
        uint16_t old_addr = existing->zigbee_info.short_addr;
        ESP_LOGI(TAG, "[EP%d] Device rejoined with new short address 0x%04X (was 0x%04X) — "
                      "updating existing device in place, not duplicating",
                 endpoint, short_address, old_addr);

        for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) {
            if (device_addrs[i] == PACK_ADDR_EP(old_addr, endpoint)) {
                device_addrs[i] = PACK_ADDR_EP(short_address, endpoint);
                break;
            }
        }
        app_gateway_remove_device_info(old_addr, endpoint);
        app_gateway_store_device_info(short_address, endpoint, existing->device_type);
        app_gateway_store_device_addrs();

        /* Any running poll timer captured the OLD short address by value
         * inside its own context struct -- stop it here rather than let
         * it keep polling a dead address. The discovery flow that led to
         * this call already re-reads scaling/basic info and will kick
         * off fresh polling under the new address right after. */
        if (existing->poll_timer) {
            esp_timer_stop(existing->poll_timer);
            esp_timer_delete(existing->poll_timer);
            existing->poll_timer = NULL;
        }

        existing->zigbee_info.short_addr = short_address;
        esp_rmaker_report_node_details();
        return ESP_OK;
    }

    esp_err_t err = esp_app_rainmaker_add_end_device(device_type, short_address, endpoint, true);
    if (err == ESP_OK) {
        if (ieee_addr) {
            esp_rainmaker_gateway_joining_device_list_t *n = find_device(short_address, endpoint);
            if (n) memcpy(n->zigbee_info.ieee_addr, ieee_addr, sizeof(esp_zb_ieee_addr_t));
        }
        esp_rmaker_report_node_details();
        ESP_LOGI(TAG, "Added device 0x%04X EP%d type=0x%04X", short_address, endpoint, device_type);
#if CONFIG_M5STACK_ZIGBEE_GATEWAY_BOARD
        if (device_count > 0)
            esp_event_post(M5STACK_DISPLAY_EVENT, DISPLAY_ZIGBEE_DEVICE_COUNT_EVENT,
                           &device_count, sizeof(device_count), portMAX_DELAY);
#endif
    }
    return err;
}

/* -----------------------------------------------------------------------
 * Public: update functions called from esp_gateway_main.c
 * --------------------------------------------------------------------- */

esp_err_t esp_app_rainmaker_remove_device(uint16_t short_address, uint8_t endpoint)
{
    esp_rainmaker_gateway_joining_device_list_t *curr = end_device_list, *pre = NULL;
    while (curr) {
        if (curr->zigbee_info.short_addr == short_address &&
            curr->zigbee_info.endpoint   == endpoint) {
            esp_rmaker_node_remove_device(esp_rmaker_get_node(), curr->device);
            /* Do not call esp_rmaker_device_delete — may be called from
             * within a callback context; node_remove is sufficient */
            for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) {
                if (device_addrs[i] == PACK_ADDR_EP(short_address, endpoint)) {
                    device_addrs[i] = DEVICE_ADDR_SENTINEL; break;
                }
            }
            device_count--;
            app_gateway_store_device_addrs();
            app_gateway_remove_device_info(short_address, endpoint);
            if (pre) pre->next = curr->next;
            else      end_device_list = curr->next;
            free(curr);
            esp_rmaker_report_node_details();
            return ESP_OK;
        }
        pre = curr; curr = curr->next;
    }
    return ESP_ERR_NOT_FOUND;
}


static esp_rainmaker_gateway_joining_device_list_t *
find_device(uint16_t short_address, uint8_t endpoint)
{
    for (esp_rainmaker_gateway_joining_device_list_t *c = end_device_list; c; c = c->next) {
        if (c->zigbee_info.short_addr == short_address &&
            c->zigbee_info.endpoint   == endpoint) return c;
    }
    return NULL;
}

/* Look up a device by IEEE (long/MAC) address + endpoint, ignoring short
 * address. IEEE addresses are the only permanent per-device identifier
 * in Zigbee; short addresses can and do change (device reset, dropped
 * association, re-pair attempt, etc.), so this is what lets us recognize
 * "same physical device, new short address" instead of registering a
 * duplicate. */
static esp_rainmaker_gateway_joining_device_list_t *
find_device_by_ieee(const uint8_t *ieee_addr, uint8_t endpoint)
{
    if (!ieee_addr) return NULL;
    for (esp_rainmaker_gateway_joining_device_list_t *c = end_device_list; c; c = c->next) {
        if (c->zigbee_info.endpoint == endpoint &&
            memcmp(c->zigbee_info.ieee_addr, ieee_addr, sizeof(esp_zb_ieee_addr_t)) == 0) {
            return c;
        }
    }
    return NULL;
}

esp_err_t esp_app_rainmaker_update_ias_param(uint16_t short_address, uint8_t endpoint, bool value)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    node->attribute_value = value;

    /* Route to correct param name based on device type */
    const char *param_name;
    switch (node->device_type) {
    case ZB_DEVICE_TYPE_PIR_LUX:
    case ZB_DEVICE_TYPE_MOTION:  param_name = PARAM_MOTION;      break;
    case ZB_DEVICE_TYPE_WATER_LEAK: param_name = "Leak";         break;
    default:                     param_name = PARAM_DOOR_STATUS; break;
    }

    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, param_name);
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_bool(value));

    /* Raise alert on alarm events only (value=true) */
    if (value) {
        const char *dev_name = esp_rmaker_device_get_name(node->device);
        char alert[80];
        switch (node->device_type) {
        case ZB_DEVICE_TYPE_WATER_LEAK:
            /* Water leak always alerts — never suppressed by home mode */
            snprintf(alert, sizeof(alert), "💧 Water leak detected! (%s)", dev_name);
            esp_rmaker_raise_alert(alert);
            break;
        case ZB_DEVICE_TYPE_PIR_LUX:
        case ZB_DEVICE_TYPE_MOTION:
            if (!home_mode) {
                snprintf(alert, sizeof(alert), "🚶 Motion detected! (%s)", dev_name);
                esp_rmaker_raise_alert(alert);
            } else {
                ESP_LOGI(TAG, "[%s] Motion detected — alert suppressed (Home Mode ON)", dev_name);
            }
            break;
        case ESP_ZB_HA_IAS_ZONE_ID:
        default:
            /* Door alerts always fire — suppressing them when home would be a separate setting */
            snprintf(alert, sizeof(alert), "🚪 Door opened! (%s)", dev_name);
            esp_rmaker_raise_alert(alert);
            break;
        }
    }

    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_battery(uint16_t short_address, uint8_t endpoint, uint8_t percent)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_BATTERY);
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_int(percent));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_sensitivity(uint16_t short_address, uint8_t endpoint, uint8_t value)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_SENSITIVITY);
    if (!p) return ESP_ERR_NOT_FOUND;
    static const char *sens_str[] = {"Low", "Medium", "High"};
    const char *str = (value <= 2) ? sens_str[value] : "Medium";
    esp_rmaker_param_update_and_report(p, esp_rmaker_str(str));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_keeptime(uint16_t short_address, uint8_t endpoint, uint8_t value)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_KEEP_TIME);
    if (!p) return ESP_ERR_NOT_FOUND;
    /* Z2M ZM35HQ_attr confirmed: 0=30s, 1=60s, 2=120s */
    static const char *time_str[] = {"30s", "60s", "120s"};
    const char *str = (value <= 2) ? time_str[value] : "30s";
    esp_rmaker_param_update_and_report(p, esp_rmaker_str(str));
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * ZCL write queue — for sleepy devices (PIR, door sensors).
 * Mirrors Z2M's sendWhen:'active' pattern: queue the write when the user
 * changes a setting, transmit it the next time any frame arrives from the
 * device (it is awake at that moment).
 * --------------------------------------------------------------------- */

esp_err_t esp_app_rainmaker_queue_zcl_write(uint16_t short_address, uint8_t endpoint,
                                             uint16_t cluster_id, uint16_t attr_id,
                                             uint8_t attr_type,
                                             const uint8_t *value, uint8_t value_len)
{
    if (value_len > 8) {
        ESP_LOGE(TAG, "queue_zcl_write: value too large (%d)", value_len);
        return ESP_ERR_INVALID_ARG;
    }
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) {
        ESP_LOGW(TAG, "[0x%04X EP%d] queue_zcl_write: device not found", short_address, endpoint);
        return ESP_ERR_NOT_FOUND;
    }

    /* Last-write-wins: if same attr already queued, update its value */
    for (pending_zcl_write_t *w = node->pending_writes; w; w = w->next) {
        if (w->cluster_id == cluster_id && w->attr_id == attr_id) {
            w->attr_type  = attr_type;
            w->value_len  = value_len;
            memcpy(w->value, value, value_len);
            ESP_LOGI(TAG, "[0x%04X EP%d] ZCL write queued (updated): cluster=0x%04X attr=0x%04X val=%d",
                     short_address, endpoint, cluster_id, attr_id, value[0]);
            return ESP_OK;
        }
    }

    pending_zcl_write_t *w = malloc(sizeof(pending_zcl_write_t));
    if (!w) return ESP_ERR_NO_MEM;
    w->cluster_id = cluster_id;
    w->attr_id    = attr_id;
    w->attr_type  = attr_type;
    w->value_len  = value_len;
    memcpy(w->value, value, value_len);
    w->next            = node->pending_writes;
    node->pending_writes = w;

    ESP_LOGI(TAG, "[0x%04X EP%d] ZCL write queued: cluster=0x%04X attr=0x%04X val=%d (will send on next wake)",
             short_address, endpoint, cluster_id, attr_id, value[0]);
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_flush_pending_writes(uint16_t short_address, uint8_t endpoint)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node || !node->pending_writes) return ESP_OK;

    ESP_LOGI(TAG, "[0x%04X EP%d] Device awake — flushing pending ZCL writes", short_address, endpoint);

    pending_zcl_write_t *w = node->pending_writes;
    node->pending_writes = NULL;  /* detach before sending */

    while (w) {
        pending_zcl_write_t *next = w->next;

        /* Build attr field on stack — safe within the Zigbee lock */
        esp_zb_zcl_attribute_t attr_field;
        attr_field.id         = w->attr_id;
        attr_field.data.type  = w->attr_type;
        attr_field.data.size  = w->value_len;
        attr_field.data.value = w->value;

        esp_zb_zcl_write_attr_cmd_t cmd = {
            .zcl_basic_cmd.dst_addr_u.addr_short = short_address,
            .zcl_basic_cmd.dst_endpoint          = endpoint,
            .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
            .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
            .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
            .clusterID    = w->cluster_id,
            .attr_number  = 1,
            .attr_field   = &attr_field,
        };

        ESP_LOGI(TAG, "[0x%04X EP%d] Sending ZCL write: cluster=0x%04X attr=0x%04X val=%d",
                 short_address, endpoint, w->cluster_id, w->attr_id, w->value[0]);

        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_write_attr_cmd_req(&cmd);
        esp_zb_lock_release();

        /* Read back the attribute immediately after writing to verify it was applied.
         * Response arrives in zb_read_attr_resp_handler which already handles
         * 0x0013 (sensitivity) and 0xF001 (keep_time) and logs the value. */
        uint16_t read_attr = w->attr_id;
        esp_zb_zcl_read_attr_cmd_t read_cmd = {0};
        read_cmd.zcl_basic_cmd.dst_addr_u.addr_short = short_address;
        read_cmd.zcl_basic_cmd.dst_endpoint          = endpoint;
        read_cmd.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
        read_cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
        read_cmd.clusterID    = w->cluster_id;
        read_cmd.attr_number  = 1;
        read_cmd.attr_field   = &read_attr;
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_read_attr_cmd_req(&read_cmd);
        esp_zb_lock_release();
        ESP_LOGI(TAG, "[0x%04X EP%d] Read-back queued: cluster=0x%04X attr=0x%04X (verify write applied)",
                 short_address, endpoint, w->cluster_id, w->attr_id);

        free(w);
        w = next;
    }
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * Batched telemetry reporting
 *
 * ESP RainMaker rate-limits MQTT publishes per node ("MQTT Budget").
 * esp_rmaker_param_update_and_report() triggers one publish PER CALL.
 * A single energy-meter poll touches ~8 params (V, I, P, S, Q, PF, two
 * energy counters, temp); with two endpoints polling every 45s that is
 * 16-18 individual publishes within a few hundred ms -- comfortably
 * enough to blow the budget and get messages dropped (the "Out of MQTT
 * Budget. Dropping publish message." lines). Adding more sensors will
 * only make this worse.
 *
 * Fix: polled telemetry is staged locally with esp_rmaker_param_update()
 * (updates the value, does NOT publish), and a short debounce timer
 * flushes everything with a single esp_rmaker_param_update_and_report()
 * call. Reporting any one param flushes every param on the whole node
 * that has a pending-but-unreported change -- not just the one you pass
 * in -- so this collapses N pending changes (across every device on the
 * node, not just one endpoint) into a single MQTT publish.
 *
 * Event-driven / low-latency params (On/Off confirmation, IAS motion,
 * battery %, etc.) intentionally keep calling
 * esp_rmaker_param_update_and_report() directly further down in this
 * file and are NOT routed through this path -- those need to reach the
 * cloud immediately, not after a debounce window.
 * --------------------------------------------------------------------- */
#define TELEMETRY_FLUSH_DELAY_US  (700ULL * 1000ULL)  /* debounce window */

static esp_timer_handle_t     s_telemetry_flush_timer   = NULL;
static esp_rmaker_param_t    *s_last_staged_param        = NULL;

static void telemetry_flush_timer_cb(void *arg)
{
    if (s_last_staged_param) {
        /* Re-read the param's OWN current value rather than replaying a
         * cached esp_rmaker_param_val_t: for STRING-type params, a cached
         * copy's .val.s would point at whatever stack buffer the caller
         * used at stage time -- long gone by the time this debounced
         * callback runs. esp_rmaker_param_get_val() returns a pointer to
         * the param's own persistent (already strdup'd, for strings)
         * storage, which is always safe to read here regardless of type. */
        esp_rmaker_param_val_t *live_val = esp_rmaker_param_get_val(s_last_staged_param);
        if (live_val) {
            esp_rmaker_param_update_and_report(s_last_staged_param, *live_val);
        }
        s_last_staged_param = NULL;
    }
}

/* Stage a polled telemetry value locally and (re)arm the debounce flush.
 * Use this instead of esp_rmaker_param_update_and_report() for
 * high-frequency polled values (electrical measurements, energy, temp). */
static void telemetry_stage_update(esp_rmaker_param_t *param, esp_rmaker_param_val_t val)
{
    if (!param) return;

    if (!s_telemetry_flush_timer) {
        esp_timer_create_args_t args = {
            .callback = telemetry_flush_timer_cb,
            .name     = "telemetry_flush",
        };
        if (esp_timer_create(&args, &s_telemetry_flush_timer) != ESP_OK) {
            /* Couldn't create the debounce timer -- report immediately
             * rather than silently losing the update. */
            esp_rmaker_param_update_and_report(param, val);
            return;
        }
    }

    esp_rmaker_param_update(param, val);
    s_last_staged_param = param;

    if (!esp_timer_is_active(s_telemetry_flush_timer)) {
        esp_timer_start_once(s_telemetry_flush_timer, TELEMETRY_FLUSH_DELAY_US);
    }
}

/* Round to N decimal places. Reduces (but, being float32, cannot fully
 * eliminate) the display noise RainMaker's JSON serializer exposes on
 * values like 924.6 -- most 1-decimal values simply aren't exactly
 * representable in a 32-bit float, so occasional 5th-decimal noise
 * ("924.60002") can still appear. That residual noise is a cosmetic
 * float32/JSON-formatting artifact, not a measurement error, and the
 * phone app's own UI rounds for display regardless. */
static inline float round1(float v) { return roundf(v * 10.0f) / 10.0f; }
static inline float round2(float v) { return roundf(v * 100.0f) / 100.0f; }
static inline float round3(float v) { return roundf(v * 1000.0f) / 1000.0f; }

esp_err_t esp_app_rainmaker_update_onoff(uint16_t short_address, uint8_t endpoint, bool state)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, ESP_RMAKER_DEF_POWER_NAME);
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_bool(state));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_power(uint16_t short_address, uint8_t endpoint, float watts)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, "Active Power");
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_float(round1(watts)));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_current(uint16_t short_address, uint8_t endpoint, float amps)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, "Current");
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_float(round3(amps)));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_voltage(uint16_t short_address, uint8_t endpoint, float volts)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, "Voltage");
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_float(round1(volts)));
    return ESP_OK;
}

/* Update a string param on the plug device (indicator_mode, power_outage_memory) */
esp_err_t esp_app_rainmaker_update_plug_setting(uint16_t short_address, uint8_t endpoint,
                                                  const char *param_name, const char *value)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, param_name);
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_str(value));
    return ESP_OK;
}

/* Update a bool param on the plug device (child_lock) */
esp_err_t esp_app_rainmaker_update_plug_bool(uint16_t short_address, uint8_t endpoint,
                                               const char *param_name, bool value)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, param_name);
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_bool(value));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_energy(uint16_t short_address, uint8_t endpoint, float kwh)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_ENERGY);
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_float(round2(kwh)));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_energy_received(uint16_t short_address, uint8_t endpoint, float kwh)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_ENERGY_RECEIVED);
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_float(round2(kwh)));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_meter_temp(uint16_t short_address, uint8_t endpoint, float celsius)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_BOARD_TEMP);
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_float(round1(celsius)));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_power_factor(uint16_t short_address, uint8_t endpoint, float pf)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_POWER_FACTOR);
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_float(round2(pf)));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_elec_scaling(uint16_t short_address, uint8_t endpoint,
                                                  uint16_t attr_id, uint16_t value)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    if (value == 0) value = 1;  /* guard against divide-by-zero */
    uint16_t *target = NULL;
    switch (attr_id) {
    case 0x0600: target = &node->elec_scale.voltage_multiplier; break;
    case 0x0601: target = &node->elec_scale.voltage_divisor;    break;
    case 0x0602: target = &node->elec_scale.current_multiplier; break;
    case 0x0603: target = &node->elec_scale.current_divisor;    break;
    case 0x0604: target = &node->elec_scale.power_multiplier;   break;
    case 0x0605: target = &node->elec_scale.power_divisor;      break;
    }
    if (target) {
        /* Only log on an actual change -- scale factors are re-requested
         * every poll cycle now (for self-healing), so logging every
         * confirmation of an unchanged value would spam the log forever.
         * Real devices don't change their own scaling, so this fires once
         * per device (when first learned) and then goes quiet. */
        if (*target != value) {
            ESP_LOGI("esp_app_rainmaker", "[0x%04X EP%d] Elec scale attr 0x%04X = %d",
                     short_address, endpoint, attr_id, value);
        }
        *target = value;
    }
    return ESP_OK;
}

bool esp_app_rainmaker_get_elec_scaling(uint16_t short_address, uint8_t endpoint,
                                         uint16_t *v_mul, uint16_t *v_div,
                                         uint16_t *i_mul, uint16_t *i_div,
                                         uint16_t *p_mul, uint16_t *p_div)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return false;
    *v_mul = node->elec_scale.voltage_multiplier;
    *v_div = node->elec_scale.voltage_divisor;
    *i_mul = node->elec_scale.current_multiplier;
    *i_div = node->elec_scale.current_divisor;
    *p_mul = node->elec_scale.power_multiplier;
    *p_div = node->elec_scale.power_divisor;
    return true;
}
esp_err_t esp_app_rainmaker_update_temperature(uint16_t short_address, uint8_t endpoint, float celsius)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_TEMPERATURE);
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_float(celsius));
    /* Alert when temperature exceeds 35°C */
    if (celsius > 35.0f) {
        char alert[80];
        snprintf(alert, sizeof(alert), "🌡️ High temperature: %.1f°C (%s)",
                 celsius, esp_rmaker_device_get_name(node->device));
        esp_rmaker_raise_alert(alert);
    }
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_humidity(uint16_t short_address, uint8_t endpoint, float percent)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_HUMIDITY);
    if (!p) return ESP_ERR_NOT_FOUND;
    telemetry_stage_update(p, esp_rmaker_float(percent));
    /* Alert when humidity exceeds 70% */
    if (percent > 70.0f) {
        char alert[80];
        snprintf(alert, sizeof(alert), "💧 High humidity: %.1f%% (%s)",
                 percent, esp_rmaker_device_get_name(node->device));
        esp_rmaker_raise_alert(alert);
    }
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_illuminance(uint16_t short_address, uint8_t endpoint, uint16_t lux)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_ILLUMINANCE);
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_int(lux));
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * Electrical measurement polling for smart plugs
 * TS011F fw >= 1.0.5 disables autonomous reporting — must poll.
 * --------------------------------------------------------------------- */

#define PLUG_POLL_INTERVAL_MS  45000  /* poll every 45 seconds */

typedef struct {
    uint16_t short_addr;
    uint8_t  endpoint;
} plug_poll_ctx_t;

static void plug_poll_timer_cb(void *arg)
{
    plug_poll_ctx_t *ctx = (plug_poll_ctx_t *)arg;

    /* Read electrical measurement: Voltage(0x0505), Current(0x0508), ActivePower(0x050B) */
    static uint16_t elec_attrs[] = {0x0505, 0x0508, 0x050B};
    esp_zb_zcl_read_attr_cmd_t elec_req = {0};
    elec_req.zcl_basic_cmd.dst_addr_u.addr_short = ctx->short_addr;
    elec_req.zcl_basic_cmd.dst_endpoint          = ctx->endpoint;
    elec_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
    elec_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    elec_req.clusterID    = 0x0B04;  /* Electrical Measurement */
    elec_req.attr_number  = 3;
    elec_req.attr_field   = elec_attrs;
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_read_attr_cmd_req(&elec_req);
    esp_zb_lock_release();

    /* Read seMetering: CurrentSummationDelivered (0x0000) = cumulative energy */
    static uint16_t meter_attr = 0x0000;
    esp_zb_zcl_read_attr_cmd_t meter_req = {0};
    meter_req.zcl_basic_cmd.dst_addr_u.addr_short = ctx->short_addr;
    meter_req.zcl_basic_cmd.dst_endpoint          = ctx->endpoint;
    meter_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
    meter_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    meter_req.clusterID    = 0x0702; /* seMetering */
    meter_req.attr_number  = 1;
    meter_req.attr_field   = &meter_attr;
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_read_attr_cmd_req(&meter_req);
    esp_zb_lock_release();
}

esp_err_t esp_app_rainmaker_start_plug_polling(uint16_t short_address, uint8_t endpoint)
{
    /* Guard: don't start a second timer if already polling */
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (node && node->poll_timer != NULL) {
        ESP_LOGD(TAG, "[0x%04X EP%d] Polling already running — skipping", short_address, endpoint);
        return ESP_OK;
    }

    plug_poll_ctx_t *ctx = malloc(sizeof(plug_poll_ctx_t));
    if (!ctx) return ESP_ERR_NO_MEM;
    ctx->short_addr = short_address;
    ctx->endpoint   = endpoint;

    esp_timer_handle_t timer;
    esp_timer_create_args_t args = {
        .callback        = plug_poll_timer_cb,
        .arg             = ctx,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "plug_poll",
    };
    esp_err_t err = esp_timer_create(&args, &timer);
    if (err != ESP_OK) { free(ctx); return err; }
    esp_timer_start_periodic(timer, PLUG_POLL_INTERVAL_MS * 1000ULL);

    /* Store timer handle in device node to prevent duplicates */
    if (node) node->poll_timer = timer;

    ESP_LOGI(TAG, "[0x%04X EP%d] Started electrical measurement polling (%ds interval)",
             short_address, endpoint, PLUG_POLL_INTERVAL_MS / 1000);
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * Electrical measurement + metering polling for measurement-only meters
 * (no relay). Same idea as the plug poller above, but reads the full set:
 * Voltage/Current/ActivePower/ReactivePower/ApparentPower/PowerFactor on
 * 0x0B04, and BOTH summation directions (Delivered + Received) on 0x0702.
 * Reuses the same plug_poll_ctx_t / PLUG_POLL_INTERVAL_MS — it's just a
 * (short_addr, endpoint) pair and a cadence, nothing plug-specific about
 * either, despite the name.
 * --------------------------------------------------------------------- */

static void meter_poll_timer_cb(void *arg)
{
    plug_poll_ctx_t *ctx = (plug_poll_ctx_t *)arg;

    /* AC scaling factors (Voltage/Current/Power multiplier+divisor) are
     * requested ONLY at registration/resume (boot), not on every poll
     * cycle -- real hardware scaling never changes at runtime. See
     * esp_app_rainmaker_add_end_device() / resume_device() for the
     * one-shot read this relies on. */

    static uint16_t elec_attrs[] = {0x0505, 0x0508, 0x050B, 0x0510};
    esp_zb_zcl_read_attr_cmd_t elec_req = {0};
    elec_req.zcl_basic_cmd.dst_addr_u.addr_short = ctx->short_addr;
    elec_req.zcl_basic_cmd.dst_endpoint          = ctx->endpoint;
    elec_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
    elec_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    elec_req.clusterID    = 0x0B04;  /* Electrical Measurement */
    elec_req.attr_number  = 4;
    elec_req.attr_field   = elec_attrs;
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_read_attr_cmd_req(&elec_req);
    esp_zb_lock_release();

    /* CurrentSummationDelivered (0x0000) + CurrentSummationReceived (0x0001) */
    static uint16_t meter_attrs[] = {0x0000, 0x0001};
    esp_zb_zcl_read_attr_cmd_t meter_req = {0};
    meter_req.zcl_basic_cmd.dst_addr_u.addr_short = ctx->short_addr;
    meter_req.zcl_basic_cmd.dst_endpoint          = ctx->endpoint;
    meter_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
    meter_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    meter_req.clusterID    = 0x0702; /* seMetering */
    meter_req.attr_number  = 2;
    meter_req.attr_field   = meter_attrs;
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_read_attr_cmd_req(&meter_req);
    esp_zb_lock_release();

    /* Temperature Measurement: MeasuredValue (0x0000) — BL0939 on-chip die temp */
    static uint16_t temp_attr = 0x0000;
    esp_zb_zcl_read_attr_cmd_t temp_req = {0};
    temp_req.zcl_basic_cmd.dst_addr_u.addr_short = ctx->short_addr;
    temp_req.zcl_basic_cmd.dst_endpoint          = ctx->endpoint;
    temp_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
    temp_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    temp_req.clusterID    = 0x0402; /* Temperature Measurement */
    temp_req.attr_number  = 1;
    temp_req.attr_field   = &temp_attr;
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_read_attr_cmd_req(&temp_req);
    esp_zb_lock_release();
}

/* -----------------------------------------------------------------------
 * Boot-time AC scaling factor request, with a short bounded retry.
 *
 * Scale factors (Voltage/Current/Power multiplier+divisor) are requested
 * ONLY at registration/resume (boot) -- never on the recurring poll cycle,
 * since real hardware scaling never changes at runtime and re-requesting
 * forever was pure log/traffic noise once things were confirmed working.
 *
 * BUT a single fire-and-forget request has no protection if that one
 * response is ever lost (packet loss, device still settling right after
 * join -- both plausible right at boot) -- the node would stay stuck on
 * default scaling (v_div=1, producing a 10x-too-high voltage reading) for
 * the entire session with no way to recover.
 *
 * This sends the request immediately, then blindly resends it two more
 * times a few seconds apart, purely during this boot-time window, then
 * stops for good. Resending is harmless (idempotent -- same 6 attributes,
 * same values every time), and three attempts within ~10 seconds of
 * registration gives real protection against a single dropped packet
 * without ever touching the 45s steady-state poll cycle. */
#define SCALE_RETRY_COUNT       2  /* extra attempts beyond the first */
#define SCALE_RETRY_DELAY_US    (4ULL * 1000ULL * 1000ULL)  /* 4s apart */

typedef struct {
    uint16_t short_addr;
    uint8_t  endpoint;
    uint8_t  attempts_left;
    esp_timer_handle_t timer;
} scale_retry_ctx_t;

static void send_scale_read(uint16_t short_addr, uint8_t endpoint)
{
    static uint16_t scale_attrs[] = {0x0600, 0x0601, 0x0602, 0x0603, 0x0604, 0x0605};
    esp_zb_zcl_read_attr_cmd_t scale_req = {0};
    scale_req.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
    scale_req.zcl_basic_cmd.dst_endpoint          = endpoint;
    scale_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
    scale_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    scale_req.clusterID    = 0x0B04;
    scale_req.attr_number  = 6;
    scale_req.attr_field   = scale_attrs;
    esp_zb_zcl_read_attr_cmd_req(&scale_req);
}

/* Only the retry sends go through here -- always fired from an
 * independent esp_timer callback, which never already holds the Zigbee
 * lock, so it's always correct for this to acquire it itself. */
static void send_scale_read_locked(uint16_t short_addr, uint8_t endpoint)
{
    esp_zb_lock_acquire(portMAX_DELAY);
    send_scale_read(short_addr, endpoint);
    esp_zb_lock_release();
}

static void scale_retry_timer_cb(void *arg)
{
    scale_retry_ctx_t *ctx = (scale_retry_ctx_t *)arg;
    send_scale_read_locked(ctx->short_addr, ctx->endpoint);
    ctx->attempts_left--;
    if (ctx->attempts_left == 0) {
        /* Safe here: this is a ONE-SHOT timer, already stopped by the
         * time its own callback runs (that's how one-shot timers work),
         * so deleting it now is the documented-safe pattern. Deleting a
         * PERIODIC timer from within its own callback -- what this used
         * to do -- corrupts the timer service's internal heap-tracked
         * state, since a periodic timer is still considered "active"
         * (scheduled for its next period) while its callback executes.
         * That was the actual cause of the heap-corruption crash this
         * fixes (surfaced later, in an unrelated mDNS allocation, which
         * is the classic symptom of corrupted allocator metadata). */
        esp_timer_delete(ctx->timer);
        free(ctx);
    } else {
        /* Re-arm as one-shot for the next attempt, instead of relying on
         * periodic auto-repeat. */
        esp_timer_start_once(ctx->timer, SCALE_RETRY_DELAY_US);
    }
}

/* Arms the bounded boot-time retry ONLY -- does NOT send the first
 * attempt. Callers differ on Zigbee-lock context (resume_device() runs
 * in task context and must acquire the lock itself for its own first
 * send; the live-join path in simple_desc_cb already runs with the lock
 * held by its caller and must NOT acquire it again), so each call site
 * keeps sending its own first attempt exactly as before, then calls this
 * afterward to schedule the safety-net retries. */
void esp_app_rainmaker_request_elec_scaling(uint16_t short_addr, uint8_t endpoint)
{
    if (SCALE_RETRY_COUNT == 0) return;

    scale_retry_ctx_t *ctx = malloc(sizeof(scale_retry_ctx_t));
    if (!ctx) return;  /* not fatal -- just skip the retry safety net */
    ctx->short_addr     = short_addr;
    ctx->endpoint       = endpoint;
    ctx->attempts_left  = SCALE_RETRY_COUNT;

    esp_timer_create_args_t args = {
        .callback = scale_retry_timer_cb,
        .arg      = ctx,
        .name     = "scale_retry",
    };
    if (esp_timer_create(&args, &ctx->timer) != ESP_OK) { free(ctx); return; }
    esp_timer_start_once(ctx->timer, SCALE_RETRY_DELAY_US);
}

esp_err_t esp_app_rainmaker_start_meter_polling(uint16_t short_address, uint8_t endpoint)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (node && node->poll_timer != NULL) {
        ESP_LOGD(TAG, "[0x%04X EP%d] Polling already running — skipping", short_address, endpoint);
        return ESP_OK;
    }

    plug_poll_ctx_t *ctx = malloc(sizeof(plug_poll_ctx_t));
    if (!ctx) return ESP_ERR_NO_MEM;
    ctx->short_addr = short_address;
    ctx->endpoint   = endpoint;

    esp_timer_handle_t timer;
    esp_timer_create_args_t args = {
        .callback        = meter_poll_timer_cb,
        .arg             = ctx,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "meter_poll",
    };
    esp_err_t err = esp_timer_create(&args, &timer);
    if (err != ESP_OK) { free(ctx); return err; }
    esp_timer_start_periodic(timer, PLUG_POLL_INTERVAL_MS * 1000ULL);

    if (node) node->poll_timer = timer;

    ESP_LOGI(TAG, "[0x%04X EP%d] Started energy meter polling (%ds interval)",
             short_address, endpoint, PLUG_POLL_INTERVAL_MS / 1000);
    return ESP_OK;
}



static void resume_device(void)
{
    app_gateway_read_device_addrs();
    for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) {
        if (device_addrs[i] != DEVICE_ADDR_SENTINEL) {
            uint16_t short_addr = UNPACK_ADDR(device_addrs[i]);
            uint8_t  endpoint   = UNPACK_EP(device_addrs[i]);
            uint16_t type       = 0;
            if (app_gateway_read_device_info(short_addr, endpoint, &type) == ESP_OK &&
                esp_app_rainmaker_add_end_device(type, short_addr, endpoint, false) == ESP_OK) {
                device_count++;
                /* Start polling for mains-powered On/Off devices (smart plugs) */
                if (type == ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID) {
                    /* Read scaling factors from device: first attempt now
                     * (task context -- must acquire the lock ourselves),
                     * then arm the bounded boot-time retry as a safety net. */
                    esp_zb_lock_acquire(portMAX_DELAY);
                    send_scale_read(short_addr, endpoint);
                    esp_zb_lock_release();
                    esp_app_rainmaker_request_elec_scaling(short_addr, endpoint);
                    /* Read genBasic manufacturer info */
                    static uint16_t basic_attrs[] = {0x0004, 0x0005, 0x4000};
                    esp_zb_zcl_read_attr_cmd_t basic_req = {0};
                    basic_req.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
                    basic_req.zcl_basic_cmd.dst_endpoint          = endpoint;
                    basic_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
                    basic_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
                    basic_req.clusterID    = 0x0000;
                    basic_req.attr_number  = 3;
                    basic_req.attr_field   = basic_attrs;
                    esp_zb_lock_acquire(portMAX_DELAY);
                    esp_zb_zcl_read_attr_cmd_req(&basic_req);
                    esp_zb_lock_release();
                    /* Read plug settings: power_outage(0xd010), child_lock(0xd020), indicator(0xd030) */
                    static uint16_t plug_attrs[] = {0xd010, 0xd020, 0xd030};
                    esp_zb_zcl_read_attr_cmd_t plug_req = {0};
                    plug_req.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
                    plug_req.zcl_basic_cmd.dst_endpoint          = endpoint;
                    plug_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
                    plug_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
                    plug_req.clusterID    = 0xe001;
                    plug_req.attr_number  = 3;
                    plug_req.attr_field   = plug_attrs;
                    esp_zb_lock_acquire(portMAX_DELAY);
                    esp_zb_zcl_read_attr_cmd_req(&plug_req);
                    esp_zb_lock_release();
                    esp_app_rainmaker_start_plug_polling(short_addr, endpoint);
                }
                /* Restart polling for energy meters */
                if (type == ZB_DEVICE_TYPE_ENERGY_METER) {
                    esp_zb_lock_acquire(portMAX_DELAY);
                    send_scale_read(short_addr, endpoint);
                    esp_zb_lock_release();
                    esp_app_rainmaker_request_elec_scaling(short_addr, endpoint);
                    esp_app_rainmaker_start_meter_polling(short_addr, endpoint);
                }
            }
        }
    }
    esp_rmaker_report_node_details();
}

/* -----------------------------------------------------------------------
 * Factory reset button
 * --------------------------------------------------------------------- */

/* -----------------------------------------------------------------------
 * Reset button — two thresholds:
 *   3s hold  → Wi-Fi credentials reset only (device stays in RainMaker account)
 *  10s hold  → Full factory reset (device removed from account)
 * --------------------------------------------------------------------- */

#define WIFI_RESET_HOLD_MS    3000
#define FACTORY_RESET_HOLD_MS 10000

static void button_press_up_cb(void *arg, void *data)
{
    button_handle_t btn = (button_handle_t)arg;
    uint32_t hold_ms = iot_button_get_ticks_time(btn);

    if (hold_ms >= FACTORY_RESET_HOLD_MS) {
        ESP_LOGW(TAG, "BOOT held %lums — Full factory reset", (unsigned long)hold_ms);
        esp_rmaker_factory_reset(RESET_DELAY, REBOOT_DELAY);
    } else if (hold_ms >= WIFI_RESET_HOLD_MS) {
        ESP_LOGW(TAG, "BOOT held %lums — Wi-Fi credentials reset only", (unsigned long)hold_ms);
        esp_rmaker_wifi_reset(RESET_DELAY, REBOOT_DELAY);
    } else {
        ESP_LOGI(TAG, "BOOT held %lums — too short, ignored (3s=WiFi reset, 10s=factory reset)",
                 (unsigned long)hold_ms);
    }
}

static esp_err_t app_reset_button_register(button_handle_t btn)
{
    if (!btn) return ESP_ERR_INVALID_ARG;
    /* Single callback on release — measure hold duration and decide action */
    return iot_button_register_cb(btn, BUTTON_PRESS_UP, button_press_up_cb, btn);
}

static void app_driver_init(void)
{
    button_config_t btn_cfg = {
        .type = BUTTON_TYPE_GPIO,
        .gpio_button_config = { .gpio_num = BUTTON_GPIO, .active_level = 0 },
    };
    app_reset_button_register(iot_button_create(&btn_cfg));
}

/* -----------------------------------------------------------------------
 * Main entry (called from Zigbee task on SKIP_STARTUP signal)
 * --------------------------------------------------------------------- */

void esp_app_rainmaker_main(void)
{
    app_driver_init();

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    app_network_init();

    esp_rmaker_config_t rainmaker_cfg = { .enable_time_sync = false };
    esp_rmaker_node_t *node = esp_rmaker_node_init(&rainmaker_cfg,
                                                     "ESP RainMaker Gateway Device", "GW");
    if (!node) {
        ESP_LOGE(TAG, "Could not initialise node. Aborting!!!");
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        abort();
    }

    zigbee_gw_device = esp_rmaker_zigbee_gateway_device_create("Zigbee_Gateway", NULL);
    esp_rmaker_device_add_cb(zigbee_gw_device, write_cb, NULL);

    /* Home Mode — suppresses motion alerts when you're home */
    esp_rmaker_param_t *home_mode_param = esp_rmaker_param_create(
        "Home Mode", NULL, esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_WRITE);
    esp_rmaker_param_add_ui_type(home_mode_param, ESP_RMAKER_UI_TOGGLE);
    esp_rmaker_device_add_param(zigbee_gw_device, home_mode_param);

    esp_rmaker_node_add_device(node, zigbee_gw_device);

    for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) device_addrs[i] = DEVICE_ADDR_SENTINEL;

    esp_rmaker_ota_enable_default();
    esp_rmaker_timezone_service_enable();
    esp_rmaker_schedule_enable();
    esp_rmaker_scenes_enable();
    app_insights_enable();
    esp_rmaker_start();

#if CONFIG_M5STACK_ZIGBEE_GATEWAY_BOARD
    app_register_m5stack_display_event_handler();
#endif

    err = app_network_start(POP_TYPE_RANDOM);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not start Wifi. Aborting!!!");
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        abort();
    }

    resume_device();
}