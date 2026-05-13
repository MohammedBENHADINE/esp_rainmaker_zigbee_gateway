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
#include "esp_timer.h"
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
#define ZIGBEE_GATEWAY_DEVICE_ENDPOINT_KEY "ep_%d"
#define ZIGBEE_GATEWAY_DEVICE_TYPE_KEY     "type_%d"
#define ZIGBEE_GATEWAY_DEVICE_ADDRS_KEY    "addr"
#define ZIGBEE_MAX_DEVICE_COUNT  16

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

static const char *TAG = "esp_app_rainmaker";

static uint8_t  device_count = 0;
static uint16_t device_addrs[ZIGBEE_MAX_DEVICE_COUNT];
static bool     perform_factory_reset = false;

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
    char key[16];
    snprintf(key, sizeof(key), ZIGBEE_GATEWAY_DEVICE_ENDPOINT_KEY, short_addr);
    nvs_set_blob(handle, key, &endpoint, sizeof(endpoint));
    snprintf(key, sizeof(key), ZIGBEE_GATEWAY_DEVICE_TYPE_KEY, short_addr);
    nvs_set_blob(handle, key, &device_type, sizeof(device_type));
    nvs_commit(handle);
    nvs_close(handle);
    return ESP_OK;
}

static esp_err_t app_gateway_remove_device_info(uint16_t short_addr)
{
    esp_err_t err;
    nvs_handle_t handle;
    err = nvs_open_from_partition(ZIGBEE_GATEWAY_INFO_PART_NAME, ZIGBEE_GATEWAY_NAMESPACE,
                                  NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    char key[16];
    snprintf(key, sizeof(key), ZIGBEE_GATEWAY_DEVICE_ENDPOINT_KEY, short_addr);
    nvs_erase_key(handle, key);
    snprintf(key, sizeof(key), ZIGBEE_GATEWAY_DEVICE_TYPE_KEY, short_addr);
    nvs_erase_key(handle, key);
    nvs_commit(handle);
    nvs_close(handle);
    return ESP_OK;
}

static esp_err_t app_gateway_read_device_info(uint16_t short_addr, uint8_t *endpoint, uint16_t *device_type)
{
    esp_err_t err;
    nvs_handle_t handle;
    err = nvs_open_from_partition(ZIGBEE_GATEWAY_INFO_PART_NAME, ZIGBEE_GATEWAY_NAMESPACE,
                                  NVS_READONLY, &handle);
    if (err != ESP_OK) return err;
    char key[16];
    size_t len = sizeof(*endpoint);
    snprintf(key, sizeof(key), ZIGBEE_GATEWAY_DEVICE_ENDPOINT_KEY, short_addr);
    err = nvs_get_blob(handle, key, endpoint, &len);
    if (err != ESP_OK) goto close;
    len = sizeof(*device_type);
    snprintf(key, sizeof(key), ZIGBEE_GATEWAY_DEVICE_TYPE_KEY, short_addr);
    err = nvs_get_blob(handle, key, device_type, &len);
close:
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
    nvs_get_blob(handle, ZIGBEE_GATEWAY_DEVICE_ADDRS_KEY, device_addrs, &len);
    nvs_close(handle);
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

    if (strcmp(param_name, PARAM_SENSITIVITY) == 0 ||
        strcmp(param_name, PARAM_KEEP_TIME)   == 0) {
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        uint8_t  dp_id      = (strcmp(param_name, PARAM_SENSITIVITY) == 0) ? 9 : 10;
        uint8_t  dp_val     = 0;

        if (strcmp(param_name, PARAM_SENSITIVITY) == 0) {
            if      (strcmp(val.val.s, "Low")    == 0) dp_val = 0;
            else if (strcmp(val.val.s, "Medium") == 0) dp_val = 1;
            else if (strcmp(val.val.s, "High")   == 0) dp_val = 2;
            else { ESP_LOGW(TAG, "Unknown sensitivity: %s", val.val.s); return ESP_OK; }
        } else {
            if      (strcmp(val.val.s, "30s")  == 0) dp_val = 1;
            else if (strcmp(val.val.s, "60s")  == 0) dp_val = 2;
            else if (strcmp(val.val.s, "120s") == 0) dp_val = 3;
            else { ESP_LOGW(TAG, "Unknown keep time: %s", val.val.s); return ESP_OK; }
        }

        esp_app_rainmaker_send_tuya_dp(short_addr, endpoint, dp_id,
                                       0x04 /* ENUM */, &dp_val, 1);
        esp_rmaker_param_update_and_report(param, val);
        return ESP_OK;
    }

    if (strcmp(param_name, PARAM_ENERGY_RESET) == 0) {
        /* Only act on true (trigger fires true then false) */
        if (!val.val.b) return ESP_OK;
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        /* TS011F energy reset: send command 0x00 (resetFactDefault) to
         * cluster 0x0000 (genBasic). This is the only known working method
         * for this device — seMetering has no reset command. */
        esp_zb_zcl_custom_cluster_cmd_req_t cmd = {0};
        cmd.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
        cmd.zcl_basic_cmd.dst_endpoint          = endpoint;
        cmd.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
        cmd.address_mode     = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
        cmd.profile_id       = ESP_ZB_AF_HA_PROFILE_ID;
        cmd.cluster_id       = 0x0000; /* genBasic */
        cmd.custom_cmd_id    = 0x00;   /* resetFactDefault */
        cmd.dis_default_resp = true;
        cmd.direction        = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV;
        cmd.data.type        = ESP_ZB_ZCL_ATTR_TYPE_NULL;
        cmd.data.size        = 0;
        cmd.data.value       = NULL;
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_custom_cluster_cmd_req(&cmd);
        esp_zb_lock_release();
        ESP_LOGI(TAG, "[0x%04X EP%d] Sent energy reset command (genBasic resetFactDefault)",
                 short_addr, endpoint);
        /* Report param back to false so the trigger resets visually */
        esp_rmaker_param_update_and_report(param, esp_rmaker_bool(false));
        return ESP_OK;
    }

    if (strcmp(param_name, "Power Outage Memory") == 0) {
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        /* cluster 0xe001 (manuSpecificTuya_3), attr 0xd010: 0=off, 1=on, 2=restore */
        static uint8_t attr_val_mem;
        if      (strcmp(val.val.s, "off")     == 0) attr_val_mem = 0;
        else if (strcmp(val.val.s, "on")      == 0) attr_val_mem = 1;
        else if (strcmp(val.val.s, "restore") == 0) attr_val_mem = 2;
        else { ESP_LOGW(TAG, "Unknown power memory: %s", val.val.s); return ESP_OK; }
        esp_zb_zcl_attribute_t attr_field = {
            0xd010, {ESP_ZB_ZCL_ATTR_TYPE_U8, sizeof(uint8_t), &attr_val_mem}
        };
        esp_zb_zcl_write_attr_cmd_t wcmd = {
            .zcl_basic_cmd.dst_addr_u.addr_short = short_addr,
            .zcl_basic_cmd.dst_endpoint          = endpoint,
            .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
            .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
            .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
            .clusterID    = 0xe001,
            .attr_number  = 1,
            .attr_field   = &attr_field,
        };
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_write_attr_cmd_req(&wcmd);
        esp_zb_lock_release();
        ESP_LOGI(TAG, "[0x%04X EP%d] Power Outage Memory → %s (raw=%d)", short_addr, endpoint, val.val.s, attr_val_mem);
        esp_rmaker_param_update_and_report(param, val);
        return ESP_OK;
    }

    if (strcmp(param_name, "Indicator Mode") == 0) {
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        /* cluster 0xe001, attr 0xd030: 0=off, 1=off/on, 2=on/off, 3=on */
        static uint8_t attr_val_ind;
        if      (strcmp(val.val.s, "off")    == 0) attr_val_ind = 0;
        else if (strcmp(val.val.s, "off/on") == 0) attr_val_ind = 1;
        else if (strcmp(val.val.s, "on/off") == 0) attr_val_ind = 2;
        else if (strcmp(val.val.s, "on")     == 0) attr_val_ind = 3;
        else { ESP_LOGW(TAG, "Unknown indicator mode: %s", val.val.s); return ESP_OK; }
        esp_zb_zcl_attribute_t attr_field = {
            0xd030, {ESP_ZB_ZCL_ATTR_TYPE_U8, sizeof(uint8_t), &attr_val_ind}
        };
        esp_zb_zcl_write_attr_cmd_t wcmd = {
            .zcl_basic_cmd.dst_addr_u.addr_short = short_addr,
            .zcl_basic_cmd.dst_endpoint          = endpoint,
            .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
            .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
            .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
            .clusterID    = 0xe001,
            .attr_number  = 1,
            .attr_field   = &attr_field,
        };
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_write_attr_cmd_req(&wcmd);
        esp_zb_lock_release();
        ESP_LOGI(TAG, "[0x%04X EP%d] Indicator Mode → %s (raw=%d)", short_addr, endpoint, val.val.s, attr_val_ind);
        esp_rmaker_param_update_and_report(param, val);
        return ESP_OK;
    }

    if (strcmp(param_name, "Child Lock") == 0) {
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        uint16_t short_addr = (uint16_t)(private_data >> 16);
        uint8_t  endpoint   = (uint8_t)(private_data);
        /* cluster 0xe001, attr 0xd020: 0=unlock, 1=lock */
        static uint8_t attr_val_lock;
        attr_val_lock = val.val.b ? 1 : 0;
        esp_zb_zcl_attribute_t attr_field = {
            0xd020, {ESP_ZB_ZCL_ATTR_TYPE_U8, sizeof(uint8_t), &attr_val_lock}
        };
        esp_zb_zcl_write_attr_cmd_t wcmd = {
            .zcl_basic_cmd.dst_addr_u.addr_short = short_addr,
            .zcl_basic_cmd.dst_endpoint          = endpoint,
            .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
            .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
            .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
            .clusterID    = 0xe001,
            .attr_number  = 1,
            .attr_field   = &attr_field,
        };
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_write_attr_cmd_req(&wcmd);
        esp_zb_lock_release();
        ESP_LOGI(TAG, "[0x%04X EP%d] Child Lock → %s", short_addr, endpoint, val.val.b ? "LOCK" : "UNLOCK");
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
                    if (device_addrs[i] == info.short_addr) {
                        device_addrs[i] = 0xFFFE; break;
                    }
                }
                device_count--;
                app_gateway_store_device_addrs();
                app_gateway_remove_device_info(info.short_addr);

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

static esp_err_t esp_app_rainmaker_add_end_device(uint16_t device_type,
                                                    uint16_t short_address,
                                                    uint8_t  endpoint,
                                                    bool     storage)
{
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
            /* Power outage memory — cluster 0xe001 attr 0xd010 */
            esp_rmaker_param_t *pmem = esp_rmaker_param_create(
                "Power Outage Memory", NULL,
                esp_rmaker_str("off"), PROP_FLAG_READ | PROP_FLAG_WRITE);
            static const char *mem_list[] = {"off", "on", "restore"};
            esp_rmaker_param_add_valid_str_list(pmem, mem_list, 3);
            esp_rmaker_param_add_ui_type(pmem, ESP_RMAKER_UI_DROPDOWN);
            esp_rmaker_device_add_param(device, pmem);
            /* Indicator LED mode — cluster 0xe001 attr 0xd030 */
            esp_rmaker_param_t *pind = esp_rmaker_param_create(
                "Indicator Mode", NULL,
                esp_rmaker_str("off/on"), PROP_FLAG_READ | PROP_FLAG_WRITE);
            static const char *ind_list[] = {"off", "off/on", "on/off", "on"};
            esp_rmaker_param_add_valid_str_list(pind, ind_list, 4);
            esp_rmaker_param_add_ui_type(pind, ESP_RMAKER_UI_DROPDOWN);
            esp_rmaker_device_add_param(device, pind);
            /* Child lock — cluster 0xe001 attr 0xd020 */
            esp_rmaker_param_t *plock = esp_rmaker_param_create(
                "Child Lock", NULL,
                esp_rmaker_bool(false), PROP_FLAG_READ | PROP_FLAG_WRITE);
            esp_rmaker_param_add_ui_type(plock, ESP_RMAKER_UI_TOGGLE);
            esp_rmaker_device_add_param(device, plock);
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

    /* Battery % — only for battery-powered devices, not mains-powered plugs/lights */
    if (device_type != ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID) {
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
    node->pending_dps     = NULL;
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
    esp_rmaker_node_add_device(esp_rmaker_get_node(), device);

    if (storage) {
        bool found_slot = false;
        for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) {
            if (device_addrs[i] == 0xFFFE) {
                device_addrs[i] = short_address;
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
                                                uint8_t  endpoint)
{
    /* Already exists? */
    for (esp_rainmaker_gateway_joining_device_list_t *c = end_device_list; c; c = c->next) {
        if (c->zigbee_info.short_addr == short_address &&
            c->zigbee_info.endpoint   == endpoint) {
            ESP_LOGI(TAG, "Device 0x%04X EP%d already online", short_address, endpoint);
            return ESP_OK;
        }
    }
    esp_err_t err = esp_app_rainmaker_add_end_device(device_type, short_address, endpoint, true);
    if (err == ESP_OK) {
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
                if (device_addrs[i] == short_address) {
                    device_addrs[i] = 0xFFFE; break;
                }
            }
            device_count--;
            app_gateway_store_device_addrs();
            app_gateway_remove_device_info(short_address);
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
            snprintf(alert, sizeof(alert), "💧 Water leak detected! (%s)", dev_name);
            esp_rmaker_raise_alert(alert);
            break;
        case ZB_DEVICE_TYPE_PIR_LUX:
        case ZB_DEVICE_TYPE_MOTION:
            snprintf(alert, sizeof(alert), "🚶 Motion detected! (%s)", dev_name);
            esp_rmaker_raise_alert(alert);
            break;
        case ESP_ZB_HA_IAS_ZONE_ID:
        default:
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
    esp_rmaker_param_update_and_report(p, esp_rmaker_int(percent));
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
    static const char *time_str[] = {"10s", "30s", "60s", "120s"};
    const char *str = (value <= 3) ? time_str[value] : "30s";
    esp_rmaker_param_update_and_report(p, esp_rmaker_str(str));
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * Tuya DP command queue — enqueue on write, flush on next device wake
 * --------------------------------------------------------------------- */

/* Internal: actually transmit one DP frame to the device */
static esp_err_t tuya_dp_transmit(uint16_t short_address, uint8_t endpoint,
                                   uint8_t dp_id, uint8_t dp_type,
                                   const uint8_t *value, uint8_t value_len)
{
    uint16_t frame_len = 2 + 1 + 1 + 2 + value_len;
    uint8_t *frame = malloc(frame_len);
    if (!frame) return ESP_ERR_NO_MEM;

    static uint16_t seq = 0;
    frame[0] = (seq >> 8) & 0xFF;
    frame[1] =  seq       & 0xFF;
    seq++;
    frame[2] = dp_id;
    frame[3] = dp_type;
    frame[4] = (value_len >> 8) & 0xFF;
    frame[5] =  value_len       & 0xFF;
    memcpy(&frame[6], value, value_len);

    esp_zb_zcl_custom_cluster_cmd_req_t cmd = {0};
    cmd.zcl_basic_cmd.dst_addr_u.addr_short = short_address;
    cmd.zcl_basic_cmd.dst_endpoint          = endpoint;
    cmd.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
    cmd.address_mode     = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    cmd.profile_id       = ESP_ZB_AF_HA_PROFILE_ID;
    cmd.cluster_id       = 0xEF00;
    cmd.custom_cmd_id    = 0x00;
    cmd.dis_default_resp = true;
    cmd.direction        = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV;
    cmd.data.type        = ESP_ZB_ZCL_ATTR_TYPE_OCTET_STRING;
    cmd.data.size        = frame_len;
    cmd.data.value       = frame;

    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_custom_cluster_cmd_req(&cmd);
    esp_zb_lock_release();

    free(frame);
    return ESP_OK;
}

/* Public: enqueue a DP — it will be sent on next wake of the device.
 * If the device is always-on (rx_on_when_idle), send immediately instead. */
esp_err_t esp_app_rainmaker_send_tuya_dp(uint16_t short_address, uint8_t endpoint,
                                          uint8_t dp_id, uint8_t dp_type,
                                          const uint8_t *value, uint16_t value_len)
{
    if (value_len > 8) {
        ESP_LOGE(TAG, "Tuya DP value too large (%d)", value_len);
        return ESP_ERR_INVALID_ARG;
    }

    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) {
        ESP_LOGW(TAG, "[0x%04X EP%d] send_tuya_dp: device not in list — command dropped", short_address, endpoint);
        return ESP_ERR_NOT_FOUND;
    }

    /* Replace any existing pending command for the same dp_id — last write wins */
    tuya_pending_dp_t *existing = node->pending_dps;
    while (existing) {
        if (existing->dp_id == dp_id) {
            existing->dp_type  = dp_type;
            existing->value_len = (uint8_t)value_len;
            memcpy(existing->value, value, value_len);
            ESP_LOGI(TAG, "[0x%04X EP%d] Tuya DP%d queued (updated existing)",
                     short_address, endpoint, dp_id);
            return ESP_OK;
        }
        existing = existing->next;
    }

    /* New entry */
    tuya_pending_dp_t *pending = malloc(sizeof(tuya_pending_dp_t));
    if (!pending) return ESP_ERR_NO_MEM;
    pending->dp_id     = dp_id;
    pending->dp_type   = dp_type;
    pending->value_len = (uint8_t)value_len;
    memcpy(pending->value, value, value_len);
    pending->next      = node->pending_dps;
    node->pending_dps  = pending;

    ESP_LOGI(TAG, "[0x%04X EP%d] Tuya DP%d queued (will send on next wake)",
             short_address, endpoint, dp_id);
    return ESP_OK;
}

/* Public: flush all pending DPs for a device — call when any frame is
 * received from the device (it is awake at that moment). */
esp_err_t esp_app_rainmaker_flush_pending_dps(uint16_t short_address, uint8_t endpoint)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) {
        ESP_LOGD(TAG, "[0x%04X EP%d] flush: device not in list — queue skipped", short_address, endpoint);
        return ESP_OK;
    }

    /* Device is awake — flush any pending Tuya DP commands */
    if (!node->pending_dps) return ESP_OK;

    ESP_LOGI(TAG, "[0x%04X EP%d] Device awake — flushing pending DP commands",
             short_address, endpoint);

    tuya_pending_dp_t *cmd = node->pending_dps;
    node->pending_dps = NULL;  /* detach list before sending */

    while (cmd) {
        tuya_pending_dp_t *next = cmd->next;
        ESP_LOGI(TAG, "[0x%04X EP%d] Sending queued Tuya DP%d",
                 short_address, endpoint, cmd->dp_id);
        tuya_dp_transmit(short_address, endpoint,
                         cmd->dp_id, cmd->dp_type,
                         cmd->value, cmd->value_len);
        free(cmd);
        cmd = next;
    }
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_onoff(uint16_t short_address, uint8_t endpoint, bool state)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, ESP_RMAKER_DEF_POWER_NAME);
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_bool(state));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_power(uint16_t short_address, uint8_t endpoint, float watts)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, "Active Power");
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_float(watts));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_current(uint16_t short_address, uint8_t endpoint, float amps)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, "Current");
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_float(amps));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_voltage(uint16_t short_address, uint8_t endpoint, float volts)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, "Voltage");
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_float(volts));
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
    esp_rmaker_param_update_and_report(p, esp_rmaker_float(kwh));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_elec_scaling(uint16_t short_address, uint8_t endpoint,
                                                  uint16_t attr_id, uint16_t value)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    if (value == 0) value = 1;  /* guard against divide-by-zero */
    switch (attr_id) {
    case 0x0600: node->elec_scale.voltage_multiplier = value; break;
    case 0x0601: node->elec_scale.voltage_divisor    = value; break;
    case 0x0602: node->elec_scale.current_multiplier = value; break;
    case 0x0603: node->elec_scale.current_divisor    = value; break;
    case 0x0604: node->elec_scale.power_multiplier   = value; break;
    case 0x0605: node->elec_scale.power_divisor      = value; break;
    }
    ESP_LOGI("esp_app_rainmaker", "[0x%04X EP%d] Elec scale attr 0x%04X = %d",
             short_address, endpoint, attr_id, value);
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
    esp_rmaker_param_update_and_report(p, esp_rmaker_float(celsius));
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
    esp_rmaker_param_update_and_report(p, esp_rmaker_float(percent));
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
    esp_zb_zcl_read_attr_cmd_req(&elec_req);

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
    esp_zb_zcl_read_attr_cmd_req(&meter_req);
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



static void resume_device(void)
{
    app_gateway_read_device_addrs();
    for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) {
        if (device_addrs[i] != 0xFFFE) {
            uint8_t  endpoint = 0;
            uint16_t type     = 0;
            if (app_gateway_read_device_info(device_addrs[i], &endpoint, &type) == ESP_OK &&
                esp_app_rainmaker_add_end_device(type, device_addrs[i], endpoint, false) == ESP_OK) {
                device_count++;
                /* Start polling for mains-powered On/Off devices (smart plugs) */
                if (type == ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID) {
                    /* Read scaling factors from device */
                    static uint16_t scale_attrs[] = {0x0600, 0x0601, 0x0602, 0x0603, 0x0604, 0x0605};
                    esp_zb_zcl_read_attr_cmd_t scale_req = {0};
                    scale_req.zcl_basic_cmd.dst_addr_u.addr_short = device_addrs[i];
                    scale_req.zcl_basic_cmd.dst_endpoint          = endpoint;
                    scale_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
                    scale_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
                    scale_req.clusterID    = 0x0B04;
                    scale_req.attr_number  = 6;
                    scale_req.attr_field   = scale_attrs;
                    esp_zb_zcl_read_attr_cmd_req(&scale_req);
                    /* Read genBasic manufacturer info */
                    static uint16_t basic_attrs[] = {0x0004, 0x0005, 0x4000};
                    esp_zb_zcl_read_attr_cmd_t basic_req = {0};
                    basic_req.zcl_basic_cmd.dst_addr_u.addr_short = device_addrs[i];
                    basic_req.zcl_basic_cmd.dst_endpoint          = endpoint;
                    basic_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
                    basic_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
                    basic_req.clusterID    = 0x0000;
                    basic_req.attr_number  = 3;
                    basic_req.attr_field   = basic_attrs;
                    esp_zb_zcl_read_attr_cmd_req(&basic_req);
                    /* Read plug settings: power_outage(0xd010), child_lock(0xd020), indicator(0xd030) */
                    static uint16_t plug_attrs[] = {0xd010, 0xd020, 0xd030};
                    esp_zb_zcl_read_attr_cmd_t plug_req = {0};
                    plug_req.zcl_basic_cmd.dst_addr_u.addr_short = device_addrs[i];
                    plug_req.zcl_basic_cmd.dst_endpoint          = endpoint;
                    plug_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
                    plug_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
                    plug_req.clusterID    = 0xe001;
                    plug_req.attr_number  = 3;
                    plug_req.attr_field   = plug_attrs;
                    esp_zb_zcl_read_attr_cmd_req(&plug_req);
                    esp_app_rainmaker_start_plug_polling(device_addrs[i], endpoint);
                }
            }
        }
    }
    esp_rmaker_report_node_details();
}

/* -----------------------------------------------------------------------
 * Factory reset button
 * --------------------------------------------------------------------- */

static void button_factory_reset_pressed_cb(void *arg, void *data)
{
    if (!perform_factory_reset) {
        ESP_LOGI(TAG, "Factory reset triggered. Release to confirm.");
        perform_factory_reset = true;
    }
}

static void button_factory_reset_released_cb(void *arg, void *data)
{
    if (perform_factory_reset) {
        ESP_LOGI(TAG, "Starting factory reset");
        esp_rmaker_factory_reset(RESET_DELAY, REBOOT_DELAY);
        perform_factory_reset = false;
    }
}

static esp_err_t app_reset_button_register(button_handle_t btn)
{
    if (!btn) return ESP_ERR_INVALID_ARG;
    esp_err_t err = 0;
    err |= iot_button_register_cb(btn, BUTTON_LONG_PRESS_HOLD, button_factory_reset_pressed_cb, NULL);
    err |= iot_button_register_cb(btn, BUTTON_PRESS_UP, button_factory_reset_released_cb, NULL);
    return err;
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
    esp_rmaker_node_add_device(node, zigbee_gw_device);

    for (int i = 0; i < ZIGBEE_MAX_DEVICE_COUNT; i++) device_addrs[i] = 0xFFFE;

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