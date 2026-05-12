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
#define PARAM_DELETE         "Delete device"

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
        /* On/Off light control */
        uint32_t private_data = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
        device_params_t info = {
            .short_addr = (uint16_t)(private_data >> 16),
            .endpoint   = (uint8_t)(private_data),
        };
        esp_gateway_control_light_on_off(val.val.b, &info);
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

    /* ── On/Off light ── */
    case ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID:
        snprintf(device_name, sizeof(device_name), "Light_0x%04X_%d", short_address, endpoint);
        device = esp_rmaker_lightbulb_device_create(device_name, (void *)priv, false);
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
                esp_rmaker_bool(false), PROP_FLAG_READ);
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
                esp_rmaker_bool(false), PROP_FLAG_READ);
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
                esp_rmaker_bool(false), PROP_FLAG_READ);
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
                esp_rmaker_bool(false), PROP_FLAG_READ);
            esp_rmaker_param_add_ui_type(pm, ESP_RMAKER_UI_TOGGLE);
            esp_rmaker_device_add_param(device, pm);
            esp_rmaker_param_t *pi = esp_rmaker_param_create(
                PARAM_ILLUMINANCE, NULL,
                esp_rmaker_int(0), PROP_FLAG_READ);
            esp_rmaker_device_add_param(device, pi);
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
                esp_rmaker_float(0.0f), PROP_FLAG_READ);
            esp_rmaker_device_add_param(device, pt);
            esp_rmaker_param_t *ph = esp_rmaker_param_create(
                PARAM_HUMIDITY, NULL,
                esp_rmaker_float(0.0f), PROP_FLAG_READ);
            esp_rmaker_device_add_param(device, ph);
        }
        break;

    default:
        ESP_LOGW(TAG, "Unknown device type 0x%04X — not creating RainMaker device", device_type);
        free(priv);
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (!device) { free(priv); return ESP_ERR_NO_MEM; }

    /* Battery % — present on all battery-powered devices (cluster 0x0001) */
    esp_rmaker_param_t *bat = esp_rmaker_param_create(
        PARAM_BATTERY, NULL,
        esp_rmaker_int(0), PROP_FLAG_READ);
    esp_rmaker_device_add_param(device, bat);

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

esp_err_t esp_app_rainmaker_update_temperature(uint16_t short_address, uint8_t endpoint, float celsius)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_TEMPERATURE);
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_float(celsius));
    return ESP_OK;
}

esp_err_t esp_app_rainmaker_update_humidity(uint16_t short_address, uint8_t endpoint, float percent)
{
    esp_rainmaker_gateway_joining_device_list_t *node = find_device(short_address, endpoint);
    if (!node) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(node->device, PARAM_HUMIDITY);
    if (!p) return ESP_ERR_NOT_FOUND;
    esp_rmaker_param_update_and_report(p, esp_rmaker_float(percent));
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
 * Resume devices from NVS on boot
 * --------------------------------------------------------------------- */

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