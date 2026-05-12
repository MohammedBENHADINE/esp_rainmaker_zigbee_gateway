/* Zigbee Gateway Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#include <esp_log.h>
#include <math.h>
#include "sdkconfig.h"
#include <esp_app_rainmaker.h>
#include "esp_check.h"
#include "esp_netif.h"
#include "esp_vfs_eventfd.h"
#include "esp_spiffs.h"
#include "nvs_flash.h"
#include "esp_rcp_update.h"
#include "esp_coexist.h"
#include "esp_vfs_dev.h"
#include <esp_gateway_main.h>
#include <esp_gateway_control.h>

#if CONFIG_SW_COEXIST_ENABLE
#include "private/esp_coexist_internal.h"
#endif
#if CONFIG_OPENTHREAD_SPINEL_ONLY
#include "esp_radio_spinel.h"
#endif
#if (!defined ZB_MACSPLIT_HOST && defined ZB_MACSPLIT_DEVICE)
#error Only Zigbee gateway host device should be defined
#endif

#if CONFIG_M5STACK_ZIGBEE_GATEWAY_BOARD
#include "m5display.h"
#endif

static const char *TAG = "ESP_ZB_GATEWAY";

uint8_t gateway_ep = ESP_GW_ENDPOINT;

/* Forward declaration needed because signal handler uses it before definition */
static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask);

/* -----------------------------------------------------------------------
 * Helpers
 * --------------------------------------------------------------------- */

/* Return true if cluster_id is in the server cluster list of simple_desc */
static bool has_server_cluster(const esp_zb_af_simple_desc_1_1_t *desc, uint16_t cluster_id)
{
    for (uint8_t i = 0; i < desc->app_input_cluster_count; i++) {
        if (desc->app_cluster_list[i] == cluster_id) return true;
    }
    return false;
}

/* -----------------------------------------------------------------------
 * Detect device type from cluster list — never from device_id alone.
 *
 * Priority order matters: check more-specific profiles first.
 *
 * Returns one of the ESP_ZB_HA_* IDs or our custom sentinel values
 * defined in esp_app_rainmaker.h.
 * --------------------------------------------------------------------- */
static uint16_t detect_device_type(const esp_zb_af_simple_desc_1_1_t *desc)
{
    bool has_ias   = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE);
    bool has_lux   = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT);
    bool has_temp  = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT);
    bool has_humi  = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT);
    bool has_onoff = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF);

    /* PIR + LUX: IAS zone AND illuminance */
    if (has_ias && has_lux)  return ZB_DEVICE_TYPE_PIR_LUX;

    /* Temp + Humidity sensor */
    if (has_temp && has_humi) return ZB_DEVICE_TYPE_TEMP_HUMIDITY;

    /* Temp only */
    if (has_temp)             return ZB_DEVICE_TYPE_TEMP_HUMIDITY;

    /* Door / window sensor: IAS zone only */
    if (has_ias)              return ESP_ZB_HA_IAS_ZONE_ID;

    /* On/Off light */
    if (has_onoff)            return ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID;

    return 0xFFFF; /* unknown */
}

/* -----------------------------------------------------------------------
 * IAS Zone helpers
 * --------------------------------------------------------------------- */

static esp_err_t zb_ias_zone_enroll_request_handler(const esp_zb_zcl_ias_zone_enroll_request_message_t *message)
{
    esp_zb_zcl_ias_zone_enroll_response_cmd_t resp_cmd = {
        .zcl_basic_cmd.dst_addr_u.addr_short = message->info.src_address.u.short_addr,
        .zcl_basic_cmd.dst_endpoint          = message->info.src_endpoint,
        .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
        .address_mode    = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .enroll_rsp_code = ESP_ZB_ZCL_IAS_ZONE_ENROLL_RESPONSE_CODE_SUCCESS,
        .zone_id         = 1,
    };
    esp_zb_zcl_ias_zone_enroll_cmd_resp(&resp_cmd);
    return ESP_OK;
}

static esp_err_t zb_ias_zone_status_change_handler(const esp_zb_zcl_ias_zone_status_change_notification_message_t *message)
{
    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty message");
    ESP_RETURN_ON_FALSE(message->info.status == ESP_ZB_ZCL_STATUS_SUCCESS,
                        ESP_ERR_INVALID_ARG, TAG, "Received message: error status(%d)", message->info.status);
    ESP_LOGI(TAG, "Received IAS zone status: 0x%x, zone id: 0x%x", message->zone_status, message->zone_id);
    /* bit 0 of zone_status = alarm1 (motion or open) */
    esp_app_rainmaker_update_ias_param(message->info.src_address.u.short_addr,
                                       message->info.src_endpoint,
                                       (message->zone_status & 0x1));
    return ESP_OK;
}

static void esp_zigbee_write_ias_cie_address(uint16_t short_addr, uint8_t endpoint)
{
    esp_zb_ieee_addr_t ieee_addr;
    esp_zb_get_long_address(ieee_addr);
    esp_zb_zcl_attribute_t attr_field = {
        ESP_ZB_ZCL_ATTR_IAS_ZONE_IAS_CIE_ADDRESS_ID,
        {ESP_ZB_ZCL_ATTR_TYPE_IEEE_ADDR, sizeof(esp_zb_ieee_addr_t), ieee_addr}
    };
    esp_zb_zcl_write_attr_cmd_t cmd_req = {
        .zcl_basic_cmd.dst_addr_u.addr_short = short_addr,
        .zcl_basic_cmd.dst_endpoint          = endpoint,
        .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .direction    = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
        .clusterID    = ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE,
        .attr_number  = 1,
        .attr_field   = &attr_field,
    };
    esp_zb_zcl_write_attr_cmd_req(&cmd_req);

    /* Proactively send Zone Enroll Response so the device gets zone_id=1
     * without waiting for it to send an Enroll Request first.
     * Some sensors (especially Tuya) skip the Enroll Request entirely and
     * report with zone_id=0xff until the coordinator sends this. */
    esp_zb_zcl_ias_zone_enroll_response_cmd_t enroll_resp = {
        .zcl_basic_cmd.dst_addr_u.addr_short = short_addr,
        .zcl_basic_cmd.dst_endpoint          = endpoint,
        .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
        .address_mode    = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .enroll_rsp_code = ESP_ZB_ZCL_IAS_ZONE_ENROLL_RESPONSE_CODE_SUCCESS,
        .zone_id         = 1,
    };
    esp_zb_zcl_ias_zone_enroll_cmd_resp(&enroll_resp);
    ESP_LOGI("ESP_ZB_GATEWAY", "[0x%04X EP%d] Sent proactive IAS Zone Enroll Response (zone_id=1)",
             short_addr, endpoint);
}

/* -----------------------------------------------------------------------
 * Attribute report handler — catches temperature, humidity, illuminance
 * --------------------------------------------------------------------- */

static esp_err_t zb_attribute_report_handler(const esp_zb_zcl_report_attr_message_t *message)
{
    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty attr report message");
    if (message->status != ESP_ZB_ZCL_STATUS_SUCCESS) return ESP_ERR_INVALID_ARG;

    uint16_t src_addr  = message->src_address.u.short_addr;
    uint8_t  src_ep    = message->src_endpoint;
    uint16_t cluster   = message->cluster;
    uint16_t attr_id   = message->attribute.id;
    void    *val       = message->attribute.data.value;

    if (!val) return ESP_OK;

    if (cluster == ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT &&
        attr_id == ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID) {
        int16_t raw = *(int16_t *)val;
        float temp  = raw / 100.0f;
        ESP_LOGI(TAG, "[0x%04X EP%d] Temperature: %.2f °C", src_addr, src_ep, temp);
        esp_app_rainmaker_update_temperature(src_addr, src_ep, temp);
    }
    else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT &&
             attr_id == ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID) {
        uint16_t raw = *(uint16_t *)val;
        float humi   = raw / 100.0f;
        ESP_LOGI(TAG, "[0x%04X EP%d] Humidity: %.2f %%", src_addr, src_ep, humi);
        esp_app_rainmaker_update_humidity(src_addr, src_ep, humi);
    }
    else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT &&
             attr_id == ESP_ZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID) {
        uint16_t raw = *(uint16_t *)val;
        /* ZCL Illuminance cluster encodes lux as: raw = 10000 * log10(lux) + 1
         * Decode: lux = 10 ^ ((raw - 1) / 10000)
         * raw=0 means lux=0 (darkness), raw=1 means 1 lux */
        uint32_t lux = 0;
        if (raw > 1) {
            lux = (uint32_t)pow(10.0f, (raw - 1) / 10000.0f);
        }
        ESP_LOGI(TAG, "[0x%04X EP%d] Illuminance: %lu lux (raw 0x%04X)", src_addr, src_ep, lux, raw);
        esp_app_rainmaker_update_illuminance(src_addr, src_ep, (uint16_t)lux);
    }
    else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG &&
             attr_id == 0x0021) { /* BatteryPercentageRemaining */
        /* ZCL battery percentage: value is in units of 0.5%, divide by 2 */
        uint8_t raw     = *(uint8_t *)val;
        uint8_t percent = raw / 2;
        ESP_LOGI(TAG, "[0x%04X EP%d] Battery: %d%%", src_addr, src_ep, percent);
        esp_app_rainmaker_update_battery(src_addr, src_ep, percent);
    }
    else {
        ESP_LOGD(TAG, "[0x%04X EP%d] Attr report cluster=0x%04X attr=0x%04X (unhandled)",
                 src_addr, src_ep, cluster, attr_id);
    }
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * simple_desc_cb — identify device by cluster list, register in RainMaker
 * --------------------------------------------------------------------- */

static void simple_desc_cb(esp_zb_zdp_status_t zdo_status, esp_zb_af_simple_desc_1_1_t *simple_desc, void *user_ctx)
{
    device_params_t *device = (device_params_t *)user_ctx;
    uint16_t short_addr = device->short_addr;
    uint8_t  endpoint   = device->endpoint;
    free(device);

    if (zdo_status != ESP_ZB_ZDP_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "[0x%04X EP%d] Simple desc failed (status=%d)", short_addr, endpoint, zdo_status);
        return;
    }

    /* Log full cluster profile */
    ESP_LOGI(TAG, "[DISC 0x%04X EP%d] Device type : 0x%04X", short_addr, endpoint, simple_desc->app_device_id);
    uint8_t in  = simple_desc->app_input_cluster_count;
    uint8_t out = simple_desc->app_output_cluster_count;
    ESP_LOGI(TAG, "[DISC 0x%04X EP%d] Server clusters (%d):", short_addr, endpoint, in);
    for (uint8_t i = 0; i < in;  i++)
        ESP_LOGI(TAG, "[DISC 0x%04X EP%d]   [S] 0x%04X", short_addr, endpoint, simple_desc->app_cluster_list[i]);
    ESP_LOGI(TAG, "[DISC 0x%04X EP%d] Client clusters (%d):", short_addr, endpoint, out);
    for (uint8_t i = 0; i < out; i++)
        ESP_LOGI(TAG, "[DISC 0x%04X EP%d]   [C] 0x%04X", short_addr, endpoint, simple_desc->app_cluster_list[in + i]);

    /* Detect what this device actually is */
    uint16_t detected = detect_device_type(simple_desc);
    ESP_LOGI(TAG, "[DISC 0x%04X EP%d] Detected as: 0x%04X", short_addr, endpoint, detected);

    /* For pure IAS zone devices, read Zone Type attr (0x0001) to distinguish
     * door / leak / motion / fire before registering in RainMaker */
    if (detected == ESP_ZB_HA_IAS_ZONE_ID) {
        /* Read IAS Zone Type attribute synchronously via direct attr read.
         * We use a simple ZCL read — the response arrives in zb_action_handler
         * as ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID.  Until we get the response,
         * register as generic IAS zone (door) — the user can re-add if wrong.
         * For now, fall through to switch which handles ESP_ZB_HA_IAS_ZONE_ID. */
        esp_zb_zcl_read_attr_cmd_t read_req = {
            .zcl_basic_cmd = {
                .dst_addr_u.addr_short = short_addr,
                .dst_endpoint          = endpoint,
                .src_endpoint          = ESP_GW_ENDPOINT,
            },
            .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
            .clusterID    = ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE,
        };
        uint16_t zone_type_attr = ESP_ZB_ZCL_ATTR_IAS_ZONE_ZONETYPE_ID;
        read_req.attr_number  = 1;
        read_req.attr_field   = &zone_type_attr;
        esp_zb_zcl_read_attr_cmd_req(&read_req);
        /* Registration will happen via zb_action_handler READ_ATTR_RESP */
        /* Still register now as fallback in case response doesn't come */
    }

    switch (detected) {

    case ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID:
        esp_app_rainmaker_add_joining_device(ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID, short_addr, endpoint);
        break;

    case ESP_ZB_HA_IAS_ZONE_ID:
        esp_zigbee_write_ias_cie_address(short_addr, endpoint);
        esp_app_rainmaker_add_joining_device(ESP_ZB_HA_IAS_ZONE_ID, short_addr, endpoint);
        break;

    case ZB_DEVICE_TYPE_PIR_LUX:
        esp_zigbee_write_ias_cie_address(short_addr, endpoint);
        esp_app_rainmaker_add_joining_device(ZB_DEVICE_TYPE_PIR_LUX, short_addr, endpoint);
        break;

    case ZB_DEVICE_TYPE_TEMP_HUMIDITY:
        esp_app_rainmaker_add_joining_device(ZB_DEVICE_TYPE_TEMP_HUMIDITY, short_addr, endpoint);
        break;

    default:
        ESP_LOGW(TAG, "[0x%04X EP%d] Unknown device type 0x%04X — not registered",
                 short_addr, endpoint, detected);
        return;
    }

    /* Immediately read battery % so it shows a real value instead of 0.
     * Response comes via ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID -> zb_read_attr_resp_handler
     * which routes battery (cluster 0x0001 attr 0x0021) to update_battery(). */
    {
        uint16_t bat_attr = 0x0021; /* BatteryPercentageRemaining */
        esp_zb_zcl_read_attr_cmd_t bat_req = {
            .zcl_basic_cmd = {
                .dst_addr_u.addr_short = short_addr,
                .dst_endpoint          = endpoint,
                .src_endpoint          = ESP_GW_ENDPOINT,
            },
            .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
            .clusterID    = ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
            .attr_number  = 1,
            .attr_field   = &bat_attr,
        };
        esp_zb_zcl_read_attr_cmd_req(&bat_req);
    }
}

/* -----------------------------------------------------------------------
 * user_find_cb — called by match_cluster; now always proceeds
 * --------------------------------------------------------------------- */

/* user_find_cb removed — simple_desc_req is now called directly from
 * ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE, bypassing match_cluster which returns
 * 0xFFFF on SDK v1.6 when num_in_clusters=0. */

/* -----------------------------------------------------------------------
 * ZCL action handler
 * --------------------------------------------------------------------- */

static esp_err_t zb_read_attr_resp_handler(const esp_zb_zcl_cmd_read_attr_resp_message_t *message)
{
    if (!message || message->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) return ESP_OK;

    uint16_t src_addr = message->info.src_address.u.short_addr;
    uint8_t  src_ep   = message->info.src_endpoint;
    uint16_t cluster  = message->info.cluster;

    esp_zb_zcl_read_attr_resp_variable_t *var = message->variables;
    while (var) {
        if (!var->attribute.data.value) { var = var->next; continue; }

        /* Battery percentage (cluster 0x0001, attr 0x0021) */
        if (cluster == ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG &&
            var->attribute.id == 0x0021) {
            uint8_t raw     = *(uint8_t *)var->attribute.data.value;
            uint8_t percent = raw / 2;
            ESP_LOGI(TAG, "[0x%04X EP%d] Battery (read): %d%%", src_addr, src_ep, percent);
            esp_app_rainmaker_update_battery(src_addr, src_ep, percent);
        }

        /* IAS Zone Type (cluster 0x0500, attr 0x0001) */
        else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE &&
                 var->attribute.id == ESP_ZB_ZCL_ATTR_IAS_ZONE_ZONETYPE_ID) {
            uint16_t zone_type = *(uint16_t *)var->attribute.data.value;
            ESP_LOGI(TAG, "[0x%04X EP%d] IAS Zone Type: 0x%04X", src_addr, src_ep, zone_type);

            uint16_t reclassified;
            switch (zone_type) {
            case ZB_IAS_ZONE_TYPE_WATER:  reclassified = ZB_DEVICE_TYPE_WATER_LEAK; break;
            case ZB_IAS_ZONE_TYPE_MOTION: reclassified = ZB_DEVICE_TYPE_MOTION;     break;
            case ZB_IAS_ZONE_TYPE_FIRE:   reclassified = ZB_DEVICE_TYPE_FIRE;       break;
            case ZB_IAS_ZONE_TYPE_CONTACT:
            default:                      reclassified = ESP_ZB_HA_IAS_ZONE_ID;     break;
            }

            if (reclassified != ESP_ZB_HA_IAS_ZONE_ID) {
                ESP_LOGI(TAG, "[0x%04X EP%d] Reclassifying to 0x%04X",
                         src_addr, src_ep, reclassified);
                esp_app_rainmaker_remove_device(src_addr, src_ep);
                esp_zigbee_write_ias_cie_address(src_addr, src_ep);
                esp_app_rainmaker_add_joining_device(reclassified, src_addr, src_ep);
            }
        }

        var = var->next;
    }
    return ESP_OK;
}


static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    esp_err_t ret = ESP_OK;
    switch (callback_id) {
    case ESP_ZB_CORE_CMD_IAS_ZONE_ZONE_ENROLL_REQUEST_ID:
        ret = zb_ias_zone_enroll_request_handler(
                  (esp_zb_zcl_ias_zone_enroll_request_message_t *)message);
        break;
    case ESP_ZB_CORE_CMD_IAS_ZONE_ZONE_STATUS_CHANGE_NOT_ID:
        ret = zb_ias_zone_status_change_handler(
                  (esp_zb_zcl_ias_zone_status_change_notification_message_t *)message);
        break;
    case ESP_ZB_CORE_REPORT_ATTR_CB_ID:
        ret = zb_attribute_report_handler(
                  (esp_zb_zcl_report_attr_message_t *)message);
        break;
    case ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID:
        ret = zb_read_attr_resp_handler(
                  (esp_zb_zcl_cmd_read_attr_resp_message_t *)message);
        break;
    default:
        ESP_LOGD(TAG, "Unhandled ZB callback 0x%x", callback_id);
        break;
    }
    return ret;
}

/* -----------------------------------------------------------------------
 * Signal handler
 * --------------------------------------------------------------------- */

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p     = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;
    esp_zb_zdo_signal_device_annce_params_t *dev_annce_params = NULL;

    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Zigbee stack initialized");
        esp_app_rainmaker_main();
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;

    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Start network formation");
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
        } else {
            ESP_LOGE(TAG, "Failed to initialize Zigbee stack (status: %d)", err_status);
        }
        break;

    case ESP_ZB_BDB_SIGNAL_FORMATION:
        if (err_status == ESP_OK) {
            esp_zb_ieee_addr_t ieee_address;
            esp_zb_get_long_address(ieee_address);
            ESP_LOGI(TAG, "Formed network successfully (ieee: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x, PAN:0x%04hx, Ch:%d)",
                     ieee_address[7], ieee_address[6], ieee_address[5], ieee_address[4],
                     ieee_address[3], ieee_address[2], ieee_address[1], ieee_address[0],
                     esp_zb_get_pan_id(), esp_zb_get_current_channel());
#if CONFIG_M5STACK_ZIGBEE_GATEWAY_BOARD
            esp_event_post(M5STACK_DISPLAY_EVENT, DISPLAY_ZIGBEE_PANID_EVENT, NULL, 0, portMAX_DELAY);
#endif
        } else {
            ESP_LOGI(TAG, "Restart network formation (status: %d)", err_status);
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_NETWORK_FORMATION, 1000);
        }
        break;

    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) ESP_LOGI(TAG, "Network steering started");
        break;

    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE:
        dev_annce_params = (esp_zb_zdo_signal_device_annce_params_t *)
                               esp_zb_app_signal_get_params(p_sg_p);
        ESP_LOGI(TAG, "New device commissioned or rejoined (short: 0x%04hx)",
                 dev_annce_params->device_short_addr);
        {
            /* Skip match_cluster entirely — it returns 0xFFFF on this SDK
             * when num_in_clusters=0.  Go straight to simple_desc on EP1.
             * Nearly all HA end-devices use endpoint 1 as their primary EP. */
            uint16_t addr = dev_annce_params->device_short_addr;
            device_params_t *device = (device_params_t *)malloc(sizeof(device_params_t));
            if (device) {
                device->short_addr = addr;
                device->endpoint   = 1;
                esp_zb_zdo_simple_desc_req_param_t req = {
                    .addr_of_interest = addr,
                    .endpoint         = 1,
                };
                esp_zb_zdo_simple_desc_req(&req, simple_desc_cb, (void *)device);
            }
        }
        break;

    default:
        ESP_LOGI(TAG, "ZDO signal: %d, status: %d", sig_type, err_status);
        break;
    }
}

/* -----------------------------------------------------------------------
 * RCP error + Zigbee task
 * --------------------------------------------------------------------- */

void rcp_error_handler(void)
{
#if(CONFIG_AUTO_UPDATE_RCP)
    ESP_LOGI(TAG, "Re-flashing RCP");
    zb_gateway_update_rcp();
#endif
    esp_restart();
}

#if CONFIG_OPENTHREAD_SPINEL_ONLY
static esp_err_t check_ot_rcp_version(void)
{
    char internal_rcp_version[RCP_VERSION_MAX_SIZE];
    ESP_RETURN_ON_ERROR(esp_radio_spinel_rcp_version_get(internal_rcp_version, ESP_RADIO_SPINEL_ZIGBEE),
                        TAG, "Fail to get rcp version from radio spinel");
    ESP_LOGI(TAG, "Running RCP Version: %s", internal_rcp_version);
#if(CONFIG_AUTO_UPDATE_RCP)
    esp_zb_gateway_board_try_update(internal_rcp_version);
#endif
    return ESP_OK;
}
#endif

#if(CONFIG_AUTO_UPDATE_RCP)
static void zb_gateway_update_rcp(void)
{
    esp_zb_rcp_deinit();
    if (esp_rcp_update() != ESP_OK) esp_rcp_mark_image_verified(false);
    esp_restart();
}

static void esp_zb_gateway_board_try_update(const char *rcp_version_str)
{
    char version_str[RCP_VERSION_MAX_SIZE];
    if (esp_rcp_load_version_in_storage(version_str, sizeof(version_str)) == ESP_OK) {
        ESP_LOGI(TAG, "Storage RCP Version: %s", version_str);
        if (strcmp(version_str, rcp_version_str)) {
            ESP_LOGI(TAG, "*** NOT MATCH VERSION! ***");
            zb_gateway_update_rcp();
        } else {
            ESP_LOGI(TAG, "*** MATCH VERSION! ***");
            esp_rcp_mark_image_verified(true);
        }
    } else {
        ESP_LOGI(TAG, "RCP firmware not found in storage, will reboot to try next image");
        esp_rcp_mark_image_verified(false);
        esp_restart();
    }
}

static esp_err_t init_spiffs(void)
{
    esp_vfs_spiffs_conf_t rcp_fw_conf = {
        .base_path = "/rcp_fw", .partition_label = "rcp_fw",
        .max_files = 10, .format_if_mount_failed = false
    };
    esp_vfs_spiffs_register(&rcp_fw_conf);
    return ESP_OK;
}
#endif

static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_ERROR_CHECK(esp_zb_bdb_start_top_level_commissioning(mode_mask));
}

static void esp_zb_task(void *pvParameters)
{
#if CONFIG_OPENTHREAD_SPINEL_ONLY
    esp_radio_spinel_register_rcp_failure_handler(rcp_error_handler, ESP_RADIO_SPINEL_ZIGBEE);
#endif
    esp_zb_cfg_t zb_nwk_cfg = ESP_ZB_ZC_CONFIG();
    esp_zb_init(&zb_nwk_cfg);
#if CONFIG_OPENTHREAD_SPINEL_ONLY
    ESP_ERROR_CHECK(check_ot_rcp_version());
#endif
    esp_zb_attribute_list_t *esp_zb_basic_cluster    = esp_zb_basic_cluster_create(NULL);
    esp_zb_attribute_list_t *esp_zb_identify_cluster = esp_zb_identify_cluster_create(NULL);
    esp_zb_attribute_list_t *esp_zb_time_cluster     = esp_zb_time_cluster_create(NULL);
    esp_zb_cluster_list_t   *esp_zb_cluster_list     = esp_zb_zcl_cluster_list_create();
    esp_zb_cluster_list_add_basic_cluster(esp_zb_cluster_list, esp_zb_basic_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_cluster_list_add_identify_cluster(esp_zb_cluster_list, esp_zb_identify_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_cluster_list_add_time_cluster(esp_zb_cluster_list, esp_zb_time_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_ep_list_t *esp_zb_ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t endpoint_config = {
        .endpoint       = ESP_GW_ENDPOINT,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id  = ESP_ZB_HA_HOME_GATEWAY_DEVICE_ID,
        .app_device_version = 0,
    };
    esp_zb_ep_list_add_gateway_ep(esp_zb_ep_list, esp_zb_cluster_list, endpoint_config);
    esp_zb_device_register(esp_zb_ep_list);
    esp_zb_core_action_handler_register(zb_action_handler);
    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
    esp_rcp_update_deinit();
    vTaskDelete(NULL);
}

void app_main(void)
{
    esp_zb_platform_config_t config = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config  = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    ESP_ERROR_CHECK(esp_zb_gateway_console_init());
#endif
#if CONFIG_M5STACK_ZIGBEE_GATEWAY_BOARD
    app_m5stack_display_start();
#endif
#if(CONFIG_AUTO_UPDATE_RCP)
    esp_rcp_update_config_t rcp_update_config = ESP_ZB_RCP_UPDATE_CONFIG();
    ESP_ERROR_CHECK(init_spiffs());
    ESP_ERROR_CHECK(esp_rcp_update_init(&rcp_update_config));
#endif
    xTaskCreate(esp_zb_task, "Zigbee_main", 8192, NULL, 5, NULL);
}