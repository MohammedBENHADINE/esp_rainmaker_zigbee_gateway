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
    bool has_ias      = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE);
    bool has_lux      = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT);
    bool has_temp     = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT);
    bool has_humi     = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT);
    bool has_onoff    = has_server_cluster(desc, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF);
    bool has_elec     = has_server_cluster(desc, 0x0B04); /* Electrical Measurement */
    bool has_metering = has_server_cluster(desc, 0x0702); /* Simple Metering */

    /* PIR + LUX: IAS zone AND illuminance */
    if (has_ias && has_lux)  return ZB_DEVICE_TYPE_PIR_LUX;

    /* Temp + Humidity sensor. Excludes elec/metering devices: our
     * 2-channel energy meter also exposes Temperature Measurement
     * (0x0402) for its own board temp, which used to get caught here
     * before the elec/metering check further down was ever reached. */
    if (has_temp && has_humi && !has_elec && !has_metering) return ZB_DEVICE_TYPE_TEMP_HUMIDITY;

    /* Temp only — same exclusion as above */
    if (has_temp && !has_elec && !has_metering) return ZB_DEVICE_TYPE_TEMP_HUMIDITY;

    /* Door / window sensor: IAS zone only */
    if (has_ias)              return ESP_ZB_HA_IAS_ZONE_ID;

    /* On/Off light / smart plug — has a relay. Checked BEFORE the meter
     * case below: a smart plug with metering (TS011F etc.) has On/Off
     * *and* Electrical Measurement/Metering, and we still want that one
     * routed through the existing plug path, not the new meter path. */
    if (has_onoff)            return ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID;

    /* Pure energy meter: Electrical Measurement and/or Metering, no
     * relay. This is the gap that used to fall through to "unknown" —
     * a measurement-only device (clamp-on meter, our 2-channel BL0939
     * board) was never recognized at all, since the old logic only ever
     * reached elec-measurement handling via the has_onoff branch above. */
    if (has_elec || has_metering) return ZB_DEVICE_TYPE_ENERGY_METER;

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
    uint16_t src_addr = message->info.src_address.u.short_addr;
    uint8_t  src_ep   = message->info.src_endpoint;
    bool alarm_active = (message->zone_status & 0x1) != 0;
    /* Device is awake — flush any pending ZCL writes */
    esp_app_rainmaker_flush_pending_writes(src_addr, src_ep);
    esp_app_rainmaker_update_ias_param(src_addr, src_ep, alarm_active);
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
    /* Device is awake — flush any pending ZCL writes */
    esp_app_rainmaker_flush_pending_writes(src_addr, src_ep);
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
        /* Tuya DP12 already reports illuminance directly — skip ZCL path to avoid
         * duplicate MQTT publishes that blow the budget. Log only. */
        uint16_t raw = *(uint16_t *)val;
        uint32_t lux = (raw > 1) ? (uint32_t)pow(10.0f, (raw - 1) / 10000.0f) : 0;
        ESP_LOGD(TAG, "[0x%04X EP%d] Illuminance (ZCL, suppressed): %lu lux", src_addr, src_ep, lux);
    }
    else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG &&
             attr_id == 0x0021) { /* BatteryPercentageRemaining */
        /* Tuya DP4 already reports battery % directly — suppress ZCL path
         * to avoid duplicate MQTT publishes. Log only. */
        uint8_t raw = *(uint8_t *)val;
        ESP_LOGD(TAG, "[0x%04X EP%d] Battery (ZCL, suppressed): %d%%", src_addr, src_ep, raw / 2);
    }
    else if (cluster == 0x0006 &&  /* On/Off */
             attr_id == ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID) {
        bool state = *(uint8_t *)val != 0;
        ESP_LOGI(TAG, "[0x%04X EP%d] On/Off: %s", src_addr, src_ep, state ? "ON" : "OFF");
        esp_app_rainmaker_update_onoff(src_addr, src_ep, state);
    }
    else if (cluster == 0x0B04) {  /* Electrical Measurement */
        uint16_t v_mul, v_div, i_mul, i_div, p_mul, p_div;
        if (!esp_app_rainmaker_get_elec_scaling(src_addr, src_ep,
                &v_mul, &v_div, &i_mul, &i_div, &p_mul, &p_div)) {
            v_mul=1; v_div=1; i_mul=1; i_div=1000; p_mul=1; p_div=1;
        }
        if (attr_id == 0x050B) {
            int16_t raw = *(int16_t *)val;
            float watts = (float)raw * p_mul / p_div;
            ESP_LOGI(TAG, "[0x%04X EP%d] Active Power: %.1f W", src_addr, src_ep, watts);
            esp_app_rainmaker_update_power(src_addr, src_ep, watts);
        } else if (attr_id == 0x0508) {
            uint16_t raw = *(uint16_t *)val;
            float amps = (float)raw * i_mul / i_div;
            ESP_LOGI(TAG, "[0x%04X EP%d] Current: %.3f A", src_addr, src_ep, amps);
            esp_app_rainmaker_update_current(src_addr, src_ep, amps);
        } else if (attr_id == 0x0505) {
            uint16_t raw = *(uint16_t *)val;
            float volts = (float)raw * v_mul / v_div;
            ESP_LOGI(TAG, "[0x%04X EP%d] Voltage: %.1f V", src_addr, src_ep, volts);
            esp_app_rainmaker_update_voltage(src_addr, src_ep, volts);
        } else if (attr_id == 0x050E) {
            int16_t raw = *(int16_t *)val;
            float var_q = (float)raw * p_mul / p_div;
            ESP_LOGI(TAG, "[0x%04X EP%d] Reactive Power: %.1f VAr", src_addr, src_ep, var_q);
            esp_app_rainmaker_update_reactive_power(src_addr, src_ep, var_q);
        } else if (attr_id == 0x050F) {
            uint16_t raw = *(uint16_t *)val;
            float va = (float)raw * p_mul / p_div;
            ESP_LOGI(TAG, "[0x%04X EP%d] Apparent Power: %.1f VA", src_addr, src_ep, va);
            esp_app_rainmaker_update_apparent_power(src_addr, src_ep, va);
        } else if (attr_id == 0x0510) {
            int8_t raw = *(int8_t *)val;
            float pf = (float)raw / 100.0f;
            ESP_LOGI(TAG, "[0x%04X EP%d] Power Factor: %.2f", src_addr, src_ep, pf);
            esp_app_rainmaker_update_power_factor(src_addr, src_ep, pf);
        }
    }
    /* seMetering CurrentSummationDelivered — unsolicited report */
    else if (cluster == 0x0702 && attr_id == 0x0000) {
        uint64_t raw = 0;
        memcpy(&raw, val, 6); /* uint48 — 6 bytes on the wire */
        float kwh = (float)raw / 100.0f;
        ESP_LOGI(TAG, "[0x%04X EP%d] Energy: %.2f kWh", src_addr, src_ep, kwh);
        esp_app_rainmaker_update_energy(src_addr, src_ep, kwh);
    }
    /* seMetering CurrentSummationReceived — unsolicited report (bidirectional) */
    else if (cluster == 0x0702 && attr_id == 0x0001) {
        uint64_t raw = 0;
        memcpy(&raw, val, 6);
        float kwh = (float)raw / 100.0f;
        ESP_LOGI(TAG, "[0x%04X EP%d] Energy Received: %.2f kWh", src_addr, src_ep, kwh);
        esp_app_rainmaker_update_energy_received(src_addr, src_ep, kwh);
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

/* Forward declarations */
static void simple_desc_cb(esp_zb_zdp_status_t zdo_status,
                            esp_zb_af_simple_desc_1_1_t *simple_desc,
                            void *user_ctx);
static void simple_desc_retry_cb(uint8_t unused);

/* -----------------------------------------------------------------------
 * active_ep_cb — called after active endpoints request.
 * Fires simple_desc_req on each discovered endpoint.
 * Handles devices that don't use EP1 (smart plugs, multi-channel devices).
 * --------------------------------------------------------------------- */

static void active_ep_cb(esp_zb_zdp_status_t zdo_status,
                          uint8_t ep_count, uint8_t *ep_id_list,
                          void *user_ctx)
{
    device_params_t *device = (device_params_t *)user_ctx;

    if (zdo_status != ESP_ZB_ZDP_STATUS_SUCCESS || ep_count == 0) {
        ESP_LOGW(TAG, "[0x%04X] Active EP request failed (status=%d) — falling back to EP1",
                 device->short_addr, zdo_status);
        /* Fallback: try EP1 directly */
        device->endpoint = 1;
        esp_zb_zdo_simple_desc_req_param_t req = {
            .addr_of_interest = device->short_addr,
            .endpoint         = 1,
        };
        esp_zb_zdo_simple_desc_req(&req, simple_desc_cb, (void *)device);
        return;
    }

    ESP_LOGI(TAG, "[0x%04X] Active endpoints (%d):", device->short_addr, ep_count);
    for (uint8_t i = 0; i < ep_count; i++)
        ESP_LOGI(TAG, "[0x%04X]   EP%d", device->short_addr, ep_id_list[i]);

    /* Query simple descriptor on EVERY active endpoint, not just the
     * first. The old code only ever looked at ep_id_list[0] — fine for a
     * single-endpoint device, but it silently drops every endpoint past
     * the first on a real multi-endpoint device (e.g. our 2-channel
     * energy meter, which puts CT1 on EP1 and CT2 on EP2 — the old code
     * would register CT1 and never even ask about EP2).
     *
     * Each endpoint gets its own independently-allocated device_params_t
     * and its own simple_desc_req — these are async and keyed by the
     * user_ctx pointer the stack hands back in simple_desc_cb, so firing
     * several in a row here is safe; they don't need to be sequenced one
     * after another the way esp_zb_discovery.c's passive logger does it.
     *
     * Skip endpoint 0 (ZDO) and 242 (Green Power), same convention as
     * esp_zb_discovery.c. */
    uint16_t short_addr = device->short_addr;
    esp_zb_ieee_addr_t ieee_addr;
    memcpy(ieee_addr, device->ieee_addr, sizeof(esp_zb_ieee_addr_t));
    free(device);
    device = NULL;

    for (uint8_t i = 0; i < ep_count; i++) {
        uint8_t ep = ep_id_list[i];
        if (ep == 0 || ep == 242) {
            ESP_LOGI(TAG, "[0x%04X]   EP%d skipped (ZDO/Green Power)", short_addr, ep);
            continue;
        }
        device_params_t *ep_device = malloc(sizeof(device_params_t));
        if (!ep_device) {
            ESP_LOGE(TAG, "[0x%04X EP%d] malloc failed — endpoint dropped", short_addr, ep);
            continue;
        }
        memset(ep_device, 0, sizeof(device_params_t));
        ep_device->short_addr = short_addr;
        ep_device->endpoint   = ep;
        memcpy(ep_device->ieee_addr, ieee_addr, sizeof(esp_zb_ieee_addr_t));
        esp_zb_zdo_simple_desc_req_param_t req = {
            .addr_of_interest = short_addr,
            .endpoint         = ep,
        };
        esp_zb_zdo_simple_desc_req(&req, simple_desc_cb, (void *)ep_device);
    }
}

/* Static slot for retry — only one device retrying at a time */
static device_params_t s_retry_device = {0};

static void simple_desc_retry_cb(uint8_t unused)
{
    ESP_LOGI(TAG, "[0x%04X EP%d] Retrying simple desc request",
             s_retry_device.short_addr, s_retry_device.endpoint);
    device_params_t *device = malloc(sizeof(device_params_t));
    if (!device) return;
    *device = s_retry_device;
    esp_zb_zdo_simple_desc_req_param_t req = {
        .addr_of_interest = device->short_addr,
        .endpoint         = device->endpoint,
    };
    esp_zb_zdo_simple_desc_req(&req, simple_desc_cb, (void *)device);
}

static void simple_desc_cb(esp_zb_zdp_status_t zdo_status,
                            esp_zb_af_simple_desc_1_1_t *simple_desc,
                            void *user_ctx)
{
    device_params_t *device = (device_params_t *)user_ctx;
    uint16_t short_addr = device->short_addr;
    uint8_t  endpoint   = device->endpoint;
    esp_zb_ieee_addr_t ieee_addr;
    memcpy(ieee_addr, device->ieee_addr, sizeof(esp_zb_ieee_addr_t));

    if (zdo_status != ESP_ZB_ZDP_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "[0x%04X EP%d] Simple desc failed (status=%d)", short_addr, endpoint, zdo_status);
        if (zdo_status == 133 && device->retry_count < 3) {
            /* Status 133 = NOT_SUPPORTED — device not ready yet.
             * Retry after 2 seconds — device needs time to settle after joining. */
            device->retry_count++;
            ESP_LOGI(TAG, "[0x%04X EP%d] Retrying simple desc in 2s (attempt %d/3)",
                     short_addr, endpoint, device->retry_count);
            esp_zb_scheduler_alarm((esp_zb_callback_t)simple_desc_retry_cb,
                                   0, 2000);
            /* Store device params for retry — use static slot */
            s_retry_device = *device;
            free(device);
            return;
        }
        /* All retries exhausted or non-retryable status.
         * Fallback: register as On/Off device — covers most smart plugs
         * that don't support Simple Descriptor but do support On/Off cluster. */
        ESP_LOGW(TAG, "[0x%04X EP%d] Simple desc permanently failed — registering as On/Off fallback",
                 short_addr, endpoint);
        ESP_LOGI(TAG, "[DISC 0x%04X EP%d] No simple descriptor — probing known clusters:", short_addr, endpoint);
        /* Read a basic attribute from each known TS011F cluster to confirm presence.
         * Responses arrive in zb_read_attr_resp_handler and will log naturally.
         * Clusters probed: genBasic(0x0000), genOnOff(0x0006),
         *   haElectricalMeasurement(0x0B04), seMetering(0x0702) */
        static const struct { uint16_t cluster; uint16_t attr; const char *name; } probes[] = {
            { 0x0000, 0x0004, "genBasic(Manufacturer)"         },
            { 0x0006, 0x0000, "genOnOff(OnOff)"                },
            { 0x0B04, 0x0505, "haElectricalMeasurement(Vrms)"  },
            { 0x0702, 0x0000, "seMetering(CurrentSummation)"   },
        };
        for (int p = 0; p < 4; p++) {
            uint16_t attr = probes[p].attr;
            esp_zb_zcl_read_attr_cmd_t probe = {0};
            probe.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
            probe.zcl_basic_cmd.dst_endpoint          = endpoint;
            probe.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
            probe.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
            probe.clusterID    = probes[p].cluster;
            probe.attr_number  = 1;
            probe.attr_field   = &attr;
            esp_zb_zcl_read_attr_cmd_req(&probe);
            ESP_LOGI(TAG, "[DISC 0x%04X EP%d]   probing %s", short_addr, endpoint, probes[p].name);
        }
        esp_app_rainmaker_add_joining_device(ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID,
                                             short_addr, endpoint, ieee_addr);
        esp_app_rainmaker_start_plug_polling(short_addr, endpoint);
        free(device);
        return;
    }
    free(device);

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
        esp_app_rainmaker_add_joining_device(ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID, short_addr, endpoint, ieee_addr);
        /* Read AC scaling factors from device before starting polling */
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
        /* Read genBasic: ManufacturerName(0x0004), ModelIdentifier(0x0005), SWBuildID(0x4000) */
        {
            static uint16_t basic_attrs[] = {0x0004, 0x0005, 0x4000};
            esp_zb_zcl_read_attr_cmd_t basic_req = {0};
            basic_req.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
            basic_req.zcl_basic_cmd.dst_endpoint          = endpoint;
            basic_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
            basic_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
            basic_req.clusterID    = 0x0000; /* genBasic */
            basic_req.attr_number  = 3;
            basic_req.attr_field   = basic_attrs;
            esp_zb_zcl_read_attr_cmd_req(&basic_req);
        }
        /* Read genOnOff plug settings: indicator(0x8001), power_outage(0x8002), overcurrent(0x8003) */
        {
            static uint16_t plug_attrs[] = {0x8001, 0x8002, 0x8003};
            esp_zb_zcl_read_attr_cmd_t plug_req = {0};
            plug_req.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
            plug_req.zcl_basic_cmd.dst_endpoint          = endpoint;
            plug_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
            plug_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
            plug_req.clusterID    = ESP_ZB_ZCL_CLUSTER_ID_ON_OFF;
            plug_req.attr_number  = 3;
            plug_req.attr_field   = plug_attrs;
            esp_zb_zcl_read_attr_cmd_req(&plug_req);
        }
        esp_app_rainmaker_start_plug_polling(short_addr, endpoint);
        break;

    case ZB_DEVICE_TYPE_ENERGY_METER:
        esp_app_rainmaker_add_joining_device(ZB_DEVICE_TYPE_ENERGY_METER, short_addr, endpoint, ieee_addr);
        /* Read AC scaling factors from device before starting polling —
         * same read as the smart-plug path; a meter with no relay still
         * needs these to interpret RMSVoltage/RMSCurrent/ActivePower. */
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
        /* Read genBasic: ManufacturerName(0x0004), ModelIdentifier(0x0005), SWBuildID(0x4000) */
        {
            static uint16_t basic_attrs[] = {0x0004, 0x0005, 0x4000};
            esp_zb_zcl_read_attr_cmd_t basic_req = {0};
            basic_req.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
            basic_req.zcl_basic_cmd.dst_endpoint          = endpoint;
            basic_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
            basic_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
            basic_req.clusterID    = 0x0000; /* genBasic */
            basic_req.attr_number  = 3;
            basic_req.attr_field   = basic_attrs;
            esp_zb_zcl_read_attr_cmd_req(&basic_req);
        }
        esp_app_rainmaker_start_meter_polling(short_addr, endpoint);
        break;

    case ESP_ZB_HA_IAS_ZONE_ID:
        esp_zigbee_write_ias_cie_address(short_addr, endpoint);
        esp_app_rainmaker_add_joining_device(ESP_ZB_HA_IAS_ZONE_ID, short_addr, endpoint, ieee_addr);
        break;

    case ZB_DEVICE_TYPE_PIR_LUX:
        esp_zigbee_write_ias_cie_address(short_addr, endpoint);
        esp_app_rainmaker_add_joining_device(ZB_DEVICE_TYPE_PIR_LUX, short_addr, endpoint, ieee_addr);
        /* Read current sensitivity (attr 0x0013) and keep_time (attr 0xF001)
         * from cluster 0x0500 so RainMaker shows correct values on join.
         * Z2M confirmed: these are ZCL attrs on ssIasZone, not Tuya DPs. */
        {
            static uint16_t pir_attrs[] = {0x0013, 0xF001};
            esp_zb_zcl_read_attr_cmd_t pir_req = {0};
            pir_req.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
            pir_req.zcl_basic_cmd.dst_endpoint          = endpoint;
            pir_req.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
            pir_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
            pir_req.clusterID    = ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE;
            pir_req.attr_number  = 2;
            pir_req.attr_field   = pir_attrs;
            esp_zb_zcl_read_attr_cmd_req(&pir_req);
        }
        break;

    case ZB_DEVICE_TYPE_TEMP_HUMIDITY:
        esp_app_rainmaker_add_joining_device(ZB_DEVICE_TYPE_TEMP_HUMIDITY, short_addr, endpoint, ieee_addr);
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

        /* On/Off state read-back (cluster 0x0006, attr 0x0000) */
        if (cluster == ESP_ZB_ZCL_CLUSTER_ID_ON_OFF &&
            var->attribute.id == ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID) {
            bool state = *(uint8_t *)var->attribute.data.value != 0;
            ESP_LOGI(TAG, "[0x%04X EP%d] On/Off confirmed: %s", src_addr, src_ep, state ? "ON" : "OFF");
            esp_app_rainmaker_update_onoff(src_addr, src_ep, state);
        }

        /* genOnOff (0x0006) Tuya-specific plug settings */
        else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_ON_OFF &&
                 (var->attribute.id == 0x8001 || var->attribute.id == 0x8002 ||
                  var->attribute.id == 0x8003)) {
            uint8_t raw = *(uint8_t *)var->attribute.data.value;
            if (var->attribute.id == 0x8001) {
                static const char *ind[] = {"off", "off/on", "on/off"};
                const char *s = (raw <= 2) ? ind[raw] : "off/on";
                ESP_LOGI(TAG, "[0x%04X EP%d] Indicator Mode: %s (raw=%d)", src_addr, src_ep, s, raw);
                esp_app_rainmaker_update_plug_setting(src_addr, src_ep, "Indicator Mode", s);
            } else if (var->attribute.id == 0x8002) {
                static const char *mem[] = {"off", "on", "restore"};
                const char *s = (raw <= 2) ? mem[raw] : "off";
                ESP_LOGI(TAG, "[0x%04X EP%d] Power Outage Memory: %s (raw=%d)", src_addr, src_ep, s, raw);
                esp_app_rainmaker_update_plug_setting(src_addr, src_ep, "Power Outage Memory", s);
            } else if (var->attribute.id == 0x8003) {
                ESP_LOGI(TAG, "[0x%04X EP%d] Overcurrent Alarm: %s", src_addr, src_ep, raw ? "ALARM" : "OK");
                esp_app_rainmaker_update_plug_bool(src_addr, src_ep, "Overcurrent Alarm", raw != 0);
            }
        }

        /* genBasic manufacturer info */
        else if (cluster == 0x0000) {
            /* ZCL strings are length-prefixed — first byte is length, skip it */
            char *str = (char *)var->attribute.data.value;
            if (var->attribute.id == 0x0004) {
                ESP_LOGI(TAG, "[0x%04X EP%d] Manufacturer: %.*s",
                         src_addr, src_ep, (uint8_t)str[0], str + 1);
            } else if (var->attribute.id == 0x0005) {
                ESP_LOGI(TAG, "[0x%04X EP%d] Model: %.*s",
                         src_addr, src_ep, (uint8_t)str[0], str + 1);
            } else if (var->attribute.id == 0x4000) {
                ESP_LOGI(TAG, "[0x%04X EP%d] SW Build: %.*s",
                         src_addr, src_ep, (uint8_t)str[0], str + 1);
            }
        }

        /* Electrical measurement read responses (cluster 0x0B04) */
        /* Electrical measurement read responses (cluster 0x0B04) */
        else if (cluster == 0x0B04) {
            /* Scaling factor attributes */
            if (var->attribute.id >= 0x0600 && var->attribute.id <= 0x0605 &&
                var->attribute.data.value) {
                uint16_t val = *(uint16_t *)var->attribute.data.value;
                esp_app_rainmaker_update_elec_scaling(src_addr, src_ep, var->attribute.id, val);
            }
            /* Measurement attributes — apply stored scaling */
            else if (var->attribute.data.value) {
                uint16_t v_mul, v_div, i_mul, i_div, p_mul, p_div;
                if (!esp_app_rainmaker_get_elec_scaling(src_addr, src_ep,
                        &v_mul, &v_div, &i_mul, &i_div, &p_mul, &p_div)) {
                    /* defaults if device not found */
                    v_mul=1; v_div=1; i_mul=1; i_div=1000; p_mul=1; p_div=1;
                }
                if (var->attribute.id == 0x050B) {
                    int16_t raw = *(int16_t *)var->attribute.data.value;
                    float watts = (float)raw * p_mul / p_div;
                    ESP_LOGI(TAG, "[0x%04X EP%d] Active Power (poll): %.1f W", src_addr, src_ep, watts);
                    esp_app_rainmaker_update_power(src_addr, src_ep, watts);
                } else if (var->attribute.id == 0x0508) {
                    uint16_t raw = *(uint16_t *)var->attribute.data.value;
                    float amps = (float)raw * i_mul / i_div;
                    ESP_LOGI(TAG, "[0x%04X EP%d] Current (poll): %.3f A", src_addr, src_ep, amps);
                    esp_app_rainmaker_update_current(src_addr, src_ep, amps);
                } else if (var->attribute.id == 0x0505) {
                    uint16_t raw = *(uint16_t *)var->attribute.data.value;
                    float volts = (float)raw * v_mul / v_div;
                    ESP_LOGI(TAG, "[0x%04X EP%d] Voltage (poll): %.1f V", src_addr, src_ep, volts);
                    esp_app_rainmaker_update_voltage(src_addr, src_ep, volts);
                } else if (var->attribute.id == 0x050E) {
                    /* ReactivePower — uses the same Power multiplier/divisor
                     * pair per ZCL spec (no separate reactive scale attrs). */
                    int16_t raw = *(int16_t *)var->attribute.data.value;
                    float var_q = (float)raw * p_mul / p_div;
                    ESP_LOGI(TAG, "[0x%04X EP%d] Reactive Power (poll): %.1f VAr", src_addr, src_ep, var_q);
                    esp_app_rainmaker_update_reactive_power(src_addr, src_ep, var_q);
                } else if (var->attribute.id == 0x050F) {
                    /* ApparentPower — also scaled by the Power multiplier/divisor. */
                    uint16_t raw = *(uint16_t *)var->attribute.data.value;
                    float va = (float)raw * p_mul / p_div;
                    ESP_LOGI(TAG, "[0x%04X EP%d] Apparent Power (poll): %.1f VA", src_addr, src_ep, va);
                    esp_app_rainmaker_update_apparent_power(src_addr, src_ep, va);
                } else if (var->attribute.id == 0x0510) {
                    /* PowerFactor — ZCL spec: int8, range -100..100 = -1.00..1.00,
                     * NOT scaled by the multiplier/divisor pair. */
                    int8_t raw = *(int8_t *)var->attribute.data.value;
                    float pf = (float)raw / 100.0f;
                    ESP_LOGI(TAG, "[0x%04X EP%d] Power Factor (poll): %.2f", src_addr, src_ep, pf);
                    esp_app_rainmaker_update_power_factor(src_addr, src_ep, pf);
                }
            }
        }

        /* Battery percentage (cluster 0x0001, attr 0x0021) */
        else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG &&
            var->attribute.id == 0x0021) {
            uint8_t raw     = *(uint8_t *)var->attribute.data.value;
            uint8_t percent = raw / 2;
            ESP_LOGI(TAG, "[0x%04X EP%d] Battery (read): %d%%", src_addr, src_ep, percent);
            esp_app_rainmaker_update_battery(src_addr, src_ep, percent);
        }

        /* seMetering CurrentSummationDelivered (cluster 0x0702, attr 0x0000) */
        else if (cluster == 0x0702 && var->attribute.id == 0x0000) {
            /* TS011F reports in units of 0.01 kWh (divisor=100) */
            uint64_t raw = 0;
            memcpy(&raw, var->attribute.data.value,
                   (var->attribute.data.size < 8) ? var->attribute.data.size : 8);
            float kwh = (float)raw / 100.0f;
            ESP_LOGI(TAG, "[0x%04X EP%d] Energy (poll): %.2f kWh (raw %llu)",
                     src_addr, src_ep, kwh, (unsigned long long)raw);
            esp_app_rainmaker_update_energy(src_addr, src_ep, kwh);
        }

        /* seMetering CurrentSummationReceived (cluster 0x0702, attr 0x0001) —
         * bidirectional/exported energy, same /100 convention as Delivered.
         * Only the 2-channel meter firmware (no relay) populates this;
         * smart plugs leave it at zero since they don't export energy. */
        else if (cluster == 0x0702 && var->attribute.id == 0x0001) {
            uint64_t raw = 0;
            memcpy(&raw, var->attribute.data.value,
                   (var->attribute.data.size < 8) ? var->attribute.data.size : 8);
            float kwh = (float)raw / 100.0f;
            ESP_LOGI(TAG, "[0x%04X EP%d] Energy Received (poll): %.2f kWh (raw %llu)",
                     src_addr, src_ep, kwh, (unsigned long long)raw);
            esp_app_rainmaker_update_energy_received(src_addr, src_ep, kwh);
        }

        /* Temperature Measurement (cluster 0x0402, attr 0x0000) —
         * BL0939 on-chip die temperature from energy meter TPS1 register.
         * Unit: int16 in 0.01°C steps (e.g. 3410 = 34.10°C). */
        else if (cluster == 0x0402 && var->attribute.id == 0x0000) {
            /* Diagnostic: dump the raw attribute type/size/bytes exactly as
             * received. If this consistently shows a 2-byte value of
             * 0x0000, the device itself is reporting 0 (or never updating
             * its Temperature Measurement attribute store before replying
             * to the read) -- that's a device-firmware issue, not a parsing
             * bug here. If the size/type looks wrong (e.g. not 2 bytes),
             * that points at a device-side ZCL implementation bug instead. */
            uint8_t  dbg_size = var->attribute.data.size;
            uint8_t *dbg_p    = (uint8_t *)var->attribute.data.value;
            ESP_LOGI(TAG, "[0x%04X EP%d] Board Temp raw attr: type=0x%02X size=%u bytes=%02X %02X",
                     src_addr, src_ep, var->attribute.data.type, dbg_size,
                     dbg_size > 0 ? dbg_p[0] : 0, dbg_size > 1 ? dbg_p[1] : 0);

            int16_t raw = *(int16_t *)var->attribute.data.value;
            float celsius = (float)raw / 100.0f;
            ESP_LOGI(TAG, "[0x%04X EP%d] Board Temp (poll): %.1f C", src_addr, src_ep, celsius);
            esp_app_rainmaker_update_meter_temp(src_addr, src_ep, celsius);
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
                esp_app_rainmaker_add_joining_device(reclassified, src_addr, src_ep, NULL);
            }
        }

        /* PIR sensitivity (cluster 0x0500, attr 0x0013 = currentZoneSensitivityLevel)
         * Values: 0=low, 1=medium, 2=high — confirmed by Z2M ZM35HQ_attr converter */
        else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE &&
                 var->attribute.id == 0x0013) {
            uint8_t raw = *(uint8_t *)var->attribute.data.value;
            static const char *sens[] = {"Low", "Medium", "High"};
            const char *str = (raw <= 2) ? sens[raw] : "?";
            ESP_LOGI(TAG, "[0x%04X EP%d] Sensitivity read-back: %s (%d) ← verify write applied",
                     src_addr, src_ep, str, raw);
            esp_app_rainmaker_update_sensitivity(src_addr, src_ep, raw);
        }

        /* PIR keep time (cluster 0x0500, attr 0xF001 — manufacturer specific)
         * Values: 0=30s, 1=60s, 2=120s — confirmed by Z2M ZM35HQ_attr converter */
        else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_IAS_ZONE &&
                 var->attribute.id == 0xF001) {
            uint8_t raw = *(uint8_t *)var->attribute.data.value;
            static const uint16_t times[] = {30, 60, 120};
            uint16_t t = (raw <= 2) ? times[raw] : 0;
            ESP_LOGI(TAG, "[0x%04X EP%d] Keep Time read-back: %ds (%d) ← verify write applied",
                     src_addr, src_ep, t, raw);
            esp_app_rainmaker_update_keeptime(src_addr, src_ep, raw);
        }

        var = var->next;
    }
    return ESP_OK;
}


/* -----------------------------------------------------------------------
 * Tuya 0xEF00 MCU Data Point handler
 *
 * Frame format (after the ZCL header, starting at message->data.value):
 *   [2 bytes seq] [DP_ID 1B] [DP_TYPE 1B] [DP_LEN 2B big-endian] [DP_VALUE DP_LEN bytes]
 *   Multiple DPs can be packed in one frame.
 *
 * DP types:
 *   0x01 BOOL    — 1 byte  (0 or 1)
 *   0x02 VALUE   — 4 bytes (int32 big-endian)
 *   0x03 STRING  — variable
 *   0x04 ENUM    — 1 byte
 *   0x05 BITMAP  — variable
 *
 * PIR+LUX sensor DPs (read-only — device pushes state, writes use ZCL attrs on 0x0500):
 *   DP1  (BOOL)  — motion (read-only, also via IAS zone status)
 *   DP4  (VALUE) — battery %  (0-100, read-only)
 *   DP9  (ENUM)  — sensitivity echo: 0=low, 1=medium, 2=high (write via ZCL 0x0500 attr 0x0013)
 *   DP10 (ENUM)  — keep_time echo:   0=30s, 1=60s, 2=120s   (write via ZCL 0x0500 attr 0xF001)
 *   DP12 (VALUE) — illuminance (raw lux, read-only)
 * ----------------------------------------------------------------------- */

#define TUYA_DP_TYPE_BOOL    0x01
#define TUYA_DP_TYPE_VALUE   0x02
#define TUYA_DP_TYPE_STRING  0x03
#define TUYA_DP_TYPE_ENUM    0x04
#define TUYA_DP_TYPE_BITMAP  0x05

static esp_err_t tuya_dp_handler(const esp_zb_zcl_custom_cluster_command_message_t *message)
{
    if (!message || !message->data.value || message->data.size < 2) return ESP_OK;

    uint16_t src_addr = message->info.src_address.u.short_addr;
    uint8_t  src_ep   = message->info.src_endpoint;
    uint8_t  cmd_id   = message->info.command.id;

    /* Device is awake — Tuya 0xEF00 frames are read-only state reports.
     * Sensitivity and keep_time are written via ZCL attrs on cluster 0x0500.
     * Flush any pending ZCL writes now that the device is active. */
    esp_app_rainmaker_flush_pending_writes(src_addr, src_ep);

    /* Tuya 0xEF00 command IDs:
     *   0x00 dataRequest   — gateway → device (we send this)
     *   0x01 dataResponse  — device confirms a setting we wrote (ack)
     *   0x02 dataReport    — device pushes unsolicited data (sensors, battery)
     *   0x06 dataQueryReq  — gateway requests all DPs (we could send this)
     */
    const char *cmd_name;
    switch (cmd_id) {
    case 0x00: cmd_name = "dataRequest";  break;
    case 0x01: cmd_name = "dataResponse"; break;
    case 0x02: cmd_name = "dataReport";   break;
    case 0x06: cmd_name = "dataQuery";    break;
    default:   cmd_name = "unknown";      break;
    }
    ESP_LOGI(TAG, "[0x%04X EP%d] Tuya 0xEF00 cmd_id=0x%02X (%s) size=%d",
             src_addr, src_ep, cmd_id, cmd_name, message->data.size);

    const uint8_t *buf  = (const uint8_t *)message->data.value;
    uint16_t       size = message->data.size;

    /* Skip 2-byte sequence number */
    if (size < 2) return ESP_OK;
    uint16_t offset = 2;

    while (offset + 4 <= size) {
        uint8_t  dp_id   = buf[offset];
        uint8_t  dp_type = buf[offset + 1];
        uint16_t dp_len  = ((uint16_t)buf[offset + 2] << 8) | buf[offset + 3];
        offset += 4;

        if (offset + dp_len > size) {
            ESP_LOGW(TAG, "[0x%04X EP%d] Tuya DP truncated at dp_id=%d", src_addr, src_ep, dp_id);
            break;
        }

        const uint8_t *dp_val = &buf[offset];
        offset += dp_len;

        /* Read big-endian uint32 helper */
        uint32_t val32 = 0;
        if (dp_len >= 4) {
            val32 = ((uint32_t)dp_val[0] << 24) | ((uint32_t)dp_val[1] << 16) |
                    ((uint32_t)dp_val[2] << 8)  |  (uint32_t)dp_val[3];
        } else if (dp_len >= 1) {
            val32 = dp_val[0];
        }

        /* For dataResponse (cmd_id=0x01): device is confirming a setting we wrote.
         * Log it prominently so we can verify the value was accepted. */
        if (cmd_id == 0x01) {
            ESP_LOGI(TAG, "[0x%04X EP%d] Tuya DP%d CONFIRMED by device (type=0x%02X val=%lu)",
                     src_addr, src_ep, dp_id, dp_type, (unsigned long)val32);
            /* Fall through to same switch to update RainMaker with confirmed value */
        } else {
            ESP_LOGD(TAG, "[0x%04X EP%d] Tuya DP%d type=0x%02X len=%d val=%lu",
                     src_addr, src_ep, dp_id, dp_type, dp_len, (unsigned long)val32);
        }

        switch (dp_id) {
        case 1:  /* Motion — BOOL — handled by IAS zone handler, suppress here */
            if (dp_type == TUYA_DP_TYPE_BOOL) {
                ESP_LOGD(TAG, "[0x%04X EP%d] Tuya DP1 Motion (suppressed, IAS zone handles this)",
                         src_addr, src_ep);
            }
            break;

        case 4:  /* Battery % — VALUE (0-100) */
            if (dp_type == TUYA_DP_TYPE_VALUE) {
                uint8_t pct = (val32 > 100) ? 100 : (uint8_t)val32;
                ESP_LOGI(TAG, "[0x%04X EP%d] Tuya DP4 Battery: %d%%", src_addr, src_ep, pct);
                esp_app_rainmaker_update_battery(src_addr, src_ep, pct);
            }
            break;

        case 12: /* Illuminance — VALUE (raw lux, direct) */
            if (dp_type == TUYA_DP_TYPE_VALUE) {
                ESP_LOGI(TAG, "[0x%04X EP%d] Tuya DP12 Illuminance: %lu lux", src_addr, src_ep, (unsigned long)val32);
                esp_app_rainmaker_update_illuminance(src_addr, src_ep, (uint16_t)(val32 > 65535 ? 65535 : val32));
            }
            break;

        case 9:  /* Sensitivity — ENUM (0=low,1=medium,2=high)
                  * Device pushes current state via 0xEF00 — read-only from our side.
                  * Writes go via ZCL attr 0x0013 on cluster 0x0500. */
            if (dp_type == TUYA_DP_TYPE_ENUM) {
                static const char *sens[] = {"low", "medium", "high"};
                ESP_LOGI(TAG, "[0x%04X EP%d] Tuya DP9 Sensitivity echo: %s (%d)%s",
                         src_addr, src_ep, (dp_val[0] <= 2) ? sens[dp_val[0]] : "?", dp_val[0],
                         (cmd_id == 0x01) ? " [CONFIRMED]" : "");
                esp_app_rainmaker_update_sensitivity(src_addr, src_ep, dp_val[0]);
            }
            break;

        case 10: /* Keep time — ENUM (0=30s,1=60s,2=120s)
                  * Device pushes current state via 0xEF00 — read-only from our side.
                  * Writes go via ZCL attr 0xF001 on cluster 0x0500. */
            if (dp_type == TUYA_DP_TYPE_ENUM) {
                static const uint16_t times[] = {30, 60, 120};
                uint16_t t = (dp_val[0] <= 2) ? times[dp_val[0]] : 0;
                ESP_LOGI(TAG, "[0x%04X EP%d] Tuya DP10 Keep time echo: %ds (%d)%s",
                         src_addr, src_ep, t, dp_val[0],
                         (cmd_id == 0x01) ? " [CONFIRMED]" : "");
                esp_app_rainmaker_update_keeptime(src_addr, src_ep, dp_val[0]);
            }
            break;

        default:
            ESP_LOGI(TAG, "[0x%04X EP%d] Tuya DP%d unhandled (cmd=0x%02X type=0x%02X len=%d val=%lu)",
                     src_addr, src_ep, dp_id, cmd_id, dp_type, dp_len, (unsigned long)val32);
            break;
        }
    }
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * Write attribute response handler — confirms 0xe001 plug setting writes
 * --------------------------------------------------------------------- */

static esp_err_t zb_write_attr_resp_handler(const esp_zb_zcl_cmd_write_attr_resp_message_t *message)
{
    if (!message) return ESP_OK;

    uint16_t src_addr = message->info.src_address.u.short_addr;
    uint8_t  src_ep   = message->info.src_endpoint;
    uint16_t cluster  = message->info.cluster;

    /* Walk the variable list — one entry per attribute written */
    esp_zb_zcl_write_attr_resp_variable_t *var = message->variables;
    while (var) {
        if (var->status == ESP_ZB_ZCL_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "[0x%04X EP%d] Write attr ACK  cluster=0x%04X attr=0x%04X — OK",
                     src_addr, src_ep, cluster, var->attribute_id);
        } else {
            ESP_LOGW(TAG, "[0x%04X EP%d] Write attr NACK cluster=0x%04X attr=0x%04X — status=0x%02X",
                     src_addr, src_ep, cluster, var->attribute_id, var->status);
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
    case ESP_ZB_CORE_CMD_WRITE_ATTR_RESP_CB_ID:
        ret = zb_write_attr_resp_handler(
                  (esp_zb_zcl_cmd_write_attr_resp_message_t *)message);
        break;
    case ESP_ZB_CORE_CMD_CUSTOM_CLUSTER_REQ_CB_ID:
        ret = tuya_dp_handler(
                  (esp_zb_zcl_custom_cluster_command_message_t *)message);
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
            /* First discover active endpoints — device may not use EP1.
             * Smart plugs, multi-channel devices often use EP2, EP3, etc.
             * active_ep_cb will then query simple_desc on each endpoint found. */
            uint16_t addr = dev_annce_params->device_short_addr;
            esp_zb_zdo_active_ep_req_param_t ep_req = {
                .addr_of_interest = addr,
            };
            device_params_t *device = (device_params_t *)malloc(sizeof(device_params_t));
            if (device) {
                memset(device, 0, sizeof(*device));
                device->short_addr = addr;
                device->endpoint   = 0;  /* will be filled per endpoint */
                memcpy(device->ieee_addr, dev_annce_params->ieee_addr, sizeof(esp_zb_ieee_addr_t));
                esp_zb_zdo_active_ep_req(&ep_req, active_ep_cb, (void *)device);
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
    /* Register Tuya 0xEF00 as a custom CLIENT cluster so the stack delivers
     * incoming Tuya MCU DP frames to our action handler instead of logging
     * "cannot find custom client cluster" errors. */
    esp_zb_attribute_list_t *tuya_cluster = esp_zb_zcl_attr_list_create(0xEF00);
    esp_zb_cluster_list_add_custom_cluster(esp_zb_cluster_list, tuya_cluster, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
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