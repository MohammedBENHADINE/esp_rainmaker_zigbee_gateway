/* Zigbee Gateway Example - Device Discovery Module
 *
 * This file is in the Public Domain (or CC0 licensed, at your option.)
 *
 * Discovery chain per joined device:
 *
 *   esp_zb_discovery_start(short_addr)
 *     └─ Active Endpoints req  →  disc_active_ep_cb()
 *          └─ Simple Descriptor req (per EP)  →  disc_simple_desc_cb()
 *               └─ logs all cluster IDs
 *
 * NOTE on SDK v1.6 limitations
 * ----------------------------
 * esp_zb_zdo_node_desc_req() is omitted: in v1.6 the param struct and
 * callback signature changed between minor releases and crashes on some
 * builds.  Active EP + Simple Desc give us everything we need anyway.
 *
 * esp_zb_zcl_disc_attr_cmd_req() (attribute discovery) is also omitted:
 * the callback does NOT receive a user_ctx pointer in v1.x — there is no
 * safe way to pass our context through it without a global.  The cluster
 * list from Simple Descriptor is already the complete picture of what a
 * device supports; attribute IDs per cluster are standardised in the ZCL
 * spec so they don't need to be discovered dynamically.
 *
 * Both can be added later once you upgrade to SDK v2.x which has a proper
 * user_ctx on every callback.
 */

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_zigbee_core.h"
#include "esp_zb_discovery.h"

/* ─── tunables ─────────────────────────────────────────────────────────── */
#define DISC_MAX_EP        16
#define DISC_MAX_CLUSTERS  32

static const char *TAG = "ZB_DISC";

/* ─── per-device discovery context ─────────────────────────────────────── */
typedef struct {
    uint16_t short_addr;
    uint8_t  ep_count;
    uint8_t  ep_list[DISC_MAX_EP];
    uint8_t  ep_idx;          /* which endpoint is being queried now */
} disc_ctx_t;

/* ─── forward declarations ──────────────────────────────────────────────── */
static void disc_req_simple_desc(disc_ctx_t *ctx);
static void disc_active_ep_cb(esp_zb_zdp_status_t status,
                               uint8_t ep_count, uint8_t *ep_id_list,
                               void *user_ctx);
static void disc_simple_desc_cb(esp_zb_zdp_status_t status,
                                 esp_zb_af_simple_desc_1_1_t *desc,
                                 void *user_ctx);

/* ─── lookup helpers ────────────────────────────────────────────────────── */

static const char *cluster_name(uint16_t id)
{
    switch (id) {
    /* General */
    case 0x0000: return "Basic";
    case 0x0001: return "Power Configuration";
    case 0x0002: return "Device Temperature";
    case 0x0003: return "Identify";
    case 0x0004: return "Groups";
    case 0x0005: return "Scenes";
    case 0x0006: return "On/Off";
    case 0x0007: return "On/Off Switch Config";
    case 0x0008: return "Level Control";
    case 0x0009: return "Alarms";
    case 0x000A: return "Time";
    case 0x0019: return "OTA Upgrade";
    case 0x0020: return "Poll Control";
    /* Closures */
    case 0x0101: return "Door Lock";
    case 0x0102: return "Window Covering";
    /* HVAC */
    case 0x0201: return "Thermostat";
    case 0x0202: return "Fan Control";
    /* Lighting */
    case 0x0300: return "Color Control";
    /* Measurement & Sensing */
    case 0x0400: return "Illuminance Measurement";
    case 0x0402: return "Temperature Measurement";
    case 0x0403: return "Pressure Measurement";
    case 0x0404: return "Flow Measurement";
    case 0x0405: return "Relative Humidity";
    case 0x0406: return "Occupancy Sensing";
    case 0x040C: return "Carbon Monoxide";
    case 0x040D: return "Carbon Dioxide";
    case 0x0415: return "PM2.5 Measurement";
    /* IAS */
    case 0x0500: return "IAS Zone";
    case 0x0501: return "IAS ACE";
    case 0x0502: return "IAS WD";
    /* Smart Energy */
    case 0x0702: return "Metering";
    /* Electrical */
    case 0x0B04: return "Electrical Measurement";
    case 0x0B05: return "Diagnostics";
    /* Tuya proprietary */
    case 0xEF00: return "Tuya Data Points";
    default: {
        static char buf[20];
        snprintf(buf, sizeof(buf), "Unknown(0x%04X)", id);
        return buf;
    }
    }
}

static const char *device_type_name(uint16_t id)
{
    switch (id) {
    case 0x0000: return "On/Off Switch";
    case 0x0002: return "On/Off Output";
    case 0x0009: return "Mains Power Outlet";
    case 0x000A: return "Door Lock";
    case 0x000C: return "Simple Sensor";
    case 0x0051: return "Smart Plug";
    case 0x0100: return "On/Off Light";
    case 0x0101: return "Dimmable Light";
    case 0x0102: return "Colour Dimmable Light";
    case 0x0103: return "On/Off Light Switch";
    case 0x0104: return "Dimmer Switch";
    case 0x0106: return "Light Sensor";
    case 0x0107: return "Occupancy Sensor";
    case 0x010E: return "Colour Temperature Light";
    case 0x010F: return "Extended Colour Light";
    case 0x0202: return "Window Covering Device";
    case 0x0301: return "Thermostat";
    case 0x0302: return "Temperature Sensor";
    case 0x0305: return "Pressure Sensor";
    case 0x0306: return "Flow Sensor";
    case 0x0402: return "IAS Zone";
    case 0x0403: return "IAS Warning Device";
    case 0x0501: return "Metering Device";
    case 0x0050: return "Home Gateway";
    default: {
        static char buf[20];
        snprintf(buf, sizeof(buf), "Unknown(0x%04X)", id);
        return buf;
    }
    }
}

/* ─── public entry point ────────────────────────────────────────────────── */

void esp_zb_discovery_start(uint16_t short_addr)
{
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "--- DISCOVERY START  addr=0x%04X ---", short_addr);

    disc_ctx_t *ctx = calloc(1, sizeof(disc_ctx_t));
    if (!ctx) {
        ESP_LOGE(TAG, "calloc failed for 0x%04X", short_addr);
        return;
    }
    ctx->short_addr = short_addr;

    /* Active Endpoints request.
     * Per the real SDK example (customized_client), the param struct
     * has only addr_of_interest — no dst_nwk_addr field in v1.x. */
    esp_zb_zdo_active_ep_req_param_t req;
    req.addr_of_interest = short_addr;
    esp_zb_zdo_active_ep_req(&req, disc_active_ep_cb, ctx);
}

/* ─── Active Endpoints callback ─────────────────────────────────────────── */

static void disc_active_ep_cb(esp_zb_zdp_status_t status,
                               uint8_t ep_count,
                               uint8_t *ep_id_list,
                               void *user_ctx)
{
    disc_ctx_t *ctx = (disc_ctx_t *)user_ctx;

    if (status != ESP_ZB_ZDP_STATUS_SUCCESS || ep_count == 0 || !ep_id_list) {
        ESP_LOGW(TAG, "[0x%04X] Active EP failed (status=%d, count=%u) -- aborting",
                 ctx->short_addr, status, ep_count);
        free(ctx);
        return;
    }

    ESP_LOGI(TAG, "[0x%04X] Active Endpoints (%u):", ctx->short_addr, ep_count);

    ctx->ep_count = 0;
    for (uint8_t i = 0; i < ep_count && ctx->ep_count < DISC_MAX_EP; i++) {
        uint8_t ep = ep_id_list[i];
        /* Skip ZDO (0) and Green Power (242) */
        if (ep == 0 || ep == 242) {
            ESP_LOGI(TAG, "[0x%04X]   EP %u (skipped - ZDO/Green Power)", ctx->short_addr, ep);
            continue;
        }
        ESP_LOGI(TAG, "[0x%04X]   EP %u", ctx->short_addr, ep);
        ctx->ep_list[ctx->ep_count++] = ep;
    }

    if (ctx->ep_count == 0) {
        ESP_LOGW(TAG, "[0x%04X] No application EPs -- aborting", ctx->short_addr);
        free(ctx);
        return;
    }

    ctx->ep_idx = 0;
    disc_req_simple_desc(ctx);
}

/* ─── Simple Descriptor request + callback ──────────────────────────────── */

static void disc_req_simple_desc(disc_ctx_t *ctx)
{
    /* Per the real SDK: addr_of_interest + endpoint only */
    esp_zb_zdo_simple_desc_req_param_t req;
    req.addr_of_interest = ctx->short_addr;
    req.endpoint         = ctx->ep_list[ctx->ep_idx];
    esp_zb_zdo_simple_desc_req(&req, disc_simple_desc_cb, ctx);
}

static void disc_simple_desc_cb(esp_zb_zdp_status_t status,
                                 esp_zb_af_simple_desc_1_1_t *desc,
                                 void *user_ctx)
{
    disc_ctx_t *ctx = (disc_ctx_t *)user_ctx;
    uint8_t ep = ctx->ep_list[ctx->ep_idx];

    if (status != ESP_ZB_ZDP_STATUS_SUCCESS || !desc) {
        ESP_LOGW(TAG, "[0x%04X] EP%u Simple Desc failed (status=%d)",
                 ctx->short_addr, ep, status);
        goto next_ep;
    }

    ESP_LOGI(TAG, "[0x%04X] -----------------------------------------", ctx->short_addr);
    ESP_LOGI(TAG, "[0x%04X] Endpoint    : %u",        ctx->short_addr, desc->endpoint);
    ESP_LOGI(TAG, "[0x%04X] Profile ID  : 0x%04X%s",  ctx->short_addr, desc->app_profile_id,
             desc->app_profile_id == 0x0104 ? " (Home Automation)" :
             desc->app_profile_id == 0xC05E ? " (Light Link)" : "");
    ESP_LOGI(TAG, "[0x%04X] Device type : 0x%04X (%s)", ctx->short_addr,
             desc->app_device_id, device_type_name(desc->app_device_id));
    ESP_LOGI(TAG, "[0x%04X] App version : %u", ctx->short_addr, desc->app_device_version);

    /* Server (input) clusters — device holds this data */
    uint8_t in  = desc->app_input_cluster_count;
    uint8_t out = desc->app_output_cluster_count;
    if (in > DISC_MAX_CLUSTERS)  in  = DISC_MAX_CLUSTERS;
    if (out > DISC_MAX_CLUSTERS) out = DISC_MAX_CLUSTERS;

    ESP_LOGI(TAG, "[0x%04X] Server clusters (%u) -- device holds this data:",
             ctx->short_addr, desc->app_input_cluster_count);
    for (uint8_t i = 0; i < in; i++) {
        uint16_t cid = desc->app_cluster_list[i];
        ESP_LOGI(TAG, "[0x%04X]   [S] 0x%04X  %s", ctx->short_addr, cid, cluster_name(cid));
    }

    ESP_LOGI(TAG, "[0x%04X] Client clusters (%u) -- device sends commands to these:",
             ctx->short_addr, desc->app_output_cluster_count);
    for (uint8_t i = 0; i < out; i++) {
        uint16_t cid = desc->app_cluster_list[in + i];
        ESP_LOGI(TAG, "[0x%04X]   [C] 0x%04X  %s", ctx->short_addr, cid, cluster_name(cid));
    }

next_ep:
    ctx->ep_idx++;
    if (ctx->ep_idx < ctx->ep_count) {
        disc_req_simple_desc(ctx);
    } else {
        ESP_LOGI(TAG, "[0x%04X] =========================================", ctx->short_addr);
        ESP_LOGI(TAG, "[0x%04X] DISCOVERY COMPLETE (%u endpoint(s))", ctx->short_addr, ctx->ep_count);
        ESP_LOGI(TAG, "[0x%04X] =========================================", ctx->short_addr);
        free(ctx);
    }
}