/* Zigbee Gateway Example - Device Discovery Module
 *
 * This file is in the Public Domain (or CC0 licensed, at your option.)
 *
 * Passive discovery: when a device joins, interrogate it with ZDO requests
 * and print everything to the log. Nothing is written to RainMaker.
 * Use the log output to understand what clusters/attributes a device has
 * before deciding how to integrate it.
 *
 * How to use
 * ----------
 * In esp_gateway_main.c, inside esp_zb_app_signal_handler(), in the
 * ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE case, add ONE line:
 *
 *     esp_zb_discovery_start(dev_annce_params->device_short_addr);
 *
 * That's it. The existing match_cluster / user_find_cb / simple_desc_cb
 * flow is untouched and keeps working in parallel.
 */

#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Kick off the full ZDO discovery chain for a newly joined device.
 *
 * Runs: Node Descriptor → Active Endpoints → Simple Descriptor (per EP)
 *       → Attribute Discovery (per server cluster on each EP).
 *
 * All results are printed to the serial log under TAG "ZB_DISC".
 * Must be called from the Zigbee task context (signal handler is fine).
 *
 * @param short_addr  16-bit network address of the joining device.
 */
void esp_zb_discovery_start(uint16_t short_addr);

#ifdef __cplusplus
}
#endif