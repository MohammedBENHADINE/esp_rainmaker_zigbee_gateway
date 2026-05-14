# ESP32 Zigbee Gateway — Developer Deep Dive
### Building a Production Multi-Sensor Gateway with ESP RainMaker

> Based on a real production implementation: ESP32-S3 coordinator + ESP32-H2 RCP running ESP-IDF v5.5.4 and esp-zigbee-lib v1.6.0

---

## Table of Contents

1. [Zigbee Protocol Fundamentals](#1-zigbee-protocol-fundamentals)
2. [Hardware Architecture](#2-hardware-architecture)
3. [ESP Zigbee SDK Overview](#3-esp-zigbee-sdk-overview)
4. [Gateway Initialization Flow](#4-gateway-initialization-flow)
5. [Device Discovery — The Right Way](#5-device-discovery--the-right-way)
6. [ZCL Clusters — The Language of Sensors](#6-zcl-clusters--the-language-of-sensors)
7. [IAS Zone — Security Sensors Deep Dive](#7-ias-zone--security-sensors-deep-dive)
8. [Tuya 0xEF00 Proprietary Protocol](#8-tuya-0xef00-proprietary-protocol)
9. [ESP RainMaker Integration](#9-esp-rainmaker-integration)
10. [Sleepy Device Management](#10-sleepy-device-management)
11. [Production Lessons Learned](#11-production-lessons-learned)
12. [Complete Implementation Reference](#12-complete-implementation-reference)

---

## 1. Zigbee Protocol Fundamentals

### 1.1 The Stack

Zigbee is a low-power mesh networking protocol built on IEEE 802.15.4. Understanding its layered architecture is essential before writing a single line of gateway code.

```
┌─────────────────────────────────────────────┐
│           Application Layer (APL)            │
│  ┌─────────────────┐  ┌────────────────────┐ │
│  │  ZCL (Cluster   │  │  ZDO (Device       │ │
│  │  Library)       │  │  Objects)          │ │
│  │  "What data"    │  │  "Network mgmt"    │ │
│  └─────────────────┘  └────────────────────┘ │
├─────────────────────────────────────────────┤
│           Network Layer (NWK)                │
│         Routing, addressing, mesh           │
├─────────────────────────────────────────────┤
│           MAC Layer (IEEE 802.15.4)          │
│      2.4 GHz radio, CSMA/CA, ACK           │
└─────────────────────────────────────────────┘
```

**ZCL (Zigbee Cluster Library)** — defines the "vocabulary" of device communication. A cluster is a group of related attributes and commands. For example, `0x0402` is the Temperature Measurement cluster. Every sensor speaks ZCL.

**ZDO (Zigbee Device Objects)** — handles network-level operations: joining, leaving, discovering other devices, binding. You use ZDO to ask "who is on the network?" and "what does this device support?"

### 1.2 Device Roles

```
┌──────────────┐     ┌──────────────┐     ┌──────────────┐
│  Coordinator │     │    Router    │     │  End Device  │
│              │◄────│              │◄────│              │
│  One per     │     │  Forwards    │     │  Sensor,     │
│  network.    │     │  messages.   │     │  actuator.   │
│  Forms PAN.  │     │  Always on.  │     │  May sleep.  │
│  (ESP32-S3)  │     │  (plugs etc) │     │  (batteries) │
└──────────────┘     └──────────────┘     └──────────────┘
```

The coordinator is the **single most critical node**. It:
- Forms the Personal Area Network (PAN) — assigns the PAN ID
- Maintains the network key (encryption)
- Manages device join/leave
- Is the trust center for security

**Critical insight**: If the coordinator reboots and forms a new PAN ID, all sleeping end devices are orphaned. They wake up, try to rejoin the old PAN, fail, and must be manually reset. This is why **network persistence** (storing PAN parameters in NVS) is the single most important production feature.

### 1.3 Addresses

Every device has two addresses:

| Type | Size | Scope | Example |
|------|------|-------|---------|
| IEEE (long) | 64-bit | Global, permanent | `20:6e:f1:b9:0d:54` |
| Network (short) | 16-bit | Local, assigned at join | `0x4AD1` |

The short address can change every time a device rejoins. Always use the IEEE address as your permanent device identifier in storage.

### 1.4 Endpoints and Profiles

A single Zigbee device can expose multiple **endpoints** (logical interfaces). Each endpoint has:
- A **profile ID** (e.g., `0x0104` = Home Automation)
- A **device type** (e.g., `0x0402` = IAS Zone)  
- A list of **server clusters** (data the device holds)
- A list of **client clusters** (data the device requests)

```
Device (IEEE: aa:bb:cc...)
├── Endpoint 1  (HA Profile, IAS Zone)
│   ├── Server: 0x0000 Basic
│   ├── Server: 0x0001 Power Config  ← battery
│   ├── Server: 0x0500 IAS Zone      ← motion/alarm
│   └── Client: 0x000A Time          ← asks coordinator for time
└── Endpoint 2  (optional, rare on sensors)
```

---

## 2. Hardware Architecture

### 2.1 The Split Architecture

The ESP32-based gateway uses a two-chip design:

```
┌─────────────────────────────────────────────────────────┐
│                    M5Stack / Custom Board                 │
│                                                          │
│  ┌─────────────────────┐     ┌──────────────────────┐   │
│  │     ESP32-S3        │     │      ESP32-H2        │   │
│  │                     │     │                      │   │
│  │  • Application code │     │  • 802.15.4 radio    │   │
│  │  • Zigbee stack     │     │  • RCP firmware      │   │
│  │  • RainMaker MQTT   │◄───►│  • Spinel protocol   │   │
│  │  • WiFi             │UART │  • No application    │   │
│  │  • NVS/Flash        │     │    code runs here    │   │
│  │                     │     │                      │   │
│  └─────────────────────┘     └──────────────────────┘   │
│          HOST                         RCP                 │
└─────────────────────────────────────────────────────────┘
```

**RCP (Radio Co-Processor)** runs Spinel protocol firmware. It handles only the 802.15.4 radio layer. The full Zigbee stack (NWK, APS, ZCL, ZDO) runs on the ESP32-S3 host.

**Spinel** is the protocol between host and RCP — a compact binary protocol for passing radio frames over UART.

### 2.2 Partition Table

```
┌─────────────┬──────────┬──────────────────────────────────┐
│ Label       │ Offset   │ Purpose                          │
├─────────────┼──────────┼──────────────────────────────────┤
│ nvs         │ 0x010000 │ WiFi credentials, RainMaker keys │
│ factory     │ 0x020000 │ Application firmware             │
│ zb_storage  │ 0x220000 │ Zigbee network state (16KB)      │
│ zb_fct      │ 0x224000 │ Zigbee factory reset marker      │
│ rcp_fw      │ 0x225000 │ RCP firmware image               │
└─────────────┴──────────┴──────────────────────────────────┘
```

The `zb_storage` partition is where the Zigbee stack persists network parameters. Without proper use of this partition, the network reforms on every reboot.

---

## 3. ESP Zigbee SDK Overview

### 3.1 Key APIs by Layer

```
ZDO Layer
  esp_zb_zdo_simple_desc_req()     ← discover device capabilities
  esp_zb_zdo_match_cluster()       ← find devices by cluster (avoid in v1.6)
  esp_zb_zdo_device_leave_req()    ← remove device from network

ZCL Layer  
  esp_zb_zcl_read_attr_cmd_req()   ← read specific attribute
  esp_zb_zcl_write_attr_cmd_req()  ← write attribute (e.g., CIE address)
  esp_zb_zcl_config_report_cmd_req() ← configure report intervals
  esp_zb_zcl_custom_cluster_cmd_req() ← send proprietary cluster command

BDB (Base Device Behavior)
  esp_zb_bdb_start_top_level_commissioning() ← start network formation/steering

Core
  esp_zb_init()                    ← initialize Zigbee stack
  esp_zb_start()                   ← start stack (non-blocking)
  esp_zb_stack_main_loop()         ← run stack (blocking, call in task)
  esp_zb_core_action_handler_register() ← register ZCL callback
  esp_zb_set_primary_network_channel_set() ← set channel mask
```

### 3.2 The Action Handler Pattern

All ZCL events arrive through a single registered callback:

```c
static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id,
                                    const void *message)
{
    switch (callback_id) {
    case ESP_ZB_CORE_CMD_IAS_ZONE_ZONE_ENROLL_REQUEST_ID:
        // Device asking to enroll in IAS zone
        break;
    case ESP_ZB_CORE_CMD_IAS_ZONE_ZONE_STATUS_CHANGE_NOT_ID:
        // Motion detected, door opened, water detected
        break;
    case ESP_ZB_CORE_REPORT_ATTR_CB_ID:
        // Temperature, humidity, battery, illuminance reports
        break;
    case ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID:
        // Response to our read attribute requests
        break;
    case ESP_ZB_CORE_CMD_CUSTOM_CLUSTER_REQ_CB_ID:
        // Tuya 0xEF00 proprietary frames
        break;
    }
    return ESP_OK;
}

// Register once in esp_zb_task():
esp_zb_core_action_handler_register(zb_action_handler);
```

### 3.3 The Signal Handler Pattern

Network-level events arrive through the signal handler, called from `esp_zb_app_signal_handler()`:

```c
void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    switch (*signal_struct->p_app_signal) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        // Stack initialized — start commissioning
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_FORMATION:
        // Network formed (or failed)
        break;
    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE:
        // A device joined or rejoined — start discovery
        break;
    }
}
```

---

## 4. Gateway Initialization Flow

```
app_main()
    │
    ├── esp_zb_platform_config()   ← configure RCP UART
    ├── nvs_flash_init()
    ├── esp_netif_init()
    └── xTaskCreate(esp_zb_task)
            │
            ├── esp_zb_init()       ← coordinator config
            ├── Build cluster list  ← Basic + Identify + Time + 0xEF00(client)
            ├── esp_zb_device_register()
            ├── esp_zb_core_action_handler_register(zb_action_handler)
            ├── esp_zb_set_primary_network_channel_set(channel_mask)
            ├── esp_zb_start(false)
            └── esp_zb_stack_main_loop()  ← never returns
```

### 4.1 Coordinator Cluster Setup

The coordinator must declare its own clusters. At minimum:

```c
esp_zb_attribute_list_t *basic    = esp_zb_basic_cluster_create(NULL);
esp_zb_attribute_list_t *identify = esp_zb_identify_cluster_create(NULL);
esp_zb_attribute_list_t *time_cl  = esp_zb_time_cluster_create(NULL);
esp_zb_cluster_list_t   *clusters = esp_zb_zcl_cluster_list_create();

esp_zb_cluster_list_add_basic_cluster(clusters, basic, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
esp_zb_cluster_list_add_identify_cluster(clusters, identify, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
esp_zb_cluster_list_add_time_cluster(clusters, time_cl, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);

// IMPORTANT: Register Tuya 0xEF00 as CLIENT to suppress error spam
// and receive Tuya proprietary frames in the action handler
esp_zb_attribute_list_t *tuya = esp_zb_zcl_attr_list_create(0xEF00);
esp_zb_cluster_list_add_custom_cluster(clusters, tuya, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
```

**Why register 0xEF00 as client?** Tuya devices send `0xEF00` commands TO the coordinator (device→coordinator direction = "to client"). Without registering the cluster client-side, the stack logs `"cannot find the custom client cluster (0xef00)"` for every Tuya frame. With it registered, frames are delivered to `zb_action_handler` via `ESP_ZB_CORE_CMD_CUSTOM_CLUSTER_REQ_CB_ID`.

### 4.2 Startup Signal Sequence

```
SKIP_STARTUP
    └── BDB_INITIALIZATION
            └── DEVICE_FIRST_START or DEVICE_REBOOT
                    └── BDB_NETWORK_FORMATION
                            └── BDB_FORMATION (success/fail)
                                    └── BDB_STEERING (open network)
                                            └── DEVICE_ANNCE (devices join)
```

---

## 5. Device Discovery — The Right Way

### 5.1 What NOT to Do (match_cluster pitfall)

The original Espressif example uses `esp_zb_zdo_match_cluster()` to filter joining devices. This has a critical bug in SDK v1.6:

```c
// THIS APPROACH IS BROKEN in SDK v1.6
cmd_req.num_in_clusters = 0;  // "match any" — returns 0xFFFF (no match)!
// Even with specific clusters, devices without those clusters are silently dropped
esp_zb_zdo_match_cluster(&cmd_req, user_find_cb, NULL);
// user_find_cb gets addr=0xFFFF, endpoint=0xFF → device not discovered
```

Result: temperature/humidity sensors and other non-IAS devices are **silently ignored**.

### 5.2 The Correct Approach — Direct Simple Descriptor

Skip `match_cluster` entirely. On `DEVICE_ANNCE`, directly request the simple descriptor:

```c
case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE: {
    uint16_t addr = dev_annce_params->device_short_addr;
    device_params_t *device = malloc(sizeof(device_params_t));
    device->short_addr = addr;
    device->endpoint   = 1;  // virtually all HA devices use EP1
    
    esp_zb_zdo_simple_desc_req_param_t req = {
        .addr_of_interest = addr,
        .endpoint         = 1,
    };
    esp_zb_zdo_simple_desc_req(&req, simple_desc_cb, (void *)device);
    break;
}
```

### 5.3 The Discovery Callback

```c
static void simple_desc_cb(esp_zb_zdp_status_t status,
                            esp_zb_af_simple_desc_1_1_t *desc,
                            void *user_ctx)
{
    device_params_t *device = (device_params_t *)user_ctx;
    
    // Log the full cluster profile
    for (uint8_t i = 0; i < desc->app_input_cluster_count; i++)
        ESP_LOGI(TAG, "[S] 0x%04X", desc->app_cluster_list[i]);
    
    // Detect device type from cluster list — NOT from device_id
    uint16_t type = detect_device_type(desc);
    
    // Register in RainMaker
    esp_app_rainmaker_add_joining_device(type, device->short_addr, device->endpoint);
    
    // Immediate battery read — don't wait for autonomous report
    uint16_t bat_attr = 0x0021;
    esp_zb_zcl_read_attr_cmd_t req = { /* ... */ };
    req.clusterID = ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG;
    req.attr_field = &bat_attr;
    esp_zb_zcl_read_attr_cmd_req(&req);
    
    free(device);
}
```

### 5.4 Cluster-Based Detection

**Never use `device_id` alone** — vendors declare `device_id = 0x0402` (IAS Zone) for door sensors, PIR sensors, water leak sensors, and fire sensors alike. The cluster list is the ground truth.

```c
static uint16_t detect_device_type(const esp_zb_af_simple_desc_1_1_t *desc)
{
    bool has_ias   = has_cluster(desc, 0x0500);  // IAS Zone
    bool has_lux   = has_cluster(desc, 0x0400);  // Illuminance
    bool has_temp  = has_cluster(desc, 0x0402);  // Temperature
    bool has_humi  = has_cluster(desc, 0x0405);  // Humidity
    bool has_onoff = has_cluster(desc, 0x0006);  // On/Off

    if (has_ias && has_lux)   return ZB_DEVICE_TYPE_PIR_LUX;
    if (has_temp && has_humi) return ZB_DEVICE_TYPE_TEMP_HUMIDITY;
    if (has_ias)              return ESP_ZB_HA_IAS_ZONE_ID;  // door initially
    if (has_onoff)            return ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID;
    return 0xFFFF;  // unknown
}
```

**For IAS Zone devices** — read the Zone Type attribute to distinguish door/window, water, motion, and fire:

```c
// After registering as generic door sensor, read Zone Type
uint16_t zone_type_attr = ESP_ZB_ZCL_ATTR_IAS_ZONE_ZONETYPE_ID;
// Response comes to zb_action_handler → ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID
// Zone type values:
//   0x000D = Motion sensor
//   0x0028 = Fire/smoke sensor  
//   0x002A = Water/flood sensor
//   0x0115 = Door/window contact
```

### 5.5 Device Discovery Flow Diagram

```
DEVICE_ANNCE (short_addr)
        │
        ▼
esp_zb_zdo_simple_desc_req(EP1)
        │
        ▼
simple_desc_cb(cluster_list)
        │
        ├── has_ias + has_lux? ──► PIR_LUX ──► RainMaker PIR device
        │                                       (Motion + Illuminance)
        │
        ├── has_temp + has_humi? ► TEMP_HUMIDITY ► RainMaker TempHumi
        │                                          (Temperature + Humidity)
        │
        └── has_ias only? ──────► Read Zone Type
                                        │
                                        ├── 0x002A ──► WATER_LEAK
                                        ├── 0x000D ──► MOTION
                                        ├── 0x0028 ──► FIRE
                                        └── 0x0115 ──► DOOR
```

---

## 6. ZCL Clusters — The Language of Sensors

### 6.1 Cluster Reference Table

| Cluster ID | Name | Key Attributes | Used For |
|------------|------|----------------|----------|
| `0x0000` | Basic | Manufacturer, Model | Device info |
| `0x0001` | Power Config | `0x0021` BatteryPercentageRemaining | Battery % |
| `0x0003` | Identify | | Blink/beep |
| `0x0006` | On/Off | `0x0000` OnOff | Lights, relays |
| `0x0020` | Poll Control | | Sleepy device poll rate |
| `0x0402` | Temperature | `0x0000` MeasuredValue | Temp × 100 → °C |
| `0x0400` | Illuminance | `0x0000` MeasuredValue | `10^((raw-1)/10000)` lux |
| `0x0405` | Humidity | `0x0000` MeasuredValue | Humidity × 100 → % |
| `0x0500` | IAS Zone | `0x0001` ZoneType, `0x0010` CIEAddress | Security sensors |
| `0x000A` | Time | | Device time sync |
| `0x0019` | OTA | | Firmware updates |
| `0xEF00` | Tuya MCU | (proprietary) | All Tuya devices |

### 6.2 Decoding Attribute Values

**Temperature** (`0x0402`, attr `0x0000`):
```c
int16_t raw = *(int16_t *)message->attribute.data.value;
float celsius = raw / 100.0f;
// raw = 2518 → 25.18°C
```

**Humidity** (`0x0405`, attr `0x0000`):
```c
uint16_t raw = *(uint16_t *)message->attribute.data.value;
float percent = raw / 100.0f;
// raw = 4832 → 48.32%
```

**Illuminance** (`0x0400`, attr `0x0000`):
```c
uint16_t raw = *(uint16_t *)message->attribute.data.value;
// ZCL encodes lux logarithmically: raw = 10000 × log10(lux) + 1
uint32_t lux = (raw > 1) ? (uint32_t)pow(10.0f, (raw - 1) / 10000.0f) : 0;
// raw = 0x86B2 (34482) → lux = 10^((34482-1)/10000) = 10^3.4481 ≈ 2806 lux
```

**Battery** (`0x0001`, attr `0x0021`):
```c
uint8_t raw = *(uint8_t *)message->attribute.data.value;
uint8_t percent = raw / 2;  // ZCL reports in 0.5% units
// raw = 180 → 90%
```

### 6.3 Attribute Report Handler

```c
static esp_err_t zb_attribute_report_handler(
    const esp_zb_zcl_report_attr_message_t *message)
{
    uint16_t src_addr = message->src_address.u.short_addr;
    uint8_t  src_ep   = message->src_endpoint;
    uint16_t cluster  = message->cluster;
    uint16_t attr_id  = message->attribute.id;
    void    *val      = message->attribute.data.value;
    
    // Flush any pending commands — device is awake
    esp_app_rainmaker_flush_pending_dps(src_addr, src_ep);
    
    if (cluster == ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT &&
        attr_id == ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID) {
        float temp = *(int16_t *)val / 100.0f;
        esp_app_rainmaker_update_temperature(src_addr, src_ep, temp);
    }
    // ... handle humidity, illuminance, battery
}
```

---

## 7. IAS Zone — Security Sensors Deep Dive

### 7.1 The Enrollment Handshake

IAS Zone is the most complex cluster. It requires a 3-step enrollment before the device starts reporting:

```
Gateway                              Sensor
   │                                    │
   │── Write CIEAddress (our IEEE) ────►│
   │   cluster=0x0500, attr=0x0010     │
   │                                    │
   │◄─ Zone Enroll Request ────────────│  (may not arrive!)
   │   (some devices skip this)        │
   │                                    │
   │── Zone Enroll Response ──────────►│
   │   zone_id=1, code=SUCCESS         │
   │                                    │
   │◄─ Zone Status Change Notifications│  (ongoing)
   │   zone_status=0x0001 (alarm on)   │
   │   zone_status=0x0000 (alarm off)  │
```

**Important**: Many Tuya sensors skip the Enroll Request entirely. They start sending Zone Status Change notifications with `zone_id=0xFF` (not enrolled) right after receiving the CIE address. The solution is to send a **proactive Enroll Response** immediately after writing the CIE address:

```c
static void esp_zigbee_write_ias_cie_address(uint16_t short_addr, uint8_t endpoint)
{
    // Step 1: Write our IEEE address to device's CIE address attribute
    esp_zb_ieee_addr_t ieee_addr;
    esp_zb_get_long_address(ieee_addr);
    // ... write attr cmd for cluster 0x0500, attr 0x0010
    esp_zb_zcl_write_attr_cmd_req(&cmd_req);
    
    // Step 2: Proactively send enroll response
    // (handles Tuya devices that skip the Enroll Request)
    esp_zb_zcl_ias_zone_enroll_response_cmd_t enroll_resp = {
        .zcl_basic_cmd.dst_addr_u.addr_short = short_addr,
        .zcl_basic_cmd.dst_endpoint          = endpoint,
        .zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT,
        .address_mode    = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .enroll_rsp_code = ESP_ZB_ZCL_IAS_ZONE_ENROLL_RESPONSE_CODE_SUCCESS,
        .zone_id         = 1,
    };
    esp_zb_zcl_ias_zone_enroll_cmd_resp(&enroll_resp);
}
```

### 7.2 Zone Status Bits

The `zone_status` field in Zone Status Change notifications is a bitmask:

```
Bit 0: Alarm 1      (primary alarm — motion, open, water detected)
Bit 1: Alarm 2      (secondary alarm)
Bit 2: Tamper       (device tampered)
Bit 3: Battery Low  (battery low)
Bit 4: Supervision  (supervision reports enabled)
Bit 5: Restore      (restore reports enabled)
Bit 6: Trouble      (trouble condition)
Bit 7: AC Mains     (AC mains fault)
```

In practice, only bit 0 matters for most sensors:
```c
bool alarm_active = (message->zone_status & 0x01) != 0;
```

### 7.3 Zone Type Values

| Value | Sensor Type |
|-------|-------------|
| `0x000D` | Motion/Presence |
| `0x0028` | Fire/Smoke |
| `0x002A` | Water/Flood |
| `0x0115` | Door/Window Contact |
| `0x021D` | Vibration |

---

## 8. Tuya 0xEF00 Proprietary Protocol

### 8.1 Why Tuya Uses a Proprietary Cluster

Tuya's Zigbee devices use the standard ZCL clusters for compatibility, but they also send all data through a parallel proprietary channel (`0xEF00`, the `manuSpecificTuya` cluster). This allows them to expose device-specific settings (sensitivity, keep time, etc.) that have no standard ZCL equivalent.

### 8.2 Frame Format

Every `0xEF00` frame follows this structure:

```
┌────────┬────────┬─────────┬────────────────┬───────────────────────┐
│ Seq Hi │ Seq Lo │  DP ID  │   DP Type      │  Length (2B BE)       │
│ 1 byte │ 1 byte │ 1 byte  │ 1 byte         │ 2 bytes big-endian    │
├────────┴────────┴─────────┴────────────────┴───────────────────────┤
│                    Value (Length bytes)                             │
└─────────────────────────────────────────────────────────────────────┘
```

**DP Types:**

| Value | Type | Length | Notes |
|-------|------|--------|-------|
| `0x01` | BOOL | 1 | 0=false, 1=true |
| `0x02` | VALUE | 4 | int32 big-endian |
| `0x03` | STRING | variable | UTF-8 |
| `0x04` | ENUM | 1 | Device-specific |
| `0x05` | BITMAP | variable | Bitfield |

### 8.3 PIR+LUX Sensor (ZM-35H-Q) DP Map

| DP | Type | Direction | Meaning |
|----|------|-----------|---------|
| 1 | BOOL | D→G | Occupancy (motion) |
| 4 | VALUE | D→G | Battery % (0-100) |
| 9 | ENUM | D↔G | Sensitivity: 0=Low, 1=Med, 2=High |
| 10 | ENUM | D↔G | Keep time: 1=30s, 2=60s, 3=120s |
| 12 | VALUE | D→G | Illuminance (raw lux, direct) |

*D=Device, G=Gateway*

### 8.4 Parsing Incoming Frames

```c
static esp_err_t tuya_dp_handler(
    const esp_zb_zcl_custom_cluster_command_message_t *message)
{
    const uint8_t *buf  = (const uint8_t *)message->data.value;
    uint16_t       size = message->data.size;
    uint16_t       offset = 2;  // skip 2-byte sequence number
    
    while (offset + 4 <= size) {
        uint8_t  dp_id   = buf[offset];
        uint8_t  dp_type = buf[offset + 1];
        uint16_t dp_len  = (buf[offset + 2] << 8) | buf[offset + 3];
        offset += 4;
        
        const uint8_t *dp_val = &buf[offset];
        offset += dp_len;
        
        uint32_t val32 = 0;
        if (dp_len >= 4)
            val32 = (dp_val[0]<<24)|(dp_val[1]<<16)|(dp_val[2]<<8)|dp_val[3];
        else if (dp_len >= 1)
            val32 = dp_val[0];
        
        switch (dp_id) {
        case 1:  /* Motion */ esp_app_rainmaker_update_ias_param(...); break;
        case 4:  /* Battery */ esp_app_rainmaker_update_battery(...); break;
        case 9:  /* Sensitivity */ esp_app_rainmaker_update_sensitivity(...); break;
        case 10: /* Keep time */ esp_app_rainmaker_update_keeptime(...); break;
        case 12: /* Illuminance — raw lux, no formula needed */
            esp_app_rainmaker_update_illuminance(..., (uint16_t)val32); break;
        }
    }
}
```

**Key difference**: DP12 illuminance is raw lux. ZCL cluster `0x0400` encodes lux logarithmically. When the same illuminance comes through both channels, apply the ZCL formula only to the `0x0400` value.

### 8.5 Sending Commands to Tuya Devices

```c
// Confirmed working (ESP SDK issue #554):
esp_zb_zcl_custom_cluster_cmd_req_t cmd = {0};
cmd.zcl_basic_cmd.dst_addr_u.addr_short = short_address;
cmd.zcl_basic_cmd.dst_endpoint          = endpoint;
cmd.zcl_basic_cmd.src_endpoint          = ESP_GW_ENDPOINT;
cmd.address_mode     = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
cmd.profile_id       = ESP_ZB_AF_HA_PROFILE_ID;
cmd.cluster_id       = 0xEF00;
cmd.custom_cmd_id    = 0x00;   // dataRequest
cmd.dis_default_resp = true;   // Tuya doesn't send ZCL default response
cmd.direction        = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV;
cmd.data.type        = ESP_ZB_ZCL_ATTR_TYPE_OCTET_STRING;
cmd.data.size        = frame_len;
cmd.data.value       = frame;  // [seq_hi][seq_lo][dp_id][type][len_hi][len_lo][value...]

esp_zb_lock_acquire(portMAX_DELAY);
esp_zb_zcl_custom_cluster_cmd_req(&cmd);
esp_zb_lock_release();
```

---

## 9. ESP RainMaker Integration

### 9.1 Architecture

```
Zigbee Sensor ──ZCL──► ESP32-S3 ──MQTT──► AWS IoT ──► RainMaker Cloud
                                                              │
                                                              ▼
                                                      ESP RainMaker App
                                                      (iOS / Android)
```

RainMaker organizes devices as a **Node** containing **Devices**, each with **Params**:

```
Node (ESP32-S3 gateway)
├── Device: Zigbee_Gateway
│   └── Param: Add_zigbee_device (bool toggle)
├── Device: Door_0x197F_1
│   ├── Param: Door Status (bool, read-only)
│   ├── Param: Battery (int, read-only)
│   └── Param: Delete device (bool, writable)
├── Device: PIR_0x4AD1_1
│   ├── Param: Motion (bool, read-only)
│   ├── Param: Illuminance (int, read-only)
│   ├── Param: Sensitivity (string enum, writable)
│   ├── Param: Keep Time (string enum, writable)
│   ├── Param: Battery (int, read-only)
│   └── Param: Delete device (bool, writable)
└── Device: TempHumi_0x4F6F_1
    ├── Param: Temperature (float, read-only)
    ├── Param: Humidity (float, read-only)
    ├── Param: Battery (int, read-only)
    └── Param: Delete device (bool, writable)
```

### 9.2 Creating a RainMaker Device

```c
// Create device
esp_rmaker_device_t *device = esp_rmaker_device_create(
    "PIR_0x4AD1_1",          // name
    "esp.device.sensor",      // type
    (void *)priv_data         // private data (encodes addr+endpoint)
);

// Add name param (required)
esp_rmaker_device_add_param(device,
    esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, "PIR_0x4AD1_1"));

// Add read-only bool param
esp_rmaker_param_t *pm = esp_rmaker_param_create(
    "Motion", ESP_RMAKER_PARAM_MODE,
    esp_rmaker_bool(false), PROP_FLAG_READ);
esp_rmaker_param_add_ui_type(pm, ESP_RMAKER_UI_TOGGLE);
esp_rmaker_device_add_param(device, pm);

// Add writable string enum param (dropdown in app)
esp_rmaker_param_t *ps = esp_rmaker_param_create(
    "Sensitivity", NULL,
    esp_rmaker_str("Medium"), PROP_FLAG_READ | PROP_FLAG_WRITE);
static const char *sens_list[] = {"Low", "Medium", "High"};
esp_rmaker_param_add_valid_str_list(ps, sens_list, 3);
esp_rmaker_param_add_ui_type(ps, ESP_RMAKER_UI_DROPDOWN);
esp_rmaker_device_add_param(device, ps);

// Register write callback
esp_rmaker_device_add_cb(device, zigbee_device_write_cb, NULL);

// Add to node
esp_rmaker_node_add_device(esp_rmaker_get_node(), device);
```

### 9.3 Updating Params

```c
// Report a new sensor reading to the cloud
esp_rmaker_param_t *p = esp_rmaker_device_get_param_by_name(device, "Temperature");
esp_rmaker_param_update_and_report(p, esp_rmaker_float(25.18f));
```

### 9.4 Handling App-Initiated Writes

```c
static esp_err_t zigbee_device_write_cb(
    const esp_rmaker_device_t *device,
    const esp_rmaker_param_t  *param,
    const esp_rmaker_param_val_t val,
    void *priv_data,
    esp_rmaker_write_ctx_t *ctx)
{
    const char *param_name = esp_rmaker_param_get_name(param);
    
    // Extract addr+endpoint from private data
    uint32_t priv = *(uint32_t *)esp_rmaker_device_get_priv_data(device);
    uint16_t addr = (uint16_t)(priv >> 16);
    uint8_t  ep   = (uint8_t)(priv);
    
    if (strcmp(param_name, "Delete device") == 0 && val.val.b) {
        // Remove from Zigbee network and RainMaker
        // IMPORTANT: Never call esp_rmaker_device_delete() here!
        // It causes use-after-free crash since we're inside the callback.
        esp_rmaker_node_remove_device(esp_rmaker_get_node(), device);
        esp_rmaker_report_node_details();
    }
    
    if (strcmp(param_name, "Sensitivity") == 0) {
        // Map string to Tuya DP value and enqueue
        uint8_t dp_val = 1; // Medium default
        if (strcmp(val.val.s, "Low") == 0)  dp_val = 0;
        if (strcmp(val.val.s, "High") == 0) dp_val = 2;
        esp_app_rainmaker_send_tuya_dp(addr, ep, 9, 0x04, &dp_val, 1);
        esp_rmaker_param_update_and_report(param, val);
    }
    return ESP_OK;
}
```

### 9.5 NVS Persistence

Devices must be stored across reboots. On boot, `resume_device()` restores devices from NVS into the in-memory linked list:

```c
// Store: short_addr → (endpoint, device_type)
nvs_set_blob(handle, "ep_0x4AD1", &endpoint, sizeof(endpoint));
nvs_set_blob(handle, "type_0x4AD1", &device_type, sizeof(device_type));

// Restore on boot:
app_gateway_read_device_addrs();  // load list of known addresses
for (int i = 0; i < MAX_DEVICES; i++) {
    if (device_addrs[i] != 0xFFFE) {
        uint8_t ep; uint16_t type;
        app_gateway_read_device_info(device_addrs[i], &ep, &type);
        esp_app_rainmaker_add_end_device(type, device_addrs[i], ep, false);
    }
}
```

---

## 10. Sleepy Device Management

### 10.1 The LoRa Class A Analogy

Battery-powered Zigbee sensors behave exactly like LoRa Class A devices:

```
Sleepy Sensor Timeline:
────────────────────────────────────────────────────
     sleep      │ wake │send report│ RX window │sleep
────────────────────────────────────────────────────
                         ▲               ▲
                    Device awake    Only window
                    (motion, timer) to send commands
```

**Rule**: You can only send commands to a sleepy device **immediately after** it sends something to you. Miss the window (typically 1-2 seconds) and the device goes back to sleep, ignoring your command.

### 10.2 The Command Queue Pattern

```c
// Device struct — add pending command queue
typedef struct tuya_pending_dp_s {
    uint8_t dp_id, dp_type, value_len;
    uint8_t value[8];
    struct tuya_pending_dp_s *next;
} tuya_pending_dp_t;

// In device list node:
tuya_pending_dp_t *pending_dps;  // NULL = no pending commands
```

**Enqueue** (called when user changes a setting in the app):
```c
esp_err_t send_tuya_dp(uint16_t addr, uint8_t ep,
                        uint8_t dp_id, uint8_t dp_type,
                        const uint8_t *value, uint8_t len)
{
    node = find_device(addr, ep);
    // Last-write-wins: replace existing entry for same dp_id
    // Or append new entry
    // → stored in node->pending_dps, NOT sent yet
}
```

**Flush** (called whenever ANY frame arrives from the device):
```c
esp_err_t flush_pending_dps(uint16_t addr, uint8_t ep)
{
    node = find_device(addr, ep);
    if (!node || !node->pending_dps) return;
    
    // Device is awake RIGHT NOW — send everything queued
    tuya_pending_dp_t *cmd = node->pending_dps;
    node->pending_dps = NULL;
    while (cmd) {
        tuya_dp_transmit(addr, ep, cmd->dp_id, cmd->dp_type,
                         cmd->value, cmd->value_len);
        free(cmd); cmd = cmd->next;
    }
}
```

**Trigger flush at every receive point**:
```c
// In zb_ias_zone_status_change_handler:
esp_app_rainmaker_flush_pending_dps(src_addr, src_ep);

// In zb_attribute_report_handler:
esp_app_rainmaker_flush_pending_dps(src_addr, src_ep);

// In tuya_dp_handler (most frequent for Tuya devices):
esp_app_rainmaker_flush_pending_dps(src_addr, src_ep);
```

### 10.3 Device Wake Windows by Type

| Device Type | Wake Trigger | Window Duration |
|-------------|-------------|-----------------|
| Door sensor | Open/close | ~2 seconds |
| PIR sensor | Motion detected | ~2 seconds per burst |
| Water leak | Water contact | ~2 seconds |
| Temp/Humidity | Timer (60-120s) | ~1 second |

---

## 11. Production Lessons Learned

### 11.1 Critical: Network Persistence (TODO #1)

**Every gateway reboot orphans all sleeping devices.**

The `zb_storage` partition exists for exactly this purpose. The fix: check if a network already exists before calling `ESP_ZB_BDB_MODE_NETWORK_FORMATION`.

```c
// CURRENT (broken for sleepy devices):
esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
// Always forms a NEW network → new PAN ID → orphans all devices

// NEEDED:
// Check NVS for existing network params
// If found → ESP_ZB_BDB_MODE_NETWORK_STEERING (rejoin existing)
// If not found → ESP_ZB_BDB_MODE_NETWORK_FORMATION (form new)
```

### 11.2 SDK Version Quirks (v1.6.0)

| Issue | Root Cause | Fix |
|-------|-----------|-----|
| `match_cluster` returns 0xFFFF | Bug with `num_in_clusters=0` | Skip match_cluster, use direct `simple_desc_req` |
| Battery attr constant undefined | `ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID` missing | Use raw `0x0021` |
| Humidity cluster name mismatch | `HUMIDITY_MEAS` → `REL_HUMIDITY_MEASUREMENT` | Use full name |
| Illuminance cluster name mismatch | `ILLUMINANCE_MEAS` → `ILLUMINANCE_MEASUREMENT` | Use full name |

### 11.3 The Delete Device Crash

**Never call `esp_rmaker_device_delete()` inside a write callback.**

The callback is invoked while the RainMaker framework holds a reference to the device. Deleting it causes a use-after-free crash (`strlen(NULL)` in the json parser).

```c
// WRONG — crashes:
esp_rmaker_device_delete(curr->device);

// CORRECT — safe:
esp_rmaker_node_remove_device(esp_rmaker_get_node(), curr->device);
// Device memory leaks slightly but no crash
// Small leak is acceptable vs crash
```

### 11.4 IAS Zone Enroll Timing

Some Tuya sensors skip the Zone Enroll Request. They report with `zone_id=0xFF` permanently. **This is a device firmware limitation** — not fixable from the gateway side. Functionality is unaffected; `zone_id` is not used for routing.

### 11.5 Battery Reporting Frequency

| Sensor | Battery Report Mechanism | Frequency |
|--------|--------------------------|-----------|
| Door sensor | Standard `0x0001` attr | On significant change |
| PIR sensor | Both `0x0001` AND `0xEF00` DP4 | Per motion event (noisy) |
| Temp/Humidity | Standard `0x0001` attr | Every report cycle |
| Water leak | Both channels | Per alarm event |

The PIR sensor sends battery through `0xEF00` DP4 multiple times per motion event. This is normal Tuya behavior — deduplicate in the app if needed.

---

## 12. Complete Implementation Reference

### 12.1 File Structure

```
main/
├── esp_gateway_main.c          ← Zigbee stack, discovery, ZCL handlers
├── esp_app_rainmaker.c         ← RainMaker device management, Tuya queue
├── esp_app_rainmaker.h         ← Public API
└── esp_gateway_zigbee_type.h   ← Device type constants, structs
```

### 12.2 Custom Device Type Constants

```c
// Standard Zigbee HA device IDs (from SDK)
ESP_ZB_HA_IAS_ZONE_ID              // 0x0402
ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID   // 0x0100

// Our custom sentinels (beyond HA spec)
#define ZB_DEVICE_TYPE_PIR_LUX       0x0A01
#define ZB_DEVICE_TYPE_TEMP_HUMIDITY 0x0A02
#define ZB_DEVICE_TYPE_WATER_LEAK    0x0A03
#define ZB_DEVICE_TYPE_MOTION        0x0A04
#define ZB_DEVICE_TYPE_FIRE          0x0A05

// IAS Zone Type attribute values
#define ZB_IAS_ZONE_TYPE_MOTION   0x000D
#define ZB_IAS_ZONE_TYPE_FIRE     0x0028
#define ZB_IAS_ZONE_TYPE_WATER    0x002A
#define ZB_IAS_ZONE_TYPE_CONTACT  0x0115
```

### 12.3 Supported Sensor Matrix

| Sensor | Clusters Used | RainMaker Params | Notes |
|--------|--------------|------------------|-------|
| Door/Window | `0x0500`, `0x0001` | Door Status, Battery | IAS Zone Type `0x0115` |
| Water Leak | `0x0500`, `0x0001`, `0xEF00` | Leak, Battery | IAS Zone Type `0x002A` |
| PIR + LUX | `0x0500`, `0x0400`, `0x0001`, `0xEF00` | Motion, Illuminance, Sensitivity, Keep Time, Battery | Tuya ZM-35H-Q |
| Temperature + Humidity | `0x0402`, `0x0405`, `0x0001` | Temperature, Humidity, Battery | Sleepy, needs button press after reboot |
| On/Off Light | `0x0006` | Power | Actuator |

### 12.4 Outstanding TODOs

| Priority | Item | Impact |
|----------|------|--------|
| 🔴 Critical | Network persistence across reboots | Every reboot orphans all sleepy devices |
| 🟠 High | Read values on boot after NVS resume | Temp/battery show 0 until first autonomous report |
| 🟠 High | Configure report intervals | Sensors report on factory schedule; needs customization |
| 🟡 Medium | Tuya keep_time/sensitivity confirmed unreliable | Device firmware rejects writes on some models |
| 🟡 Low | zone_id 0xFF cosmetic | Non-compliant Tuya firmware; no functional impact |


TODO 

— PIR Keep Time / Sensitivity writes not effective : 

    ZCL write to 0x0500 attr 0xF001 (keep_time) and 0x0013 (sensitivity) ACK correctly and read-back confirms value stored
    But device firmware ignores stored values for actual behavior
    Tested: ZM35HQ_attr approach (Z2M standard)
    Untested alternatives: ZB003X enum mapping (0=0s, 1=30s, 2=60s, 3=120s), software-side timeout
    Possible workaround: gateway-side keep_time timer (start on motion=true, suppress motion=false until timer expires)
    Device-specific firmware limitation — may be a different hardware variant than Z2M tested

— Keep last values in NVS specially the params to stay in sync with the sensors.

check indepth data history : https://dashboard.rainmaker.espressif.com/home/nodes/


---

*Gateway implementation: ESP32-S3 + ESP32-H2 RCP · ESP-IDF v5.5.4 · esp-zigbee-lib v1.6.0 · ESP RainMaker*

*Source: https://github.com/MohammedBENHADINE/esp_rainmaker_zigbee_gateway*
