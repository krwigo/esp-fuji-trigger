#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_nimble_hci.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "host/ble_att.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_store.h"
#include "host/ble_uuid.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "services/gap/ble_svc_gap.h"
#include "store/config/ble_store_config.h"

extern void ble_store_config_init(void);

static const char *TAG = "fuji-trigger";

#define SWITCH_UP_GPIO GPIO_NUM_1
#define SWITCH_DOWN_GPIO GPIO_NUM_3
#define LED_GPIO GPIO_NUM_8

#define NVS_NAMESPACE "fuji"
#define NVS_KEY_CAMERA "camera"
#define NVS_KEY_HANDLES "handles"
#define HANDLE_CACHE_MAGIC 0x46554831U

#define DEBUG_NO_SLEEP 1
#define IDLE_SLEEP_TIMEOUT_MS (60000)

#define PAIRING_TIMEOUT_MS (60000)
#define REFRESH_SCAN_TIMEOUT_MS (5000)
#define CONNECT_TIMEOUT_MS (15000)
#define CONNECT_SETTLE_MS (50)
#define FOCUS_SETTLE_MS (200)
#define SHUTTER_PRESS_MS (180)
#define DELAY_SELECT_HOLD_US (1500ULL * 1000ULL)
#define LONG_HOLD_CLEAR_US (30ULL * 1000ULL * 1000ULL)
#define DELAY_TRIGGER_US (5ULL * 1000ULL * 1000ULL)
#define BOOT_SIGNAL_PULSE_MS (80)
#define BOOT_SIGNAL_GAP_MS (120)

#define EVT_HOST_SYNC BIT0
#define EVT_SCAN_MATCH BIT1
#define EVT_SCAN_DONE BIT2
#define EVT_CONNECT_OK BIT3
#define EVT_CONNECT_FAIL BIT4
#define EVT_GATT_DONE BIT5
#define EVT_GATT_FAIL BIT6
#define EVT_DISCONNECTED BIT7

#define FUJI_CONN_ITVL_MIN 6
#define FUJI_CONN_ITVL_MAX 6
#define FUJI_CONN_LATENCY 0
#define FUJI_CONN_TIMEOUT (2 * BLE_GAP_INITIAL_SUPERVISION_TIMEOUT)

typedef enum {
    ACTION_NONE = 0,
} rtc_action_t;

typedef enum {
    BOOT_REASON_COLD = 0,
    BOOT_REASON_GPIO = 1,
    BOOT_REASON_OTHER = 2,
} boot_reason_t;

typedef enum {
    REQUEST_NONE = 0,
    REQUEST_PAIR = 1,
    REQUEST_TRIGGER_NOW = 2,
    REQUEST_TRIGGER_DELAY = 3,
    REQUEST_CLEAR_PAIR = 4,
} request_t;

typedef struct {
    uint8_t valid;
    uint8_t addr_type;
    uint8_t token[4];
    uint8_t addr[6];
    char name[32];
} saved_pair_t;

typedef struct {
    uint32_t magic;
    uint8_t valid;
    uint8_t addr_type;
    uint8_t reserved[2];
    uint8_t token[4];
    uint8_t addr[6];
    uint16_t pair_handle;
    uint8_t pair_properties;
    uint8_t pair_reserved;
    uint16_t iden_handle;
    uint8_t iden_properties;
    uint8_t iden_reserved;
    uint16_t ind1_handle;
    uint16_t ind2_handle;
    uint16_t not1_handle;
    uint16_t geotag_update_handle;
    uint16_t ind3_handle;
    uint16_t shutter_handle;
    uint8_t shutter_properties;
    uint8_t shutter_reserved;
} fuji_handle_cache_t;

typedef struct {
    bool found;
    ble_addr_t addr;
    uint8_t token[4];
    char name[32];
} scan_result_t;

typedef struct {
    bool found;
    uint16_t start_handle;
    uint16_t end_handle;
} svc_result_t;

typedef struct {
    ble_uuid_any_t uuid;
    uint16_t def_handle;
    uint16_t val_handle;
    uint8_t properties;
} chr_info_t;

typedef struct {
    chr_info_t items[16];
    size_t count;
} chr_list_t;

RTC_DATA_ATTR static uint32_t s_rtc_magic;
RTC_DATA_ATTR static uint32_t s_rtc_action;

static EventGroupHandle_t s_events;
static uint8_t s_own_addr_type;
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_shutter_handle;
static uint8_t s_shutter_properties;
static bool s_fuji_session_ready;

static scan_result_t s_scan_result;
static svc_result_t s_svc_result;
static chr_list_t s_chr_list;

static char s_controller_name[32];
static fuji_handle_cache_t s_handle_cache;

static const ble_uuid128_t UUID_FUJI_CR_SVC = BLE_UUID128_INIT(
    0xb8, 0x2c, 0xcf, 0x4e, 0x2c, 0x91, 0xe2, 0x97,
    0x8e, 0x45, 0x14, 0xb2, 0x2e, 0x4c, 0x85, 0xaf);
static const ble_uuid128_t UUID_FUJI_XAPP_SVC = BLE_UUID128_INIT(
    0x0a, 0x77, 0xbb, 0xee, 0x18, 0xdd, 0x96, 0x86,
    0x77, 0x4c, 0xd4, 0xed, 0x42, 0x41, 0x7c, 0x11);
static const ble_uuid128_t UUID_FUJI_PAIR_SVC = BLE_UUID128_INIT(
    0xb8, 0x6f, 0xf1, 0xb0, 0x13, 0xff, 0x65, 0x8b,
    0x6e, 0x46, 0xf6, 0xdf, 0x68, 0xde, 0xf1, 0x91);
static const ble_uuid128_t UUID_FUJI_PAIR_CHR = BLE_UUID128_INIT(
    0x71, 0xd6, 0xdb, 0x16, 0x25, 0xf5, 0x3f, 0xb7,
    0x60, 0x4e, 0x33, 0x96, 0xeb, 0x56, 0xa3, 0xab);
static const ble_uuid128_t UUID_FUJI_IDEN_CHR = BLE_UUID128_INIT(
    0xa1, 0xd4, 0x30, 0x46, 0x4b, 0x05, 0xf5, 0xa6,
    0xff, 0x49, 0xd1, 0x62, 0x3e, 0x16, 0xb9, 0x85);
static const ble_uuid128_t UUID_FUJI_CONF_SVC = BLE_UUID128_INIT(
    0x14, 0x7b, 0x06, 0x29, 0xd1, 0x77, 0xc9, 0xac,
    0xde, 0x40, 0xb6, 0xf3, 0xfe, 0x20, 0x00, 0x4c);
static const ble_uuid128_t UUID_FUJI_IND1_CHR = BLE_UUID128_INIT(
    0xfa, 0x77, 0x58, 0x0b, 0x98, 0xaa, 0x4c, 0x8d,
    0x95, 0x43, 0xcc, 0x0f, 0x66, 0x3f, 0x8e, 0xa6);
static const ble_uuid128_t UUID_FUJI_IND2_CHR = BLE_UUID128_INIT(
    0xae, 0x4d, 0xf7, 0xa1, 0x3b, 0xb7, 0x45, 0xa5,
    0x92, 0x48, 0x6b, 0xb7, 0x04, 0xba, 0x17, 0xbd);
static const ble_uuid128_t UUID_FUJI_NOT1_CHR = BLE_UUID128_INIT(
    0x50, 0xda, 0x01, 0x5b, 0xfc, 0xf7, 0xdc, 0xa8,
    0x01, 0x48, 0x40, 0x5d, 0x37, 0x01, 0x15, 0xf9);
static const ble_uuid128_t UUID_FUJI_GEOTAG_UPDATE_CHR = BLE_UUID128_INIT(
    0x22, 0x91, 0x31, 0x55, 0x20, 0x71, 0x9a, 0xa2,
    0xf4, 0x46, 0x1a, 0xf4, 0xb7, 0xc7, 0x06, 0xad);
static const ble_uuid128_t UUID_FUJI_IND3_CHR = BLE_UUID128_INIT(
    0xf0, 0x51, 0x9c, 0x20, 0xfe, 0x08, 0x90, 0xa3,
    0x05, 0x42, 0x75, 0xef, 0x06, 0xc4, 0x9e, 0x04);
static const ble_uuid128_t UUID_FUJI_SHUTTER_SVC = BLE_UUID128_INIT(
    0xac, 0xdf, 0x6c, 0x33, 0x91, 0xe6, 0x2a, 0xaa,
    0x8d, 0x45, 0x8f, 0x4e, 0x81, 0xeb, 0x14, 0x65);
static const ble_uuid128_t UUID_FUJI_SHUTTER_CHR = BLE_UUID128_INIT(
    0xa8, 0xf7, 0x6a, 0x16, 0x79, 0x1a, 0x3d, 0xa0,
    0x77, 0x47, 0xf0, 0x4f, 0xc6, 0x49, 0xcf, 0x7f);

static const uint8_t FUJI_SHUTTER_CMD[2] = {0x01, 0x00};
static const uint8_t FUJI_SHUTTER_PRESS[2] = {0x02, 0x00};
static const uint8_t FUJI_SHUTTER_FOCUS[2] = {0x03, 0x00};
static const uint8_t FUJI_SHUTTER_RELEASE[2] = {0x00, 0x00};

static void host_task(void *param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void format_addr(const ble_addr_t *addr, char *buffer, size_t len) {
    snprintf(buffer, len, "%02x:%02x:%02x:%02x:%02x:%02x",
             addr->val[5], addr->val[4], addr->val[3],
             addr->val[2], addr->val[1], addr->val[0]);
}

static void led_set(bool on) {
    gpio_set_level(LED_GPIO, on ? 0 : 1);
}

static void init_led(void) {
    gpio_config_t io = {
        .pin_bit_mask = BIT64(LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    led_set(false);
}

static void led_pulse(uint32_t on_ms, uint32_t off_ms) {
    led_set(true);
    vTaskDelay(pdMS_TO_TICKS(on_ms));
    led_set(false);
    if (off_ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(off_ms));
    }
}

static void led_pulse_count(int count, uint32_t on_ms, uint32_t off_ms) {
    for (int i = 0; i < count; ++i) {
        led_pulse(on_ms, off_ms);
    }
}

static void init_switch_gpio(void) {
    gpio_deep_sleep_hold_dis();
    ESP_ERROR_CHECK(gpio_hold_dis(SWITCH_DOWN_GPIO));

    gpio_config_t io = {
        .pin_bit_mask = BIT64(SWITCH_UP_GPIO) | BIT64(SWITCH_DOWN_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    ESP_ERROR_CHECK(gpio_set_pull_mode(SWITCH_UP_GPIO, GPIO_PULLUP_ONLY));
    ESP_ERROR_CHECK(gpio_set_pull_mode(SWITCH_DOWN_GPIO, GPIO_PULLDOWN_ONLY));
}

static const char *wakeup_cause_name(esp_sleep_wakeup_cause_t cause) {
    switch (cause) {
        case ESP_SLEEP_WAKEUP_UNDEFINED:
            return "undefined";
        case ESP_SLEEP_WAKEUP_EXT0:
            return "ext0";
        case ESP_SLEEP_WAKEUP_EXT1:
            return "ext1";
        case ESP_SLEEP_WAKEUP_TIMER:
            return "timer";
        case ESP_SLEEP_WAKEUP_TOUCHPAD:
            return "touch";
        case ESP_SLEEP_WAKEUP_ULP:
            return "ulp";
        case ESP_SLEEP_WAKEUP_GPIO:
            return "gpio";
        case ESP_SLEEP_WAKEUP_UART:
            return "uart";
        case ESP_SLEEP_WAKEUP_WIFI:
            return "wifi";
        case ESP_SLEEP_WAKEUP_COCPU:
            return "cocpu";
        case ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG:
            return "cocpu-trap";
        case ESP_SLEEP_WAKEUP_BT:
            return "bt";
        default:
            return "other";
    }
}

static const char *reset_reason_name(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_UNKNOWN:
            return "unknown";
        case ESP_RST_POWERON:
            return "poweron";
        case ESP_RST_EXT:
            return "external";
        case ESP_RST_SW:
            return "software";
        case ESP_RST_PANIC:
            return "panic";
        case ESP_RST_INT_WDT:
            return "int-wdt";
        case ESP_RST_TASK_WDT:
            return "task-wdt";
        case ESP_RST_WDT:
            return "wdt";
        case ESP_RST_DEEPSLEEP:
            return "deepsleep";
        case ESP_RST_BROWNOUT:
            return "brownout";
        case ESP_RST_SDIO:
            return "sdio";
        case ESP_RST_USB:
            return "usb";
        case ESP_RST_JTAG:
            return "jtag";
        case ESP_RST_EFUSE:
            return "efuse";
        case ESP_RST_PWR_GLITCH:
            return "power-glitch";
        case ESP_RST_CPU_LOCKUP:
            return "cpu-lockup";
        default:
            return "other";
    }
}

static const char *boot_reason_name(boot_reason_t reason) {
    switch (reason) {
        case BOOT_REASON_COLD:
            return "cold";
        case BOOT_REASON_GPIO:
            return "gpio";
        case BOOT_REASON_OTHER:
        default:
            return "other";
    }
}

static const char *request_name(request_t request) {
    switch (request) {
        case REQUEST_NONE:
            return "none";
        case REQUEST_PAIR:
            return "pair";
        case REQUEST_TRIGGER_NOW:
            return "trigger-now";
        case REQUEST_TRIGGER_DELAY:
            return "trigger-delay";
        case REQUEST_CLEAR_PAIR:
            return "clear-pair";
        default:
            return "unknown";
    }
}

static const char *att_error_name(int status) {
    switch (status) {
        case 0:
            return "ok";
        case BLE_ATT_ERR_INVALID_HANDLE:
            return "invalid-handle";
        case BLE_ATT_ERR_READ_NOT_PERMITTED:
            return "read-not-permitted";
        case BLE_ATT_ERR_WRITE_NOT_PERMITTED:
            return "write-not-permitted";
        case BLE_ATT_ERR_INVALID_PDU:
            return "invalid-pdu";
        case BLE_ATT_ERR_INSUFFICIENT_AUTHEN:
            return "insufficient-authen";
        case BLE_ATT_ERR_REQ_NOT_SUPPORTED:
            return "req-not-supported";
        case BLE_ATT_ERR_INVALID_OFFSET:
            return "invalid-offset";
        case BLE_ATT_ERR_INSUFFICIENT_AUTHOR:
            return "insufficient-author";
        case BLE_ATT_ERR_PREPARE_QUEUE_FULL:
            return "prepare-queue-full";
        case BLE_ATT_ERR_ATTR_NOT_FOUND:
            return "attr-not-found";
        case BLE_ATT_ERR_ATTR_NOT_LONG:
            return "attr-not-long";
        case BLE_ATT_ERR_INSUFFICIENT_KEY_SZ:
            return "insufficient-key-size";
        case BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN:
            return "invalid-attr-len";
        case BLE_ATT_ERR_UNLIKELY:
            return "unlikely";
        case BLE_ATT_ERR_INSUFFICIENT_ENC:
            return "insufficient-enc";
        case BLE_ATT_ERR_UNSUPPORTED_GROUP:
            return "unsupported-group";
        case BLE_ATT_ERR_INSUFFICIENT_RES:
            return "insufficient-res";
        default:
            return "other";
    }
}

static const char *uuid_str(const ble_uuid_t *uuid, char *buffer) {
    return ble_uuid_to_str(uuid, buffer);
}

static bool switch_active(void) {
    return gpio_get_level(SWITCH_UP_GPIO) == 0;
}

static uint32_t elapsed_ms_since(int64_t start_us) {
    int64_t delta_us = esp_timer_get_time() - start_us;
    if (delta_us < 0) {
        delta_us = 0;
    }
    return (uint32_t)(delta_us / 1000ULL);
}

static boot_reason_t detect_boot_reason(void) {
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

    if (cause == ESP_SLEEP_WAKEUP_GPIO) {
        uint64_t status = esp_sleep_get_gpio_wakeup_status();
        if (status & BIT64(SWITCH_UP_GPIO)) {
            return BOOT_REASON_GPIO;
        }
    }

    if (cause == ESP_SLEEP_WAKEUP_UNDEFINED) {
        return BOOT_REASON_COLD;
    }

    return BOOT_REASON_OTHER;
}

static void build_controller_name(void) {
    uint64_t mac = 0;

    esp_efuse_mac_get_default((uint8_t *)&mac);
    snprintf(s_controller_name, sizeof(s_controller_name), "fuji-%05" PRIx64,
             mac & 0xfffffULL);
}

static void log_switch_state(const char *label) {
    ESP_LOGI(TAG,
             "%s wake=%s reset=%s sw(up=%d down=%d)",
             label,
             wakeup_cause_name(esp_sleep_get_wakeup_cause()),
             reset_reason_name(esp_reset_reason()),
             gpio_get_level(SWITCH_UP_GPIO),
             gpio_get_level(SWITCH_DOWN_GPIO));
}

static void init_nvs(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

static bool load_saved_pair(saved_pair_t *pair) {
    nvs_handle_t nvs;
    size_t size = sizeof(*pair);
    esp_err_t err;

    memset(pair, 0, sizeof(*pair));
    err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs);
    if (err != ESP_OK) {
        return false;
    }

    err = nvs_get_blob(nvs, NVS_KEY_CAMERA, pair, &size);
    nvs_close(nvs);

    return err == ESP_OK && size == sizeof(*pair) && pair->valid == 1;
}

static void save_saved_pair(const saved_pair_t *pair) {
    nvs_handle_t nvs;

    ESP_ERROR_CHECK(nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs));
    ESP_ERROR_CHECK(nvs_set_blob(nvs, NVS_KEY_CAMERA, pair, sizeof(*pair)));
    ESP_ERROR_CHECK(nvs_commit(nvs));
    nvs_close(nvs);
}

static bool handle_cache_matches_pair(const saved_pair_t *pair, const fuji_handle_cache_t *cache) {
    return cache->magic == HANDLE_CACHE_MAGIC &&
           cache->valid == 1 &&
           pair->valid == 1 &&
           cache->addr_type == pair->addr_type &&
           memcmp(cache->addr, pair->addr, sizeof(cache->addr)) == 0 &&
           memcmp(cache->token, pair->token, sizeof(cache->token)) == 0;
}

static void clear_handle_cache_nvs(void) {
    nvs_handle_t nvs;

    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_erase_key(nvs, NVS_KEY_HANDLES);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}

static void clear_handle_cache(void) {
    memset(&s_handle_cache, 0, sizeof(s_handle_cache));
    clear_handle_cache_nvs();
}

static void load_handle_cache(const saved_pair_t *pair) {
    nvs_handle_t nvs;
    size_t size = sizeof(s_handle_cache);
    esp_err_t err;

    memset(&s_handle_cache, 0, sizeof(s_handle_cache));
    if (!pair->valid) {
        return;
    }

    err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs);
    if (err != ESP_OK) {
        return;
    }

    err = nvs_get_blob(nvs, NVS_KEY_HANDLES, &s_handle_cache, &size);
    nvs_close(nvs);

    if (err != ESP_OK || size != sizeof(s_handle_cache) ||
        !handle_cache_matches_pair(pair, &s_handle_cache)) {
        memset(&s_handle_cache, 0, sizeof(s_handle_cache));
        return;
    }

    ESP_LOGI(TAG, "Loaded cached Fuji handles for %s", pair->name);
}

static void save_handle_cache(const saved_pair_t *pair) {
    nvs_handle_t nvs;

    if (!handle_cache_matches_pair(pair, &s_handle_cache)) {
        return;
    }

    ESP_ERROR_CHECK(nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs));
    ESP_ERROR_CHECK(nvs_set_blob(nvs, NVS_KEY_HANDLES, &s_handle_cache, sizeof(s_handle_cache)));
    ESP_ERROR_CHECK(nvs_commit(nvs));
    nvs_close(nvs);
}

static void clear_saved_pair(saved_pair_t *pair) {
    nvs_handle_t nvs;

    if (pair->valid) {
        ble_addr_t addr = {
            .type = pair->addr_type,
        };
        memcpy(addr.val, pair->addr, sizeof(addr.val));
        ble_store_util_delete_peer(&addr);
    }

    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_erase_key(nvs, NVS_KEY_CAMERA);
        nvs_commit(nvs);
        nvs_close(nvs);
    }

    memset(pair, 0, sizeof(*pair));
    clear_handle_cache();
}

static void prepare_idle_sleep(void) {
    init_switch_gpio();

    // Hold the pulldown through deep sleep so shorting GPIO1 to GPIO3 still
    // drags GPIO1 low while asleep.
    ESP_ERROR_CHECK(gpio_hold_en(SWITCH_DOWN_GPIO));
    gpio_deep_sleep_hold_en();

    ESP_ERROR_CHECK(esp_deep_sleep_enable_gpio_wakeup(
        BIT64(SWITCH_UP_GPIO), ESP_GPIO_WAKEUP_GPIO_LOW));
}

static void sleep_until_gpio(void) {
    s_rtc_action = ACTION_NONE;
    led_set(false);
    prepare_idle_sleep();
    esp_deep_sleep_start();
}

static bool pairing_led_state(int64_t elapsed_us) {
    return ((elapsed_us / 1000ULL) % 700ULL) < 120ULL;
}

static bool delayed_hold_led_state(int64_t elapsed_us) {
    uint64_t phase_ms = (elapsed_us / 1000ULL) % 700ULL;
    return phase_ms < 100ULL || (phase_ms >= 220ULL && phase_ms < 320ULL);
}

static void show_boot_signal(boot_reason_t reason) {
    if (reason == BOOT_REASON_COLD || reason == BOOT_REASON_OTHER) {
        led_pulse_count(3, BOOT_SIGNAL_PULSE_MS, BOOT_SIGNAL_GAP_MS);
    }
}

static request_t classify_paired_gpio_request(void) {
    int64_t start_us = esp_timer_get_time();

    while (switch_active()) {
        int64_t held_us = esp_timer_get_time() - start_us;

        if (held_us >= LONG_HOLD_CLEAR_US) {
            led_pulse_count(6, 60, 60);
            return REQUEST_CLEAR_PAIR;
        }

        if (held_us >= DELAY_SELECT_HOLD_US) {
            led_set(delayed_hold_led_state(held_us));
        } else {
            led_set(true);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }

    led_set(false);
    return (esp_timer_get_time() - start_us) >= DELAY_SELECT_HOLD_US
               ? REQUEST_TRIGGER_DELAY
               : REQUEST_TRIGGER_NOW;
}

static request_t resolve_request(boot_reason_t boot_reason,
                                 const saved_pair_t *pair,
                                 bool startup_switch_pressed) {
    if (startup_switch_pressed) {
        if (!pair->valid) {
            return REQUEST_PAIR;
        }
        if (switch_active()) {
            return classify_paired_gpio_request();
        }
        return REQUEST_TRIGGER_NOW;
    }

    switch (boot_reason) {
        case BOOT_REASON_GPIO:
            if (!pair->valid) {
                return REQUEST_PAIR;
            }
            if (!switch_active()) {
                return REQUEST_TRIGGER_NOW;
            }
            return classify_paired_gpio_request();

        case BOOT_REASON_COLD:
        case BOOT_REASON_OTHER:
        default:
            s_rtc_action = ACTION_NONE;
            return REQUEST_NONE;
    }
}

static void wait_for_delayed_trigger(int64_t start_us) {
    int64_t deadline_us = start_us + DELAY_TRIGGER_US;

    ESP_LOGI(TAG, "Delayed capture selected: waiting %u ms before capture",
             (unsigned)(DELAY_TRIGGER_US / 1000ULL));

    while (true) {
        int64_t now_us = esp_timer_get_time();

        if (now_us >= deadline_us) {
            break;
        }

        led_set(delayed_hold_led_state(now_us - start_us));
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    led_set(false);
    ESP_LOGI(TAG, "Delayed capture wait complete after %u ms",
             elapsed_ms_since(start_us));
}

static bool adv_has_uuid128(const struct ble_hs_adv_fields *fields, const ble_uuid_t *uuid) {
    for (int i = 0; i < fields->num_uuids128; ++i) {
        if (ble_uuid_cmp(&fields->uuids128[i].u, uuid) == 0) {
            return true;
        }
    }
    return false;
}

static bool match_fuji_basic_adv(const struct ble_gap_disc_desc *disc, scan_result_t *result) {
    struct ble_hs_adv_fields fields;
    uint16_t company_id;

    if (disc->event_type != BLE_HCI_ADV_RPT_EVTYPE_ADV_IND &&
        disc->event_type != BLE_HCI_ADV_RPT_EVTYPE_DIR_IND) {
        return false;
    }

    if (ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data) != 0) {
        return false;
    }

    if (fields.mfg_data_len != 7) {
        return false;
    }

    company_id = fields.mfg_data[0] | (((uint16_t)fields.mfg_data[1]) << 8);
    if (company_id != 0x04d8 || fields.mfg_data[2] != 0x02) {
        return false;
    }

    if (!adv_has_uuid128(&fields, &UUID_FUJI_CR_SVC.u) &&
        !adv_has_uuid128(&fields, &UUID_FUJI_XAPP_SVC.u)) {
        return false;
    }

    memset(result, 0, sizeof(*result));
    result->found = true;
    result->addr = disc->addr;
    memcpy(result->token, &fields.mfg_data[3], sizeof(result->token));

    if (fields.name != NULL && fields.name_len > 0) {
        size_t copy = fields.name_len;
        if (copy >= sizeof(result->name)) {
            copy = sizeof(result->name) - 1;
        }
        memcpy(result->name, fields.name, copy);
        result->name[copy] = '\0';
    } else {
        format_addr(&disc->addr, result->name, sizeof(result->name));
    }

    return true;
}

static int gap_event(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
        case BLE_GAP_EVENT_DISC:
            if (match_fuji_basic_adv(&event->disc, &s_scan_result)) {
                char addr[24];
                format_addr(&s_scan_result.addr, addr, sizeof(addr));
                ESP_LOGI(TAG, "Matched Fujifilm basic advertisement: %s (%s)",
                         s_scan_result.name, addr);
                xEventGroupSetBits(s_events, EVT_SCAN_MATCH);
                ble_gap_disc_cancel();
            }
            return 0;

        case BLE_GAP_EVENT_DISC_COMPLETE:
            xEventGroupSetBits(s_events, EVT_SCAN_DONE);
            return 0;

        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                s_conn_handle = event->connect.conn_handle;
                xEventGroupSetBits(s_events, EVT_CONNECT_OK);
            } else {
                ESP_LOGW(TAG, "Connection failed, status=%d", event->connect.status);
                xEventGroupSetBits(s_events, EVT_CONNECT_FAIL);
            }
            return 0;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "Disconnected, reason=%d", event->disconnect.reason);
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            s_fuji_session_ready = false;
            s_shutter_handle = 0;
            s_shutter_properties = 0;
            xEventGroupSetBits(s_events, EVT_DISCONNECTED);
            return 0;

        case BLE_GAP_EVENT_NOTIFY_RX:
            ESP_LOGI(TAG, "Notify rx: conn=%u attr=%u len=%u",
                     event->notify_rx.conn_handle,
                     event->notify_rx.attr_handle,
                     OS_MBUF_PKTLEN(event->notify_rx.om));
            return 0;

        case BLE_GAP_EVENT_REPEAT_PAIRING:
        {
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
                ble_store_util_delete_peer(&desc.peer_id_addr);
            }
            return BLE_GAP_REPEAT_PAIRING_RETRY;
        }

        default:
            return 0;
    }
}

static int gatt_disc_svc_cb(uint16_t conn_handle,
                            const struct ble_gatt_error *error,
                            const struct ble_gatt_svc *service,
                            void *arg) {
    if (error->status == 0 && service != NULL) {
        s_svc_result.found = true;
        s_svc_result.start_handle = service->start_handle;
        s_svc_result.end_handle = service->end_handle;
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        xEventGroupSetBits(s_events, EVT_GATT_DONE);
    } else {
        ESP_LOGW(TAG, "Service discovery failed, status=%d", error->status);
        xEventGroupSetBits(s_events, EVT_GATT_FAIL);
    }
    return 0;
}

static int gatt_disc_chr_cb(uint16_t conn_handle,
                            const struct ble_gatt_error *error,
                            const struct ble_gatt_chr *chr,
                            void *arg) {
    if (error->status == 0 && chr != NULL) {
        char uuid[BLE_UUID_STR_LEN];

        ESP_LOGI(TAG, "Characteristic uuid=%s def=%u val=%u props=0x%02x",
                 uuid_str(&chr->uuid.u, uuid), chr->def_handle, chr->val_handle, chr->properties);
        if (s_chr_list.count < (sizeof(s_chr_list.items) / sizeof(s_chr_list.items[0]))) {
            chr_info_t *slot = &s_chr_list.items[s_chr_list.count++];
            memset(slot, 0, sizeof(*slot));
            slot->uuid = chr->uuid;
            slot->def_handle = chr->def_handle;
            slot->val_handle = chr->val_handle;
            slot->properties = chr->properties;
        }
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        xEventGroupSetBits(s_events, EVT_GATT_DONE);
    } else {
        ESP_LOGW(TAG, "Characteristic discovery failed, status=%d", error->status);
        xEventGroupSetBits(s_events, EVT_GATT_FAIL);
    }
    return 0;
}

static int gatt_write_cb(uint16_t conn_handle,
                         const struct ble_gatt_error *error,
                         struct ble_gatt_attr *attr,
                         void *arg) {
    if (error->status == 0) {
        xEventGroupSetBits(s_events, EVT_GATT_DONE);
    } else {
        ESP_LOGW(TAG, "Write failed, status=%d (%s) handle=%u", error->status,
                 att_error_name(error->status),
                 attr != NULL ? attr->handle : 0);
        xEventGroupSetBits(s_events, EVT_GATT_FAIL);
    }
    return 0;
}

static bool wait_for_gatt_result(uint32_t timeout_ms) {
    EventBits_t bits = xEventGroupWaitBits(
        s_events, EVT_GATT_DONE | EVT_GATT_FAIL, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms));
    return (bits & EVT_GATT_DONE) != 0;
}

static bool discover_service(uint16_t conn_handle, const ble_uuid_t *uuid, svc_result_t *out) {
    memset(&s_svc_result, 0, sizeof(s_svc_result));
    xEventGroupClearBits(s_events, EVT_GATT_DONE | EVT_GATT_FAIL);

    if (ble_gattc_disc_svc_by_uuid(conn_handle, uuid, gatt_disc_svc_cb, NULL) != 0) {
        return false;
    }

    if (!wait_for_gatt_result(5000)) {
        return false;
    }

    if (!s_svc_result.found) {
        return false;
    }

    *out = s_svc_result;
    return true;
}

static bool discover_chars(uint16_t conn_handle, uint16_t start, uint16_t end, chr_list_t *out) {
    memset(&s_chr_list, 0, sizeof(s_chr_list));
    xEventGroupClearBits(s_events, EVT_GATT_DONE | EVT_GATT_FAIL);

    if (ble_gattc_disc_all_chrs(conn_handle, start, end, gatt_disc_chr_cb, NULL) != 0) {
        return false;
    }

    if (!wait_for_gatt_result(5000)) {
        return false;
    }

    *out = s_chr_list;
    return out->count > 0;
}

static bool write_flat_sync(uint16_t conn_handle, uint16_t handle, const void *data, uint16_t len) {
    xEventGroupClearBits(s_events, EVT_GATT_DONE | EVT_GATT_FAIL);

    if (ble_gattc_write_flat(conn_handle, handle, data, len, gatt_write_cb, NULL) != 0) {
        return false;
    }

    return wait_for_gatt_result(5000);
}

static bool write_chr_sync(uint16_t conn_handle,
                           uint16_t handle,
                           uint8_t properties,
                           const void *data,
                           uint16_t len) {
    ESP_LOGI(TAG, "Write handle=%u props=0x%02x len=%u", handle, properties, len);

    if ((properties & BLE_GATT_CHR_PROP_WRITE) != 0) {
        return write_flat_sync(conn_handle, handle, data, len);
    }

    if ((properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) != 0) {
        int rc = ble_gattc_write_no_rsp_flat(conn_handle, handle, data, len);
        if (rc != 0) {
            ESP_LOGW(TAG, "Write-no-rsp failed rc=%d handle=%u", rc, handle);
            return false;
        }
        return true;
    }

    ESP_LOGW(TAG, "Characteristic handle=%u not writable props=0x%02x", handle, properties);
    return false;
}

static const chr_info_t *find_chr(const chr_list_t *list, const ble_uuid_t *uuid) {
    for (size_t i = 0; i < list->count; ++i) {
        if (ble_uuid_cmp(&list->items[i].uuid.u, uuid) == 0) {
            return &list->items[i];
        }
    }
    return NULL;
}

static bool subscribe_value_handle(uint16_t conn_handle, uint16_t value_handle, bool indication);

static bool subscribe_chr(uint16_t conn_handle,
                          const chr_info_t *chr,
                          bool indication) {
    return subscribe_value_handle(conn_handle, chr->val_handle, indication);
}

static bool subscribe_value_handle(uint16_t conn_handle, uint16_t value_handle, bool indication) {
    uint16_t cccd_handle = value_handle + 1;
    uint8_t value[2] = {indication ? 0x02 : 0x01, 0x00};

    ESP_LOGI(TAG, "Subscribe value handle=%u cccd=%u mode=%s",
             value_handle, cccd_handle, indication ? "indication" : "notification");
    return write_flat_sync(conn_handle, cccd_handle, value, sizeof(value));
}

static bool subscribe_required_chr(uint16_t conn_handle,
                                   const chr_list_t *list,
                                   const ble_uuid_t *uuid,
                                   bool indication) {
    const chr_info_t *chr = find_chr(list, uuid);
    char uuid_text[BLE_UUID_STR_LEN];

    if (chr == NULL) {
        ESP_LOGW(TAG, "Required config characteristic missing uuid=%s",
                 uuid_str(uuid, uuid_text));
        return false;
    }

    if (!subscribe_chr(conn_handle, chr, indication)) {
        ESP_LOGW(TAG, "Required config subscription failed uuid=%s handle=%u",
                 uuid_str(uuid, uuid_text), chr->val_handle);
        return false;
    }

    return true;
}

static bool connect_sync(const ble_addr_t *addr) {
    char addr_str[24];
    struct ble_gap_conn_params params = {
        .scan_itvl = 0x0010,
        .scan_window = 0x0010,
        .itvl_min = FUJI_CONN_ITVL_MIN,
        .itvl_max = FUJI_CONN_ITVL_MAX,
        .latency = FUJI_CONN_LATENCY,
        .supervision_timeout = FUJI_CONN_TIMEOUT,
        .min_ce_len = BLE_GAP_INITIAL_CONN_MIN_CE_LEN,
        .max_ce_len = BLE_GAP_INITIAL_CONN_MAX_CE_LEN,
    };

    format_addr(addr, addr_str, sizeof(addr_str));
    ESP_LOGI(TAG, "Connecting to %s", addr_str);

    xEventGroupClearBits(s_events, EVT_CONNECT_OK | EVT_CONNECT_FAIL | EVT_DISCONNECTED);
    if (ble_gap_connect(s_own_addr_type, addr, CONNECT_TIMEOUT_MS, &params, gap_event, NULL) != 0) {
        return false;
    }

    EventBits_t bits = xEventGroupWaitBits(
        s_events, EVT_CONNECT_OK | EVT_CONNECT_FAIL, pdTRUE, pdFALSE, pdMS_TO_TICKS(20000));

    return (bits & EVT_CONNECT_OK) != 0;
}

static void disconnect_if_needed(void) {
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return;
    }

    xEventGroupClearBits(s_events, EVT_DISCONNECTED);
    ble_gap_terminate(s_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    xEventGroupWaitBits(s_events, EVT_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(3000));
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
}

static bool pair_scan(uint32_t timeout_ms, scan_result_t *result) {
    struct ble_gap_disc_params params = {
        .itvl = 0x0010,
        .window = 0x0010,
        .filter_duplicates = 1,
        .passive = 0,
        .limited = 0,
        .filter_policy = 0,
    };
    int64_t start_us = esp_timer_get_time();

    memset(&s_scan_result, 0, sizeof(s_scan_result));
    xEventGroupClearBits(s_events, EVT_SCAN_MATCH | EVT_SCAN_DONE);

    if (ble_gap_disc(s_own_addr_type, timeout_ms, &params, gap_event, NULL) != 0) {
        return false;
    }

    while (true) {
        int64_t elapsed_us = esp_timer_get_time() - start_us;
        EventBits_t bits = xEventGroupWaitBits(
            s_events, EVT_SCAN_MATCH | EVT_SCAN_DONE, pdFALSE, pdFALSE, pdMS_TO_TICKS(200));

        led_set(pairing_led_state(elapsed_us));

        if (bits & EVT_SCAN_MATCH) {
            xEventGroupWaitBits(
                s_events, EVT_SCAN_DONE, pdTRUE, pdFALSE, pdMS_TO_TICKS(2000));
            led_set(false);
            ESP_LOGI(TAG, "Pair scan matched after %u ms", elapsed_ms_since(start_us));
            *result = s_scan_result;
            return true;
        }

        if (bits & EVT_SCAN_DONE) {
            led_set(false);
            return false;
        }

        if (elapsed_us >= ((int64_t)timeout_ms * 1000LL)) {
            ble_gap_disc_cancel();
        }
    }
}

static bool fuji_prepare_cached_connection(const saved_pair_t *pair) {
    int64_t start_us = esp_timer_get_time();

    if (!handle_cache_matches_pair(pair, &s_handle_cache)) {
        return false;
    }

    if (!connect_sync(&(ble_addr_t){
            .type = pair->addr_type,
            .val = {pair->addr[0], pair->addr[1], pair->addr[2],
                    pair->addr[3], pair->addr[4], pair->addr[5]},
        })) {
        return false;
    }

    ESP_LOGI(TAG, "Connected after %u ms", elapsed_ms_since(start_us));

    vTaskDelay(pdMS_TO_TICKS(CONNECT_SETTLE_MS));

    ESP_LOGI(TAG, "Preparing Fuji connection from cached handles");

    if (!write_chr_sync(s_conn_handle, s_handle_cache.pair_handle, s_handle_cache.pair_properties,
                        pair->token, sizeof(pair->token))) {
        return false;
    }
    if (!write_chr_sync(s_conn_handle, s_handle_cache.iden_handle, s_handle_cache.iden_properties,
                        s_controller_name, strlen(s_controller_name))) {
        return false;
    }

    ESP_LOGI(TAG, "Pair/identify complete after %u ms", elapsed_ms_since(start_us));

    if (!subscribe_value_handle(s_conn_handle, s_handle_cache.ind1_handle, true) ||
        !subscribe_value_handle(s_conn_handle, s_handle_cache.ind2_handle, true) ||
        !subscribe_value_handle(s_conn_handle, s_handle_cache.not1_handle, false) ||
        !subscribe_value_handle(s_conn_handle, s_handle_cache.geotag_update_handle, false) ||
        !subscribe_value_handle(s_conn_handle, s_handle_cache.ind3_handle, true)) {
        return false;
    }

    ESP_LOGI(TAG, "Config subscriptions complete after %u ms", elapsed_ms_since(start_us));

    s_shutter_handle = s_handle_cache.shutter_handle;
    s_shutter_properties = s_handle_cache.shutter_properties;
    s_fuji_session_ready = true;
    ESP_LOGI(TAG, "Shutter handle=%u props=0x%02x", s_shutter_handle, s_shutter_properties);
    ESP_LOGI(TAG, "Shutter ready after %u ms", elapsed_ms_since(start_us));
    return true;
}

static bool fuji_prepare_connection(const saved_pair_t *pair) {
    int64_t start_us = esp_timer_get_time();
    svc_result_t pair_svc;
    svc_result_t conf_svc;
    svc_result_t shutter_svc;
    chr_list_t pair_chrs;
    chr_list_t conf_chrs;
    chr_list_t shutter_chrs;
    const chr_info_t *pair_chr;
    const chr_info_t *iden_chr;
    const chr_info_t *ind1_chr;
    const chr_info_t *ind2_chr;
    const chr_info_t *not1_chr;
    const chr_info_t *geotag_update_chr;
    const chr_info_t *ind3_chr;
    const chr_info_t *shutter_chr;

    if (!connect_sync(&(ble_addr_t){
            .type = pair->addr_type,
            .val = {pair->addr[0], pair->addr[1], pair->addr[2],
                    pair->addr[3], pair->addr[4], pair->addr[5]},
        })) {
        return false;
    }

    ESP_LOGI(TAG, "Connected after %u ms", elapsed_ms_since(start_us));

    vTaskDelay(pdMS_TO_TICKS(CONNECT_SETTLE_MS));

    ESP_LOGI(TAG, "Preparing Fuji connection");
    ESP_LOGI(TAG, "Running Fuji pairing handshake");

    if (!discover_service(s_conn_handle, &UUID_FUJI_PAIR_SVC.u, &pair_svc)) {
        return false;
    }
    if (!discover_chars(s_conn_handle, pair_svc.start_handle, pair_svc.end_handle, &pair_chrs)) {
        return false;
    }

    pair_chr = find_chr(&pair_chrs, &UUID_FUJI_PAIR_CHR.u);
    iden_chr = find_chr(&pair_chrs, &UUID_FUJI_IDEN_CHR.u);
    if (pair_chr == NULL || iden_chr == NULL) {
        return false;
    }

    ESP_LOGI(TAG, "Pair chr handle=%u props=0x%02x", pair_chr->val_handle, pair_chr->properties);
    ESP_LOGI(TAG, "Iden chr handle=%u props=0x%02x", iden_chr->val_handle, iden_chr->properties);

    if (!write_chr_sync(s_conn_handle, pair_chr->val_handle, pair_chr->properties,
                        pair->token, sizeof(pair->token))) {
        return false;
    }
    if (!write_chr_sync(s_conn_handle, iden_chr->val_handle, iden_chr->properties,
                        s_controller_name, strlen(s_controller_name))) {
        return false;
    }

    ESP_LOGI(TAG, "Pair/identify complete after %u ms", elapsed_ms_since(start_us));

    if (!discover_service(s_conn_handle, &UUID_FUJI_CONF_SVC.u, &conf_svc) ||
        !discover_chars(s_conn_handle, conf_svc.start_handle, conf_svc.end_handle, &conf_chrs)) {
        ESP_LOGW(TAG, "Fuji config service unavailable");
        return false;
    }

    ind1_chr = find_chr(&conf_chrs, &UUID_FUJI_IND1_CHR.u);
    ind2_chr = find_chr(&conf_chrs, &UUID_FUJI_IND2_CHR.u);
    not1_chr = find_chr(&conf_chrs, &UUID_FUJI_NOT1_CHR.u);
    geotag_update_chr = find_chr(&conf_chrs, &UUID_FUJI_GEOTAG_UPDATE_CHR.u);
    ind3_chr = find_chr(&conf_chrs, &UUID_FUJI_IND3_CHR.u);

    if (!subscribe_required_chr(s_conn_handle, &conf_chrs, &UUID_FUJI_IND1_CHR.u, true) ||
        !subscribe_required_chr(s_conn_handle, &conf_chrs, &UUID_FUJI_IND2_CHR.u, true) ||
        !subscribe_required_chr(s_conn_handle, &conf_chrs, &UUID_FUJI_NOT1_CHR.u, false) ||
        !subscribe_required_chr(s_conn_handle, &conf_chrs, &UUID_FUJI_GEOTAG_UPDATE_CHR.u, false) ||
        !subscribe_required_chr(s_conn_handle, &conf_chrs, &UUID_FUJI_IND3_CHR.u, true)) {
        return false;
    }

    ESP_LOGI(TAG, "Config subscriptions complete after %u ms", elapsed_ms_since(start_us));

    if (!discover_service(s_conn_handle, &UUID_FUJI_SHUTTER_SVC.u, &shutter_svc)) {
        return false;
    }
    if (!discover_chars(s_conn_handle, shutter_svc.start_handle, shutter_svc.end_handle,
                        &shutter_chrs)) {
        return false;
    }

    shutter_chr = find_chr(&shutter_chrs, &UUID_FUJI_SHUTTER_CHR.u);
    if (shutter_chr == NULL) {
        return false;
    }

    s_shutter_handle = shutter_chr->val_handle;
    s_shutter_properties = shutter_chr->properties;

    memset(&s_handle_cache, 0, sizeof(s_handle_cache));
    s_handle_cache.magic = HANDLE_CACHE_MAGIC;
    s_handle_cache.valid = 1;
    s_handle_cache.addr_type = pair->addr_type;
    memcpy(s_handle_cache.token, pair->token, sizeof(s_handle_cache.token));
    memcpy(s_handle_cache.addr, pair->addr, sizeof(s_handle_cache.addr));
    s_handle_cache.pair_handle = pair_chr->val_handle;
    s_handle_cache.pair_properties = pair_chr->properties;
    s_handle_cache.iden_handle = iden_chr->val_handle;
    s_handle_cache.iden_properties = iden_chr->properties;
    s_handle_cache.ind1_handle = ind1_chr->val_handle;
    s_handle_cache.ind2_handle = ind2_chr->val_handle;
    s_handle_cache.not1_handle = not1_chr->val_handle;
    s_handle_cache.geotag_update_handle = geotag_update_chr->val_handle;
    s_handle_cache.ind3_handle = ind3_chr->val_handle;
    s_handle_cache.shutter_handle = s_shutter_handle;
    s_handle_cache.shutter_properties = s_shutter_properties;
    save_handle_cache(pair);
    s_fuji_session_ready = true;

    ESP_LOGI(TAG, "Shutter handle=%u props=0x%02x", s_shutter_handle, s_shutter_properties);
    ESP_LOGI(TAG, "Shutter ready after %u ms", elapsed_ms_since(start_us));
    return true;
}

static bool fuji_fire_shutter(int64_t start_us) {
    bool ok;

    if (!s_fuji_session_ready || s_conn_handle == BLE_HS_CONN_HANDLE_NONE ||
        s_shutter_handle == 0) {
        return false;
    }

    ok = write_chr_sync(s_conn_handle, s_shutter_handle, s_shutter_properties,
                        FUJI_SHUTTER_CMD, sizeof(FUJI_SHUTTER_CMD)) &&
         write_chr_sync(s_conn_handle, s_shutter_handle, s_shutter_properties,
                        FUJI_SHUTTER_FOCUS, sizeof(FUJI_SHUTTER_FOCUS));
    if (ok) {
        ESP_LOGI(TAG, "Focus press sent after %u ms", elapsed_ms_since(start_us));
        vTaskDelay(pdMS_TO_TICKS(FOCUS_SETTLE_MS));
        ok = write_chr_sync(s_conn_handle, s_shutter_handle, s_shutter_properties,
                            FUJI_SHUTTER_CMD, sizeof(FUJI_SHUTTER_CMD)) &&
             write_chr_sync(s_conn_handle, s_shutter_handle, s_shutter_properties,
                            FUJI_SHUTTER_PRESS, sizeof(FUJI_SHUTTER_PRESS));
    }
    if (ok) {
        ESP_LOGI(TAG, "Shutter press sent after %u ms", elapsed_ms_since(start_us));
        vTaskDelay(pdMS_TO_TICKS(SHUTTER_PRESS_MS));
        ok = write_chr_sync(s_conn_handle, s_shutter_handle, s_shutter_properties,
                            FUJI_SHUTTER_CMD, sizeof(FUJI_SHUTTER_CMD)) &&
             write_chr_sync(s_conn_handle, s_shutter_handle, s_shutter_properties,
                            FUJI_SHUTTER_RELEASE, sizeof(FUJI_SHUTTER_RELEASE));
        if (ok) {
            ESP_LOGI(TAG, "Shutter release sent after %u ms", elapsed_ms_since(start_us));
        }
    }

    return ok;
}

static bool fuji_trigger(saved_pair_t *pair, bool keep_connected) {
    int64_t start_us = esp_timer_get_time();
    bool ok;

    ESP_LOGI(TAG, "Starting capture");

    if (!s_fuji_session_ready || s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        s_shutter_handle = 0;
        s_shutter_properties = 0;
        ok = fuji_prepare_cached_connection(pair);
        if (!ok) {
            disconnect_if_needed();
            ESP_LOGW(TAG, "Cached Fuji handles unavailable or failed, rediscovering");
            ok = fuji_prepare_connection(pair);
        }
        if (!ok) {
            disconnect_if_needed();
            ESP_LOGI(TAG, "Capture attempt finished after %u ms result=0",
                     elapsed_ms_since(start_us));
            return false;
        }
    } else {
        ESP_LOGI(TAG, "Reusing active Fuji session");
    }

    ok = fuji_fire_shutter(start_us);
    if (!keep_connected || !ok) {
        disconnect_if_needed();
    }

    ESP_LOGI(TAG, "Capture attempt finished after %u ms result=%d",
             elapsed_ms_since(start_us), ok);
    return ok;
}

static bool fuji_pair_camera(saved_pair_t *pair) {
    int64_t start_us = esp_timer_get_time();
    scan_result_t result;
    saved_pair_t candidate;
    char addr[24];

    ESP_LOGI(TAG, "Entering pairing mode");
    if (!pair_scan(PAIRING_TIMEOUT_MS, &result)) {
        ESP_LOGW(TAG, "Pairing scan timed out");
        return false;
    }

    memset(&candidate, 0, sizeof(candidate));
    candidate.valid = 1;
    candidate.addr_type = result.addr.type;
    memcpy(candidate.addr, result.addr.val, sizeof(candidate.addr));
    memcpy(candidate.token, result.token, sizeof(candidate.token));
    strncpy(candidate.name, result.name, sizeof(candidate.name) - 1);
    candidate.name[sizeof(candidate.name) - 1] = '\0';

    format_addr(&result.addr, addr, sizeof(addr));
    ESP_LOGI(TAG, "Pairing with %s (%s)", candidate.name, addr);

    if (!fuji_prepare_connection(&candidate)) {
        disconnect_if_needed();
        return false;
    }

    disconnect_if_needed();
    *pair = candidate;
    save_saved_pair(pair);
    ESP_LOGI(TAG, "Saved pairing for %s", pair->name);
    ESP_LOGI(TAG, "Pairing flow finished after %u ms", elapsed_ms_since(start_us));
    return true;
}

static void ble_on_reset(int reason) {
    ESP_LOGW(TAG, "NimBLE reset, reason=%d", reason);
}

static void ble_on_sync(void) {
    int rc;

    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto failed: %d", rc);
        return;
    }

    rc = ble_svc_gap_device_name_set(s_controller_name);
    if (rc != 0) {
        ESP_LOGW(TAG, "Failed to set GAP device name: %d", rc);
    }

    xEventGroupSetBits(s_events, EVT_HOST_SYNC);
}

static void init_nimble(void) {
    ESP_ERROR_CHECK(nimble_port_init());

    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    ble_store_config_init();
    ble_svc_gap_init();
    ble_att_set_preferred_mtu(CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU);

    nimble_port_freertos_init(host_task);
}

static bool init_ble_runtime(void) {
    EventBits_t bits;

    s_events = xEventGroupCreate();
    if (s_events == NULL) {
        ESP_LOGE(TAG, "Failed to create event group");
        return false;
    }

    init_nimble();

    bits = xEventGroupWaitBits(s_events, EVT_HOST_SYNC, pdTRUE, pdFALSE, pdMS_TO_TICKS(5000));
    if ((bits & EVT_HOST_SYNC) == 0) {
        ESP_LOGE(TAG, "Timed out waiting for NimBLE host sync");
        return false;
    }

    return true;
}

static void run_debug_idle_loop(saved_pair_t *pair) {
    int64_t last_activity_us = esp_timer_get_time();

    ESP_LOGW(TAG, "Debug awake mode enabled: keeping session alive before idle sleep");

    while (true) {
        int64_t button_start_us;
        request_t request;
        bool ok;

        if (!switch_active()) {
            if ((esp_timer_get_time() - last_activity_us) >=
                ((int64_t)IDLE_SLEEP_TIMEOUT_MS * 1000LL)) {
                ESP_LOGI(TAG, "Idle timeout reached, entering deep sleep");
                disconnect_if_needed();
                sleep_until_gpio();
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        button_start_us = esp_timer_get_time();
        ESP_LOGI(TAG, "Button press detected");

        if (!pair->valid) {
            ESP_LOGI(TAG, "Button press with no saved pair: entering pairing mode");
            while (switch_active()) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            ok = fuji_pair_camera(pair);
            last_activity_us = esp_timer_get_time();
            ESP_LOGI(TAG, "Pairing result=%d saved_pair=%d total_button_to_result=%u ms",
                     ok, pair->valid, elapsed_ms_since(button_start_us));
            continue;
        }

        request = classify_paired_gpio_request();
        ESP_LOGI(TAG, "Debug button request=%s", request_name(request));

        if (request == REQUEST_CLEAR_PAIR) {
            disconnect_if_needed();
            clear_saved_pair(pair);
            ESP_LOGW(TAG, "Saved pairing cleared");
            continue;
        }

        if (request == REQUEST_TRIGGER_DELAY) {
            wait_for_delayed_trigger(button_start_us);
        }

        led_set(true);
        ok = fuji_trigger(pair, true);
        led_set(false);
        last_activity_us = esp_timer_get_time();

        if (!ok) {
            ESP_LOGW(TAG, "Trigger sequence failed");
        }

        ESP_LOGI(TAG, "Button to capture result took %u ms", elapsed_ms_since(button_start_us));

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void run_debug_idle_loop_with_startup_press(saved_pair_t *pair, bool startup_switch_pressed) {
    if (!startup_switch_pressed) {
        run_debug_idle_loop(pair);
        return;
    }

    ESP_LOGI(TAG, "Startup switch press latched before BLE init");

    if (!pair->valid) {
        bool ok;
        int64_t start_us = esp_timer_get_time();

        ESP_LOGI(TAG, "Startup press with no saved pair: entering pairing mode");
        ok = fuji_pair_camera(pair);
        ESP_LOGI(TAG, "Pairing result=%d saved_pair=%d total_button_to_result=%u ms",
                 ok, pair->valid, elapsed_ms_since(start_us));
        run_debug_idle_loop(pair);
        return;
    }

    if (switch_active()) {
        request_t request = classify_paired_gpio_request();
        bool ok;
        int64_t start_us = esp_timer_get_time();

        ESP_LOGI(TAG, "Startup button request=%s", request_name(request));
        if (request == REQUEST_CLEAR_PAIR) {
            disconnect_if_needed();
            clear_saved_pair(pair);
            ESP_LOGW(TAG, "Saved pairing cleared");
            run_debug_idle_loop(pair);
            return;
        }

        if (request == REQUEST_TRIGGER_DELAY) {
            wait_for_delayed_trigger(start_us);
        }

        led_set(true);
        ok = fuji_trigger(pair, true);
        led_set(false);

        if (!ok) {
            ESP_LOGW(TAG, "Trigger sequence failed");
        }

        ESP_LOGI(TAG, "Button to capture result took %u ms", elapsed_ms_since(start_us));
        run_debug_idle_loop(pair);
        return;
    }

    // If the wake press was released during boot, still honor it as a short press.
    {
        bool ok;
        int64_t start_us = esp_timer_get_time();

        ESP_LOGI(TAG, "Startup wake press released during boot, treating as trigger-now");
        led_set(true);
        ok = fuji_trigger(pair, true);
        led_set(false);

        if (!ok) {
            ESP_LOGW(TAG, "Trigger sequence failed");
        }

        ESP_LOGI(TAG, "Button to capture result took %u ms", elapsed_ms_since(start_us));
        run_debug_idle_loop(pair);
    }
}

void app_main(void) {
    saved_pair_t pair;
    boot_reason_t boot_reason;
    request_t request;
    bool ok;
    bool startup_switch_pressed;

    if (s_rtc_magic != 0x46554a49U) {
        s_rtc_magic = 0x46554a49U;
        s_rtc_action = ACTION_NONE;
    }

    init_switch_gpio();
    startup_switch_pressed = switch_active();
    init_nvs();
    init_led();
    build_controller_name();
    log_switch_state("boot");

    load_saved_pair(&pair);
    load_handle_cache(&pair);
    boot_reason = detect_boot_reason();
    show_boot_signal(boot_reason);
    request = resolve_request(boot_reason, &pair, startup_switch_pressed);

    ESP_LOGI(TAG, "Boot reason=%s startup_switch=%d saved_pair=%d request=%s",
             boot_reason_name(boot_reason), startup_switch_pressed,
             pair.valid, request_name(request));

    if (request == REQUEST_CLEAR_PAIR) {
        ESP_LOGW(TAG, "Clearing saved pairing on long hold");
        init_ble_runtime();
        clear_saved_pair(&pair);
        esp_restart();
    }

#if DEBUG_NO_SLEEP
    if (!init_ble_runtime()) {
        ESP_LOGE(TAG, "BLE runtime init failed in debug no-sleep mode");
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    run_debug_idle_loop_with_startup_press(&pair, startup_switch_pressed);
    return;
#endif

    if (request == REQUEST_NONE) {
        sleep_until_gpio();
    }

    if (!init_ble_runtime()) {
        sleep_until_gpio();
    }

    if (request == REQUEST_PAIR) {
        ESP_LOGI(TAG, "No saved pairing, entering pairing mode");
        ok = fuji_pair_camera(&pair);
        if (!ok) {
            sleep_until_gpio();
        }
        sleep_until_gpio();
    }

    if (request == REQUEST_TRIGGER_DELAY) {
        wait_for_delayed_trigger(esp_timer_get_time());
    }

    led_set(true);
    ok = fuji_trigger(&pair, false);
    led_set(false);

    if (!ok) {
        ESP_LOGW(TAG, "Trigger sequence failed");
    }

    sleep_until_gpio();
}
