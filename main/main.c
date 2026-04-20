#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "esp_log_buffer.h"
#include "esp_mac.h"
#include "esp_spp_api.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#define TAG "Antena SMX"
#define DEVICE_NAME TAG

// UART configuration
#define BLINK_GPIO GPIO_NUM_2
#define UART0_PORT UART_NUM_0
#define UART0_TX_PIN GPIO_NUM_1
#define UART0_RX_PIN GPIO_NUM_3
// Host /dev/ttyACM0 settings must match this UART0 baud rate.
#define UART0_BAUD_RATE 115200
#define UART2_PORT UART_NUM_2
#define UART2_TX_PIN GPIO_NUM_17
#define UART2_RX_PIN GPIO_NUM_16
#define UART2_SCAN_START_BAUD_RATE 9600
#define UART2_SCAN_DWELL_MS 350
#define UART_BUFFER_SIZE 2048
#define IO_CHUNK_SIZE UART_BUFFER_SIZE
#define UART_PORT_NONE ((uart_port_t)-1)
#define SPP_TX_QUEUE_SIZE 4096
#define SPP_TX_CHUNK_SIZE 512
#define SPP_RESET_COMMAND "#ESP_RESET#"
#define SPP_RESET_ACK "Resetting device...\r\n"
#define SPP_RESET_DELAY_MS 100

// Uncomment to enable ultra-light NMEA filtering.
#define ENABLE_NMEA_PROCESSING

#ifdef ENABLE_NMEA_PROCESSING
// NMEA protocol bitmask definitions
#define NMEA_NONE 0
#define NMEA_GGA (1 << 0)
#define NMEA_RMC (1 << 1)
#define NMEA_GLL (1 << 2)
#define NMEA_VTG (1 << 3)
#define NMEA_GSA (1 << 4)
#define NMEA_GSV (1 << 5)

#define NMEA_ESSENTIAL NMEA_RMC
#define NMEA_POSITION_ONLY (NMEA_GGA | NMEA_RMC)
#define NMEA_REDUNDANT (NMEA_GGA | NMEA_RMC | NMEA_GLL)
#define NMEA_POSITION_AND_SPEED (NMEA_GGA | NMEA_RMC | NMEA_GLL | NMEA_VTG)
#define NMEA_RECOMMENDED (NMEA_GGA | NMEA_RMC | NMEA_VTG | NMEA_GSA)
#define NMEA_ALL 0xFF

// Select the sentence types to forward.
#define ENABLED_NMEA_PROTOCOLS NMEA_POSITION_ONLY

#define NMEA_PREFIX_LEN 6
#define NMEA_TYPE_OFFSET 3
#define NMEA_MAX_SENTENCE_LEN 128
#endif

// Bluetooth globals
static volatile uint32_t current_spp_handle = 0;
static volatile bool is_spp_connected = false;
static volatile bool is_spp_congested = false;
static volatile bool is_spp_write_pending = false;
static volatile bool is_restart_pending = false;
static volatile bool next_led_state_on = true;
static volatile TickType_t restart_requested_at = 0;

static const uint8_t CUSTOM_MAC_PREFIX[3] = {0x53, 0x4D, 0x58};
static portMUX_TYPE spp_tx_lock = portMUX_INITIALIZER_UNLOCKED;
static size_t spp_tx_queue_head = 0;
static size_t spp_tx_queue_len = 0;
static int spp_tx_active_len = 0;
static uint8_t spp_tx_queue[SPP_TX_QUEUE_SIZE];
static uint8_t spp_tx_active_buffer[SPP_TX_CHUNK_SIZE];
static const int uart2_baud_scan_rates[] = {
    UART2_SCAN_START_BAUD_RATE,
    9600,
    19200,
    57600,
    115200,
    4800,
};

#ifdef ENABLE_NMEA_PROCESSING
typedef struct {
    bool in_sentence;
    bool keep_sentence;
    uint16_t sentence_len;
    uint8_t prefix_len;
    uint8_t sentence[NMEA_MAX_SENTENCE_LEN];
    uint8_t prefix[NMEA_PREFIX_LEN];
} nmea_stream_state_t;

typedef struct {
    bool baud_locked;
    size_t baud_index;
    TickType_t baud_started_at;
    int baud_rate;
} uart2_baud_scan_state_t;

static nmea_stream_state_t uart2_to_spp_state;
static nmea_stream_state_t uart2_baud_scan_probe_state;
static uart2_baud_scan_state_t uart2_baud_scan_state;
#endif

// -------------------------------------------------------------------------
// Fast send helpers
// -------------------------------------------------------------------------

static void log_io_buffer(const char *label, const uint8_t *data, int len)
{
    if (len <= 0) {
        return;
    }

    ESP_LOGI(TAG, "%s (%d bytes)", label, len);
    ESP_LOG_BUFFER_HEXDUMP(TAG, data, len, ESP_LOG_INFO);
}

static void reset_spp_tx_state(void)
{
    portENTER_CRITICAL(&spp_tx_lock);
    spp_tx_queue_head = 0;
    spp_tx_queue_len = 0;
    spp_tx_active_len = 0;
    is_spp_write_pending = false;
    portEXIT_CRITICAL(&spp_tx_lock);
}

static bool enqueue_spp_tx_bytes(const uint8_t *data, int len)
{
    if (len <= 0) {
        return false;
    }

    bool enqueued = false;

    portENTER_CRITICAL(&spp_tx_lock);

    if ((size_t)len <= (SPP_TX_QUEUE_SIZE - spp_tx_queue_len)) {
        const size_t tail = (spp_tx_queue_head + spp_tx_queue_len) % SPP_TX_QUEUE_SIZE;
        size_t first_copy_len = (size_t)len;

        if (tail + (size_t)len > SPP_TX_QUEUE_SIZE) {
            first_copy_len = SPP_TX_QUEUE_SIZE - tail;
        }

        memcpy(spp_tx_queue + tail, data, first_copy_len);

        if ((size_t)len > first_copy_len) {
            memcpy(spp_tx_queue, data + first_copy_len, (size_t)len - first_copy_len);
        }

        spp_tx_queue_len += (size_t)len;
        enqueued = true;
    }

    portEXIT_CRITICAL(&spp_tx_lock);

    return enqueued;
}

static void finish_spp_tx(bool consume_bytes)
{
    portENTER_CRITICAL(&spp_tx_lock);

    if (consume_bytes && spp_tx_active_len > 0) {
        spp_tx_queue_head = (spp_tx_queue_head + (size_t)spp_tx_active_len) % SPP_TX_QUEUE_SIZE;
        spp_tx_queue_len -= (size_t)spp_tx_active_len;
    }

    spp_tx_active_len = 0;
    is_spp_write_pending = false;

    portEXIT_CRITICAL(&spp_tx_lock);
}

static void kick_spp_tx(void)
{
    uint32_t handle = 0;
    int write_len = 0;
    bool should_write = false;

    portENTER_CRITICAL(&spp_tx_lock);

    if (is_spp_connected &&
        current_spp_handle != 0 &&
        !is_spp_congested &&
        !is_spp_write_pending &&
        spp_tx_queue_len > 0) {
        size_t first_copy_len;

        write_len = (int)spp_tx_queue_len;
        if (write_len > SPP_TX_CHUNK_SIZE) {
            write_len = SPP_TX_CHUNK_SIZE;
        }

        first_copy_len = (size_t)write_len;
        if (spp_tx_queue_head + (size_t)write_len > SPP_TX_QUEUE_SIZE) {
            first_copy_len = SPP_TX_QUEUE_SIZE - spp_tx_queue_head;
        }

        memcpy(spp_tx_active_buffer, spp_tx_queue + spp_tx_queue_head, first_copy_len);

        if ((size_t)write_len > first_copy_len) {
            memcpy(spp_tx_active_buffer + first_copy_len,
                   spp_tx_queue,
                   (size_t)write_len - first_copy_len);
        }

        spp_tx_active_len = write_len;
        is_spp_write_pending = true;
        handle = current_spp_handle;
        should_write = true;
    }

    portEXIT_CRITICAL(&spp_tx_lock);

    if (!should_write) {
        return;
    }

    if (esp_spp_write(handle, write_len, spp_tx_active_buffer) != ESP_OK) {
        finish_spp_tx(false);
    }
}

static inline void send_to_uart_port(uart_port_t port, const uint8_t *data, int len)
{
    if (len > 0) {
        uart_write_bytes(port, (const char *)data, len);
    }
}

static inline void send_to_uart_peers(uart_port_t source_port, const uint8_t *data, int len)
{
    if (source_port != UART0_PORT) {
        send_to_uart_port(UART0_PORT, data, len);
    }

    if (source_port != UART2_PORT) {
        send_to_uart_port(UART2_PORT, data, len);
    }
}

static inline bool send_to_spp(uint32_t handle, const uint8_t *data, int len)
{
    if (len <= 0 || handle == 0 || !is_spp_connected) {
        return false;
    }

    log_io_buffer("Bluetooth TX queued", data, len);

    if (!enqueue_spp_tx_bytes(data, len)) {
        return false;
    }

    kick_spp_tx();
    return true;
}

static bool matches_spp_reset_command(const uint8_t *data, int len)
{
    const size_t command_len = strlen(SPP_RESET_COMMAND);

    while (len > 0 && (data[len - 1] == '\r' || data[len - 1] == '\n')) {
        len--;
    }

    while (len > 0 && (*data == '\r' || *data == '\n')) {
        data++;
        len--;
    }

    return len == (int)command_len && memcmp(data, SPP_RESET_COMMAND, command_len) == 0;
}

static bool handle_spp_control_command(const uint8_t *data, int len)
{
    if (!matches_spp_reset_command(data, len)) {
        return false;
    }

    send_to_spp(current_spp_handle, (const uint8_t *)SPP_RESET_ACK, strlen(SPP_RESET_ACK));
    is_restart_pending = true;
    restart_requested_at = xTaskGetTickCount();
    return true;
}

#ifdef ENABLE_NMEA_PROCESSING
static inline void nmea_stream_reset(nmea_stream_state_t *state)
{
    state->in_sentence = false;
    state->keep_sentence = false;
    state->sentence_len = 0;
    state->prefix_len = 0;
}

static inline uint8_t nmea_type_to_mask(const uint8_t *type)
{
    switch (type[0]) {
    case 'G':
        switch (type[1]) {
        case 'G':
            return (type[2] == 'A') ? NMEA_GGA : NMEA_NONE;
        case 'L':
            return (type[2] == 'L') ? NMEA_GLL : NMEA_NONE;
        case 'S':
            if (type[2] == 'A') {
                return NMEA_GSA;
            }
            if (type[2] == 'V') {
                return NMEA_GSV;
            }
            return NMEA_NONE;
        default:
            return NMEA_NONE;
        }

    case 'R':
        return (type[1] == 'M' && type[2] == 'C') ? NMEA_RMC : NMEA_NONE;

    case 'V':
        return (type[1] == 'T' && type[2] == 'G') ? NMEA_VTG : NMEA_NONE;

    default:
        return NMEA_NONE;
    }
}

static inline bool nmea_packet_allowed(const uint8_t *prefix)
{
#if ENABLED_NMEA_PROTOCOLS == NMEA_ALL
    (void)prefix;
    return true;
#elif ENABLED_NMEA_PROTOCOLS == NMEA_NONE
    (void)prefix;
    return false;
#else
    const uint8_t *type = prefix + NMEA_TYPE_OFFSET;
    return (nmea_type_to_mask(type) & ENABLED_NMEA_PROTOCOLS) != 0;
#endif
}

static int nmea_hex_digit_to_value(uint8_t digit)
{
    if (digit >= '0' && digit <= '9') {
        return digit - '0';
    }

    if (digit >= 'A' && digit <= 'F') {
        return digit - 'A' + 10;
    }

    if (digit >= 'a' && digit <= 'f') {
        return digit - 'a' + 10;
    }

    return -1;
}

static bool nmea_sentence_has_valid_checksum(const uint8_t *sentence, int sentence_len)
{
    int end = sentence_len;
    const uint8_t *checksum_sep = NULL;
    uint8_t checksum = 0;
    int expected_hi;
    int expected_lo;

    while (end > 0 && (sentence[end - 1] == '\r' || sentence[end - 1] == '\n')) {
        end--;
    }

    if (end < (NMEA_PREFIX_LEN + 3) || sentence[0] != '$') {
        return false;
    }

    checksum_sep = memchr(sentence + 1, '*', (size_t)(end - 1));
    if (checksum_sep == NULL || (end - (int)(checksum_sep - sentence)) != 3) {
        return false;
    }

    expected_hi = nmea_hex_digit_to_value(checksum_sep[1]);
    expected_lo = nmea_hex_digit_to_value(checksum_sep[2]);
    if (expected_hi < 0 || expected_lo < 0) {
        return false;
    }

    for (const uint8_t *cursor = sentence + 1; cursor < checksum_sep; cursor++) {
        checksum ^= *cursor;
    }

    return checksum == (uint8_t)((expected_hi << 4) | expected_lo);
}

static void set_uart2_baud_scan_rate(size_t baud_index)
{
    const size_t baud_count = sizeof(uart2_baud_scan_rates) / sizeof(uart2_baud_scan_rates[0]);

    uart2_baud_scan_state.baud_index = baud_index % baud_count;
    uart2_baud_scan_state.baud_rate = uart2_baud_scan_rates[uart2_baud_scan_state.baud_index];
    uart2_baud_scan_state.baud_started_at = xTaskGetTickCount();
    nmea_stream_reset(&uart2_to_spp_state);
    nmea_stream_reset(&uart2_baud_scan_probe_state);

    ESP_ERROR_CHECK(uart_set_baudrate(UART2_PORT, (uint32_t)uart2_baud_scan_state.baud_rate));
    ESP_ERROR_CHECK(uart_flush_input(UART2_PORT));
}

static void init_uart2_baud_scan(void)
{
    uart2_baud_scan_state.baud_locked = false;
    set_uart2_baud_scan_rate(0);
}

static void service_uart2_baud_scan(void)
{
    if (uart2_baud_scan_state.baud_locked) {
        return;
    }

    if ((xTaskGetTickCount() - uart2_baud_scan_state.baud_started_at) >=
        pdMS_TO_TICKS(UART2_SCAN_DWELL_MS)) {
        set_uart2_baud_scan_rate(uart2_baud_scan_state.baud_index + 1);
    }
}

static inline bool nmea_append_sentence_data(nmea_stream_state_t *state,
                                             const uint8_t *data,
                                             int len)
{
    if ((int)state->sentence_len + len > NMEA_MAX_SENTENCE_LEN) {
        nmea_stream_reset(state);
        return false;
    }

    memcpy(state->sentence + state->sentence_len, data, (size_t)len);

    if (state->prefix_len < NMEA_PREFIX_LEN) {
        int prefix_copy_len = NMEA_PREFIX_LEN - state->prefix_len;
        if (prefix_copy_len > len) {
            prefix_copy_len = len;
        }

        memcpy(state->prefix + state->prefix_len, data, (size_t)prefix_copy_len);
        state->prefix_len += prefix_copy_len;

        if (state->prefix_len == NMEA_PREFIX_LEN) {
            state->keep_sentence = nmea_packet_allowed(state->prefix);
        }
    }

    state->sentence_len += (uint16_t)len;
    return true;
}

static bool scan_nmea_stream_for_first_allowed_packet(nmea_stream_state_t *state,
                                                      const uint8_t *data,
                                                      int len)
{
    int index = 0;

    while (index < len) {
        if (!state->in_sentence) {
            const uint8_t *start = memchr(data + index, '$', (size_t)(len - index));
            if (start == NULL) {
                return false;
            }

            index = (int)(start - data);
            const int remaining = len - index;
            const uint8_t *line_end = memchr(start, '\n', (size_t)remaining);

            if (line_end != NULL) {
                const int sentence_len = (int)(line_end - start) + 1;
                if (sentence_len >= NMEA_PREFIX_LEN &&
                    sentence_len <= NMEA_MAX_SENTENCE_LEN &&
                    nmea_packet_allowed(start) &&
                    nmea_sentence_has_valid_checksum(start, sentence_len)) {
                    return true;
                }
                index += sentence_len;
                continue;
            }

            state->in_sentence = true;
            state->keep_sentence = false;
            state->sentence_len = 0;
            state->prefix_len = 0;

            (void)nmea_append_sentence_data(state, start, len - index);
            return false;
        }

        const uint8_t *body = data + index;
        const int remaining = len - index;
        const uint8_t *line_end = memchr(body, '\n', (size_t)remaining);

        if (line_end == NULL) {
            (void)nmea_append_sentence_data(state, body, remaining);
            return false;
        }

        const int body_len = (int)(line_end - body) + 1;
        const bool matched = nmea_append_sentence_data(state, body, body_len) &&
                             state->prefix_len == NMEA_PREFIX_LEN &&
                             state->keep_sentence &&
                             nmea_sentence_has_valid_checksum(state->sentence, state->sentence_len);

        index += body_len;
        nmea_stream_reset(state);

        if (matched) {
            return true;
        }
    }

    return false;
}

// Sentence-atomic parser: each '$...\\n' sentence is forwarded by one write call.
static void process_nmea_stream(nmea_stream_state_t *state,
                                const uint8_t *data,
                                int len,
                                uint32_t spp_handle)
{
    int index = 0;

    while (index < len) {
        if (!state->in_sentence) {
            const uint8_t *start = memchr(data + index, '$', (size_t)(len - index));
            if (start == NULL) {
                return;
            }

            index = (int)(start - data);
            const int remaining = len - index;
            const uint8_t *line_end = memchr(start, '\n', (size_t)remaining);

            if (line_end != NULL) {
                const int sentence_len = (int)(line_end - start) + 1;
                if (sentence_len >= NMEA_PREFIX_LEN &&
                    sentence_len <= NMEA_MAX_SENTENCE_LEN &&
                    nmea_packet_allowed(start)) {
                    if (send_to_spp(spp_handle, start, sentence_len) &&
                        nmea_type_to_mask(start + NMEA_TYPE_OFFSET) == NMEA_RMC) {
                        gpio_set_level(BLINK_GPIO, next_led_state_on ? 1 : 0);
                        next_led_state_on = !next_led_state_on;
                    }
                }
                index += sentence_len;
                continue;
            }

            state->in_sentence = true;
            state->keep_sentence = false;
            state->sentence_len = 0;
            state->prefix_len = 0;

            if (!nmea_append_sentence_data(state, start, len - index)) {
                return;
            }
            return;
        }

        const uint8_t *body = data + index;
        const int remaining = len - index;
        const uint8_t *line_end = memchr(body, '\n', (size_t)remaining);

        if (line_end == NULL) {
            (void)nmea_append_sentence_data(state, body, remaining);
            return;
        }

        const int body_len = (int)(line_end - body) + 1;
        if (nmea_append_sentence_data(state, body, body_len) &&
            state->prefix_len == NMEA_PREFIX_LEN &&
            state->keep_sentence) {
            if (send_to_spp(spp_handle, state->sentence, state->sentence_len) &&
                nmea_type_to_mask(state->prefix + NMEA_TYPE_OFFSET) == NMEA_RMC) {
                gpio_set_level(BLINK_GPIO, next_led_state_on ? 1 : 0);
                next_led_state_on = !next_led_state_on;
            }
        }

        index += body_len;
        nmea_stream_reset(state);
    }
}
#endif

// -------------------------------------------------------------------------
// Bluetooth callbacks
// -------------------------------------------------------------------------

typedef struct {
    esp_mac_type_t type;
    const char *label;
} mac_override_target_t;

static void apply_prefixed_mac_addresses(void)
{
    static const mac_override_target_t targets[] = {
#if SOC_WIFI_SUPPORTED && CONFIG_ESP_MAC_ADDR_UNIVERSE_WIFI_STA
        {ESP_MAC_WIFI_STA, "Wi-Fi STA"},
#endif
#if SOC_WIFI_SUPPORTED && CONFIG_ESP_MAC_ADDR_UNIVERSE_WIFI_AP
        {ESP_MAC_WIFI_SOFTAP, "Wi-Fi SoftAP"},
#endif
#if CONFIG_ESP_MAC_ADDR_UNIVERSE_BT
        {ESP_MAC_BT, "Bluetooth"},
#endif
#if CONFIG_ESP_MAC_ADDR_UNIVERSE_ETH
        {ESP_MAC_ETH, "Ethernet"},
#endif
    };
    uint8_t current_mac[6];
    uint8_t prefixed_mac[6];

    // 53:4d:58 is multicast, so ESP-IDF will not accept it as a base MAC.
    ESP_LOGW(TAG,
             "Applying per-interface MAC overrides for prefix %02x:%02x:%02x",
             CUSTOM_MAC_PREFIX[0],
             CUSTOM_MAC_PREFIX[1],
             CUSTOM_MAC_PREFIX[2]);

    for (size_t index = 0; index < sizeof(targets) / sizeof(targets[0]); index++) {
        ESP_ERROR_CHECK(esp_read_mac(current_mac, targets[index].type));

        memcpy(prefixed_mac, current_mac, sizeof(prefixed_mac));
        memcpy(prefixed_mac, CUSTOM_MAC_PREFIX, sizeof(CUSTOM_MAC_PREFIX));

        ESP_ERROR_CHECK(esp_iface_mac_addr_set(prefixed_mac, targets[index].type));
        ESP_LOGI(TAG,
                 "%s MAC override: " MACSTR " -> " MACSTR,
                 targets[index].label,
                 MAC2STR(current_mac),
                 MAC2STR(prefixed_mac));
    }
}

static void update_device_name_with_mac(void)
{
    const uint8_t *mac = esp_bt_dev_get_address();
    if (mac != NULL) {
        char name[32];
        snprintf(name, sizeof(name), "%s", DEVICE_NAME);
        esp_bt_dev_set_device_name(name);
        ESP_LOGI(TAG, "Device name set to: %s", name);
    } else {
        esp_bt_dev_set_device_name(DEVICE_NAME);
    }
}

static void esp_spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
    switch (event) {
    case ESP_SPP_INIT_EVT:
        ESP_LOGI(TAG, "ESP_SPP_INIT_EVT: Starting server");
        update_device_name_with_mac();
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        esp_spp_start_srv(ESP_SPP_SEC_NONE, ESP_SPP_ROLE_SLAVE, 0, "hermes");
        break;

    case ESP_SPP_SRV_OPEN_EVT:
        ESP_LOGI(TAG, "Connection established, handle=%" PRIu32, param->srv_open.handle);
        current_spp_handle = param->srv_open.handle;
        is_spp_connected = true;
        is_spp_congested = false;
        next_led_state_on = true;
        gpio_set_level(BLINK_GPIO, 0);
        reset_spp_tx_state();
        break;

    case ESP_SPP_CLOSE_EVT:
        ESP_LOGI(TAG, "Connection closed");
        is_spp_connected = false;
        is_spp_congested = false;
        current_spp_handle = 0;
        is_restart_pending = false;
        next_led_state_on = true;
        gpio_set_level(BLINK_GPIO, 0);
        restart_requested_at = 0;
        reset_spp_tx_state();
#ifdef ENABLE_NMEA_PROCESSING
        nmea_stream_reset(&uart2_to_spp_state);
#endif
        break;

    case ESP_SPP_CONG_EVT:
        is_spp_congested = param->cong.cong;
        break;

    case ESP_SPP_WRITE_EVT:
        is_spp_congested = param->write.cong;
        finish_spp_tx(param->write.status == ESP_SPP_SUCCESS);
        break;

    case ESP_SPP_DATA_IND_EVT:
        if (handle_spp_control_command(param->data_ind.data, param->data_ind.len)) {
            break;
        }
        send_to_uart_peers(UART_PORT_NONE, param->data_ind.data, param->data_ind.len);
        break;

    default:
        break;
    }
}

static void esp_bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Authentication success: %s", param->auth_cmpl.device_name);
        } else {
            ESP_LOGE(TAG, "Authentication failed, status=%d", param->auth_cmpl.stat);
        }
        break;

    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "Pairing request: auto-accepting confirmation");
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;

    case ESP_BT_GAP_PIN_REQ_EVT:
        if (param->pin_req.min_16_digit) {
            esp_bt_pin_code_t pin_code = {0};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 16, pin_code);
        } else {
            esp_bt_pin_code_t pin_code = {'1', '2', '3', '4'};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code);
        }
        break;

    default:
        break;
    }
}

// -------------------------------------------------------------------------
// Initialization
// -------------------------------------------------------------------------

static void start_bluetooth(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    apply_prefixed_mac_addresses();

    // Release BLE memory because only Classic BT SPP is used.
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));

    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    ESP_ERROR_CHECK(esp_bt_gap_register_callback(esp_bt_gap_cb));
    ESP_ERROR_CHECK(esp_spp_register_callback(esp_spp_cb));
    ESP_ERROR_CHECK(esp_spp_init(ESP_SPP_MODE_CB));

    esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
    esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
}

static void silence_terminal_console(void)
{
    esp_log_level_set("*", ESP_LOG_NONE);
}

static void setup_uart_port(uart_port_t port, int tx_pin, int rx_pin, int baud_rate)
{
    const uart_config_t uart_config = {
        .baud_rate = baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(port, UART_BUFFER_SIZE, UART_BUFFER_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(port, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(port, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_flush_input(port));
}

static void setup_uarts(void)
{
    setup_uart_port(UART0_PORT, UART0_TX_PIN, UART0_RX_PIN, UART0_BAUD_RATE);
    setup_uart_port(UART2_PORT, UART2_TX_PIN, UART2_RX_PIN, UART2_SCAN_START_BAUD_RATE);
#ifdef ENABLE_NMEA_PROCESSING
    init_uart2_baud_scan();
#endif
}

static int read_uart_bytes_now(uart_port_t port, uint8_t *buffer, size_t buffer_size)
{
    size_t buffered_len = 0;

    if (uart_get_buffered_data_len(port, &buffered_len) != ESP_OK || buffered_len == 0) {
        return 0;
    }

    if (buffered_len > buffer_size) {
        buffered_len = buffer_size;
    }

    return uart_read_bytes(port, buffer, buffered_len, 0);
}

static bool handle_uart0_rx(uint8_t *buffer, size_t buffer_size)
{
    const int read_len = read_uart_bytes_now(UART0_PORT, buffer, buffer_size);

    if (read_len <= 0) {
        return false;
    }

    log_io_buffer("UART0 RX", buffer, read_len);
    send_to_uart_peers(UART0_PORT, buffer, read_len);
    send_to_spp(current_spp_handle, buffer, read_len);
    return true;
}

static bool handle_uart2_rx(uint8_t *buffer, size_t buffer_size)
{
    const int read_len = read_uart_bytes_now(UART2_PORT, buffer, buffer_size);

    if (read_len <= 0) {
        return false;
    }

#ifdef ENABLE_NMEA_PROCESSING
    if (!uart2_baud_scan_state.baud_locked) {
        if (!scan_nmea_stream_for_first_allowed_packet(&uart2_baud_scan_probe_state, buffer, read_len)) {
            return true;
        }

        uart2_baud_scan_state.baud_locked = true;
        nmea_stream_reset(&uart2_baud_scan_probe_state);
        nmea_stream_reset(&uart2_to_spp_state);
        return true;
    }
#endif

    log_io_buffer("UART2 RX", buffer, read_len);
    send_to_uart_peers(UART2_PORT, buffer, read_len);

#ifdef ENABLE_NMEA_PROCESSING
    process_nmea_stream(&uart2_to_spp_state,
                        buffer,
                        read_len,
                        current_spp_handle);
#else
    send_to_spp(current_spp_handle, buffer, read_len);
#endif

    return true;
}

// -------------------------------------------------------------------------
// Main application
// -------------------------------------------------------------------------

void app_main(void)
{
    static uint8_t io_buffer[IO_CHUNK_SIZE];


    silence_terminal_console();
    start_bluetooth();
    setup_uarts();

    gpio_reset_pin(BLINK_GPIO);
    gpio_set_direction(BLINK_GPIO, GPIO_MODE_OUTPUT);
    next_led_state_on = true;
    gpio_set_level(BLINK_GPIO, 0);

    // Blink the led at startup as debug
    for(int i = 0; i < 5; i++)
    {
        gpio_set_level(BLINK_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(200));
        gpio_set_level(BLINK_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(200));
    }


    
#ifdef ENABLE_NMEA_PROCESSING
    nmea_stream_reset(&uart2_to_spp_state);
#endif

    while (1) {
        if (is_restart_pending) {
            const TickType_t now = xTaskGetTickCount();

            if ((now - restart_requested_at) >= pdMS_TO_TICKS(SPP_RESET_DELAY_MS)) {
                esp_restart();
            }

            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

#ifdef ENABLE_NMEA_PROCESSING
        service_uart2_baud_scan();
#endif

        const bool handled_uart0 = handle_uart0_rx(io_buffer, sizeof(io_buffer));
        const bool handled_uart2 = handle_uart2_rx(io_buffer, sizeof(io_buffer));

        kick_spp_tx();

        if (!handled_uart0 && !handled_uart2) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
}
