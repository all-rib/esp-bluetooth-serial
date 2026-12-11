#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_bt.h"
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

// GPIO2 is the onboard LED on the ESP32 dev boards this firmware targets.
#define BLINK_GPIO GPIO_NUM_2
#define STARTUP_BLINK_INTERVAL_MS 200

// UART0 is kept at the host/USB serial side baud rate.
#define UART0_PORT UART_NUM_0
#define UART0_TX_PIN GPIO_NUM_1
#define UART0_RX_PIN GPIO_NUM_3
#define UART0_BAUD_RATE 115200

// UART2 listens to the external GPS/NMEA source and auto-scans the baud rate.
#define UART2_PORT UART_NUM_2
#define UART2_TX_PIN GPIO_NUM_17
#define UART2_RX_PIN GPIO_NUM_16

// The UART driver keeps a larger ISR-side buffer; the app loop reads in smaller chunks.
#define UART_DRIVER_RX_BUFFER_SIZE 2048
#define IO_CHUNK_SIZE 1024

// Bluetooth writes are queued because esp_spp_write() accepts only one active write at a time.
#define SPP_TX_QUEUE_SIZE 4096
#define SPP_TX_CHUNK_SIZE 512

#define SPP_RESET_COMMAND "#ESP_RESET#"
#define SPP_RESET_ACK "Resetting device...\r\n"
#define SPP_RESET_DELAY_MS 100

// NMEA sentences are "$" + 5-char talker/type prefix + comma-separated fields + checksum.
#define NMEA_PREFIX_LEN 6
#define NMEA_TYPE_OFFSET 3
#define NMEA_MAX_SENTENCE_LEN 128
#define UART2_HDOP_WINDOW_PACKETS 5

typedef struct {
    int baud_rate;
    uint32_t dwell_ms;
} baud_scan_rate_t;

static const baud_scan_rate_t UART2_BAUD_SCAN_RATES[] = {
    {4800,   1400},
    {9600,   1100},
    {19200,  700},
    {38400,  400},
    {57600,  300},
    {115200, 250},
};

#define UART2_BAUD_SCAN_RATE_COUNT \
    (sizeof(UART2_BAUD_SCAN_RATES) / sizeof(UART2_BAUD_SCAN_RATES[0]))

typedef struct {
    // locked=true means the scanner found a valid NMEA sentence at the current baud.
    bool locked;
    size_t index;
    // FreeRTOS tick when this baud rate started; used to decide when to try the next one.
    TickType_t started_at;
} uart2_baud_scan_state_t;

typedef struct {
    // Parser is between '$' and '\n'; bytes before '$' are ignored.
    bool in_sentence;
    uint16_t sentence_len;
    uint8_t sentence[NMEA_MAX_SENTENCE_LEN];
} nmea_probe_state_t;

typedef struct {
    // Current sentence being assembled from whichever UART is active.
    bool in_sentence;
    uint16_t sentence_len;
    uint8_t sentence[NMEA_MAX_SENTENCE_LEN];
    // Last valid GGA is held until the following RMC arrives, forming a pair.
    bool has_pending_gga;
    uint16_t pending_gga_len;
    uint8_t pending_gga[NMEA_MAX_SENTENCE_LEN];
    int pending_gga_hdop_milli;
    // Best pair in the current window, where smaller HDOP means better quality.
    bool has_best_pair;
    uint16_t best_gga_len;
    uint8_t best_gga[NMEA_MAX_SENTENCE_LEN];
    uint16_t best_rmc_len;
    uint8_t best_rmc[NMEA_MAX_SENTENCE_LEN];
    int best_hdop_milli;
    int pair_count;
} nmea_filter_state_t;

// These flags are written from Bluetooth callbacks and read by the main task.
static volatile uint32_t current_spp_handle = 0;
static volatile bool is_spp_connected = false;
static volatile bool is_spp_congested = false;
// ESP SPP callback mode allows one outstanding esp_spp_write() at a time.
static volatile bool is_spp_write_pending = false;
// Restart is delayed long enough to queue the acknowledgement back to Bluetooth.
static volatile bool is_restart_pending = false;
static volatile TickType_t restart_requested_at = 0;
// true means the next confirmed RMC packet should turn the LED on.
static volatile bool next_led_state_on = true;

static const uint8_t CUSTOM_MAC_PREFIX[3] = {0x53, 0x4D, 0x58};

static portMUX_TYPE spp_tx_lock = portMUX_INITIALIZER_UNLOCKED;
// Circular queue indexes for bytes waiting to be sent over Bluetooth SPP.
static size_t spp_tx_queue_head = 0;
static size_t spp_tx_queue_len = 0;
// Active write snapshot; consumed only after ESP_SPP_WRITE_EVT reports success.
static int spp_tx_active_len = 0;
static int spp_tx_active_rmc_packet_ends = 0;
static uint8_t spp_tx_queue[SPP_TX_QUEUE_SIZE];
// Parallel marker queue: 1 means "this byte is the end of an RMC packet".
static uint8_t spp_tx_queue_rmc_packet_ends[SPP_TX_QUEUE_SIZE];
static uint8_t spp_tx_active_buffer[SPP_TX_CHUNK_SIZE];

static uart2_baud_scan_state_t uart2_baud_scan_state;
static nmea_probe_state_t uart2_baud_probe_state;
static nmea_filter_state_t nmea_filter_state;

// -------------------------------------------------------------------------
// Fast send helpers
// -------------------------------------------------------------------------

static inline void log_io_buffer(const char *label, const uint8_t *data, int len)
{
    // ESP_LOG_BUFFER_HEXDUMP expects a positive length.
    if (len <= 0) {
        return;
    }

    ESP_LOGI(TAG, "%s (%d bytes)", label, len);
    // Keep raw bytes visible when logging is enabled; useful for NMEA framing issues.
    ESP_LOG_BUFFER_HEXDUMP(TAG, data, len, ESP_LOG_INFO);
}

static inline void switch_led(void)
{
    // RMC indicator mode: first sent RMC turns the LED on, then each sent RMC flips it.
    gpio_set_level(BLINK_GPIO, next_led_state_on ? 1 : 0);
    next_led_state_on = !next_led_state_on;
}

static void reset_spp_tx_state(void)
{
    // The queue can be touched by the main task and SPP callbacks, so update it atomically.
    portENTER_CRITICAL(&spp_tx_lock);
    spp_tx_queue_head = 0;
    spp_tx_queue_len = 0;
    spp_tx_active_len = 0;
    spp_tx_active_rmc_packet_ends = 0;
    is_spp_write_pending = false;
    portEXIT_CRITICAL(&spp_tx_lock);
}

static bool enqueue_spp_tx_bytes(const uint8_t *data, int len, bool mark_rmc_packet)
{
    // Empty writes are ignored because there is nothing to enqueue or confirm.
    if (len <= 0) {
        return false;
    }

    // Protect the circular queue while calculating indexes and copying bytes.
    portENTER_CRITICAL(&spp_tx_lock);

    // Do not partially enqueue a packet; either the whole packet fits or it is dropped.
    if ((size_t)len > (SPP_TX_QUEUE_SIZE - spp_tx_queue_len)) {
        portEXIT_CRITICAL(&spp_tx_lock);
        return false;
    }

    // tail is where the new bytes start in the circular queue.
    const size_t tail = (spp_tx_queue_head + spp_tx_queue_len) % SPP_TX_QUEUE_SIZE;
    size_t first_copy_len = (size_t)len;

    // If the data crosses the end of the circular buffer, split the copy in two.
    if (tail + (size_t)len > SPP_TX_QUEUE_SIZE) {
        first_copy_len = SPP_TX_QUEUE_SIZE - tail;
    }

    memcpy(spp_tx_queue + tail, data, first_copy_len);
    memset(spp_tx_queue_rmc_packet_ends + tail, 0, first_copy_len);

    if ((size_t)len > first_copy_len) {
        memcpy(spp_tx_queue, data + first_copy_len, (size_t)len - first_copy_len);
        memset(spp_tx_queue_rmc_packet_ends, 0, (size_t)len - first_copy_len);
    }

    if (mark_rmc_packet) {
        // Mark the packet only at its final byte so the LED flips after Bluetooth sends it.
        const size_t rmc_end_index = (tail + (size_t)len - 1) % SPP_TX_QUEUE_SIZE;
        spp_tx_queue_rmc_packet_ends[rmc_end_index] = 1;
    }

    spp_tx_queue_len += (size_t)len;

    portEXIT_CRITICAL(&spp_tx_lock);

    return true;
}

static void finish_spp_tx(bool consume_bytes)
{
    int sent_rmc_packet_ends = 0;

    // Only a successful ESP_SPP_WRITE_EVT is allowed to consume bytes from the queue.
    portENTER_CRITICAL(&spp_tx_lock);

    if (consume_bytes && spp_tx_active_len > 0) {
        // Advance the circular queue past the bytes that Bluetooth confirmed.
        spp_tx_queue_head = (spp_tx_queue_head + (size_t)spp_tx_active_len) % SPP_TX_QUEUE_SIZE;
        spp_tx_queue_len -= (size_t)spp_tx_active_len;
        // Save this before clearing active state; LED changes happen outside the lock.
        sent_rmc_packet_ends = spp_tx_active_rmc_packet_ends;
    }

    spp_tx_active_len = 0;
    spp_tx_active_rmc_packet_ends = 0;
    is_spp_write_pending = false;

    portEXIT_CRITICAL(&spp_tx_lock);

    // Each confirmed RMC packet toggles the LED once.
    for (int index = 0; index < sent_rmc_packet_ends; index++) {
        switch_led();
    }
}

static void kick_spp_tx(void)
{
    uint32_t handle = 0;
    int write_len = 0;

    portENTER_CRITICAL(&spp_tx_lock);

    // Start a Bluetooth write only when connected, uncongested, idle, and queued data exists.
    if (is_spp_connected &&
        current_spp_handle != 0 &&
        !is_spp_congested &&
        !is_spp_write_pending &&
        spp_tx_queue_len > 0) {
        size_t first_copy_len;
        int active_rmc_packet_ends = 0;

        // Send at most SPP_TX_CHUNK_SIZE bytes per esp_spp_write() call.
        write_len = (int)spp_tx_queue_len;
        if (write_len > SPP_TX_CHUNK_SIZE) {
            write_len = SPP_TX_CHUNK_SIZE;
        }

        // Copy the next chunk from the circular queue into the contiguous active buffer.
        first_copy_len = (size_t)write_len;
        if (spp_tx_queue_head + (size_t)write_len > SPP_TX_QUEUE_SIZE) {
            first_copy_len = SPP_TX_QUEUE_SIZE - spp_tx_queue_head;
        }

        memcpy(spp_tx_active_buffer, spp_tx_queue + spp_tx_queue_head, first_copy_len);
        for (size_t index = 0; index < first_copy_len; index++) {
            active_rmc_packet_ends += spp_tx_queue_rmc_packet_ends[spp_tx_queue_head + index];
        }

        if ((size_t)write_len > first_copy_len) {
            memcpy(spp_tx_active_buffer + first_copy_len,
                   spp_tx_queue,
                   (size_t)write_len - first_copy_len);
            for (size_t index = 0; index < (size_t)write_len - first_copy_len; index++) {
                active_rmc_packet_ends += spp_tx_queue_rmc_packet_ends[index];
            }
        }

        spp_tx_active_len = write_len;
        // Remember how many RMC packet ends are inside this active write.
        spp_tx_active_rmc_packet_ends = active_rmc_packet_ends;
        is_spp_write_pending = true;
        handle = current_spp_handle;
    }

    portEXIT_CRITICAL(&spp_tx_lock);

    // write_len stays zero when the preconditions above were not met.
    if (write_len <= 0) {
        return;
    }

    // If the write call itself fails, keep the queued bytes and clear the active write state.
    if (esp_spp_write(handle, write_len, spp_tx_active_buffer) != ESP_OK) {
        finish_spp_tx(false);
    }
}

static inline void send_to_spp(const uint8_t *data, int len, bool mark_rmc_packet)
{
    // Nothing is queued unless SPP is connected and has a valid connection handle.
    if (len <= 0 || current_spp_handle == 0 || !is_spp_connected) {
        return;
    }

    log_io_buffer("Bluetooth TX queued", data, len);

    if (!enqueue_spp_tx_bytes(data, len, mark_rmc_packet)) {
        return;
    }

    kick_spp_tx();
}

static void handle_spp_control_command(const uint8_t *data, int len)
{
    const size_t command_len = strlen(SPP_RESET_COMMAND);

    // Allow reset command lines with CR/LF around them.
    while (len > 0 && (data[len - 1] == '\r' || data[len - 1] == '\n')) {
        len--;
    }

    while (len > 0 && (*data == '\r' || *data == '\n')) {
        data++;
        len--;
    }

    // Anything that is not exactly the reset command is ignored as normal SPP data.
    if (len != (int)command_len || memcmp(data, SPP_RESET_COMMAND, command_len) != 0) {
        return;
    }

    // Queue an acknowledgement first; the main loop restarts after SPP_RESET_DELAY_MS.
    send_to_spp((const uint8_t *)SPP_RESET_ACK, strlen(SPP_RESET_ACK), false);
    is_restart_pending = true;
    restart_requested_at = xTaskGetTickCount();
}

static inline int nmea_hex_digit_to_value(uint8_t digit)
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

static bool nmea_checksum_ok(const uint8_t *sentence, int len)
{
    // Ignore the line ending; the checksum covers only bytes between '$' and '*'.
    while (len > 0 &&
           (sentence[len - 1] == '\r' || sentence[len - 1] == '\n')) {
        len--;
    }

    // Short or non-NMEA-looking buffers cannot carry "$...*hh".
    if (len < 10 || sentence[0] != '$') {
        return false;
    }

    const uint8_t *star = memchr(sentence + 1, '*', (size_t)(len - 1));

    // The '*' must be followed by exactly two hex checksum digits.
    if (star == NULL || (sentence + len) - star != 3) {
        return false;
    }

    // Convert the transmitted checksum from ASCII hex to a byte.
    const int high = nmea_hex_digit_to_value(star[1]);
    const int low = nmea_hex_digit_to_value(star[2]);
    if (high < 0 || low < 0) {
        return false;
    }

    // NMEA checksum is XOR of all payload bytes after '$' and before '*'.
    uint8_t checksum = 0;
    for (const uint8_t *ptr = sentence + 1; ptr < star; ptr++) {
        checksum ^= *ptr;
    }

    return checksum == (uint8_t)((high << 4) | low);
}

// -------------------------------------------------------------------------
// UART2 baud scan
// -------------------------------------------------------------------------

static inline void nmea_probe_reset(nmea_probe_state_t *state)
{
    state->in_sentence = false;
    state->sentence_len = 0;
}

static inline bool nmea_sentence_looks_valid(const uint8_t *sentence, int len)
{
    // The probe only needs to know whether the stream contains a known NMEA sentence type.
    if (len < NMEA_PREFIX_LEN || sentence[0] != '$') {
        return false;
    }

    const uint8_t *type = sentence + NMEA_TYPE_OFFSET;
    return (type[0] == 'G' && type[1] == 'G' && type[2] == 'A') ||
           (type[0] == 'R' && type[1] == 'M' && type[2] == 'C') ||
           (type[0] == 'G' && type[1] == 'L' && type[2] == 'L') ||
           (type[0] == 'V' && type[1] == 'T' && type[2] == 'G') ||
           (type[0] == 'G' && type[1] == 'S' && type[2] == 'A') ||
           (type[0] == 'G' && type[1] == 'S' && type[2] == 'V');
}

static bool nmea_get_field_range(const uint8_t *sentence,
                                 int len,
                                 int field_number,
                                 const uint8_t **field_start,
                                 int *field_len)
{
    // Make field scanning independent of CR/LF at the end of a complete sentence.
    while (len > 0 &&
           (sentence[len - 1] == '\r' || sentence[len - 1] == '\n')) {
        len--;
    }

    const uint8_t *end = sentence + len;
    const uint8_t *cursor = memchr(sentence, ',', (size_t)len);
    int current_field = 1;

    // No comma means there are no NMEA fields after the talker/type prefix.
    if (cursor == NULL) {
        return false;
    }

    // Field 1 starts just after the first comma; '*' ends the final field.
    const uint8_t *start = cursor + 1;
    for (cursor = start; cursor <= end; cursor++) {
        if (cursor == end || *cursor == ',' || *cursor == '*') {
            if (current_field == field_number) {
                *field_start = start;
                *field_len = (int)(cursor - start);
                return *field_len > 0;
            }

            if (cursor == end || *cursor == '*') {
                return false;
            }

            current_field++;
            start = cursor + 1;
        }
    }

    return false;
}

static bool nmea_parse_decimal_milli(const uint8_t *field, int len, int *value)
{
    int integer_part = 0;
    int fractional_part = 0;
    int fractional_digits = 0;
    bool seen_dot = false;
    bool seen_digit = false;

    // Parse a decimal string into thousandths so HDOP can be compared as an integer.
    for (int index = 0; index < len; index++) {
        const uint8_t byte = field[index];

        // Only one decimal separator is valid.
        if (byte == '.') {
            if (seen_dot) {
                return false;
            }
            seen_dot = true;
            continue;
        }

        // HDOP is expected to be numeric; reject fields with units or signs.
        if (byte < '0' || byte > '9') {
            return false;
        }

        seen_digit = true;

        if (!seen_dot) {
            integer_part = (integer_part * 10) + (byte - '0');
        } else if (fractional_digits < 3) {
            fractional_part = (fractional_part * 10) + (byte - '0');
            fractional_digits++;
        }
    }

    if (!seen_digit) {
        return false;
    }

    // Normalize "1", "1.2", and "1.23" to milli units: 1000, 1200, 1230.
    while (fractional_digits < 3) {
        fractional_part *= 10;
        fractional_digits++;
    }

    *value = (integer_part * 1000) + fractional_part;
    return true;
}

static bool nmea_parse_hdop_milli(const uint8_t *sentence, int len, int *hdop_milli)
{
    const uint8_t *field = NULL;
    int field_len = 0;

    // HDOP is field 8 of GGA. Non-GGA sentences are not HDOP candidates.
    if (len < NMEA_PREFIX_LEN ||
        sentence[0] != '$' ||
        memcmp(sentence + NMEA_TYPE_OFFSET, "GGA", 3) != 0) {
        return false;
    }

    if (!nmea_get_field_range(sentence, len, 8, &field, &field_len)) {
        return false;
    }

    return nmea_parse_decimal_milli(field, field_len, hdop_milli);
}

static bool nmea_probe_feed(nmea_probe_state_t *state, const uint8_t *data, int len)
{
    for (int index = 0; index < len; index++) {
        const uint8_t byte = data[index];

        // '$' starts or restarts a sentence, even if a previous one was incomplete.
        if (byte == '$') {
            state->sentence[0] = byte;
            state->sentence_len = 1;
            state->in_sentence = true;
            continue;
        }

        if (!state->in_sentence) {
            continue;
        }

        // Drop malformed overlong sentences and wait for the next '$'.
        if (state->sentence_len >= NMEA_MAX_SENTENCE_LEN) {
            nmea_probe_reset(state);
            continue;
        }

        state->sentence[state->sentence_len++] = byte;

        // A full line is enough to decide whether this baud rate is valid.
        if (byte == '\n') {
            const bool valid = nmea_sentence_looks_valid(state->sentence,
                                                        state->sentence_len) &&
                               nmea_checksum_ok(state->sentence,
                                                state->sentence_len);
            nmea_probe_reset(state);
            if (valid) {
                return true;
            }
        }
    }

    return false;
}

static inline void nmea_filter_reset(nmea_filter_state_t *state)
{
    // Reset both the sentence parser and the "best pair in current window" state.
    state->in_sentence = false;
    state->sentence_len = 0;
    state->has_pending_gga = false;
    state->pending_gga_len = 0;
    state->pending_gga_hdop_milli = 0;
    state->has_best_pair = false;
    state->best_gga_len = 0;
    state->best_rmc_len = 0;
    state->best_hdop_milli = 0;
    state->pair_count = 0;
}

static void nmea_filter_complete_sentence(nmea_filter_state_t *state)
{
    int hdop_milli = 0;

    // Ignore corrupted sentences before they can update the GGA/RMC pairing state.
    if (!nmea_checksum_ok(state->sentence, state->sentence_len)) {
        return;
    }

    // A valid GGA provides the HDOP score used to rank the following RMC.
    if (nmea_parse_hdop_milli(state->sentence, state->sentence_len, &hdop_milli)) {
        memcpy(state->pending_gga, state->sentence, (size_t)state->sentence_len);
        state->pending_gga_len = state->sentence_len;
        state->pending_gga_hdop_milli = hdop_milli;
        state->has_pending_gga = true;
        return;
    }

    // RMC is useful only when it follows a pending GGA from the same NMEA cycle.
    if (memcmp(state->sentence + NMEA_TYPE_OFFSET, "RMC", 3) != 0 ||
        !state->has_pending_gga) {
        return;
    }

    // Keep the lowest-HDOP GGA/RMC pair inside the current window.
    if (!state->has_best_pair ||
        state->pending_gga_hdop_milli < state->best_hdop_milli) {
        memcpy(state->best_gga, state->pending_gga, (size_t)state->pending_gga_len);
        state->best_gga_len = state->pending_gga_len;
        memcpy(state->best_rmc, state->sentence, (size_t)state->sentence_len);
        state->best_rmc_len = state->sentence_len;
        state->best_hdop_milli = state->pending_gga_hdop_milli;
        state->has_best_pair = true;
    }

    state->pair_count++;
    state->has_pending_gga = false;
    state->pending_gga_len = 0;

    // Once the window is full, send only the best pair and start a new window.
    if (state->pair_count >= UART2_HDOP_WINDOW_PACKETS) {
        if (state->has_best_pair) {
            // Only the RMC send is marked because the LED follows confirmed RMC packets.
            send_to_spp(state->best_gga, state->best_gga_len, false);
            send_to_spp(state->best_rmc, state->best_rmc_len, true);
        }

        state->has_best_pair = false;
        state->best_gga_len = 0;
        state->best_rmc_len = 0;
        state->best_hdop_milli = 0;
        state->pair_count = 0;
    }
}

static void nmea_filter_feed(nmea_filter_state_t *state,
                             const uint8_t *data,
                             int len)
{
    for (int index = 0; index < len; index++) {
        const uint8_t byte = data[index];

        // '$' starts or restarts sentence assembly.
        if (byte == '$') {
            state->sentence[0] = byte;
            state->sentence_len = 1;
            state->in_sentence = true;
            continue;
        }

        if (!state->in_sentence) {
            continue;
        }

        // Overlong sentences are invalid; discard them until the next '$'.
        if (state->sentence_len >= NMEA_MAX_SENTENCE_LEN) {
            state->in_sentence = false;
            state->sentence_len = 0;
            continue;
        }

        state->sentence[state->sentence_len++] = byte;

        // Full NMEA lines are processed atomically so GGA/RMC pairs stay aligned.
        if (byte == '\n') {
            nmea_filter_complete_sentence(state);
            state->in_sentence = false;
            state->sentence_len = 0;
        }
    }
}

static void uart2_baud_set(size_t index)
{
    // Wrap the scan index so service() can keep advancing forever until it locks.
    uart2_baud_scan_state.index = index % UART2_BAUD_SCAN_RATE_COUNT;
    uart2_baud_scan_state.started_at = xTaskGetTickCount();
    // A baud change invalidates any partially read sentence.
    nmea_probe_reset(&uart2_baud_probe_state);

    // ESP_ERROR_CHECK aborts on driver errors; failing to set baud is not recoverable here.
    ESP_ERROR_CHECK(uart_set_baudrate(
        UART2_PORT,
        (uint32_t)UART2_BAUD_SCAN_RATES[uart2_baud_scan_state.index].baud_rate));
    // Drop bytes captured at the old baud rate before probing at the new one.
    ESP_ERROR_CHECK(uart_flush_input(UART2_PORT));
}

static void uart2_baud_scan_service(void)
{
    // Once a valid NMEA sentence is detected, keep the current UART2 baud rate.
    if (uart2_baud_scan_state.locked) {
        return;
    }

    const uint32_t dwell_ms =
        UART2_BAUD_SCAN_RATES[uart2_baud_scan_state.index].dwell_ms;

    // pdMS_TO_TICKS converts the dwell time to the same units used by xTaskGetTickCount().
    if ((xTaskGetTickCount() - uart2_baud_scan_state.started_at) >=
        pdMS_TO_TICKS(dwell_ms)) {
        uart2_baud_set(uart2_baud_scan_state.index + 1);
    }
}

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
// Include only MAC address spaces enabled for this ESP-IDF target/configuration.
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

    // The prefix identifies this product while preserving the interface-specific suffix.
    ESP_LOGW(TAG,
             "Applying per-interface MAC overrides for prefix %02x:%02x:%02x",
             CUSTOM_MAC_PREFIX[0],
             CUSTOM_MAC_PREFIX[1],
             CUSTOM_MAC_PREFIX[2]);

    for (size_t index = 0; index < sizeof(targets) / sizeof(targets[0]); index++) {
        // ESP_ERROR_CHECK intentionally stops boot on MAC API failures.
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

static void esp_spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
    switch (event) {
    case ESP_SPP_INIT_EVT:
        ESP_LOGI(TAG, "ESP_SPP_INIT_EVT: Starting server");
        // Publish the Classic Bluetooth name before making the device discoverable.
        ESP_ERROR_CHECK(esp_bt_gap_set_device_name(DEVICE_NAME));
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        esp_spp_start_srv(ESP_SPP_SEC_NONE, ESP_SPP_ROLE_SLAVE, 0, "hermes");
        break;

    case ESP_SPP_SRV_OPEN_EVT:
        ESP_LOGI(TAG, "Connection established, handle=%" PRIu32, param->srv_open.handle);
        current_spp_handle = param->srv_open.handle;
        is_spp_connected = true;
        is_spp_congested = false;
        // Enter RMC indicator mode from LED off; the first sent RMC turns it on.
        next_led_state_on = true;
        gpio_set_level(BLINK_GPIO, 0);
        // A new connection should not inherit bytes or parser state from an old one.
        reset_spp_tx_state();
        nmea_filter_reset(&nmea_filter_state);
        break;

    case ESP_SPP_CLOSE_EVT:
        ESP_LOGI(TAG, "Connection closed");
        is_spp_connected = false;
        is_spp_congested = false;
        current_spp_handle = 0;
        is_restart_pending = false;
        restart_requested_at = 0;
        // Normal state after disconnect is LED off forever until another RMC is sent.
        next_led_state_on = true;
        gpio_set_level(BLINK_GPIO, 0);
        // Drop unsent Bluetooth bytes because there is no active SPP handle anymore.
        reset_spp_tx_state();
        nmea_filter_reset(&nmea_filter_state);
        break;

    case ESP_SPP_CONG_EVT:
        // When congested, kick_spp_tx() waits before starting another esp_spp_write().
        is_spp_congested = param->cong.cong;
        break;

    case ESP_SPP_WRITE_EVT:
        // This callback confirms the previous esp_spp_write(); only success consumes bytes.
        is_spp_congested = param->write.cong;
        finish_spp_tx(param->write.status == ESP_SPP_SUCCESS);
        break;

    case ESP_SPP_DATA_IND_EVT:
        // Incoming SPP data is used only for control commands right now.
        handle_spp_control_command(param->data_ind.data, param->data_ind.len);
        break;

    default:
        break;
    }
}

static void esp_bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        // Log authentication result; pairing does not change the data path directly.
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Authentication success: %s", param->auth_cmpl.device_name);
        } else {
            ESP_LOGE(TAG, "Authentication failed, status=%d", param->auth_cmpl.stat);
        }
        break;

    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "Pairing request: auto-accepting confirmation");
        // This device has no UI, so SSP confirmation is accepted automatically.
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;

    case ESP_BT_GAP_PIN_REQ_EVT:
        // Some clients still ask for legacy PIN pairing.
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
    // NVS is required by the Bluetooth stack for keys and controller state.
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // Recreate NVS when the partition is full or was made by an incompatible version.
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    apply_prefixed_mac_addresses();

    // BLE is unused, so release that controller memory before enabling Classic BT.
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    // ESP_ERROR_CHECK makes initialization failures explicit instead of continuing half-started.
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));

    // Bluedroid hosts GAP pairing and SPP callbacks.
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    ESP_ERROR_CHECK(esp_bt_gap_register_callback(esp_bt_gap_cb));
    ESP_ERROR_CHECK(esp_spp_register_callback(esp_spp_cb));
    ESP_ERROR_CHECK(esp_spp_init(ESP_SPP_MODE_CB));

    esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
    // Configure IO capability used by Secure Simple Pairing.
    esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
}

static void setup_uart_port(uart_port_t port, int tx_pin, int rx_pin, int baud_rate)
{
    // Same driver setup is used for UART0 host serial and UART2 GPS serial.
    const uart_config_t uart_config = {
        .baud_rate = baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    // ESP_ERROR_CHECK is used because UART init failures leave the firmware unusable.
    ESP_ERROR_CHECK(uart_driver_install(port, UART_DRIVER_RX_BUFFER_SIZE, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(port, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(port, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_flush_input(port));
}

static int read_uart_bytes_now(uart_port_t port, uint8_t *buffer, size_t buffer_size)
{
    size_t buffered_len = 0;

    // Polling read: return immediately when there is no buffered UART data.
    if (uart_get_buffered_data_len(port, &buffered_len) != ESP_OK || buffered_len == 0) {
        return 0;
    }

    // Never read more than the caller-provided buffer can hold.
    if (buffered_len > buffer_size) {
        buffered_len = buffer_size;
    }

    return uart_read_bytes(port, buffer, buffered_len, 0);
}

static bool handle_uart0_rx(uint8_t *buffer, size_t buffer_size)
{
    const int read_len = read_uart_bytes_now(UART0_PORT, buffer, buffer_size);

    // false tells the main loop that no work was done, allowing it to sleep briefly.
    if (read_len <= 0) {
        return false;
    }

    log_io_buffer("UART0 RX", buffer, read_len);
    // UART0 mock input must behave like real antenna input: same NMEA filter, same LED logic.
    nmea_filter_feed(&nmea_filter_state, buffer, read_len);
    return true;
}

static bool handle_uart2_rx(uint8_t *buffer, size_t buffer_size)
{
    const int read_len = read_uart_bytes_now(UART2_PORT, buffer, buffer_size);

    // false tells the main loop that no work was done, allowing it to sleep briefly.
    if (read_len <= 0) {
        return false;
    }

    log_io_buffer("UART2 RX", buffer, read_len);

    // Until a valid NMEA sentence is found, UART2 data is used only for baud detection.
    if (!uart2_baud_scan_state.locked) {
        if (nmea_probe_feed(&uart2_baud_probe_state, buffer, read_len)) {
            // Lock the baud rate and feed the same bytes into the real HDOP filter.
            uart2_baud_scan_state.locked = true;
            nmea_filter_reset(&nmea_filter_state);
            nmea_filter_feed(&nmea_filter_state, buffer, read_len);
        }
        return true;
    }

    nmea_filter_feed(&nmea_filter_state, buffer, read_len);
    return true;
}

// -------------------------------------------------------------------------
// Main application
// -------------------------------------------------------------------------

void app_main(void)
{
    static uint8_t io_buffer[IO_CHUNK_SIZE];

    gpio_reset_pin(BLINK_GPIO);
    gpio_set_direction(BLINK_GPIO, GPIO_MODE_OUTPUT);

    // Startup indicator: blink 5 times, then hold the normal state with LED off.
    next_led_state_on = true;
    for (int index = 0; index < 5; index++) {
        gpio_set_level(BLINK_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(STARTUP_BLINK_INTERVAL_MS));
        gpio_set_level(BLINK_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(STARTUP_BLINK_INTERVAL_MS));
    }

    // Disable logs after the visible LED startup signal; logs are noisy on the serial bridge.
    esp_log_level_set("*", ESP_LOG_NONE);
    start_bluetooth();

    setup_uart_port(UART0_PORT, UART0_TX_PIN, UART0_RX_PIN, UART0_BAUD_RATE);
    setup_uart_port(UART2_PORT,
                    UART2_TX_PIN,
                    UART2_RX_PIN,
                    UART2_BAUD_SCAN_RATES[0].baud_rate);
    // Force the scanner to start at the first baud-rate entry.
    uart2_baud_scan_state.locked = false;
    uart2_baud_set(0);

    nmea_probe_reset(&uart2_baud_probe_state);
    nmea_filter_reset(&nmea_filter_state);

    while (1) {
        // Restart only after the acknowledgement has had a short chance to go out over SPP.
        if (is_restart_pending) {
            const TickType_t now = xTaskGetTickCount();

            // Compare FreeRTOS ticks; pdMS_TO_TICKS keeps the delay portable.
            if ((now - restart_requested_at) >= pdMS_TO_TICKS(SPP_RESET_DELAY_MS)) {
                esp_restart();
            }

            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        bool handled_io = handle_uart0_rx(io_buffer, sizeof(io_buffer));
        handled_io = handle_uart2_rx(io_buffer, sizeof(io_buffer)) || handled_io;

        // Keep scanning UART2 baud rates until the probe locks on valid NMEA.
        if (!uart2_baud_scan_state.locked) {
            uart2_baud_scan_service();
        }

        // Give the SPP queue a chance to start the next chunk after callbacks clear flags.
        kick_spp_tx();

        // If neither UART produced data, yield briefly instead of spinning the CPU.
        if (!handled_io) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
}
