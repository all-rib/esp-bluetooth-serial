#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_bt_device.h"
#include "esp_spp_api.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_vfs_dev.h"
#include "esp_task_wdt.h"

#define TAG "HERMES_LOCK"
#define DEVICE_NAME "hermes_lock"

// UART Configuration
#define BLINK_GPIO GPIO_NUM_2
#define UART_PORT UART_NUM_0
#define BUF_SIZE 256
#define MAX_SEND_LEN 100
#define SEND_RATE_LIMIT_HZ 5
#define RX_BUF_SIZE 1024 // Larger buffer to handle split packets

// #define ENABLE_NMEA_PROCESSING

#ifdef ENABLE_NMEA_PROCESSING
// NMEA Protocol Definitions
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

// Select the protocols to send
#define ENABLED_NMEA_PROTOCOLS NMEA_RECOMMENDED 
#endif

// Bluetooth Globals
static uint32_t current_spp_handle = 0;
static bool is_spp_connected = false;
#ifdef ENABLE_NMEA_PROCESSING
static uint8_t bt_rx_buffer[RX_BUF_SIZE];
static int bt_rx_len = 0;
static int process_and_send_nmea_to_uart(const uint8_t *in_data, int in_len);
#endif

// -------------------------------------------------------------------------
// Bluetooth Callbacks
// -------------------------------------------------------------------------

static void update_device_name_with_mac(void) {
    const uint8_t *mac = esp_bt_dev_get_address();
    if (mac) {
        char name[32];
        snprintf(name, sizeof(name), "HERMES_%02X%02X", mac[4], mac[5]);
        esp_bt_dev_set_device_name(name);
        ESP_LOGI(TAG, "Device name set to: %s", name);
    } else {
        esp_bt_dev_set_device_name(DEVICE_NAME);
    }
}

static void esp_spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
    switch (event) {
    case ESP_SPP_INIT_EVT:
        ESP_LOGI(TAG, "ESP_SPP_INIT_EVT: Starting server");
        update_device_name_with_mac();
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        esp_spp_start_srv(ESP_SPP_SEC_NONE, ESP_SPP_ROLE_SLAVE, 0, "hermes");
        break;

    case ESP_SPP_SRV_OPEN_EVT:
        ESP_LOGI(TAG, "Connection Established! Handle: %" PRIu32, param->srv_open.handle);
        current_spp_handle = param->srv_open.handle;
        is_spp_connected = true;
        break;

    case ESP_SPP_CLOSE_EVT:
        ESP_LOGI(TAG, "Connection Closed");
        is_spp_connected = false;
        current_spp_handle = 0;
        break;

    case ESP_SPP_DATA_IND_EVT:
#ifdef ENABLE_NMEA_PROCESSING
        if (bt_rx_len + param->data_ind.len <= RX_BUF_SIZE) {
            memcpy(bt_rx_buffer + bt_rx_len, param->data_ind.data, param->data_ind.len);
            bt_rx_len += param->data_ind.len;
            
            int consumed = process_and_send_nmea_to_uart(bt_rx_buffer, bt_rx_len);
            
            if (consumed < bt_rx_len) {
                memmove(bt_rx_buffer, bt_rx_buffer + consumed, bt_rx_len - consumed);
            }
            bt_rx_len -= consumed;
        }
#else
        uart_write_bytes(UART_PORT, (const char *)param->data_ind.data, param->data_ind.len);
#endif
        break;

    default:
        break;
    }
}

static void esp_bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param) {
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Authentication Success: %s", param->auth_cmpl.device_name);
        } else {
            ESP_LOGE(TAG, "Authentication Failed, Status: %d", param->auth_cmpl.stat);
        }
        break;

    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "Pairing Request: Accepting user confirmation automatically");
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
// Helper Functions
// -------------------------------------------------------------------------

#ifdef ENABLE_NMEA_PROCESSING
// Processes the input buffer and sends valid NMEA sentences directly via SPP.
// Returns the number of bytes consumed from in_data.
static int process_and_send_nmea(uint32_t handle, const uint8_t *in_data, int in_len) {
    int consumed = 0;
    int i = 0;

    while (i < in_len) {
        // 1. Find Start of Sentence
        if (in_data[i] != '$') {
            i++;
            consumed = i; // Discard garbage immediately
            continue;
        }

        // 2. Find End of Sentence (Newline)
        int end = i + 1;
        while (end < in_len && in_data[end] != '\n') {
            end++;
        }

        // If no newline found, we have an incomplete packet at the end of the buffer.
        // Stop processing and return 'consumed' so the rest is saved for next time.
        if (end >= in_len) {
            break;
        }

        // 3. Check Protocol (Optimized: Direct char compare is faster than strncmp)
        if (i + 5 < end) { // Ensure enough length for type check
            bool keep = false;
            const char *t = (const char *)&in_data[i + 3]; // Type starts after "$GP"
            
            if (ENABLED_NMEA_PROTOCOLS == NMEA_ALL) keep = true;
            else if (ENABLED_NMEA_PROTOCOLS != NMEA_NONE) {
                switch (t[0]) {
                    case 'G':
                        switch (t[1]) {
                            case 'G': if (t[2] == 'A') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_GGA); break;
                            case 'L': if (t[2] == 'L') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_GLL); break;
                            case 'S':
                                if      (t[2] == 'A') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_GSA);
                                else if (t[2] == 'V') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_GSV);
                                break;
                        }
                        break;
                    case 'R':
                        if (t[1]=='M' && t[2]=='C') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_RMC);
                        break;
                    case 'V':
                        if (t[1]=='T' && t[2]=='G') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_VTG);
                        break;
                }
            }
            
            if (keep) {
                // Zero-copy send: Point directly to the buffer
                const uint8_t *send_ptr = in_data + i;
                int total_len = end - i + 1;
                int sent = 0;

                while (sent < total_len) {
                    int chunk = total_len - sent;
                    if (chunk > MAX_SEND_LEN) chunk = MAX_SEND_LEN;

                    esp_spp_write(handle, chunk, (uint8_t *)send_ptr + sent);
                    sent += chunk;
                    
                    // Rate limit per chunk
                    vTaskDelay(pdMS_TO_TICKS(1000 / SEND_RATE_LIMIT_HZ));
                }
            }
        }
        
        // Advance past this sentence
        i = end + 1;
        consumed = i;
    }
    return consumed;
}

// Processes the input buffer and sends valid NMEA sentences directly via UART.
// Returns the number of bytes consumed from in_data.
static int process_and_send_nmea_to_uart(const uint8_t *in_data, int in_len) {
    int consumed = 0;
    int i = 0;

    while (i < in_len) {
        // 1. Find Start of Sentence
        if (in_data[i] != '$') {
            i++;
            consumed = i; // Discard garbage immediately
            continue;
        }

        // 2. Find End of Sentence (Newline)
        int end = i + 1;
        while (end < in_len && in_data[end] != '\n') {
            end++;
        }

        // If no newline found, we have an incomplete packet at the end of the buffer.
        // Stop processing and return 'consumed' so the rest is saved for next time.
        if (end >= in_len) {
            break;
        }

        // 3. Check Protocol (Optimized: Direct char compare is faster than strncmp)
        if (i + 5 < end) { // Ensure enough length for type check
            bool keep = false;
            const char *t = (const char *)&in_data[i + 3]; // Type starts after "$GP"
            
            if (ENABLED_NMEA_PROTOCOLS == NMEA_ALL) keep = true;
            else if (ENABLED_NMEA_PROTOCOLS != NMEA_NONE) {
                switch (t[0]) {
                    case 'G':
                        switch (t[1]) {
                            case 'G': if (t[2] == 'A') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_GGA); break;
                            case 'L': if (t[2] == 'L') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_GLL); break;
                            case 'S':
                                if      (t[2] == 'A') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_GSA);
                                else if (t[2] == 'V') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_GSV);
                                break;
                        }
                        break;
                    case 'R':
                        if (t[1]=='M' && t[2]=='C') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_RMC);
                        break;
                    case 'V':
                        if (t[1]=='T' && t[2]=='G') keep = (ENABLED_NMEA_PROTOCOLS & NMEA_VTG);
                        break;
                }
            }
            
            if (keep) {
                uart_write_bytes(UART_PORT, (const char *)(in_data + i), end - i + 1);
            }
        }
        
        // Advance past this sentence
        i = end + 1;
        consumed = i;
    }
    return consumed;
}
#endif

// -------------------------------------------------------------------------
// Initialization Functions
// -------------------------------------------------------------------------

void start_bluetooth(void) {
	esp_err_t ret = nvs_flash_init();
	if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_ERROR_CHECK(nvs_flash_erase());
		ret = nvs_flash_init();
	}
	ESP_ERROR_CHECK(ret);

	// Release BLE memory to save RAM since you only need Classic SPP
	ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

	esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
	
	// Use CLASSIC_BT to match the SPP requirements and avoid INVALID_ARG
	ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
	
	ESP_ERROR_CHECK(esp_bluedroid_init());
	ESP_ERROR_CHECK(esp_bluedroid_enable());
	ESP_ERROR_CHECK(esp_bt_gap_register_callback(esp_bt_gap_cb));
	ESP_ERROR_CHECK(esp_spp_register_callback(esp_spp_cb));
	ESP_ERROR_CHECK(esp_spp_init(ESP_SPP_MODE_CB));

	// Security remains the same
	esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
	esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
	esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
}

void setup_uart(void) {
    uart_config_t uart_config = {
        .baud_rate = 38400,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_config));
    esp_vfs_dev_uart_use_driver(UART_PORT);
}

// -------------------------------------------------------------------------
// Main Application
// If you connect the antenna on RX0 and TX0, just turn the esp on, and as soon as the antenna receives anything, it will transmit through bluetooth
// -------------------------------------------------------------------------

void app_main(void) {
    start_bluetooth();
    setup_uart();
    
    gpio_reset_pin(BLINK_GPIO);
    gpio_set_direction(BLINK_GPIO, GPIO_MODE_OUTPUT);

    ESP_LOGI(TAG, "System Initialized. Waiting for Bluetooth connection...");

#ifdef ENABLE_NMEA_PROCESSING
    static uint8_t rx_buffer[RX_BUF_SIZE];
    static int rx_len = 0;
#else
    uint8_t *data = (uint8_t *) malloc(RX_BUF_SIZE);
#endif

    while (1) {
        if (!is_spp_connected) {
            // LOCKED STATE
            // Blink LED
            static int led_state = 0;
            gpio_set_level(BLINK_GPIO, led_state);
            led_state = !led_state;

            // Print status every 1 second
            printf("Waiting connection\n");
            
            // Clear UART buffer (discard data)
            uart_flush_input(UART_PORT);
#ifdef ENABLE_NMEA_PROCESSING
            rx_len = 0;
#endif
            vTaskDelay(pdMS_TO_TICKS(1000));
        } 
        else {
            gpio_set_level(BLINK_GPIO, 1);
            // CONNECTED STATE
            
#ifdef ENABLE_NMEA_PROCESSING
            // 1. Read into the end of the existing buffer
            int read_len = uart_read_bytes(UART_PORT, rx_buffer + rx_len, RX_BUF_SIZE - rx_len, 20 / portTICK_PERIOD_MS);
            
            if (read_len > 0) {
                rx_len += read_len;
                
                // 2. Process and send directly (Zero Copy)
                int consumed = process_and_send_nmea(current_spp_handle, rx_buffer, rx_len);

                // 4. Shift remaining data (incomplete packet) to start of buffer
                if (consumed < rx_len) {
                    memmove(rx_buffer, rx_buffer + consumed, rx_len - consumed);
                }
                rx_len -= consumed;
            }
#else
            // 1. Read new data (up to buffer size to catch full lines)
            int len = uart_read_bytes(UART_PORT, data, RX_BUF_SIZE, 20 / portTICK_PERIOD_MS);
            
            if (len > 0) {
                // Find the last complete line (most recent)
                int end = -1;
                int start = -1;

                // Search backwards for newline
                for (int i = len - 1; i >= 0; i--) {
                    if (data[i] == '\n') {
                        end = i;
                        break;
                    }
                }

                if (end != -1) {
                    for (int i = end; i >= 0; i--) {
                        if (data[i] == '$') {
                            start = i;
                            break;
                        }
                    }
                }

                if (start != -1 && end != -1) {
                    int line_len = end - start + 1;
                    if (line_len > MAX_SEND_LEN) line_len = MAX_SEND_LEN;

                    esp_spp_write(current_spp_handle, line_len, &data[start]);
                    vTaskDelay(pdMS_TO_TICKS(1000 / SEND_RATE_LIMIT_HZ));
                }
            }
#endif
        }
    }
#ifndef ENABLE_NMEA_PROCESSING
    free(data);
#endif
}