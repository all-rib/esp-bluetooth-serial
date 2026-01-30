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
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "HERMES_LOCK"
#define DEVICE_NAME "hermes_lock"

// UART Configuration
#define UART_PORT UART_NUM_0
#define BUF_SIZE 1024

// Bluetooth Globals
static uint32_t current_spp_handle = 0;
static bool is_spp_connected = false;

// -------------------------------------------------------------------------
// Bluetooth Callbacks
// -------------------------------------------------------------------------

static void esp_spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
    switch (event) {
    case ESP_SPP_INIT_EVT:
        ESP_LOGI(TAG, "ESP_SPP_INIT_EVT: Starting server");
        esp_bt_dev_set_device_name(DEVICE_NAME);
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        esp_spp_start_srv(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_SLAVE, 0, "hermes");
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
}

// -------------------------------------------------------------------------
// Main Application
// If you connect the antenna on RX0 and TX0, just turn the esp on, and as soon as the antenna receives anything, it will transmit through bluetooth
// -------------------------------------------------------------------------

void app_main(void) {
    start_bluetooth();
    setup_uart();

    ESP_LOGI(TAG, "System Initialized. Waiting for Bluetooth connection...");

    uint8_t *data = (uint8_t *) malloc(BUF_SIZE);

    while (1) {
        if (!is_spp_connected) {
            // LOCKED STATE
            // Print status every 1 second
            printf("waiting connection\n");
            
            // Clear UART buffer (discard data)
            size_t buffered_len;
            uart_get_buffered_data_len(UART_PORT, &buffered_len);
            if (buffered_len > 0) {
                uart_read_bytes(UART_PORT, data, BUF_SIZE, 0);
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        } 
        else {
            // CONNECTED STATE
            // Read with short timeout (20ms) for responsiveness
            int len = uart_read_bytes(UART_PORT, data, BUF_SIZE - 1, 20 / portTICK_PERIOD_MS);
            
            if (len > 0) {
                data[len] = '\0'; // Null-terminate
                printf("sending: %s\n", (char *)data);
                esp_spp_write(current_spp_handle, len, data);
            }
        }
    }
    free(data);
}