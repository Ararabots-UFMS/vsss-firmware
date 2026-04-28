#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "driver/uart.h"
#include "driver/gpio.h"

#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#define TAG "TX_ESPNOW"

#define UART_PORT       UART_NUM_0
#define UART_TX_PIN     4
#define UART_RX_PIN     3
#define UART_BAUD       115200

#define BLINK_GPIO      GPIO_NUM_2

// MAC do robô
//uint8_t robot_mac[6] = {0x78, 0x21, 0x84, 0x8E, 0x3A, 0x04};
uint8_t broadcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ... (definições de UART e Queue) ...
#define PKT_SIZE 5 

// RX do Python: ID, opcode, L, R = 4 bytes
uint8_t uart_raw[4];
static QueueHandle_t uart_queue;
uint8_t final_pkt[PKT_SIZE];

static void wifi_init()
{
    // 1. Inicializa o stack de rede (Necessário)
    ESP_ERROR_CHECK(esp_netif_init());

    // 2. Cria o loop de eventos padrão (Necessário)
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // 3. Pega a configuração padrão do Wi-Fi
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    // 4. Inicializa o Wi-Fi
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // 5. Define o armazenamento (RAM, já que não vamos salvar)
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    // 6. Define o modo (STA é o modo padrão para ESP-NOW)
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    // 7. Inicia o Wi-Fi
    ESP_ERROR_CHECK(esp_wifi_start());

    // 8. AGORA, finalmente, podemos inicializar o ESP-NOW
    ESP_ERROR_CHECK(esp_now_init()); 

    // 9. O resto do seu código para adicionar o peer de broadcast
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, broadcast_mac, 6); 
    peer.ifidx = WIFI_IF_STA;
    peer.channel = 1; 
    peer.encrypt = false;

    ESP_ERROR_CHECK(esp_now_add_peer(&peer)); 
    ESP_LOGI(TAG, "Wi-Fi e ESP-NOW iniciados. Peer de Broadcast adicionado.");
}


static void uart_init()
{
    uart_config_t cfg = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    uart_driver_install(UART_PORT, 256, 0, 0, NULL, 0);
    uart_param_config(UART_PORT, &cfg);
    uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static void uart_reader_task(void *arg)
{
    while (1)
    {
        int len = uart_read_bytes(UART_PORT, uart_raw, 4, pdMS_TO_TICKS(5));

        if (len == 4)
        {
            xQueueSend(uart_queue, uart_raw, 0);
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

static void espnow_sender_task(void *arg)
{
    uint8_t rx[4];

    while (1)
    {
        // Espera receber 4 bytes da UART (do Python)
        if (xQueueReceive(uart_queue, rx, portMAX_DELAY))
        {
            // Monta o pacote final
            final_pkt[0] = 0;     // lixo (conforme seu código original)
            final_pkt[1] = rx[0]; // ID
            final_pkt[2] = rx[1]; // opcode
            final_pkt[3] = rx[2]; // L
            final_pkt[4] = rx[3]; // R

            // Envia o pacote para o endereço de BROADCAST
            esp_err_t status = esp_now_send(broadcast_mac, final_pkt, PKT_SIZE);

            ESP_LOGI(TAG, "BROADCAST TX → id=%d op=%d L=%d R=%d | %s",
                     final_pkt[1], final_pkt[2],
                     final_pkt[3], final_pkt[4],
                     esp_err_to_name(status));

            if (status == ESP_OK)
            {
                gpio_set_level(BLINK_GPIO, 1);
                vTaskDelay(pdMS_TO_TICKS(20));
                gpio_set_level(BLINK_GPIO, 0);
            }
        }
    }
}

void app_main()
{
    ESP_ERROR_CHECK(nvs_flash_init());

    gpio_reset_pin(BLINK_GPIO);
    gpio_set_direction(BLINK_GPIO, GPIO_MODE_OUTPUT);

    uart_queue = xQueueCreate(10, sizeof(uart_raw));

    wifi_init();
   
    uart_init();

    xTaskCreate(uart_reader_task, "uart_reader", 4096, NULL, 10, NULL);
    xTaskCreate(espnow_sender_task, "espnow_sender", 4096, NULL, 8, NULL);

    ESP_LOGI(TAG, "Transmissor iniciado!");
}
