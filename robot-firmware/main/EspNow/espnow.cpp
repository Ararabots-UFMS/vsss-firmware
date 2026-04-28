
#include <stdlib.h>
#include <time.h>
#include <string.h>
#include <assert.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"

#include "nvs_flash.h"
#include "esp_random.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_crc.h"

#include "espnow.h"
#include "esp_private/wifi.h"
#include "definitions.h"
#include "Utils.h"

#define ESPNOW_MAXDELAY 512

static const char *TAG = "espnow_example";

/* removi package_index/last_package_index da lógica central,
   mantenho as variáveis apenas por compatibilidade se necessário */
static int package_index = -1, last_package_index = -1;

static QueueHandle_t s_example_espnow_queue = NULL;

// MAC de controle já não é necessário para processar pacotes,
// mas deixei a definição caso queira manter peer específico.
static uint8_t s_specific_controller_mac[ESP_NOW_ETH_ALEN] = {0x24, 0x6F, 0x28, 0xAA, 0xBB, 0xCC};
static uint8_t own_mac[ESP_NOW_ETH_ALEN];
TaskHandle_t led_handle = NULL;

/* Inicialização do Wi-Fi (mantive sua versão defensiva) */
static void example_wifi_init(void)
{
    esp_err_t ret;

    ret = esp_netif_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init failed: %s", esp_err_to_name(ret));
        return;
    }

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_event_loop_create_default failed: %s", esp_err_to_name(ret));
        return;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(ret));
        return;
    }

    ret = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_set_storage returned %s", esp_err_to_name(ret));
        // continua mesmo assim
    }

    ret = esp_wifi_set_mode(ESPNOW_WIFI_MODE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_set_mode failed: %s", esp_err_to_name(ret));
        return;
    }

    ret = esp_wifi_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start failed: %s", esp_err_to_name(ret));
        return;
    }

    ret = esp_wifi_set_channel(CONFIG_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_set_channel returned: %s", esp_err_to_name(ret));
    }

#if CONFIG_ESPNOW_ENABLE_LONG_RANGE
    ret = esp_wifi_set_protocol(ESPNOW_WIFI_IF,
            WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_set_protocol returned: %s", esp_err_to_name(ret));
    }
#endif

    ESP_LOGI(TAG, "example_wifi_init done");
}

/* checa password no início do payload */
inline bool password_cmp(const uint8_t *data){
    for(int i = 0; i < (int)(sizeof(CONFIG_PAYLOAD_PASSWORD)-1); ++i) {
        if(data[i] != CONFIG_PAYLOAD_PASSWORD[i]) return false;
    }
    return true;
}

/* função de callback — apenas valida tamanho + password e coloca na fila */
static void example_espnow_recv_cb(const uint8_t *mac_addr, const uint8_t *data, int len)
{
    arara_only_payload_t evt;

    if (mac_addr == NULL || data == NULL || len != sizeof(arara_payload_t)) {
        ESP_LOGE(TAG, "Receive cb arg error (mac/data/len) -> mac=%p data=%p len=%d expected=%d",
                 mac_addr, data, len, (int)sizeof(arara_payload_t));
        return;
    }

    ESP_LOGI(TAG, "Received packet from %02X:%02X:%02X:%02X:%02X:%02X len=%d",
        mac_addr[0], mac_addr[1], mac_addr[2],
        mac_addr[3], mac_addr[4], mac_addr[5], len);

    // Dump do pacote (hex) para debug
    for (int i = 0; i < len; i += 16) {
        int line_len = (len - i) > 16 ? 16 : (len - i);
        char line[80] = {0};
        for (int j = 0; j < line_len; ++j) {
            char tmp[4];
            sprintf(tmp, "%02X ", data[i + j]);
            strcat(line, tmp);
        }
        ESP_LOGI(TAG, "%s", line);
    }

    // valida password no prefixo
    if (!password_cmp(data)) {
        ESP_LOGW(TAG, "Password mismatch - pacote descartado");
        return;
    }

    // copia apenas a parte útil (somente a porção "only payload")
    memcpy(&evt, &data[sizeof(CONFIG_PAYLOAD_PASSWORD)-1], sizeof(arara_only_payload_t));

    if (s_example_espnow_queue == NULL) {
        ESP_LOGW(TAG, "recv_cb: queue not ready, dropping packet");
        return;
    }

    if (xQueueSend(s_example_espnow_queue, &evt, (TickType_t)ESPNOW_MAXDELAY) != pdTRUE) {
        ESP_LOGW(TAG, "Send receive queue fail");
    } else {
        ESP_LOGI(TAG, "Pacote empilhado para processamento");
    }
}

/* Task que processa pacotes vindos da fila
   - agora processamos TODOS os slots do pacote (0..CONFIG_ROBOTS_IN_WIFI_PKG-1)
   - cada slot é passado para parser_params com offset +2, como antes
   - há log para cada slot processado
*/
static void example_espnow_task(void *pvParameter)
{
    arara_only_payload_t evt;
    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(TAG, "example_espnow_task started");

    // indica startup (led + buzzer)
    led_handle = enable(LED_PIN, DUTY_CYCLE_40, FREQ_2, 0);
    enable(SPEAKER_PIN, DUTY_CYCLE_50, FREQ_12, BT_TIME);

    while (1) {
        if (s_example_espnow_queue == NULL) {
            ESP_LOGE(TAG, "example_espnow_task: queue NULL, aborting task");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        if (xQueueReceive(s_example_espnow_queue, &evt, portMAX_DELAY) == pdTRUE) {
            ESP_LOGI(TAG, "Processing packet from queue");

            // curto blink para indicar recepção e iniciar processamento
            gpio_set_level(LED_PIN, 1);
            vTaskDelay(pdMS_TO_TICKS(20));
            gpio_set_level(LED_PIN, 0);

            // Processa todos os slots do pacote
            for (int slot = 0; slot < CONFIG_ROBOTS_IN_WIFI_PKG; ++slot) {
                const uint8_t *slot_ptr = (uint8_t*)&evt[slot * CONFIG_MIN_PKG_SIZE];

                // Log do começo do slot (2 primeiros bytes e dois campos chave)
                ESP_LOGI(TAG, "Slot %d: first bytes: %02X %02X ... (offset %d)",
                         slot, slot_ptr[0], slot_ptr[1], slot * CONFIG_MIN_PKG_SIZE);

                // Mantendo lógica original: parser_params espera offset +2
                parser_params((uint8_t*)&evt[slot * CONFIG_MIN_PKG_SIZE + 2]);
            }

            // Atualiza índices (mantive por compatibilidade)
            last_package_index = package_index;
        }
    }
}

/* Inicialização do subsystem ESPNOW */
static esp_err_t example_espnow_init(void)
{
    esp_err_t ret = ESP_OK;

    s_example_espnow_queue = xQueueCreate(CONFIG_ROBOTS_IN_WIFI_PKG, sizeof(arara_only_payload_t));
    if (s_example_espnow_queue == NULL) {
        ESP_LOGE(TAG, "Create queue fail");
        return ESP_FAIL;
    }

    // Initialize ESPNOW
    ret = esp_now_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_now_init failed: %s", esp_err_to_name(ret));
        vQueueDelete(s_example_espnow_queue);
        s_example_espnow_queue = NULL;
        return ret;
    }

    ret = esp_now_register_recv_cb((esp_now_recv_cb_t)example_espnow_recv_cb);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_now_register_recv_cb failed: %s", esp_err_to_name(ret));
        esp_now_deinit();
        vQueueDelete(s_example_espnow_queue);
        s_example_espnow_queue = NULL;
        return ret;
    }

#if CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE
    ret = esp_now_set_wake_window(65535);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_now_set_wake_window returned: %s", esp_err_to_name(ret));
    }
#endif

    // Set primary master key
    ret = esp_now_set_pmk((uint8_t *)CONFIG_ESPNOW_PMK);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_now_set_pmk returned: %s", esp_err_to_name(ret));
        // não é fatal, continua
    }

    // NÃO dependemos mais do peer->peer_addr para aceitar pacotes:
    // Se quiser, pode adicionar peer específico (mas não é necessário quando validamos payload)
    esp_now_peer_info_t peer = {};
    peer.channel = CONFIG_ESPNOW_CHANNEL;
    peer.ifidx = ESPNOW_WIFI_IF;
    peer.encrypt = false;
    memcpy(peer.peer_addr, s_specific_controller_mac, ESP_NOW_ETH_ALEN);
    ret = esp_now_add_peer(&peer);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_now_add_peer returned: %s", esp_err_to_name(ret));
        // continua mesmo assim
    }

    // create task
    BaseType_t x = xTaskCreate(example_espnow_task, "example_espnow_task", 4096, NULL, 4, NULL);
    if (x != pdPASS) {
        ESP_LOGE(TAG, "Failed to create example_espnow_task");
        esp_now_deinit();
        vQueueDelete(s_example_espnow_queue);
        s_example_espnow_queue = NULL;
        return ESP_FAIL;
    }

#if CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE
    ret = esp_now_set_wake_window(65535);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_now_set_wake_window returned: %s", esp_err_to_name(ret));
    }
#endif

    ESP_LOGI(TAG, "example_espnow_init done");
    return ESP_OK;
}

void setup_esp_now(void)
{
    // NVS init: try to init, se precisar erase trata.
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "nvs_flash_init returned %s", esp_err_to_name(ret));
        // continua mesmo assim, mas é recomendado corrigir
    }

    example_wifi_init();

    if (esp_read_mac(own_mac, ESP_MAC_WIFI_STA) != ESP_OK) {
        ESP_LOGW(TAG, "esp_read_mac failed");
    } else {
        ESP_LOGI(TAG, "Own MAC: %02X:%02X:%02X:%02X:%02X:%02X",
                 own_mac[0], own_mac[1], own_mac[2],
                 own_mac[3], own_mac[4], own_mac[5]);
    }

    if (example_espnow_init() != ESP_OK) {
        ESP_LOGE(TAG, "example_espnow_init failed");
    }
}
