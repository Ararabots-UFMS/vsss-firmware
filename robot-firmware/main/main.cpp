
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_netif.h"

// --- Definições ---
static const char *TAG = "ROBOT_FIRMWARE";

// --- Definições de Pinos ---
const gpio_num_t pin_PWMA = GPIO_NUM_32; // Motor A (Direito)
const gpio_num_t pin_AIN1 = GPIO_NUM_26;
const gpio_num_t pin_AIN2 = GPIO_NUM_25;
const gpio_num_t pin_PWMB = GPIO_NUM_12; // Motor B (Esquerdo)
const gpio_num_t pin_BIN1 = GPIO_NUM_27;
const gpio_num_t pin_BIN2 = GPIO_NUM_14;
const gpio_num_t pin_STBY = GPIO_NUM_13;
const gpio_num_t pin_Buzzer = GPIO_NUM_19;

// LED Onboard para status de "ligado"
#define LED_PIN GPIO_NUM_2
int idRobo = 3;
// --- Configurações do PWM ---
const int freq_PWM = 1000;
const ledc_channel_t canal_PWMA = LEDC_CHANNEL_0;
const ledc_channel_t canal_PWMB = LEDC_CHANNEL_1;
const int resolucao_PWM = 8;
#define RES_PWM    LEDC_TIMER_8_BIT
#define CANAL_BUZZ LEDC_CHANNEL_2 

// --- Configurações ESPNOW ---
uint8_t controller_mac[] = {0xB4, 0xE6, 0x2D, 0xB5, 0xA8, 0xC9};

// --- Protótipos de Função ---
void wifi_init();
void espnow_init();
void init_hardware();
void buzzer_tone(int freq, int duration_ms);
void play_startup_sound();
void set_motors(uint8_t opcode, uint8_t speedL, uint8_t speedR);
// <--- CORREÇÃO 1: Assinatura do callback atualizada
void on_data_recv(const esp_now_recv_info *info, const uint8_t *data, int len);


/**
 * @brief Inicializa WiFi em modo STA para ESP-NOW
 */
void wifi_init() {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "WiFi inicializado em modo STA.");
}

/**
 * @brief Inicializa ESP-NOW como receptor
 */
void espnow_init() {
    ESP_ERROR_CHECK(esp_now_init());
    // A chamada agora bate com o protótipo da função
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_data_recv));
    ESP_LOGI(TAG, "ESP-NOW inicializado.");

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, controller_mac, 6);
    peerInfo.channel = 0;
    peerInfo.ifidx = WIFI_IF_STA;
    peerInfo.encrypt = false;
    
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao adicionar peer (controle)");
    } else {
        ESP_LOGI(TAG, "Peer (controle) adicionado com sucesso.");
    }
}

/**
 * @brief Configura todos os pinos de motor, PWM e buzzer
 */
void init_hardware() {
    // --- Configuração dos Pinos de Controle dos Motores (GPIO) ---
    // (A sintaxe .campo = valor funcionou aqui, então vamos manter)
    gpio_config_t io_config_motors = {
        .pin_bit_mask = (1ULL << pin_AIN1) | (1ULL << pin_AIN2) | (1ULL << pin_BIN1) | (1ULL << pin_BIN2) | (1ULL << pin_STBY),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_config_motors);
    gpio_set_level(pin_STBY, 0);

    // <--- CORREÇÃO 2: Alterada a inicialização das structs LEDC para o modo C++
    
    // --- Configuração dos Pinos PWM dos Motores ---
    ledc_timer_config_t timer_pwm_motors = {}; // Zera a struct
    timer_pwm_motors.speed_mode       = LEDC_HIGH_SPEED_MODE;
    timer_pwm_motors.duty_resolution  = (ledc_timer_bit_t)resolucao_PWM;
    timer_pwm_motors.timer_num        = LEDC_TIMER_1;
    timer_pwm_motors.freq_hz          = freq_PWM;
    timer_pwm_motors.clk_cfg          = LEDC_AUTO_CLK;
    ledc_timer_config(&timer_pwm_motors);

    ledc_channel_config_t ch_pwm_a = {}; // Zera a struct
    ch_pwm_a.speed_mode = LEDC_HIGH_SPEED_MODE;
    ch_pwm_a.channel    = canal_PWMA;
    ch_pwm_a.timer_sel  = LEDC_TIMER_1;
    ch_pwm_a.gpio_num   = (int)pin_PWMA; // O campo .gpio_num é 'int'
    ch_pwm_a.duty       = 0;
    ch_pwm_a.hpoint     = 0;
    ledc_channel_config(&ch_pwm_a);

    ledc_channel_config_t ch_pwm_b = {}; // Zera a struct
    ch_pwm_b.speed_mode = LEDC_HIGH_SPEED_MODE;
    ch_pwm_b.channel    = canal_PWMB;
    ch_pwm_b.timer_sel  = LEDC_TIMER_1;
    ch_pwm_b.gpio_num   = (int)pin_PWMB; // O campo .gpio_num é 'int'
    ch_pwm_b.duty       = 0;
    ch_pwm_b.hpoint     = 0;
    ledc_channel_config(&ch_pwm_b);

    // --- Configuração do Buzzer ---
    ledc_timer_config_t timer_buzzer = {}; // Zera a struct
    timer_buzzer.speed_mode       = LEDC_HIGH_SPEED_MODE;
    timer_buzzer.duty_resolution  = RES_PWM;
    timer_buzzer.timer_num        = LEDC_TIMER_0;
    timer_buzzer.freq_hz          = 2000;
    timer_buzzer.clk_cfg          = LEDC_AUTO_CLK;
    ledc_timer_config(&timer_buzzer);

    ledc_channel_config_t ch_buzzer = {}; // Zera a struct
    ch_buzzer.speed_mode = LEDC_HIGH_SPEED_MODE;
    ch_buzzer.channel    = CANAL_BUZZ;
    ch_buzzer.timer_sel  = LEDC_TIMER_0;
    ch_buzzer.gpio_num   = (int)pin_Buzzer; // O campo .gpio_num é 'int'
    ch_buzzer.duty       = 0;
    ch_buzzer.hpoint     = 0;
    ledc_channel_config(&ch_buzzer);

    // --- Configuração do LED de Status ---
    gpio_reset_pin(LED_PIN);
    gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(LED_PIN, 1); // Acende o LED para indicar "ligado"

    ESP_LOGI(TAG, "Hardware (Motores, Buzzer, LED) inicializado.");
}

/**
 * @brief Toca um tom no buzzer
 */
void buzzer_tone(int freq, int duration_ms) {
    if (freq == 0) {
        ledc_set_duty(LEDC_HIGH_SPEED_MODE, CANAL_BUZZ, 0);
        ledc_update_duty(LEDC_HIGH_SPEED_MODE, CANAL_BUZZ);
        vTaskDelay(duration_ms / portTICK_PERIOD_MS);
        return;
    }
    
    ledc_set_freq(LEDC_HIGH_SPEED_MODE, LEDC_TIMER_0, freq);
    ledc_set_duty(LEDC_HIGH_SPEED_MODE, CANAL_BUZZ, 128); // 50% duty cycle
    ledc_update_duty(LEDC_HIGH_SPEED_MODE, CANAL_BUZZ);

    vTaskDelay(duration_ms / portTICK_PERIOD_MS);

    ledc_set_duty(LEDC_HIGH_SPEED_MODE, CANAL_BUZZ, 0);
    ledc_update_duty(LEDC_HIGH_SPEED_MODE, CANAL_BUZZ);
}

/**
 * @brief Toca um som simples de inicialização
 */
void play_startup_sound() {
    ESP_LOGI(TAG, "Tocando som de inicialização...");
    buzzer_tone(500, 100);
    vTaskDelay(50 / portTICK_PERIOD_MS);
    buzzer_tone(750, 100);
    vTaskDelay(50 / portTICK_PERIOD_MS);
    buzzer_tone(1000, 100);
}

/**
 * @brief Define a direção e velocidade dos motores
 */
void set_motors(uint8_t opcode, uint8_t speedL, uint8_t speedR) {
    
    if (opcode == 0 && speedL == 0 && speedR == 0) {
        gpio_set_level(pin_STBY, 0); 
        ledc_set_duty(LEDC_HIGH_SPEED_MODE, canal_PWMA, 0);
        ledc_set_duty(LEDC_HIGH_SPEED_MODE, canal_PWMB, 0);
    } else {
        gpio_set_level(pin_STBY, 1); 

        switch (opcode) {
            case 0: // Frente (L>=0, R>=0)
                
                 gpio_set_level(pin_AIN1, 0); gpio_set_level(pin_AIN2, 1);
                gpio_set_level(pin_BIN1, 1); gpio_set_level(pin_BIN2, 0);
                break;
            case 3: // Ré (L<=0, R<=0)
                
                gpio_set_level(pin_AIN1, 1); gpio_set_level(pin_AIN2, 0);
                gpio_set_level(pin_BIN1, 0); gpio_set_level(pin_BIN2, 1);
                break;
            case 2: // Virar Direita (L>=0, R<=0)
                gpio_set_level(pin_AIN1, 1); gpio_set_level(pin_AIN2, 0);
                gpio_set_level(pin_BIN1, 1); gpio_set_level(pin_BIN2, 0);
                break;
            case 1: // Virar Esquerda (L<=0, R>=0)
                gpio_set_level(pin_AIN1, 0); gpio_set_level(pin_AIN2, 1);
                gpio_set_level(pin_BIN1, 0); gpio_set_level(pin_BIN2, 1);
                break;
        }

        ledc_set_duty(LEDC_HIGH_SPEED_MODE, canal_PWMA, speedR);
        ledc_set_duty(LEDC_HIGH_SPEED_MODE, canal_PWMB, speedL);
    }

    ledc_update_duty(LEDC_HIGH_SPEED_MODE, canal_PWMA);
    ledc_update_duty(LEDC_HIGH_SPEED_MODE, canal_PWMB);
}

/**
 * @brief Callback chamado quando dados ESP-NOW são recebidos
 * // <--- CORREÇÃO 1: Assinatura da função atualizada
 */
void on_data_recv(const esp_now_recv_info *info, const uint8_t *data, int len) {
    
   

    if (len < 5) {
        ESP_LOGW(TAG, "Pacote recebido muito curto: %d bytes", len);
        return;
    }
    uint8_t IDrcv = data[1];
    if (IDrcv == idRobo){
        uint8_t opcode = data[2];
        uint8_t speedL = data[3];
        uint8_t speedR = data[4];
    
        // ESP_LOGI(TAG, "CMD: op=%d, L=%d, R=%d", opcode, speedL, speedR);
        set_motors(opcode, speedL, speedR);
    }
}


/**
 * @brief Função principal
 */
extern "C" void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    init_hardware();
    play_startup_sound();

    wifi_init();
    espnow_init();

    ESP_LOGI(TAG, "Robô pronto! Aguardando comandos via ESP-NOW...");
}