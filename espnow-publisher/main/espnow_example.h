#ifndef ARARA_PAYLOAD_H
#define ARARA_PAYLOAD_H

#include <stdint.h>
#include <string.h>
#include "sdkconfig.h"

// ---------------------------------------------------------
// Configuração do Wi-Fi via menuconfig
// ---------------------------------------------------------
#if CONFIG_ESPNOW_WIFI_MODE_STATION
    #define ESPNOW_WIFI_MODE WIFI_MODE_STA
    #define ESPNOW_WIFI_IF   ESP_IF_WIFI_STA
#else
    #define ESPNOW_WIFI_MODE WIFI_MODE_AP
    #define ESPNOW_WIFI_IF   ESP_IF_WIFI_AP
#endif

#define IS_BROADCAST_ADDR(addr) \
    (memcmp(addr, s_example_broadcast_mac, ESP_NOW_ETH_ALEN) == 0)

// ---------------------------------------------------------
// Password definido no menuconfig
// IMPORTANTE: CONFIG_PAYLOAD_PASSWORD é string literal C.
// Ex: "abc123"
// sizeof() inclui o '\0', então subtraímos -1.
// ---------------------------------------------------------
#define PAYLOAD_PASSWORD        CONFIG_PAYLOAD_PASSWORD
#define PAYLOAD_PASSWORD_LEN   (sizeof(CONFIG_PAYLOAD_PASSWORD) - 1)

// ---------------------------------------------------------
// Tamanho da área de payload dos robôs
// ---------------------------------------------------------
#define ROBOT_PAYLOAD_TOTAL_SIZE \
    (CONFIG_ROBOTS_IN_WIFI_PKG * CONFIG_MIN_PKG_SIZE)

// ---------------------------------------------------------
// Tipos utilizados no ESPNOW
// ---------------------------------------------------------

// Pacote SEM senha (somente os dados dos robôs)
typedef uint8_t arara_only_payload_t[
    ROBOT_PAYLOAD_TOTAL_SIZE
];

// Pacote COM senha (dados + password)
typedef uint8_t arara_payload_t[
    ROBOT_PAYLOAD_TOTAL_SIZE + PAYLOAD_PASSWORD_LEN
];

#endif // ARARA_PAYLOAD_H
