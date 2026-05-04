#ifndef _DEFINITIONS_H
#define _DEFINITIONS_H

#include <math.h>
#include <stdint.h>
#include "driver/ledc.h"
#include "esp_err.h"
#include "driver/gpio.h"

// Should debug?
#if CONFIG_DEBUG_MODE
#define DEBUG
#endif

// Robot name and tag for debug
#define SPP_TAG         "ROBOT_TESTER"
#define SPP_SERVER_NAME "SPP_SERVER"
#define DEVICE_NAME     "ROBOT_TESTER"

// PARSER OPCODES
#define SET_MOTOR_CODE              0 // 0000 0000
#define SET_ANGLE_CORRECTION_CODE   1 // 0001 0000
#define SET_PID_CODE                2 // 0010 0000
#define SET_SPIN_CODE               3 // 0011 0000
// END PARSER OPCODES

// GYROSCOPE CONSTANTS
#define GYRO_SDA_PIN        GPIO_NUM_16
#define GYRO_SCL_PIN        GPIO_NUM_5
#define GYRO_CLOCK_SPEED    400000
#define GYRO_INT_PIN        4
#define GYRO_SAMPLE_RATE    250
// END GYROSCOPE CONSTANTS

// MOTOR CLASS CONSTANTS
#define PWM_FREQ            20000
#define HORARIO             1
#define ANTIHORARIO         0

#define AIN1                    GPIO_NUM_26
#define AIN2                    GPIO_NUM_25
#define PWMA                    GPIO_NUM_32
#define MOTOR_PWM_CHANNEL_A     LEDC_CHANNEL_1
#define BIN1                    GPIO_NUM_27
#define BIN2                    GPIO_NUM_14
#define PWMB                    GPIO_NUM_12
#define MOTOR_PWM_CHANNEL_B     LEDC_CHANNEL_2
#define MOTOR_PWM_TIMER         LEDC_TIMER_1
#define MOTOR_PWM_BIT_NUM       LEDC_TIMER_8_BIT
#define MOTOR_TASK_STACK        8192
#define MOTOR_MAX_EN_SPEED      70
#define MOTOR_ACCELERATION      15
// END MOTOR CLASS CONSTANTS

// VOLTIMETER
#define DEFAULT_VREF            1100
#define NO_OF_SAMPLES           64
#define SPEAKER_PIN             GPIO_NUM_19
#define LED_PIN                 GPIO_NUM_22
#define R1                      100150
#define R2                      9910
#define V_MIN                   10.000f
#define MEASURE_TIME            60000   // ms
#define VOLTIMETER_TASK_STACK   2048
// END VOLTIMETER

// MISC
// #define HARDWARE_ACCELERATION
#define HIGH        1
#define LOW         0

// FIX: controle de tipo separado em 3 valores distintos para evitar colisão
// OLD_CONTROL  = velocidades diretas L/R vindas do parser (SET_MOTOR_CODE)
// NEW_CONTROL  = correção de ângulo com PID + gyro (SET_ANGLE_CORRECTION_CODE)
// PIDCONTROL é o valor comparado em motor_control_task para entrar no branch PID.
// Mantemos NEW_CONTROL == PIDCONTROL pois são o mesmo branch, mas agora
// estão declarados explicitamente para evitar confusão.
#define OLD_CONTROL     1   // controle direto L/R
#define NEW_CONTROL     0   // controle com PID + ângulo
#define PIDCONTROL      0   // valor usado em motor_control_task para o branch PID
// END MISC

#define BUZZER_TIME     20000000
#define NO_CONEC_TIME   35000000
#define GIRO_TIME        800000

#define DUTY_CYCLE_5    0.05f
#define DUTY_CYCLE_10   0.1f
#define DUTY_CYCLE_30   0.3f
#define DUTY_CYCLE_40   0.4f
#define DUTY_CYCLE_50   0.5f
#define DUTY_CYCLE_60   0.6f
#define DUTY_CYCLE_80   0.8f
#define DUTY_CYCLE_90   0.9f
#define DUTY_CYCLE_100  1.0f

#define FREQ_1      1.0f
#define FREQ_2      0.5f
#define FREQ_3      0.33f
#define FREQ_4      0.25f
#define FREQ_6      0.1667f
#define FREQ_8      0.125f
#define FREQ_10     0.1f
#define FREQ_12     0.0833f

#define CORE_ZERO           0
#define CORE_ONE            1
#define DEFAULT_TASK_SIZE   512

#define BT_TIME     100000

#define PIDERRO     0.5f

#endif


#ifndef __STRUCTS__
#define __STRUCTS__

typedef struct motorPackage {
    uint8_t theta           = 0;  // Ângulo alvo (graus)
    uint8_t speed_l         = 0;  // Velocidade roda esquerda
    uint8_t wheels_direction = 0; // Direção: 0=frente 1=esq 2=dir 3=trás
    uint8_t speed_r         = 0;  // Velocidade roda direita
    uint8_t control_type    = 1;  // OLD_CONTROL=1 / NEW_CONTROL(PID)=0
    // FIX: rotation_direction agora é int8_t para suportar -1 (CCW), 0, +1 (CW)
    int8_t  rotation_direction = 0; // -1=anti-horário  0=nenhum  +1=horário
    unsigned long int packetID = 0;
} motorPackage;

typedef struct controlPackage {
    float KP = 0.0f;
    float KI = 0.0f;
    float KD = 0.0f;
} controlPackage;

#endif