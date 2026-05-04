#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "time.h"
#include "sys/time.h"
#include "driver/mcpwm_prelude.h"
#include "driver/gpio.h"
#include <stdio.h>
#include <math.h>

#include "PIDController.h"

#include "espnow.h"


#include "Motors.h"
#include "Voltimetro.h"
#include "definitions.h"
#include "Utils.h"


#define PIDCONTROL 0
#define PI         3.14159265359
#define DEG2RAD    0.01745329251

struct motorPackage motor_package;
struct controlPackage control_package;
Motor motor_left  = Motor(AIN1, AIN2, PWMA, MOTOR_PWM_CHANNEL_A);
Motor motor_right = Motor(BIN1, BIN2, PWMB, MOTOR_PWM_CHANNEL_B);

uint8_t lastTheta     = -1;
uint8_t lastDirection = -1;
uint8_t lastSpeed     = -1;

float yaw;

SemaphoreHandle_t yawSemaphore         = xSemaphoreCreateBinary();
SemaphoreHandle_t motorPackageSemaphore = xSemaphoreCreateBinary();

TaskHandle_t motorTaskHandler;

PIDCONTROLLER pid_controller = PIDCONTROLLER(3, 0, 0.5);

void readYawFromGyro(float *_yaw)
{
  if (xSemaphoreTake(yawSemaphore, 1.0 / portTICK_PERIOD_MS) == pdTRUE) {
    *_yaw = yaw;
    xSemaphoreGive(yawSemaphore);
  }
}

void writeYawFromGyro(float *_yaw)
{
  if (xSemaphoreTake(yawSemaphore, 1.0 / portTICK_PERIOD_MS) == pdTRUE) {
    yaw = *_yaw;
    xSemaphoreGive(yawSemaphore);
  }
}

void readMotorPackage(motorPackage *p)
{
  if (xSemaphoreTake(motorPackageSemaphore, 1.0 / portTICK_PERIOD_MS) == pdTRUE) {
    *p = motor_package;
    xSemaphoreGive(motorPackageSemaphore);
  }
}

void writeMotorPackage(motorPackage *p)
{
  if (xSemaphoreTake(motorPackageSemaphore, 1.0 / portTICK_PERIOD_MS) == pdTRUE) {
    motor_package = *p;
    xSemaphoreGive(motorPackageSemaphore);
  }
}



void motor_control_task(void *pvParameter)
{
  unsigned long int lastPacket = 0;
  float myYaw, diff, pid, lSpeed, rSpeed;
  float speed = 0;
  bool lDirection, rDirection;
  motorPackage myMotorPackage;

  while (1)
  {
    auto notificationValue = ulTaskNotifyTake(pdFALSE, (TickType_t)portMAX_DELAY);

    if (notificationValue > 0)
    {
      readMotorPackage(&myMotorPackage);

      if (myMotorPackage.control_type != PIDCONTROL)
      {
   
        #ifdef DEBUG
          ESP_LOGI("MOTOR", "LEFT WHEEL SPEED: %u",  myMotorPackage.speed_l);
          ESP_LOGI("MOTOR", "RIGHT WHEEL SPEED: %u", myMotorPackage.speed_r);
        #endif
        motor_left.enable(myMotorPackage.speed_l,  myMotorPackage.wheels_direction >> 1);
        motor_right.enable(myMotorPackage.speed_r, myMotorPackage.wheels_direction & 1);
      }
      else
      {

        readYawFromGyro(&myYaw);

        if (myMotorPackage.packetID != lastPacket)
        {
          lastPacket = myMotorPackage.packetID;
          diff = (myMotorPackage.rotation_direction == 1)
                   ? myMotorPackage.theta
                   : -(float)myMotorPackage.theta;
          pid_controller.setGoal(myYaw + diff);
          speed = myMotorPackage.speed_l;
        }

        pid_controller.updateReading(myYaw);
        pid = pid_controller.control();

        if (myMotorPackage.wheels_direction == 0) // frente
        {
          lSpeed = speed - pid;
          rSpeed = speed + pid;
        }
        else // ré
        {
          lSpeed = speed + pid;
          rSpeed = speed - pid;
        }

        lDirection = (lSpeed < 0)
          ? (~(myMotorPackage.wheels_direction >> 1) & 0x01)
          :  ((myMotorPackage.wheels_direction >> 1) & 0x01);
        rDirection = (rSpeed < 0)
          ? (~myMotorPackage.wheels_direction & 0x01)
          :  (myMotorPackage.wheels_direction & 0x01);

        lSpeed = fabs(lSpeed);
        rSpeed = fabs(rSpeed);

        lSpeed = lSpeed <= 255 ? lSpeed : 255;
        rSpeed = rSpeed <= 255 ? rSpeed : 255;

        #ifdef DEBUG
          ESP_LOGI("PID CONTROLLER", "my Yaw %f  Goal Yaw %f", myYaw, pid_controller.goal_());
          ESP_LOGI("PID CONTROLLER", "LSPEED %f  RSPEED %f",   lSpeed, rSpeed);
        #endif

        motor_left.enable((unsigned char)lSpeed,  lDirection);
        motor_right.enable((unsigned char)rSpeed, rDirection);
      }
    }
  }
}

void voltimetro_task(void *pvParameters)
{
  Voltimetro voltimetro(R1, R2);

  esp_rom_gpio_pad_select_gpio(SPEAKER_PIN);
  gpio_set_direction(SPEAKER_PIN, GPIO_MODE_OUTPUT);

  #ifdef DEBUG
    ESP_LOGI("VOLTIMETRO", "Initialized");
  #endif

  float measure;
  while (1)
  {
    measure = voltimetro.getVoltage();
    if (measure < V_MIN)
    {
      enable(SPEAKER_PIN, DUTY_CYCLE_30, FREQ_12, BUZZER_TIME);
    }
    else
    {
      gpio_set_level(SPEAKER_PIN, LOW);
      gpio_set_level(LED_PIN,     LOW);
    }
    vTaskDelay(MEASURE_TIME / portTICK_PERIOD_MS);
  }
}

extern "C" {
  void app_main();
}

void app_main()
{
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
  {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  // FIX BUG 3: motorPackageSemaphore inicializado aqui para que
  // readMotorPackage/writeMotorPackage não travem na primeira chamada.
  // yawSemaphore é dado em gyro_task quando o gyro estiver ativo;
  // como o gyro está desabilitado, também inicializamos aqui.
  xSemaphoreGive(motorPackageSemaphore);
  xSemaphoreGive(yawSemaphore);

  #if CONFIG_BT_ENABLED
    setup_bluetooth();
  #else
    setup_esp_now();
  #endif

  pid_controller.load_params();

  vTaskDelay(200 / portTICK_PERIOD_MS);

  // Para reativar o gyro, descomentar o bloco abaixo e reimplementar gyro_task:
  // auto g = xTaskCreatePinnedToCore(gyro_task, "gyro_task",
  //                  4 * DEFAULT_TASK_SIZE, NULL, 2, NULL, CORE_ONE);
  // if (g != pdPASS) ESP_LOGE("GYRO", "Error creating thread, ERR_CODE: #%X", g);

  auto x = xTaskCreate(voltimetro_task, "voltimetro", VOLTIMETER_TASK_STACK, NULL, 1, NULL);
  if (x != pdPASS)
  {
    ESP_LOGE("VOLTIMETER", "Error creating thread, ERR_CODE: #%X", x);
  }

  x = xTaskCreatePinnedToCore(motor_control_task, "motor_control_task",
                               MOTOR_TASK_STACK, NULL, 3, &motorTaskHandler, CORE_ONE);
  if (x != pdPASS)
  {
    ESP_LOGE("MOTORS", "Error creating thread, ERR_CODE: #%X", x);
  }
}