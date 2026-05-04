#include "Motors.h"
#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "sdkconfig.h"
#include "driver/mcpwm_prelude.h"
#include "soc/mcpwm_reg.h"
#include "soc/mcpwm_struct.h"
#include "esp_timer.h"
#include "esp_log.h"

Motor::Motor(gpio_num_t _in1, gpio_num_t _in2, gpio_num_t _pwmPin, ledc_channel_t _pwmChannel)
{
  in1        = _in1;
  in2        = _in2;
  pwmPin     = _pwmPin;
  pwmChannel = _pwmChannel;

  // FIX: structs zeradas com = {} para evitar lixo de memória nos campos não setados
  ledc_timer_config_t ledc_timer = {};
  ledc_timer.speed_mode      = LEDC_HIGH_SPEED_MODE;
  ledc_timer.duty_resolution = MOTOR_PWM_BIT_NUM;
  ledc_timer.timer_num       = MOTOR_PWM_TIMER;
  ledc_timer.freq_hz         = PWM_FREQ;
  ledc_timer.clk_cfg         = LEDC_AUTO_CLK;

  ledc_channel_config_t ledc_channel = {};
  ledc_channel.gpio_num   = pwmPin;
  ledc_channel.speed_mode = LEDC_HIGH_SPEED_MODE;
  ledc_channel.channel    = pwmChannel;
  ledc_channel.intr_type  = LEDC_INTR_DISABLE;
  ledc_channel.timer_sel  = MOTOR_PWM_TIMER;
  ledc_channel.duty       = 0;
  ledc_channel.hpoint     = 0;

  // FIX: timer configurado ANTES do canal (canal depende do timer já existir)
  ESP_ERROR_CHECK( ledc_timer_config(&ledc_timer) );
  ESP_ERROR_CHECK( ledc_channel_config(&ledc_channel) );

  esp_rom_gpio_pad_select_gpio(in1);
  gpio_set_direction(in1, GPIO_MODE_OUTPUT);

  esp_rom_gpio_pad_select_gpio(in2);
  gpio_set_direction(in2, GPIO_MODE_OUTPUT);

  init();
}

void Motor::init()
{
  gpio_set_level(in1, HIGH);
  gpio_set_level(in2, HIGH);
  ESP_ERROR_CHECK( ledc_set_duty(LEDC_HIGH_SPEED_MODE, pwmChannel, 0) );
  ESP_ERROR_CHECK( ledc_update_duty(LEDC_HIGH_SPEED_MODE, pwmChannel) );
  sentidoAtual   = -1;
  currentSpeed   = 0;
  lastEnableTime = esp_timer_get_time();
}

void Motor::enable(unsigned char _pwm, bool sentido)
{
  if (sentidoAtual != -1 && sentido != sentidoAtual)
  {
    init();
  }

  unsigned char pwm = _pwm;

  #ifdef HARDWARE_ACCELERATION
    if (_pwm > currentSpeed)
    {
      pwm = currentSpeed;
      if (currentSpeed == 0)
      {
        pwm = (_pwm < MOTOR_MAX_EN_SPEED) ? _pwm : MOTOR_MAX_EN_SPEED;
        updateTime(esp_timer_get_time());
      }
      else
      {
        float tNow  = esp_timer_get_time();
        float deltaT = tNow - lastEnableTime;
        if (deltaT >= 50000)
        {
          updateTime(tNow);
          pwm = (currentSpeed + MOTOR_ACCELERATION >= _pwm) ? _pwm : pwm + MOTOR_ACCELERATION;
        }
      }
    }
    currentSpeed = pwm;
  #endif

  gpio_set_level(in1,  sentido);
  gpio_set_level(in2, !sentido);
  ESP_ERROR_CHECK( ledc_set_duty(LEDC_HIGH_SPEED_MODE, pwmChannel, pwm) );
  ESP_ERROR_CHECK( ledc_update_duty(LEDC_HIGH_SPEED_MODE, pwmChannel) );

  sentidoAtual = sentido;
}

void Motor::updateTime(int64_t t)
{
  lastEnableTime = t;
}

unsigned char Motor::speed()
{
  return currentSpeed;
}