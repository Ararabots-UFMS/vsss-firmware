#ifndef __VOLTIMETRO__
#define __VOLTIMETRO__


//#include <Arduino.h>
#include <stdio.h>
#include <stdlib.h>
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "definitions.h"

class Voltimetro
{
  protected:
    // Valor resistor 1 divisor de tensão
    unsigned long int r1;
    // Valor resistor 2 divisor de tensão
    unsigned long int r2;
    // Fator de conversão
    float factor;
    uint32_t  adc_reading;
    float read_Voltage;

    adc_oneshot_unit_handle_t adc_handle;
    adc_cali_handle_t adc_cali_handle;
    bool calibration_enabled;

    float analogRead();

  public:
    // Método construtor da classe
    Voltimetro( float _r1, float _r2 );
    // Retorna a tensão da bateria
    float getVoltage();
    void perform_reading(void*);
};
#endif
