#ifndef __VOLTIMETRO__
#define __VOLTIMETRO__

#include <stdio.h>
#include <stdlib.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "definitions.h"

class Voltimetro
{
protected:
    unsigned long int r1;
    unsigned long int r2;
    float factor;

    adc_oneshot_unit_handle_t adc_handle;
    adc_cali_handle_t adc_cali_handle;
    bool calibration_enabled = false;

    float analogRead();

public:
    Voltimetro(float _r1, float _r2);
    float getVoltage();
    void perform_reading(void*);
};

#endif
