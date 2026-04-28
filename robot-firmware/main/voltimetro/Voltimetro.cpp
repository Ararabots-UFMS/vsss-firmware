#ifndef __VOLTIMETRO__
#include "Voltimetro.h"
#endif

#define DEFAULT_BITWIDTH    ADC_BITWIDTH_12
#define DEFAULT_ATTEN       ADC_ATTEN_DB_12     // substituindo o DB_11
#define DEFAULT_CHANNEL     ADC_CHANNEL_0       // GPIO36 (ADC1_CH0)
#define DEFAULT_UNIT        ADC_UNIT_1

Voltimetro::Voltimetro(float _r1, float _r2)
{
    r1 = _r1;
    r2 = _r2;

    // fator do divisor resistivo
    factor = (float)(r1 + r2) / (float)r2;

    // ---------------------------
    // Inicializar ADC One-Shot
    // ---------------------------
    adc_oneshot_unit_init_cfg_t init_config = {};
    init_config.unit_id = DEFAULT_UNIT;

    adc_oneshot_new_unit(&init_config, &adc_handle);

    adc_oneshot_chan_cfg_t config = {};
    config.bitwidth = DEFAULT_BITWIDTH;
    config.atten    = DEFAULT_ATTEN;

    adc_oneshot_config_channel(adc_handle, DEFAULT_CHANNEL, &config);

    // ---------------------------
    // Ativar Calibração nova
    // ---------------------------
    adc_cali_line_fitting_config_t cali_config = {};
    cali_config.unit_id  = DEFAULT_UNIT;
    cali_config.atten    = DEFAULT_ATTEN;
    cali_config.bitwidth = DEFAULT_BITWIDTH;

    if (adc_cali_create_scheme_line_fitting(&cali_config, &adc_cali_handle) == ESP_OK) {
        calibration_enabled = true;
    } else {
        calibration_enabled = false;
    }
}

float Voltimetro::analogRead()
{
    int raw = 0;
    int sum = 0;

    for (int i = 0; i < NO_OF_SAMPLES; i++) {
        adc_oneshot_read(adc_handle, DEFAULT_CHANNEL, &raw);
        sum += raw;
    }

    raw = sum / NO_OF_SAMPLES;

    int voltage_mv = raw;
    if (calibration_enabled) {
        adc_cali_raw_to_voltage(adc_cali_handle, raw, &voltage_mv);
    }

    return (float)voltage_mv;
}

float Voltimetro::getVoltage()
{
    return (analogRead() * factor) / 1000.0f;
}

void Voltimetro::perform_reading(void *pvParameters)
{
    // ainda não usado
}
