#ifndef __VOLTIMETRO__
#include "Voltimetro.h"
#endif



#define VOLTIMETRO_BITWIDTH     ADC_BITWIDTH_12
#define VOLTIMETRO_ATTEN        ADC_ATTEN_DB_12   // ~0–3.9 V, adequado para divisor resistivo
#define VOLTIMETRO_CHANNEL      ADC_CHANNEL_0     // GPIO36 (ADC1_CH0)
#define VOLTIMETRO_UNIT         ADC_UNIT_1

Voltimetro::Voltimetro(float _r1, float _r2)
{
    r1 = _r1;
    r2 = _r2;

    // Fator do divisor resistivo: Vbat = Vadc * (R1+R2)/R2
    factor = (float)(r1 + r2) / (float)r2;

    // --------------------------------------------------
    // Inicializar unidade ADC em modo One-Shot
    // --------------------------------------------------
    adc_oneshot_unit_init_cfg_t init_cfg = {};
    init_cfg.unit_id = VOLTIMETRO_UNIT;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_cfg, &adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.bitwidth = VOLTIMETRO_BITWIDTH;
    chan_cfg.atten    = VOLTIMETRO_ATTEN;
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, VOLTIMETRO_CHANNEL, &chan_cfg));

    // --------------------------------------------------
    // Calibração (Line Fitting — suportada no ESP32)
    // --------------------------------------------------
    adc_cali_line_fitting_config_t cali_cfg = {};
    cali_cfg.unit_id  = VOLTIMETRO_UNIT;
    cali_cfg.atten    = VOLTIMETRO_ATTEN;
    cali_cfg.bitwidth = VOLTIMETRO_BITWIDTH;

    calibration_enabled =
        (adc_cali_create_scheme_line_fitting(&cali_cfg, &adc_cali_handle) == ESP_OK);
}

float Voltimetro::analogRead()
{
    int raw = 0, sum = 0;

    for (int i = 0; i < NO_OF_SAMPLES; i++) {
        adc_oneshot_read(adc_handle, VOLTIMETRO_CHANNEL, &raw);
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
    // analogRead() retorna mV → dividimos por 1000 para obter Volts
    return (analogRead() * factor) / 1000.0f;
}

void Voltimetro::perform_reading(void* pvParameters)
{
    // Reservado para uso futuro
}