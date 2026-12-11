#include "battery_voltage.h"

#include <math.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

/* Yahboom original microROS board: GPIO3 = ADC1 channel 2, 4.03:1 divider.
 * https://www.yahboom.net/public/upload/upload-html/1711444085/Battery%20voltage%20detection.html */
#define BATTERY_CHANNEL ADC_CHANNEL_2
#define BATTERY_ATTENUATION ADC_ATTEN_DB_12

static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t calibration;

esp_err_t battery_voltage_init(void)
{
    if (adc != NULL) return ESP_OK;
    adc_oneshot_unit_init_cfg_t unit = {.unit_id = ADC_UNIT_1};
    esp_err_t err = adc_oneshot_new_unit(&unit, &adc);
    if (err != ESP_OK) return err;
    adc_oneshot_chan_cfg_t channel = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = BATTERY_ATTENUATION,
    };
    err = adc_oneshot_config_channel(adc, BATTERY_CHANNEL, &channel);
    if (err != ESP_OK) {
        (void)adc_oneshot_del_unit(adc);
        adc = NULL;
        return err;
    }
    adc_cali_curve_fitting_config_t config = {
        .unit_id = ADC_UNIT_1,
        .chan = BATTERY_CHANNEL,
        .atten = BATTERY_ATTENUATION,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    /* Raw readings remain usable if this chip has no calibration data. */
    if (adc_cali_create_scheme_curve_fitting(&config, &calibration) != ESP_OK) {
        calibration = NULL;
    }
    return ESP_OK;
}

esp_err_t battery_voltage_read(int *raw, int *millivolts, double *voltage)
{
    if (raw == NULL || millivolts == NULL || voltage == NULL) return ESP_ERR_INVALID_ARG;
    *raw = -1;
    *millivolts = -1;
    *voltage = NAN;
    if (adc == NULL) return ESP_ERR_INVALID_STATE;
    int sample;
    esp_err_t err = adc_oneshot_read(adc, BATTERY_CHANNEL, &sample);
    if (err != ESP_OK) return err;
    *raw = sample;
    if (calibration == NULL) return ESP_ERR_NOT_SUPPORTED;
    err = adc_cali_raw_to_voltage(calibration, sample, millivolts);
    if (err == ESP_OK) *voltage = (double)*millivolts * 4.03 / 1000.0;
    return err;
}
