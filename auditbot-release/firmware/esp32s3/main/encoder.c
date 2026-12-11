#include "encoder.h"

#include <stdbool.h>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "esp_attr.h"

#define ENCODER_PCNT_HIGH_LIMIT 10000
#define ENCODER_PCNT_LOW_LIMIT (-10000)
#define ENCODER_GLITCH_NS 1000

typedef struct {
    int a_gpio;
    int b_gpio;
    pcnt_unit_handle_t unit;
    pcnt_channel_handle_t channel_a;
    pcnt_channel_handle_t channel_b;
    volatile int64_t accumulated;
    portMUX_TYPE lock;
} encoder_hw_t;

static encoder_hw_t encoders[ENCODER_COUNT] = {
    {6, 7, NULL, NULL, NULL, 0, portMUX_INITIALIZER_UNLOCKED},
    {47, 48, NULL, NULL, NULL, 0, portMUX_INITIALIZER_UNLOCKED},
    {11, 12, NULL, NULL, NULL, 0, portMUX_INITIALIZER_UNLOCKED},
    {1, 2, NULL, NULL, NULL, 0, portMUX_INITIALIZER_UNLOCKED},
};
static bool encoder_ready;

static bool IRAM_ATTR encoder_watch_callback(pcnt_unit_handle_t unit,
                                   const pcnt_watch_event_data_t *event_data,
                                   void *user_ctx)
{
    encoder_hw_t *encoder = (encoder_hw_t *)user_ctx;
    (void)unit;
    if (encoder == NULL || event_data == NULL) {
        return false;
    }
    portENTER_CRITICAL_ISR(&encoder->lock);
    encoder->accumulated += event_data->watch_point_value;
    portEXIT_CRITICAL_ISR(&encoder->lock);
    (void)pcnt_unit_clear_count(encoder->unit);
    return false;
}

static esp_err_t configure_gpio(int gpio)
{
    gpio_config_t config = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&config);
}

static esp_err_t configure_encoder(encoder_hw_t *encoder)
{
    esp_err_t err = configure_gpio(encoder->a_gpio);
    if (err != ESP_OK) return err;
    err = configure_gpio(encoder->b_gpio);
    if (err != ESP_OK) return err;

    pcnt_unit_config_t unit_config = {
        .high_limit = ENCODER_PCNT_HIGH_LIMIT,
        .low_limit = ENCODER_PCNT_LOW_LIMIT,
        .flags.accum_count = false,
    };
    err = pcnt_new_unit(&unit_config, &encoder->unit);
    if (err != ESP_OK) return err;

    pcnt_chan_config_t channel_a_config = {
        .edge_gpio_num = encoder->a_gpio,
        .level_gpio_num = encoder->b_gpio,
    };
    err = pcnt_new_channel(encoder->unit, &channel_a_config,
                           &encoder->channel_a);
    if (err != ESP_OK) return err;

    pcnt_chan_config_t channel_b_config = {
        .edge_gpio_num = encoder->b_gpio,
        .level_gpio_num = encoder->a_gpio,
    };
    err = pcnt_new_channel(encoder->unit, &channel_b_config,
                           &encoder->channel_b);
    if (err != ESP_OK) return err;

    /* Both edges of both phases provide full quadrature decoding. */
    err = pcnt_channel_set_edge_action(encoder->channel_a,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    if (err != ESP_OK) return err;
    err = pcnt_channel_set_level_action(encoder->channel_a,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    if (err != ESP_OK) return err;
    err = pcnt_channel_set_edge_action(encoder->channel_b,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    if (err != ESP_OK) return err;
    err = pcnt_channel_set_level_action(encoder->channel_b,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    if (err != ESP_OK) return err;

    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = ENCODER_GLITCH_NS,
    };
    err = pcnt_unit_set_glitch_filter(encoder->unit, &filter_config);
    if (err != ESP_OK) return err;
    err = pcnt_unit_add_watch_point(encoder->unit, ENCODER_PCNT_HIGH_LIMIT);
    if (err != ESP_OK) return err;
    err = pcnt_unit_add_watch_point(encoder->unit, ENCODER_PCNT_LOW_LIMIT);
    if (err != ESP_OK) return err;

    pcnt_event_callbacks_t callbacks = {.on_reach = encoder_watch_callback};
    err = pcnt_unit_register_event_callbacks(encoder->unit, &callbacks,
                                             encoder);
    if (err != ESP_OK) return err;
    err = pcnt_unit_clear_count(encoder->unit);
    if (err != ESP_OK) return err;
    err = pcnt_unit_enable(encoder->unit);
    if (err != ESP_OK) return err;
    return pcnt_unit_start(encoder->unit);
}

esp_err_t encoder_init(void)
{
    if (encoder_ready) return ESP_OK;
    for (int i = 0; i < ENCODER_COUNT; ++i) {
        esp_err_t err = configure_encoder(&encoders[i]);
        if (err != ESP_OK) return err;
    }
    encoder_ready = true;
    return ESP_OK;
}

int64_t encoder_get_count(encoder_id_t id)
{
    if (!encoder_ready || id < 0 || id >= ENCODER_COUNT) return 0;
    encoder_hw_t *encoder = &encoders[id];
    int hardware_count = 0;
    portENTER_CRITICAL(&encoder->lock);
    (void)pcnt_unit_get_count(encoder->unit, &hardware_count);
    int64_t count = encoder->accumulated + hardware_count;
    portEXIT_CRITICAL(&encoder->lock);
    return count;
}

void encoder_get_all_counts(int64_t counts[ENCODER_COUNT])
{
    if (counts == NULL) return;
    for (int i = 0; i < ENCODER_COUNT; ++i) {
        counts[i] = encoder_get_count((encoder_id_t)i);
    }
}

esp_err_t encoder_clear_count(encoder_id_t id)
{
    if (!encoder_ready || id < 0 || id >= ENCODER_COUNT) {
        return ESP_ERR_INVALID_STATE;
    }
    encoder_hw_t *encoder = &encoders[id];
    portENTER_CRITICAL(&encoder->lock);
    encoder->accumulated = 0;
    esp_err_t err = pcnt_unit_clear_count(encoder->unit);
    portEXIT_CRITICAL(&encoder->lock);
    return err;
}

void encoder_clear_all(void)
{
    for (int i = 0; i < ENCODER_COUNT; ++i) {
        (void)encoder_clear_count((encoder_id_t)i);
    }
}
