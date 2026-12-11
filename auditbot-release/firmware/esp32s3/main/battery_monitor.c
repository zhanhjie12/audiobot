#include "battery_monitor.h"
#include "battery_voltage.h"
#include "battery_alarm.h"
#include "buzzer_pattern.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Yahboom's active buzzer on GPIO46 is active high. */
#define BUZZER_GPIO GPIO_NUM_46

static portMUX_TYPE status_lock = portMUX_INITIALIZER_UNLOCKED;
static battery_monitor_status_t latest = {
    .raw = -1, .adc_mv = -1, .voltage = NAN, .error = ESP_ERR_INVALID_STATE,
};
static bool started;
static uint8_t pending_beeps;
static uint32_t beep_requests;

static void battery_monitor_task(void *arg)
{
    (void)arg;
    battery_alarm_t alarm = {0};
    buzzer_pattern_t pattern = {0};
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        battery_monitor_status_t sample = {.ready = true};
        sample.error = battery_voltage_read(&sample.raw, &sample.adc_mv, &sample.voltage);
        bool on = battery_alarm_update(&alarm, sample.error == ESP_OK ? sample.voltage : NAN);
        sample.low = alarm.low;
        portENTER_CRITICAL(&status_lock);
        if (pending_beeps && !alarm.low && sample.error == ESP_OK) {
            if (buzzer_pattern_start(&pattern, pending_beeps)) beep_requests++;
        }
        pending_beeps = 0;
        bool reply_on = buzzer_pattern_update(&pattern, alarm.low || sample.error != ESP_OK);
        sample.beep_busy = pattern.remaining != 0;
        sample.beep_requests = beep_requests;
        portEXIT_CRITICAL(&status_lock);
        on = on || reply_on;
        esp_err_t gpio_err = gpio_set_level(BUZZER_GPIO, on);
        sample.buzzer_on = on && gpio_err == ESP_OK;
        sample.ready = gpio_err == ESP_OK;
        portENTER_CRITICAL(&status_lock);
        latest = sample;
        portEXIT_CRITICAL(&status_lock);
        /* Runs independently of micro-ROS, including while waiting for its Agent. */
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(BATTERY_ALARM_SAMPLE_MS));
    }
}

esp_err_t battery_monitor_start(void)
{
    if (started) return ESP_OK;
    esp_err_t err = gpio_set_level(BUZZER_GPIO, 0);
    if (err != ESP_OK) return err;
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << BUZZER_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&config);
    if (err != ESP_OK) return err;
    err = battery_voltage_init();
    if (err != ESP_OK) return err;
    if (xTaskCreate(battery_monitor_task, "battery_monitor", 3072, NULL, 2, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    started = true;
    return ESP_OK;
}

void battery_monitor_get_status(battery_monitor_status_t *status)
{
    if (status == NULL) return;
    portENTER_CRITICAL(&status_lock);
    *status = latest;
    portEXIT_CRITICAL(&status_lock);
}

bool battery_monitor_beep(uint8_t count)
{
    portENTER_CRITICAL(&status_lock);
    bool accepted = started && latest.ready && latest.error == ESP_OK &&
        !latest.low && !latest.beep_busy && !pending_beeps && count >= 1 && count <= 3;
    if (accepted) {
        pending_beeps = count;
        latest.beep_busy = true;
    }
    portEXIT_CRITICAL(&status_lock);
    return accepted;
}
