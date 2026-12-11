#include "motor_control.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "drive_controller.h"
#include "encoder.h"
#include "mecanum_geometry.h"
#include "motor_board.h"

#define MOTOR_PERIOD_MS 10
#define MOTOR_PWM_MAX 1023U
#define MOTOR_TASK_PRIORITY (CONFIG_MICRO_ROS_APP_TASK_PRIO + 1)

_Static_assert(ENCODER_COUNT == DRIVE_WHEELS, "Motor and encoder counts must match");
_Static_assert(pdMS_TO_TICKS(MOTOR_PERIOD_MS) > 0, "RTOS tick rate must support 100 Hz");
_Static_assert(MOTOR_TASK_PRIORITY < configMAX_PRIORITIES, "Motor task priority too high");

static const char *TAG = "motor";
static const motor_pin_config_t pins[DRIVE_WHEELS] = MOTOR_BOARD_PINS;
static const int encoder_sign[DRIVE_WHEELS] = MECANUM_ENCODER_SIGNS;
static drive_controller_t controller;
static SemaphoreHandle_t controller_mutex;
static bool ready;
static bool pwm_configured[8];
static bool enable_configured;
static int output_sign[DRIVE_WHEELS];
static motor_control_status_t status;
static int64_t last_command_us;

static esp_err_t set_pwm(int channel, uint32_t duty)
{
    /* The fade API requires ledc_fade_func_install(). This controller updates
     * duty synchronously every 10 ms, so use the non-fade API instead. */
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE,
                                  (ledc_channel_t)channel, duty);
    if (err != ESP_OK) return err;
    err = ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)channel);
    if (err == ESP_OK) status.pwm[channel] = duty;
    return err;
}

static esp_err_t stop_outputs(void)
{
    /* Brake only after successful initialization; failed init leaves pins low. */
    bool brake = ready && MOTOR_STOP_BRAKE && MOTOR_DRIVER_MODE == MOTOR_DRIVER_DUAL_PWM;
    esp_err_t first_error = ESP_OK;
    if (enable_configured) {
        first_error = gpio_set_level(MOTOR_ENABLE_GPIO,
                             brake ? MOTOR_ENABLE_ACTIVE_LEVEL : !MOTOR_ENABLE_ACTIVE_LEVEL);
    }
    for (int i = 0; i < 8; ++i) {
        if (pwm_configured[i]) {
            /* Both bridge inputs high is the documented brake state. */
            uint32_t duty = 0;
            if (brake && MOTOR_DRIVER_MODE == MOTOR_DRIVER_DUAL_PWM) {
                duty = MOTOR_PWM_MAX;
            }
            esp_err_t err = set_pwm(i, duty);
            if (first_error == ESP_OK) first_error = err;
        }
    }
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        if (MOTOR_DRIVER_MODE == MOTOR_DRIVER_PWM_IN1_IN2 && pwm_configured[i]) {
            esp_err_t err = gpio_set_level(pins[i].in1_gpio, 0);
            if (first_error == ESP_OK) first_error = err;
            err = gpio_set_level(pins[i].in2_gpio, 0);
            if (first_error == ESP_OK) first_error = err;
        }
        output_sign[i] = 0;
    }
    memset(status.duty, 0, sizeof(status.duty));
    return first_error;
}

static bool pin_reserved(int pin)
{
    static const int reserved[] = {6, 7, 47, 48, 11, 12, 1, 2, 39, 40,
                                  19, 20, 43, 44, 3, 8, 21, 41, 17, 18, 45, 46, 0};
    for (unsigned i = 0; i < sizeof(reserved) / sizeof(reserved[0]); ++i) {
        if (pin == reserved[i]) return true;
    }
    /* ESP32-S3 flash/PSRAM pins; do not use them for a motor driver. */
    if (pin >= 26 && pin <= 37) return true;
    return pin == CONFIG_MICROROS_UART_TXD || pin == CONFIG_MICROROS_UART_RXD ||
           pin == CONFIG_MICROROS_UART_RTS || pin == CONFIG_MICROROS_UART_CTS;
}

static bool claim_pin(int pin, bool output, uint64_t *used)
{
    if (pin < 0 || pin >= 64 || !GPIO_IS_VALID_GPIO(pin) ||
        (output && !GPIO_IS_VALID_OUTPUT_GPIO(pin)) || pin_reserved(pin) ||
        (*used & (1ULL << pin))) return false;
    *used |= 1ULL << pin;
    return true;
}

static esp_err_t validate_pins(void)
{
    uint64_t used = 0;
    if (MOTOR_DRIVER_MODE != MOTOR_DRIVER_PWM_IN1_IN2 &&
        MOTOR_DRIVER_MODE != MOTOR_DRIVER_DUAL_PWM) return ESP_ERR_INVALID_ARG;
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        if ((pins[i].direction_sign != 1 && pins[i].direction_sign != -1) ||
            !claim_pin(pins[i].in1_gpio, true, &used) ||
            !claim_pin(pins[i].in2_gpio, true, &used)) return ESP_ERR_INVALID_ARG;
        if (MOTOR_DRIVER_MODE == MOTOR_DRIVER_PWM_IN1_IN2) {
            if (!claim_pin(pins[i].pwm_gpio, true, &used)) return ESP_ERR_INVALID_ARG;
        } else if (pins[i].pwm_gpio != -1) {
            return ESP_ERR_INVALID_ARG;
        }
    }
    if (MOTOR_ENABLE_GPIO != -1 && !claim_pin(MOTOR_ENABLE_GPIO, true, &used)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (MOTOR_ESTOP_GPIO != -1 && !claim_pin(MOTOR_ESTOP_GPIO, false, &used)) {
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

static esp_err_t configure_output(int pin, int initial_level)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) return err;
    return gpio_set_level(pin, initial_level);
}

static esp_err_t configure_pwm(int channel, int pin)
{
    ledc_channel_config_t cfg = {
        .gpio_num = pin,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = (ledc_channel_t)channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    esp_err_t err = ledc_channel_config(&cfg);
    if (err == ESP_OK) pwm_configured[channel] = true;
    return err;
}

static esp_err_t configure_stop_input(int pin)
{
    if (pin < 0 || !GPIO_IS_VALID_GPIO(pin)) return ESP_ERR_INVALID_ARG;
    gpio_config_t stop = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = MOTOR_ESTOP_ACTIVE_LEVEL == 0,
        .pull_down_en = MOTOR_ESTOP_ACTIVE_LEVEL != 0,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&stop);
}

static esp_err_t configure_driver(void)
{
    esp_err_t err;
    if (MOTOR_ENABLE_GPIO != -1) {
        err = configure_output(MOTOR_ENABLE_GPIO, !MOTOR_ENABLE_ACTIVE_LEVEL);
        if (err != ESP_OK) return err;
        enable_configured = true;
    }
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = MOTOR_PWM_FREQUENCY_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    err = ledc_timer_config(&timer);
    if (err != ESP_OK) return err;
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        err = configure_output(pins[i].in1_gpio, 0);
        if (err != ESP_OK) return err;
        err = configure_output(pins[i].in2_gpio, 0);
        if (err != ESP_OK) return err;
        if (MOTOR_DRIVER_MODE == MOTOR_DRIVER_PWM_IN1_IN2) {
            err = configure_pwm(i, pins[i].pwm_gpio);
        } else {
            err = configure_pwm(2 * i, pins[i].in1_gpio);
            if (err == ESP_OK) err = configure_pwm(2 * i + 1, pins[i].in2_gpio);
        }
        if (err != ESP_OK) return err;
    }
    if (MOTOR_ESTOP_GPIO != -1) {
        err = configure_stop_input(MOTOR_ESTOP_GPIO);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

static bool physical_stop_active(void)
{
    return MOTOR_ESTOP_GPIO != -1 &&
           gpio_get_level(MOTOR_ESTOP_GPIO) == MOTOR_ESTOP_ACTIVE_LEVEL;
}

static esp_err_t apply_outputs(const double duty[DRIVE_WHEELS])
{
    bool moving = false;
    for (int i = 0; i < DRIVE_WHEELS; ++i) moving |= fabs(duty[i]) > 1e-6;
    if (!moving) {
        return stop_outputs();
    }
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        double signed_duty = duty[i] * pins[i].direction_sign;
        int sign = signed_duty > 0 ? 1 : signed_duty < 0 ? -1 : 0;
        uint32_t pwm = (uint32_t)lround(fabs(signed_duty) * MOTOR_PWM_MAX);
        esp_err_t err;
        /* One neutral control period on reversal before energizing the other side. */
        if (sign * output_sign[i] < 0) {
            if (MOTOR_DRIVER_MODE == MOTOR_DRIVER_PWM_IN1_IN2) {
                err = set_pwm(i, 0);
                if (err == ESP_OK) err = gpio_set_level(pins[i].in1_gpio, 0);
                if (err == ESP_OK) err = gpio_set_level(pins[i].in2_gpio, 0);
            } else {
                err = set_pwm(2 * i, 0);
                if (err == ESP_OK) err = set_pwm(2 * i + 1, 0);
            }
            if (err != ESP_OK) return err;
            output_sign[i] = 0;
            continue;
        }
        if (MOTOR_DRIVER_MODE == MOTOR_DRIVER_PWM_IN1_IN2) {
            if (sign != output_sign[i]) {
                err = set_pwm(i, 0);
                if (err != ESP_OK) return err;
                /* Both direction pins low before selecting the new polarity. */
                err = gpio_set_level(pins[i].in1_gpio, 0);
                if (err != ESP_OK) return err;
                err = gpio_set_level(pins[i].in2_gpio, 0);
                if (err != ESP_OK) return err;
                if (sign != 0) {
                    err = gpio_set_level(sign > 0 ? pins[i].in1_gpio : pins[i].in2_gpio, 1);
                    if (err != ESP_OK) return err;
                }
            }
            err = set_pwm(i, pwm);
        } else {
            /* Deactivate the opposite bridge input before driving this input. */
            int active = 2 * i + (sign < 0 ? 1 : 0);
            int inactive = 2 * i + (sign < 0 ? 0 : 1);
            err = set_pwm(inactive, 0);
            if (err == ESP_OK) err = set_pwm(active, pwm);
        }
        if (err != ESP_OK) return err;
        output_sign[i] = sign;
    }
    if (enable_configured) {
        return gpio_set_level(MOTOR_ENABLE_GPIO, MOTOR_ENABLE_ACTIVE_LEVEL);
    }
    return ESP_OK;
}

static void motor_task(void *arg)
{
    (void)arg;
    int64_t previous_counts[DRIVE_WHEELS];
    encoder_get_all_counts(previous_counts);
    int64_t previous_us = esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_PERIOD_MS));
        int64_t counts[DRIVE_WHEELS];
        encoder_get_all_counts(counts);
        int64_t now_us = esp_timer_get_time();
        double dt = (double)(now_us - previous_us) / 1000000.0;
        double measured[DRIVE_WHEELS] = {0};
        double duty[DRIVE_WHEELS];
        if (dt > 0.0) {
            for (int i = 0; i < DRIVE_WHEELS; ++i) {
                measured[i] = (double)(counts[i] - previous_counts[i]) * encoder_sign[i]
                    * (2.0 * 3.14159265358979323846 / COUNTS_PER_REV) / dt;
            }
        }
        for (int i = 0; i < DRIVE_WHEELS; ++i) previous_counts[i] = counts[i];
        previous_us = now_us;

        xSemaphoreTake(controller_mutex, portMAX_DELAY);
        status.control_dt_ms = dt * 1000.0;
        memcpy(status.measured, measured, sizeof(measured));
        memcpy(status.encoder_counts, counts, sizeof(counts));
        drive_controller_physical_stop(&controller, physical_stop_active());
        drive_controller_step(&controller, measured, dt, esp_timer_get_time(), duty);
        memcpy(status.duty, duty, sizeof(duty));
        esp_err_t err = apply_outputs(duty);
        if (err != ESP_OK) {
            if (status.driver_error == ESP_OK) status.driver_error = err;
            drive_controller_fault(&controller);
            (void)stop_outputs();
        }
        xSemaphoreGive(controller_mutex);
    }
}

esp_err_t motor_control_init(void)
{
    if (ready) return ESP_OK;
#ifndef CONFIG_MOTOR_CONTROL_ENABLED
    ESP_LOGW(TAG, "Motor outputs disabled: configure motor_board.h and enable motor control");
    return ESP_ERR_NOT_SUPPORTED;
#endif
    esp_err_t err = validate_pins();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Invalid/conflicting motor GPIO configuration; no outputs configured");
        return err;
    }
    err = configure_driver();
    if (err != ESP_OK) {
        stop_outputs();
        return err;
    }
    drive_controller_init(&controller);
    drive_controller_physical_stop(&controller, physical_stop_active());
    controller_mutex = xSemaphoreCreateMutex();
    if (controller_mutex == NULL) {
        stop_outputs();
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(motor_task, "motor_100hz", 4096, NULL,
                    MOTOR_TASK_PRIORITY, NULL) != pdPASS) {
        stop_outputs();
        vSemaphoreDelete(controller_mutex);
        controller_mutex = NULL;
        return ESP_ERR_NO_MEM;
    }
    ready = true;
    ESP_LOGI(TAG, "100 Hz motor control ready; timeout=300 ms; KEY1 GPIO%d active=%d",
             MOTOR_ESTOP_GPIO, MOTOR_ESTOP_ACTIVE_LEVEL);
    return ESP_OK;
}

void motor_control_command(double vx, double vy, double wz)
{
    if (!ready) return;
    xSemaphoreTake(controller_mutex, portMAX_DELAY);
    drive_controller_physical_stop(&controller, physical_stop_active());
    last_command_us = esp_timer_get_time();
    status.commands_received++;
    if (drive_controller_command(&controller, vx, vy, wz, last_command_us)) {
        status.commands_accepted++;
    }
    xSemaphoreGive(controller_mutex);
}

void motor_control_emergency_stop(bool active)
{
    if (!ready) return;
    xSemaphoreTake(controller_mutex, portMAX_DELAY);
    drive_controller_physical_stop(&controller, physical_stop_active());
    drive_controller_estop(&controller, active);
    if (controller.estop_latched) {
        esp_err_t err = stop_outputs();
        if (err != ESP_OK) {
            if (status.driver_error == ESP_OK) status.driver_error = err;
            drive_controller_fault(&controller);
        }
    }
    xSemaphoreGive(controller_mutex);
}

void motor_control_fault(void)
{
    if (!ready) return;
    xSemaphoreTake(controller_mutex, portMAX_DELAY);
    drive_controller_fault(&controller);
    esp_err_t err = stop_outputs();
    if (err != ESP_OK && status.driver_error == ESP_OK) status.driver_error = err;
    xSemaphoreGive(controller_mutex);
}

void motor_control_get_status(motor_control_status_t *out)
{
    if (out == NULL) return;
    if (!ready) {
        memset(out, 0, sizeof(*out));
        out->last_command_age_ms = -1;
        return;
    }
    xSemaphoreTake(controller_mutex, portMAX_DELAY);
    *out = status;
    out->ready = ready;
    out->estop = controller.estop_latched;
    out->physical_stop = controller.physical_stop;
    out->fault = controller.fault_latched;
    out->fault_reason = controller.fault_reason;
    out->has_command = controller.has_command;
    out->last_command_age_ms = status.commands_received == 0 ? -1 :
        (esp_timer_get_time() - last_command_us) / 1000;
    memcpy(out->target, controller.target, sizeof(out->target));
    xSemaphoreGive(controller_mutex);
}
