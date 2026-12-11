#pragma once

/* Yahboom microROS ESP32-S3 control board (user-provided GPIO table).
 * M1/M2/M3/M4 = left front / left rear / right front / right rear.
 * PWM_IN1_IN2: pwm_gpio is PWM; in1_gpio/in2_gpio are direction outputs.
 * DUAL_PWM: in1_gpio/in2_gpio are PWM inputs; pwm_gpio must be -1.
 */
typedef enum {
    MOTOR_DRIVER_PWM_IN1_IN2,
    MOTOR_DRIVER_DUAL_PWM,
} motor_driver_mode_t;

typedef struct {
    int pwm_gpio;
    int in1_gpio;
    int in2_gpio;
    int direction_sign;
} motor_pin_config_t;

#define MOTOR_DRIVER_MODE MOTOR_DRIVER_DUAL_PWM
#define MOTOR_PWM_FREQUENCY_HZ 25000
/* A/B follow board labels. Left wheels use B for forward, right wheels A,
 * assuming mirrored mounting. Verify polarity and encoder signs with wheels raised.
 * Manufacturer M1 example: https://www.yahboom.net/public/upload/upload-html/1708481463/Drive%20motor.html
 */
#define MOTOR_BOARD_PINS { \
    {-1, 4, 5, -1},   /* M1: left front */ \
    {-1, 15, 16, -1}, /* M2: left rear */ \
    {-1, 9, 10, +1},  /* M3: right front */ \
    {-1, 13, 14, +1}, /* M4: right rear */ \
}
/* Both bridge inputs high = brake, as used in the manufacturer's bdc_motor demo. */
#define MOTOR_STOP_BRAKE 1

/* Optional shared driver enable (STBY/EN). -1 means absent. */
#define MOTOR_ENABLE_GPIO (-1)
#define MOTOR_ENABLE_ACTIVE_LEVEL 1
/* Onboard KEY1: manufacturer documents pull-up input, low when pressed.
 * https://www.yahboom.net/public/upload/upload-html/1711444032/Button%20function.html
 */
#define MOTOR_ESTOP_GPIO 42
#define MOTOR_ESTOP_ACTIVE_LEVEL 0
