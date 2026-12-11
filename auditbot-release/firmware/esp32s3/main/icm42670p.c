#include "icm42670p.h"

#include <stdint.h>

#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ICM42670P_SCL GPIO_NUM_39
#define ICM42670P_SDA GPIO_NUM_40

#define ICM42670P_ADDR0 0x68
#define ICM42670P_ADDR1 0x69

#define REG_ACCEL_DATA_X1 0x0B
#define REG_PWR_MGMT0     0x1F
#define REG_GYRO_CONFIG0  0x20
#define REG_ACCEL_CONFIG0 0x21
#define REG_WHO_AM_I      0x75

#define WHO_AM_I_VALUE    0x67

static i2c_master_bus_handle_t i2c_bus = NULL;
static i2c_master_dev_handle_t imu_dev = NULL;


static esp_err_t reg_read(
    i2c_master_dev_handle_t dev,
    uint8_t reg,
    uint8_t *data,
    size_t len)
{
    return i2c_master_transmit_receive(
        dev,
        &reg,
        1,
        data,
        len,
        100
    );
}


static esp_err_t reg_write(
    i2c_master_dev_handle_t dev,
    uint8_t reg,
    uint8_t value)
{
    uint8_t buf[2] = {reg, value};

    return i2c_master_transmit(
        dev,
        buf,
        sizeof(buf),
        100
    );
}


static esp_err_t try_address(uint8_t address)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = 400000,
    };

    i2c_master_dev_handle_t candidate = NULL;

    esp_err_t err = i2c_master_bus_add_device(
        i2c_bus,
        &dev_cfg,
        &candidate
    );

    if (err != ESP_OK) {
        return err;
    }

    uint8_t who_am_i = 0;

    err = reg_read(
        candidate,
        REG_WHO_AM_I,
        &who_am_i,
        1
    );

    if (err == ESP_OK && who_am_i == WHO_AM_I_VALUE) {
        imu_dev = candidate;
        return ESP_OK;
    }

    i2c_master_bus_rm_device(candidate);

    return ESP_ERR_NOT_FOUND;
}


esp_err_t icm42670p_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = ICM42670P_SDA,
        .scl_io_num = ICM42670P_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(
        &bus_cfg,
        &i2c_bus
    );

    if (err != ESP_OK) {
        return err;
    }

    err = try_address(ICM42670P_ADDR0);

    if (err != ESP_OK) {
        err = try_address(ICM42670P_ADDR1);
    }

    if (err != ESP_OK) {
        return err;
    }

    /*
     * Gyro:
     * ±500 dps
     * 100 Hz
     *
     * FS bits = 10
     * ODR bits = 0111
     * => 0x47
     */
    err = reg_write(
        imu_dev,
        REG_GYRO_CONFIG0,
        0x47
    );

    if (err != ESP_OK) {
        return err;
    }

    /*
     * Accel:
     * ±4 g
     * 100 Hz
     *
     * FS bits = 10
     * ODR bits = 0111
     * => 0x47
     */
    err = reg_write(
        imu_dev,
        REG_ACCEL_CONFIG0,
        0x47
    );

    if (err != ESP_OK) {
        return err;
    }

    /*
     * Gyro LN + Accel LN
     *
     * GYRO_MODE  = 11
     * ACCEL_MODE = 11
     *
     * => 0x0F
     */
    err = reg_write(
        imu_dev,
        REG_PWR_MGMT0,
        0x0F
    );

    if (err != ESP_OK) {
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(50));

    return ESP_OK;
}


esp_err_t icm42670p_read(icm42670p_data_t *data)
{
    if (imu_dev == NULL || data == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t raw[12];

    esp_err_t err = reg_read(
        imu_dev,
        REG_ACCEL_DATA_X1,
        raw,
        sizeof(raw)
    );

    if (err != ESP_OK) {
        return err;
    }

    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);

    int16_t gx = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t gy = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t gz = (int16_t)((raw[10] << 8) | raw[11]);

    /*
     * ±4 g:
     * 32768 / 4 = 8192 LSB/g
     */
    const float accel_scale =
        9.80665f / 8192.0f;

    /*
     * ±500 dps:
     * 32768 / 500 = 65.536 LSB/(deg/s)
     */
    const float gyro_scale =
        (1.0f / 65.536f) *
        0.017453292519943295f;

    data->accel_x = ax * accel_scale;
    data->accel_y = ay * accel_scale;
    data->accel_z = az * accel_scale;

    data->gyro_x = gx * gyro_scale;
    data->gyro_y = gy * gyro_scale;
    data->gyro_z = gz * gyro_scale;

    return ESP_OK;
}
