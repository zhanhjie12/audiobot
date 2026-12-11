#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "driver/uart.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/u_int8.h>
#include <std_msgs/msg/string.h>
#include <rosidl_runtime_c/string_functions.h>

#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>
#include "esp32_serial_transport.h"

#include "icm42670p.h"
#include "encoder.h"
#include "mecanum_odom.h"
#include "motor_control.h"
#include "battery_monitor.h"
#include <stdbool.h>
#include <math.h>


#define RCCHECK(fn) { \
    rcl_ret_t temp_rc = fn; \
    if (temp_rc != RCL_RET_OK) { \
        motor_control_fault(); \
        vTaskDelete(NULL); \
    } \
}

#define RCSOFTCHECK(fn) { \
    rcl_ret_t temp_rc = fn; \
    if (temp_rc != RCL_RET_OK) { \
        ros_errors++; \
        rcl_reset_error(); \
    } \
}

/* ROS entities */
rcl_publisher_t odom_publisher;
rcl_publisher_t imu_publisher;
rcl_publisher_t motor_status_publisher;
rcl_subscription_t cmd_vel_subscriber;
rcl_subscription_t emergency_stop_subscriber;
rcl_subscription_t buzzer_subscriber;

/* ROS messages */
nav_msgs__msg__Odometry odom_msg;
sensor_msgs__msg__Imu imu_msg;
geometry_msgs__msg__Twist cmd_vel_msg;
std_msgs__msg__Bool emergency_stop_msg;
std_msgs__msg__UInt8 buzzer_msg;
static char motor_status_buffer[896];
static std_msgs__msg__String motor_status_msg;
static uint32_t ros_errors;


// global parameters
static bool imu_available = false;
static bool odom_available = false;
static mecanum_odom_state_t odom_state;
static const char *TAG = "main";
static bool emergency_stop_received;



/* Receive /cmd_vel */
void cmd_vel_callback(const void *msgin)
{
    /* Discard velocity sampled in the same executor batch as an e-stop transition. */
    if (emergency_stop_received) return;
    const geometry_msgs__msg__Twist *cmd = msgin;
    /* The chassis supports x/y translation and yaw only. Invalid input stops it. */
    if (cmd == NULL || !isfinite(cmd->linear.x) || !isfinite(cmd->linear.y) ||
        !isfinite(cmd->linear.z) || !isfinite(cmd->angular.x) ||
        !isfinite(cmd->angular.y) || !isfinite(cmd->angular.z) ||
        cmd->linear.z != 0.0 || cmd->angular.x != 0.0 || cmd->angular.y != 0.0) {
        motor_control_emergency_stop(true);
        return;
    }
    motor_control_command(cmd->linear.x, cmd->linear.y, cmd->angular.z);
}

void emergency_stop_callback(const void *msgin)
{
    emergency_stop_received = true;
    const std_msgs__msg__Bool *stop = msgin;
    motor_control_emergency_stop(stop == NULL || stop->data);
}

static void buzzer_callback(const void *msgin)
{
    const std_msgs__msg__UInt8 *msg = msgin;
    if (msg) battery_monitor_beep(msg->data);
}

static void publish_motor_status(void)
{
    motor_control_status_t s;
    motor_control_get_status(&s);
    battery_monitor_status_t battery;
    battery_monitor_get_status(&battery);
    char battery_text[24];
    if (isfinite(battery.voltage)) {
        snprintf(battery_text, sizeof(battery_text), "%.2f", battery.voltage);
    } else {
        strcpy(battery_text, "null");
    }
    const char *reason = "none";
    if (s.fault_reason == DRIVE_FAULT_TIMING) reason = "timing";
    if (s.fault_reason == DRIVE_FAULT_FEEDBACK) reason = "feedback";
    if (s.fault_reason == DRIVE_FAULT_EXTERNAL) {
        reason = s.driver_error == ESP_OK ? "ros" : "driver";
    }
    int length = snprintf(motor_status_buffer, sizeof(motor_status_buffer),
        "{\"ready\":%s,\"estop\":%s,\"key1\":%s,\"fault\":\"%s\","
        "\"driver_error\":%d,\"rx\":%" PRIu32 ",\"accepted\":%" PRIu32 ","
        "\"active\":%s,\"age_ms\":%" PRId64 ",\"dt_ms\":%.2f,"
        "\"target\":[%.2f,%.2f,%.2f,%.2f],"
        "\"measured\":[%.2f,%.2f,%.2f,%.2f],"
        "\"encoder_counts\":[%" PRId64 ",%" PRId64 ",%" PRId64 ",%" PRId64 "],"
        "\"duty\":[%.3f,%.3f,%.3f,%.3f],"
        "\"pwm_ab\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu],\"ros_errors\":%" PRIu32 ","
        "\"battery_v\":%s,\"battery_raw\":%d,\"battery_adc_mv\":%d,\"battery_error\":%d,"
        "\"battery_alarm_ready\":%s,\"battery_low\":%s,\"buzzer_on\":%s,"
        "\"buzzer_api\":1,\"beep_busy\":%s,\"beep_requests\":%" PRIu32 "}",
        s.ready ? "true" : "false", s.estop ? "true" : "false",
        s.physical_stop ? "true" : "false", reason, (int)s.driver_error,
        s.commands_received, s.commands_accepted, s.has_command ? "true" : "false",
        s.last_command_age_ms, s.control_dt_ms,
        s.target[0], s.target[1], s.target[2], s.target[3],
        s.measured[0], s.measured[1], s.measured[2], s.measured[3],
        s.encoder_counts[0], s.encoder_counts[1], s.encoder_counts[2], s.encoder_counts[3],
        s.duty[0], s.duty[1], s.duty[2], s.duty[3],
        (unsigned long)s.pwm[0], (unsigned long)s.pwm[1],
        (unsigned long)s.pwm[2], (unsigned long)s.pwm[3],
        (unsigned long)s.pwm[4], (unsigned long)s.pwm[5],
        (unsigned long)s.pwm[6], (unsigned long)s.pwm[7], ros_errors,
        battery_text, battery.raw, battery.adc_mv, (int)battery.error,
        battery.ready ? "true" : "false", battery.low ? "true" : "false",
        battery.buzzer_on ? "true" : "false", battery.beep_busy ? "true" : "false",
        battery.beep_requests);
    if (length < 0 || (size_t)length >= sizeof(motor_status_buffer)) return;
    motor_status_msg.data.data = motor_status_buffer;
    motor_status_msg.data.size = (size_t)length;
    motor_status_msg.data.capacity = sizeof(motor_status_buffer);
    RCSOFTCHECK(rcl_publish(&motor_status_publisher, &motor_status_msg, NULL));
}


/* Publish /odom and /imu at 50 Hz */
void sensor_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);

    if (timer == NULL) {
        return;
    }

    /*
     * Prefer time synchronized with the micro-ROS Agent.
     * If synchronization is unavailable, fall back to the
     * ESP32 monotonic timer so timestamps still increase.
     */
    int64_t now_ns = rmw_uros_epoch_nanos();

    if (now_ns <= 0) {
        now_ns = esp_timer_get_time() * 1000LL;
    }

    int32_t sec = (int32_t)(now_ns / 1000000000LL);
    uint32_t nanosec =
        (uint32_t)(now_ns % 1000000000LL);

    odom_msg.header.stamp.sec = sec;
    odom_msg.header.stamp.nanosec = nanosec;

    imu_msg.header.stamp.sec = sec;
    imu_msg.header.stamp.nanosec = nanosec;


    if (odom_available) {
        (void)mecanum_odom_update(&odom_state);
    }

    odom_msg.pose.pose.position.x = odom_state.x;
    odom_msg.pose.pose.position.y = odom_state.y;
    odom_msg.pose.pose.position.z = 0.0;
    odom_msg.pose.pose.orientation.x = 0.0;
    odom_msg.pose.pose.orientation.y = 0.0;
    odom_msg.pose.pose.orientation.z = sin(odom_state.yaw / 2.0);
    odom_msg.pose.pose.orientation.w = cos(odom_state.yaw / 2.0);
    odom_msg.twist.twist.linear.x = odom_state.vx;
    odom_msg.twist.twist.linear.y = odom_state.vy;
    odom_msg.twist.twist.linear.z = 0.0;
    odom_msg.twist.twist.angular.x = 0.0;
    odom_msg.twist.twist.angular.y = 0.0;
    odom_msg.twist.twist.angular.z = odom_state.wz;


    if (imu_available)
    {
        icm42670p_data_t imu_data;

        if (icm42670p_read(&imu_data) == ESP_OK)
        {
            imu_msg.angular_velocity.x = imu_data.gyro_x;
            imu_msg.angular_velocity.y = imu_data.gyro_y;
            imu_msg.angular_velocity.z = imu_data.gyro_z;

            imu_msg.linear_acceleration.x = imu_data.accel_x;
            imu_msg.linear_acceleration.y = imu_data.accel_y;
            imu_msg.linear_acceleration.z = imu_data.accel_z;
        }
    }


    RCSOFTCHECK(
        rcl_publish(&odom_publisher, &odom_msg, NULL)
    );

    RCSOFTCHECK(
        rcl_publish(&imu_publisher, &imu_msg, NULL)
    );
    static uint32_t status_ticks;
    if (++status_ticks >= 25) {
        status_ticks = 0;
        publish_motor_status();
    }
}


void micro_ros_task(void *arg)
{
    rcl_allocator_t allocator =
        rcl_get_default_allocator();

    rclc_support_t support;

    /* The Agent may start after the board. Wait without accepting motion. */
    while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    /* Connect to Agent */
    RCCHECK(
        rclc_support_init(
            &support,
            0,
            NULL,
            &allocator
        )
    );

    /*
     * Synchronize ESP32 micro-ROS time with Agent.
     * If this fails, timer callback still has monotonic fallback.
     */
    RCSOFTCHECK(
        rmw_uros_sync_session(1000)
    );


    /* Create ROS node */
    rcl_node_t node;

    RCCHECK(
        rclc_node_init_default(
            &node,
            "esp32s3_base_node",
            "",
            &support
        )
    );


    /* Initialize messages */
    geometry_msgs__msg__Twist__init(
        &cmd_vel_msg
    );
    std_msgs__msg__Bool__init(&emergency_stop_msg);
    std_msgs__msg__UInt8__init(&buzzer_msg);

    nav_msgs__msg__Odometry__init(
        &odom_msg
    );

    sensor_msgs__msg__Imu__init(
        &imu_msg
    );


    /* Frame IDs */
    rosidl_runtime_c__String__assign(
        &odom_msg.header.frame_id,
        "odom"
    );

    rosidl_runtime_c__String__assign(
        &odom_msg.child_frame_id,
        "base_link"
    );

    rosidl_runtime_c__String__assign(
        &imu_msg.header.frame_id,
        "base_link"
    );


    /*
     * Initial odometry orientation:
     * identity quaternion.
     */
    odom_msg.pose.pose.orientation.x = 0.0;
    odom_msg.pose.pose.orientation.y = 0.0;
    odom_msg.pose.pose.orientation.z = 0.0;
    odom_msg.pose.pose.orientation.w = 1.0;


    /*
     * We do not yet provide an orientation estimate from IMU.
     * ROS convention: covariance[0] = -1 means unavailable.
     */
    imu_msg.orientation_covariance[0] = -1.0;
    /* Provisional wheel odometry covariance; calibrate on the chassis. */
    odom_msg.pose.covariance[0] = 0.01;
    odom_msg.pose.covariance[7] = 0.01;
    odom_msg.pose.covariance[14] = 1000000.0;
    odom_msg.pose.covariance[21] = 1000000.0;
    odom_msg.pose.covariance[28] = 1000000.0;
    odom_msg.pose.covariance[35] = 0.04;
    odom_msg.twist.covariance[0] = 0.04;
    odom_msg.twist.covariance[7] = 0.04;
    odom_msg.twist.covariance[14] = 1000000.0;
    odom_msg.twist.covariance[21] = 1000000.0;
    odom_msg.twist.covariance[28] = 1000000.0;
    odom_msg.twist.covariance[35] = 0.09;


    /* /odom publisher */
    RCCHECK(
        rclc_publisher_init_default(
            &odom_publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                nav_msgs,
                msg,
                Odometry
            ),
            "odom"
        )
    );


    /* /imu publisher */
    RCCHECK(
        rclc_publisher_init_default(
            &imu_publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                sensor_msgs,
                msg,
                Imu
            ),
            "imu"
        )
    );


    RCCHECK(rclc_publisher_init_default(
        &motor_status_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "motor_status"));

    /* Bound sensor acknowledgement waits so velocity callbacks remain responsive. */
    RCCHECK(rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&odom_publisher), 10));
    RCCHECK(rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&imu_publisher), 10));
    RCCHECK(rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&motor_status_publisher), 10));

    /* /cmd_vel subscriber */
    /* Best effort, depth one: do not replay a backlog of velocity commands. */
    rmw_qos_profile_t command_qos = rmw_qos_profile_sensor_data;
    command_qos.depth = 1;
    RCCHECK(
        rclc_subscription_init(
            &cmd_vel_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                geometry_msgs,
                msg,
                Twist
            ),
            "cmd_vel",
            &command_qos
        )
    );

    rmw_qos_profile_t stop_qos = rmw_qos_profile_default;
    stop_qos.depth = 1;
    RCCHECK(
        rclc_subscription_init(
            &emergency_stop_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
            "emergency_stop",
            &stop_qos
        )
    );


    RCCHECK(rclc_subscription_init(
        &buzzer_subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
        "buzzer/beep", &stop_qos));

    /*
     * 20 ms = 50 Hz
     *
     * One timer publishes both /odom and /imu.
     */
    rcl_timer_t sensor_timer;

    RCCHECK(
        rclc_timer_init_default2(
            &sensor_timer,
            &support,
            RCL_MS_TO_NS(20),
            sensor_timer_callback,
            true
        )
    );


    /*
     * Executor handles:
     * 1 timer
     * 3 subscriptions
     */
    rclc_executor_t executor;

    RCCHECK(
        rclc_executor_init(
            &executor,
            &support.context,
            4,
            &allocator
        )
    );

    /* Process emergency stop before velocity commands and sensor I/O. */
    RCCHECK(rclc_executor_add_subscription(
        &executor, &emergency_stop_subscriber, &emergency_stop_msg,
        &emergency_stop_callback, ON_NEW_DATA));

    RCCHECK(
        rclc_executor_add_subscription(
            &executor,
            &cmd_vel_subscriber,
            &cmd_vel_msg,
            &cmd_vel_callback,
            ON_NEW_DATA
        )
    );

    RCCHECK(rclc_executor_add_subscription(
        &executor, &buzzer_subscriber, &buzzer_msg, &buzzer_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&executor, &sensor_timer));


    while (1) {
        emergency_stop_received = false;
        rcl_ret_t spin_result = rclc_executor_spin_some(
            &executor,
            RCL_MS_TO_NS(5)
        );
        if (spin_result != RCL_RET_OK && spin_result != RCL_RET_TIMEOUT) {
            motor_control_fault();
            vTaskDelete(NULL);
        }

        usleep(1000);
    }


    /* Normally unreachable */
    RCSOFTCHECK(rcl_publisher_fini(
        &odom_publisher,
        &node
    ));

    RCSOFTCHECK(rcl_publisher_fini(
        &imu_publisher,
        &node
    ));

    RCSOFTCHECK(rcl_subscription_fini(
        &cmd_vel_subscriber,
        &node
    ));
    RCSOFTCHECK(rcl_subscription_fini(&emergency_stop_subscriber, &node));
    RCSOFTCHECK(rcl_subscription_fini(&buzzer_subscriber, &node));
    RCSOFTCHECK(rcl_publisher_fini(&motor_status_publisher, &node));

    RCSOFTCHECK(rcl_node_fini(&node));

    geometry_msgs__msg__Twist__fini(
        &cmd_vel_msg
    );
    std_msgs__msg__Bool__fini(&emergency_stop_msg);
    std_msgs__msg__UInt8__fini(&buzzer_msg);

    nav_msgs__msg__Odometry__fini(
        &odom_msg
    );

    sensor_msgs__msg__Imu__fini(
        &imu_msg
    );

    vTaskDelete(NULL);
}


static size_t uart_port = UART_NUM_0;


void app_main(void)
{
#if defined(RMW_UXRCE_TRANSPORT_CUSTOM)

    rmw_uros_set_custom_transport(
        true,
        (void *)&uart_port,
        esp32_serial_open,
        esp32_serial_close,
        esp32_serial_write,
        esp32_serial_read
    );

#else


#error micro-ROS transports misconfigured

#endif

    esp_err_t battery_err = battery_monitor_start();
    if (battery_err != ESP_OK) {
        ESP_LOGW(TAG, "Battery monitor unavailable: %s", esp_err_to_name(battery_err));
    }
    esp_err_t encoder_err = encoder_init();
    if (encoder_err == ESP_OK) {
        odom_available = (mecanum_odom_init() == ESP_OK);
        esp_err_t motor_err = motor_control_init();
        if (motor_err != ESP_OK && motor_err != ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGE(TAG, "Motor control initialization failed: %s", esp_err_to_name(motor_err));
        }
    } else {
        ESP_LOGE(TAG, "Encoder initialization failed; motor outputs disabled: %s",
                 esp_err_to_name(encoder_err));
    }

    esp_err_t imu_err = icm42670p_init();
    imu_available = (imu_err == ESP_OK);
    if (!imu_available) {
        ESP_LOGE(TAG, "ICM42670P initialization failed: %s", esp_err_to_name(imu_err));
    }

    /* Console and XRCE share UART0: plain text after transport starts corrupts frames. */
    esp_log_level_set("*", ESP_LOG_NONE);

    if (xTaskCreate(
        micro_ros_task,
        "uros_task",
        CONFIG_MICRO_ROS_APP_STACK,
        NULL,
        CONFIG_MICRO_ROS_APP_TASK_PRIO,
        NULL
    ) != pdPASS) {
        motor_control_fault();
        ESP_LOGE(TAG, "Cannot create micro-ROS task; motor outputs disabled");
    }
}
