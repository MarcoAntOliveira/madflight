#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <Wire.h>
#include <quartenions.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <geometry_msgs/msg/vector3_stamped.h>

#if !defined(MICRO_ROS_TRANSPORT_ARDUINO_SERIAL)
#error This example is only avaliable for Arduino framework with serial transport.
#endif

#define LED1 2

rcl_publisher_t pub_att;
geometry_msgs__msg__Vector3Stamped msg_att;

rcl_publisher_t pub_torque;
geometry_msgs__msg__Vector3Stamped msg_torque;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

SemaphoreHandle_t rosMutex;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void error_loop() {
  while (1) {
    delay(100);
  }
}

struct ControlTelemetry {
    Euler att;
    double tau_roll;
    double tau_pitch;
};

static portMUX_TYPE g_telem_mux = portMUX_INITIALIZER_UNLOCKED;
static ControlTelemetry g_telem{};

const uint32_t DT_US = 4000;
Quat q_est(1.0, 0.0, 0.0, 0.0);
Vec3 gyro_bias(0.0, 0.0, 0.0);
uint32_t last_us = 0;

void attitude_ctrl_task(void* pvParameters);
void telemetry_task(void* pvParameters);

bool read_imu(ImuSample& out) {
    out.gyro_rad_s = Vec3(0.0, 0.0, 0.0);
    out.accel_m_s2 = Vec3(0.0, 0.0, 9.81);
    return true;
}

void calibrate_gyro(int samples) {
    Vec3 sum(0.0, 0.0, 0.0);
    ImuSample s;
    for (int i = 0; i < samples; ++i) {
        if (read_imu(s)) {
            sum.x += s.gyro_rad_s.x;
            sum.y += s.gyro_rad_s.y;
            sum.z += s.gyro_rad_s.z;
        }
        delay(2);
    }
    gyro_bias = Vec3(sum.x / samples, sum.y / samples, sum.z / samples);
}

void setup() {
  Serial.begin(115200);
  set_microros_serial_transports(Serial);
  delay(2000);

  pinMode(LED1, OUTPUT);

  allocator = rcl_get_default_allocator();
  Wire.begin();
  Wire.setClock(400000);
  calibrate_gyro(500);

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "att_ctrl_node", "", &support));

  RCCHECK(rclc_publisher_init_default(
    &pub_att,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3Stamped),
    "att/euler"));

  RCCHECK(rclc_publisher_init_default(
    &pub_torque,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3Stamped),
    "ctrl/torque"));

  rosMutex = xSemaphoreCreateMutex();

  // Controle em prioridade maior (sem tocar em micro-ROS nem Serial)
  xTaskCreatePinnedToCore(
      attitude_ctrl_task,
      "att_ctrl",
      4096,
      nullptr,
      4,
      nullptr,
      1
  );

  // Telemetria / micro-ROS em taxa menor (ex.: 50 Hz)
  xTaskCreatePinnedToCore(
      telemetry_task,
      "ros_telem",
      4096,
      nullptr,
      2,
      nullptr,
      0
  );
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}

void attitude_ctrl_task(void* pvParameters) {
    (void)pvParameters;

    const TickType_t period_ticks = pdMS_TO_TICKS(DT_US / 1000U);
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t prev_us = micros();

    for (;;) {
        vTaskDelayUntil(&last_wake, period_ticks);

        uint32_t now = micros();
        double dt = (now - prev_us) * 1e-6;
        prev_us = now;

        ImuSample imu;
        if (!read_imu(imu)) {
            continue;
        }

        imu.gyro_rad_s.x -= gyro_bias.x;
        imu.gyro_rad_s.y -= gyro_bias.y;
        imu.gyro_rad_s.z -= gyro_bias.z;

        q_est = complementary_update(q_est, imu, dt, 0.98);
        Euler att = quat_to_euler(q_est);

        const double kp_rp = 4.0;
        double p_ref = kp_rp * (0.0 - att.roll);
        double q_ref = kp_rp * (0.0 - att.pitch);

        const double kp_rate = 0.2;
        double tau_roll  = kp_rate * (p_ref - imu.gyro_rad_s.x);
        double tau_pitch = kp_rate * (q_ref - imu.gyro_rad_s.y);

        taskENTER_CRITICAL(&g_telem_mux);
        g_telem.att = att;
        g_telem.tau_roll = tau_roll;
        g_telem.tau_pitch = tau_pitch;
        taskEXIT_CRITICAL(&g_telem_mux);
    }
}

void telemetry_task(void* pvParameters) {
    (void)pvParameters;
    bool led_state = false;

    for (;;) {
        ControlTelemetry snap{};
        taskENTER_CRITICAL(&g_telem_mux);
        snap = g_telem;
        taskEXIT_CRITICAL(&g_telem_mux);

        int64_t now_ns = esp_timer_get_time() * 1000LL;
        int32_t sec = static_cast<int32_t>(now_ns / 1000000000LL);
        uint32_t nanosec = static_cast<uint32_t>(now_ns % 1000000000LL);

        msg_att.header.stamp.sec = sec;
        msg_att.header.stamp.nanosec = nanosec;
        msg_att.vector.x = snap.att.roll;
        msg_att.vector.y = snap.att.pitch;
        msg_att.vector.z = snap.att.yaw;

        msg_torque.header.stamp.sec = sec;
        msg_torque.header.stamp.nanosec = nanosec;
        msg_torque.vector.x = snap.tau_roll;
        msg_torque.vector.y = snap.tau_pitch;
        msg_torque.vector.z = 0.0;

        if (xSemaphoreTake(rosMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            RCSOFTCHECK(rcl_publish(&pub_att, &msg_att, NULL));
            RCSOFTCHECK(rcl_publish(&pub_torque, &msg_torque, NULL));
            xSemaphoreGive(rosMutex);
        }

        led_state = !led_state;
        digitalWrite(LED1, led_state);
        vTaskDelay(pdMS_TO_TICKS(20)); // ~50 Hz
    }
}