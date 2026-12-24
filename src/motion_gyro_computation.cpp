#include <Arduino.h>
#include <Wire.h>
#include <micro_ros_platformio.h>
#include "GY521.h"
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <geometry_msgs/msg/twist.h>

#if !defined(MICRO_ROS_TRANSPORT_ARDUINO_SERIAL)
#error This example is only avaliable for Arduino framework with serial transport.
#endif

GY521 sensor(0x68);
rcl_publisher_t publisher;
geometry_msgs__msg__Twist msg;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

uint32_t sensor_last_us;
uint32_t sensor_max_us;
uint32_t ros_last_us;
uint32_t ros_max_us;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { error_loop(); } }
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) {} }

// Error handle loop
void error_loop() {
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

SemaphoreHandle_t dataMutex = nullptr;
SemaphoreHandle_t rosMutex = nullptr;

TaskHandle_t sensorTaskHandle = nullptr;
void taskLeituraSensor(void *pvParameters);

TaskHandle_t rosTaskHandle = nullptr;
void vTaskCallbackRos(void *pvParameters);

volatile float x = 0.0f;
volatile float y = 0.0f;
volatile float z = 0.0f;

void setup() {
  // Transporte serial (não use Serial.print aqui: Serial é o canal do micro-ROS)
  Serial.begin(115200);
  set_microros_serial_transports(Serial);
  delay(2000);

  dataMutex = xSemaphoreCreateMutex();
  rosMutex = xSemaphoreCreateMutex();
  if (dataMutex == nullptr || rosMutex == nullptr) {
    error_loop();
  }

  Wire.begin();
  delay(100);

  while (sensor.wakeup() == false) {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }

  sensor.setAccelSensitivity(2); // 8g
  sensor.setGyroSensitivity(1);  // 500 degrees/s
  sensor.setThrottle();

  // Valores de calibração do GY-521
  sensor.axe = 0.574;
  sensor.aye = -0.002;
  sensor.aze = -1.043;
  sensor.gxe = 10.702;
  sensor.gye = -6.436;
  sensor.gze = -0.676;

  allocator = rcl_get_default_allocator();

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "micro_ros_platformio_node", "", &support));

  RCCHECK(rclc_publisher_init_default(
      &publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
      "micro_ros_platformio_node_publisher"));

  msg.linear.x = 0.0;
  msg.linear.y = 0.0;
  msg.linear.z = 0.0;
  msg.angular.x = 0.0;
  msg.angular.y = 0.0;
  msg.angular.z = 0.0;

  xTaskCreatePinnedToCore(
      taskLeituraSensor,
      "TaskSensor",
      8192,
      nullptr,
      2,
      &sensorTaskHandle,
      1);

  xTaskCreatePinnedToCore(
      vTaskCallbackRos,
      "TaskRos",
      8192,
      nullptr,
      2,
      &rosTaskHandle,
      0);
}

void loop() {
  // Tudo acontece nas tasks. Só libera a CPU.
  vTaskDelay(pdMS_TO_TICKS(1000));
}

void taskLeituraSensor(void *pvParameters) {
  (void)pvParameters;
 
  uint32_t counter = 0;
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t periodo = pdMS_TO_TICKS(100); // 10 Hz

  for (;;) {
    int64_t t0 = esp_timer_get_time();
    sensor.read();
    float lx = sensor.getAngleX();
    float ly = sensor.getAngleY();
    float lz = sensor.getAngleZ();

    if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      x = lx;
      y = ly;
      z = lz;
      xSemaphoreGive(dataMutex);
    }
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - t0);
    sensor_last_us = elapsed;
    if (elapsed > sensor_max_us) sensor_max_us = elapsed;
    counter++;
    vTaskDelayUntil(&lastWakeTime, periodo);
  }
}

void vTaskCallbackRos(void *pvParameters) {
  (void)pvParameters;

  for (;;) {
    float lx = 0.0f;
    float ly = 0.0f;
    float lz = 0.0f;
    int64_t t0 = esp_timer_get_time();
    if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      lx = x;
      ly = y;
      lz = z;
      xSemaphoreGive(dataMutex);
    }

    if (xSemaphoreTake(rosMutex, portMAX_DELAY) == pdTRUE) {
      msg.angular.x = lx;
      msg.angular.y = ly;
      msg.angular.z = lz;
      RCSOFTCHECK(rcl_publish(&publisher, &msg, NULL));
      xSemaphoreGive(rosMutex);
    }
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - t0);
    ros_last_us = elapsed;
    if (elapsed > sensor_max_us) ros_max_us = elapsed;

    vTaskDelay(pdMS_TO_TICKS(200));
  }
}