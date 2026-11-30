#include <Wire.h>
#include "ICM42688.h"
#include <math.h>

// Initialize ICM42688 on default I2C bus (Wire) at address 0x68 (AP_AD0 tied to GND)
// Change to 0x69 if AP_AD0 is tied to 3V3
ICM42688 IMU(Wire, 0x68);

constexpr float RAD_TO_DEG_F = 57.2957795f;
constexpr float ALPHA = 0.98f;  // Gyro weight in complementary filter

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;
bool anglesInitialized = false;
uint32_t lastMicros = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  // Start I2C on Arduino Nano ESP32 default pins (SDA = D4, SCL = D5)
  Wire.begin(D4, D5);

  int status = IMU.begin();
  if (status < 0) {
    Serial.print("IMU initialization failed. Error code: ");
    Serial.println(status);
    while (1) {}
  }

  Serial.println("ICM-42688-P initialized!");
  Serial.println("Roll_deg\tPitch_deg\tYaw_deg\tTemp_C");
  lastMicros = micros();
}

void loop() {
  uint32_t nowMicros = micros();
  float dt = (nowMicros - lastMicros) * 1e-6f;
  lastMicros = nowMicros;
  if (dt <= 0.0f || dt > 0.5f) {
    dt = 0.01f;
  }

  IMU.getAGT();

  float ax = IMU.accX();  // in g
  float ay = IMU.accY();  // in g
  float az = IMU.accZ();  // in g

  float gx = IMU.gyrX();  // in deg/s
  float gy = IMU.gyrY();  // in deg/s
  float gz = IMU.gyrZ();  // in deg/s

  // Accelerometer-derived roll and pitch (degrees)
  float accelRoll = atan2f(ay, az) * RAD_TO_DEG_F;
  float accelPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;

  if (!anglesInitialized) {
    roll = accelRoll;
    pitch = accelPitch;
    yaw = 0.0f;
    anglesInitialized = true;
  } else {
    roll = ALPHA * (roll + gx * dt) + (1.0f - ALPHA) * accelRoll;
    pitch = ALPHA * (pitch + gy * dt) + (1.0f - ALPHA) * accelPitch;
    yaw += gz * dt;
  }

  Serial.print("Roll: ");
  Serial.print(roll, 2);
  Serial.print("\t");
  Serial.print("Pitch: ");
  Serial.print(pitch, 2);
  Serial.print("\t");
  Serial.print("Yaw");
  Serial.print(yaw, 2);
  Serial.print("\t");
  Serial.println(IMU.temp(), 2);

  delay(10);
}
