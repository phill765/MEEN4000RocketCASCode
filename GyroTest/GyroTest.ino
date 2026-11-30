#include <Wire.h>
#include <ICM42688.h>
#include <math.h>

ICM42688 IMU(Wire, 0x68);

constexpr float RAD_TO_DEG_F = 57.2957795f;
constexpr float ALPHA = 0.96f;           // Smoother gyro weight for roll/pitch
constexpr float GYRO_DEADBAND = 0.15f;   // deg/s threshold to ignore resting noise

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;

float rollOffset = 0.0f;
float pitchOffset = 0.0f;
float gyroZOffset = 0.0f;
bool anglesInitialized = false;
uint32_t lastMicros = 0;

void calibrateGyroZ() {
  Serial.println("Calibrating Gyro Z... Keep sensor completely still.");
  float sum = 0.0f;
  const int samples = 2000;
  for (int i = 0; i < samples; i++) {
    IMU.getAGT();
    sum += IMU.gyrZ();
    delay(2);
  }
  gyroZOffset = sum / samples;
  Serial.print("Gyro Z Offset: ");
  Serial.println(gyroZOffset, 4);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  Wire.begin(D4, D5);
  int status = IMU.begin();
  if (status < 0) {
    Serial.print("ICM-42688-P initialization failed. Error code: ");
    Serial.println(status);
    while (1) {}
  }

  Serial.println("ICM-42688-P initialized!");
  calibrateGyroZ();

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
  float ax = IMU.accX();
  float ay = IMU.accY();
  float az = IMU.accZ();
  float gx = IMU.gyrX();
  float gy = IMU.gyrY();
  float gz = IMU.gyrZ() - gyroZOffset; // Remove resting bias

  // Apply deadband to stop slow creep when stationary
  if (fabsf(gz) < GYRO_DEADBAND) {
    gz = 0.0f;
  }

  float rawAccelRoll = atan2f(ay, az) * RAD_TO_DEG_F;
  float rawAccelPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;

  if (!anglesInitialized) {
    rollOffset = rawAccelRoll;
    pitchOffset = rawAccelPitch;
    roll = 0.0f;
    pitch = 0.0f;
    yaw = 0.0f;
    anglesInitialized = true;
  } else {
    float accelRoll = rawAccelRoll - rollOffset;
    float accelPitch = rawAccelPitch - pitchOffset;

    roll = ALPHA * (roll + gx * dt) + (1.0f - ALPHA) * accelRoll;
    pitch = ALPHA * (pitch + gy * dt) + (1.0f - ALPHA) * accelPitch;
    yaw += gz * dt;
  }

  Serial.print("Roll: ");
  Serial.print(roll, 2);
  Serial.print("\tPitch: ");
  Serial.print(pitch, 2);
  Serial.print("\tYaw: ");
  Serial.print(yaw, 2);
  Serial.print("\tTemp (C): ");
  Serial.println(IMU.temp(), 2);

  delay(10);
    
  }
}
