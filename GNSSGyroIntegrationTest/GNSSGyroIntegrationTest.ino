#include <SparkFun_u-blox_GNSS_v3.h>
#include <Wire.h>
#include <ICM42688.h>
#include <math.h>

SFE_UBLOX_GNSS_SERIAL myGNSS;

// Define free digital pins on the Arduino Nano ESP32 for Serial1
const int GNSS_RX_PIN = D0; // Connect to NEO-F10 TX
const int GNSS_TX_PIN = D1; // Connect to NEO-F10 RX

ICM42688 IMU(Wire, 0x68);

constexpr float RAD_TO_DEG_F = 57.2957795f;
constexpr float ALPHA = 0.96f;          // Gyro weight for roll/pitch
constexpr float YAW_ALPHA = 0.98f;      // Gyro weight for yaw fusion when moving
constexpr float GYRO_DEADBAND = 0.15f;  // deg/s threshold to ignore resting noise
constexpr long MIN_GROUND_SPEED = 500;  // mm/s (0.5 m/s) required for valid GPS heading

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;
float rollOffset = 0.0f;
float pitchOffset = 0.0f;
float gyroZOffset = 0.0f;
bool anglesInitialized = false;
uint32_t lastMicros = 0;

// Helper to keep angles between -180 and +180 degrees
float wrap180(float angle) {
  while (angle > 180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle;
}

// Helper to keep yaw in standard compass format (0 to 360 degrees)
float wrap360(float angle) {
  while (angle >= 360.0f) angle -= 360.0f;
  while (angle < 0.0f) angle += 360.0f;
  return angle;
}

void calibrateGyroZ() {
  Serial.println("Calibrating Yaw Gyro (remapped Z <- X)... Keep sensor completely still.");
  float sum = 0.0f;
  const int samples = 2000;
  for (int i = 0; i < samples; i++) {
    IMU.getAGT();
    sum += IMU.gyrX(); // New Z is mapped from old X
    delay(2);
  }
  gyroZOffset = sum / samples;
  Serial.print("Yaw Gyro Offset: ");
  Serial.println(gyroZOffset, 4);
}

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Serial.println("NEO-F10N + ICM-42688-P Fusion (X->Y, Y->Z, Z->X remapped)");

  Serial1.begin(38400, SERIAL_8N1, GNSS_RX_PIN, GNSS_TX_PIN);
  while (myGNSS.begin(Serial1) == false) {
    Serial.println("u-blox GNSS not detected at 38400 baud. Retrying...");
    delay(1000);
  }
  Serial.println("GNSS connected!");
  myGNSS.setUART1Output(COM_TYPE_UBX);

  Wire.begin(D4, D5);
  int status = IMU.begin();
  if (status < 0) {
    Serial.print("ICM-42688-P initialization failed. Error code: ");
    Serial.println(status);
    while (1) {}
  }
  Serial.println("ICM-42688-P initialized!");

  calibrateGyroZ();

  // Wait for valid 3D GNSS fix before starting main loop
  Serial.println("Waiting for GNSS 3D fix...");
  while (true) {
    if (myGNSS.getPVT()) {
      byte fixType = myGNSS.getFixType();
      byte SIV = myGNSS.getSIV();
      if (fixType >= 3 && myGNSS.getGnssFixOk()) {
        // Initialize yaw to current GNSS heading if available
        yaw = myGNSS.getHeading() / 100000.0f;
        Serial.println("GNSS 3D Fix acquired! Starting data output.");
        break;
      }
      Serial.print("Acquiring fix... Type: ");
      Serial.print(fixType);
      Serial.print(" | SIV: ");
      Serial.println(SIV);
    }
    delay(100);
  }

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

  // Remap: X -> Y, Y -> Z, Z -> X
  float ax = IMU.accY();
  float ay = IMU.accZ();
  float az = IMU.accX();
  float gx = IMU.gyrY();
  float gy = IMU.gyrZ();
  float gz = IMU.gyrX() - gyroZOffset;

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
    anglesInitialized = true;
  } else {
    float accelRoll = rawAccelRoll - rollOffset;
    float accelPitch = rawAccelPitch - pitchOffset;
    roll = ALPHA * (roll + gx * dt) + (1.0f - ALPHA) * accelRoll;
    pitch = ALPHA * (pitch + gy * dt) + (1.0f - ALPHA) * accelPitch;

    // Note: Remapped yaw axis (+Z of sensor) is CCW positive, while Compass Heading is CW positive.
    // Subtracting gz * dt aligns IMU yaw direction with compass heading.
    yaw = wrap360(yaw - gz * dt);
  }

  // Check for new GNSS solution
  if (myGNSS.getPVT()) {
    long latitude = myGNSS.getLatitude();
    long longitude = myGNSS.getLongitude();
    long altitude = myGNSS.getAltitude();
    byte SIV = myGNSS.getSIV();
    long groundSpeed = myGNSS.getGroundSpeed(); // mm/s
    float gnssHeading = myGNSS.getHeading() / 100000.0f; // deg (0 to 360)

    // Only fuse GNSS heading when moving fast enough for valid Course Over Ground
    if (myGNSS.getGnssFixOk() && groundSpeed > MIN_GROUND_SPEED) {
      float headingError = wrap180(gnssHeading - yaw);
      yaw = wrap360(yaw + (1.0f - YAW_ALPHA) * headingError);
    }

    Serial.print("Roll: ");
    Serial.print(roll, 2);
    Serial.print("\tPitch: ");
    Serial.print(pitch, 2);
    Serial.print("\tYaw: ");
    Serial.print(yaw, 2);
    Serial.print("\tTemp (C): ");
    Serial.print(IMU.temp(), 2);
    Serial.print(" | Lat: ");
    Serial.print(latitude / 10000000.0, 7);
    Serial.print(" | Lon: ");
    Serial.print(longitude / 10000000.0, 7);
    Serial.print(" | Alt: ");
    Serial.print(altitude / 1000.0, 1);
    Serial.print(" | Spd(m/s): ");
    Serial.print(groundSpeed / 1000.0, 2);
    Serial.print(" | SIV: ");
    Serial.println(SIV);
  }
}
